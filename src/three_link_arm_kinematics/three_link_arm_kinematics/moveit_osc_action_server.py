import rclpy
import time
import numpy as np
from rclpy.node import Node
from rclpy.action import (ActionServer,GoalResponse,CancelResponse,)
from control_msgs.action import FollowJointTrajectory
from .trajectory_parser import TrajectoryParser
from .trajectory_sampler import TrajectorySampler
from rclpy.task import Future
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger
from controller_manager_msgs.msg import ControllerManagerActivity
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from .osc_control_core import OSCControlCore
from rclpy.duration import Duration
from .stop_trajectory_sampler import StopTrajectorySampler
from .stop_trajectory_search import StopTrajectorySearch
from .joint_emergency_brake import JointEmergencyBrake

#创建 Action Server 类
class MoveItOSCActionServer(Node):
  def __init__(self):
    super().__init__("moveit_osc_action_server")
    self.parser = TrajectoryParser()

    # 轨迹与执行状态
    self.pending_sampler = None
    self.active_sampler = None
    self.active_goal_handle = None
    self.execution_future = None
    self.start_time = None
    self.last_log_time = -1.0
    self.state = "IDLE"
    # Active / Pending 双缓冲任务管理
    self.active_context = None
    self.pending_context = None
    self.goal_contexts = {}
    self.preempt_requested = False
    # 默认路径容差
    self.path_position_tolerance = np.full(3, 0.05)
    self.path_velocity_tolerance = np.full(3, 0.2)
    # 终点容差
    self.goal_position_tolerance = np.full(3, 0.02)
    self.goal_velocity_tolerance = np.full(3, 0.05)
    # 当前任务的独立容差配置
    self.goal_config = None
    self.goal_time_tolerance = 1.0
    self.finish_start_time = None
    # 平滑停止轨迹配置
    # 主动制动实验开关
    self.experimental_predictive_braking = True
    # 奇异值趋势历史数据
    self.braking_history = []
    # 奇异值趋势估计窗口
    self.braking_window = 0.1
    # 额外制动时间余量
    self.braking_reserve = 0.02
    # STOPPING阶段独立预测保护
    self.experimental_stopping_guard = True
    # 预测未来30ms，每1ms采样一次
    self.stopping_prediction_times = (np.arange(31, dtype=float) * 0.001)
    self.stop_duration = 0.5
    self.stop_time_tolerance = 1.0
    self.stop_position_tolerance = 0.02
    self.stop_velocity_tolerance = 0.02
    self.stop_sampler = None
    self.stop_start_time = None
    self.stop_outcome = None
    self.stop_peak_raw = np.zeros(3)
    # STOPPING 切换力矩记录
    self.stop_transition_pending = False
    self.stop_transition_previous_torque = None
    self.stop_transition_reason = None
    # Action Feedback 发布周期
    self.feedback_period = 0.1
    self.last_feedback_time = -float("inf")

    # 允许启动时选择控制模式
    self.declare_parameter("control_mode", "A_strict")
    control_mode = self.get_parameter("control_mode").value
    self.core = OSCControlCore(
      torque_limit=(5.3, 5.3, 5.3),
      control_mode=control_mode,
    )
    # 自适应制动实验开关，默认保留原控制流程
    self.declare_parameter( "experimental_adaptive_stop", False)
    self.experimental_adaptive_stop = (self.get_parameter( "experimental_adaptive_stop").value)
    # 复用现有动力学及运动学模型
    self.stop_search = StopTrajectorySearch(
      model=self.core.osc.dynamics,
      kin=self.core.controller.kinematics,
      torque_limit=5.3
    )
    # 独立关节空间应急制动
    self.emergency_brake = JointEmergencyBrake(
      model=self.core.osc.dynamics,
      torque_limit=5.3,
      kv=10.0
    )
    # 搜索时间软预算
    self.stop_search_budget_ms = 5.0
    # 应急制动状态
    self.emergency_states = (
      "EMERGENCY_BRAKING",
      "EMERGENCY_HOLD",
      "EMERGENCY_FAILED",
    )
    self.emergency_start_time = None
    self.emergency_low_speed_since = None
    self.emergency_anchor = None
    self.emergency_reason = None
    self.emergency_timeout = 3.0
    self.emergency_hold_duration = 2.0
    self.get_logger().info(f"当前 OSC 控制模式: {control_mode}")

    self.q = None
    self.dq = None
    self.hold_q = None
    self.last_joint_wall = None
    # 关节反馈原始仿真时间戳
    self.last_joint_stamp_ns = None
    # 接收关节反馈时的仿真时间
    self.last_joint_receive_sim_ns = None
    # 有效关节反馈序号
    self.joint_sample_seq = 0
    self.last_effort_wall = None
    self.last_raw_effort = None
    self.last_commanded_torque = None
    self.last_sim = None
    self.effort_active = False
    # 控制器是否曾经成功接管
    self.controller_ever_active = False
    # 控制循环间隔监测
    self.last_control_loop_wall = None
    self.last_loop_gap_ms = None
    # 启动阶段关节反馈稳定性检查
    self.valid_joint_streak = 0
    self.startup_feedback_required = 20
    self.startup_feedback_waiting = False

    # 订阅实际关节状态
    self.create_subscription(JointState, "/joint_states", self.on_joint_state, 10)
    # 订阅控制器运行状态
    activity_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    self.create_subscription(ControllerManagerActivity, "/controller_manager/activity", self.on_controller_activity, activity_qos)
    # 力矩指令与跟踪日志
    self.tau_pub = self.create_publisher(Float64MultiArray, "/joint_effort_command", 10)
    self.tracking_pub = self.create_publisher(Float64MultiArray, "/osc_tracking", 10)
    self.torque_debug_pub = self.create_publisher(Float64MultiArray, "/osc_torque_debug", 10)
    self.qp_debug_pub = self.create_publisher(Float64MultiArray, "/osc_qp_debug", 10,)
    # OSC控制链路时间诊断
    self.timing_debug_pub = self.create_publisher(Float64MultiArray,"/osc_timing_debug",10,)
    self.create_service(Trigger, "/osc_ready", self.on_ready)

    self.action_server = ActionServer(
      self,
      FollowJointTrajectory,
      "/osc_goal_probe/follow_joint_trajectory",
      execute_callback=self.execute_callback,
      goal_callback=self.goal_callback,
      cancel_callback=self.cancel_callback,
      handle_accepted_callback=self.handle_accepted_callback,
    )
    self.get_logger().info("OSC Action Server 已启动")
    self.control_period = 0.01
    self.create_timer(self.control_period, self.control_loop)

  #新增关节状态回调
    # 获取实际关节位置和速度
  def on_joint_state(self, msg):
    names = ("joint1", "joint2", "joint3")
    if not all(name in msg.name for name in names):
      return
    indices = [msg.name.index(name) for name in names]
    if max(indices) >= len(msg.position) or max(indices) >= len(msg.velocity):
      return
    q = np.array([msg.position[i] for i in indices], dtype=float)
    dq = np.array([msg.velocity[i] for i in indices], dtype=float)
    if np.all(np.isfinite(q)) and np.all(np.isfinite(dq)):
      now_wall = time.monotonic()
      # 首次反馈或反馈间隔超过200ms，重新累计稳定次数
      if (self.last_joint_wall is None or now_wall - self.last_joint_wall > 0.2):
        self.valid_joint_streak = 0
      # 连续有效反馈计数，最多记录20次
      self.valid_joint_streak = min(self.valid_joint_streak + 1, self.startup_feedback_required,)
      self.q = q
      self.dq = dq
      self.last_joint_wall = now_wall
      # 保存该帧关节状态的原始采样时间
      self.last_joint_stamp_ns = ( msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec)
      # 保存接收到该帧时的仿真时钟
      self.last_joint_receive_sim_ns = (self.get_clock().now().nanoseconds)
      # 每接收一帧有效关节状态，序号增加
      self.joint_sample_seq += 1

  # 获取 effort_controller 激活状态
  def on_controller_activity(self, msg):
    active = any(c.name == "effort_controller" and c.state.label == "active" for c in msg.controllers)
    was_active = self.effort_active
    self.effort_active = active
    # 记录控制器第一次成功接管
    if active and not self.controller_ever_active:
      self.controller_ever_active = True
      self.get_logger().info( "effort_controller 首次成功接管")
    # 曾经接管成功，后来意外停止，立即故障锁定
    if was_active and not active:
      self.fault("effort_controller 意外停止")

  #新增就绪检查与故障处理
      # 检查控制器是否具备执行条件
  def check_ready(self):
    now = time.monotonic()
    # 故障状态必须明确报告，不能当作普通忙碌状态
    if self.state == "FAULT":
      return "OSC 当前处于 FAULT"
    if self.state != "IDLE":
      return "OSC 当前非空闲状态"
    if self.q is None or self.dq is None or self.hold_q is None:
      return "尚未获得有效保持姿态"
    if self.last_joint_wall is None or now - self.last_joint_wall > 0.2:
      return "关节反馈超时"
    # 启动阶段要求连续20条有效关节反馈
    if (
      self.startup_feedback_waiting
      or self.valid_joint_streak < self.startup_feedback_required
    ):
      return (
        f"启动阶段等待关节反馈稳定 "
        f"({self.valid_joint_streak}/{self.startup_feedback_required})"
      )
    if self.q is None or self.dq is None or self.hold_q is None:
      return "尚未获得有效保持姿态"
    if self.last_joint_wall is None or now - self.last_joint_wall > 0.2:
      return "关节反馈超时"
    if self.last_effort_wall is None or now - self.last_effort_wall > 0.1:
      return "尚无有效力矩"
    if np.max(np.abs(self.dq)) > 0.1:
      return "关节速度过大"
    if np.max(np.abs(self.q - self.hold_q)) > 0.02:
      return "保持姿态误差过大"
    # 根据控制模式执行不同的就绪检查
    if self.core.control_mode == "D_qp":
      # D_qp 检查最终输出力矩
      if self.last_commanded_torque is None:
        return "尚无有效最终力矩"
      if not np.all(np.isfinite(self.last_commanded_torque)):
        return "最终输出力矩包含非法数值"
      if np.any(np.abs(self.last_commanded_torque) > self.core.torque_limit + 1e-5):
        return "最终输出力矩超限"
    else:
      # A_strict 保留原来的检查逻辑
      if self.last_raw_effort is None or np.any(
          np.abs(self.last_raw_effort) > self.core.torque_limit
      ):
        return "需求力矩超限"
    return None
  
  def on_ready(self, request, response):
    reason = self.check_ready()
    response.success = reason is None
    response.message = reason or "OSC 已就绪"
    return response

  #验证与上下文管理函数
    # 检查新 Goal 的硬件与反馈条件，允许当前机械臂正在运动
  def check_goal_ready(self):
    if self.state in self.emergency_states:
      return "当前处于应急制动锁定状态"
    now = time.monotonic()
    if self.state == "FAULT":
      return "OSC 当前处于 FAULT"
    if not self.effort_active:
      return "effort_controller 未激活"
    if self.q is None or self.dq is None:
      return "尚未获得有效关节反馈"
    if self.last_joint_wall is None or now - self.last_joint_wall > 0.2:
      return "关节反馈超时"
    if self.last_effort_wall is None or now - self.last_effort_wall > 0.1:
      return "尚无有效力矩"
    if not np.all(np.isfinite(self.q)) or not np.all(np.isfinite(self.dq)):
      return "关节反馈包含非法数值"
    return None
  
  # 将 Goal 解析为独立候选任务，不修改当前 Active / Pending
  def prepare_goal_request(self, goal_request, check_start=True):
    stamp = goal_request.trajectory.header.stamp
    if stamp.sec != 0 or stamp.nanosec != 0:
      raise ValueError("暂不支持指定轨迹启动时间")
    if goal_request.multi_dof_trajectory.points or goal_request.multi_dof_trajectory.joint_names:
      raise ValueError("暂不支持多自由度轨迹")
    if goal_request.component_path_tolerance or goal_request.component_goal_tolerance:
      raise ValueError("暂不支持多自由度分量容差")

    path_position, path_velocity = self.parse_tolerance(goal_request.path_tolerance, self.path_position_tolerance, self.path_velocity_tolerance)
    goal_position, goal_velocity = self.parse_tolerance(goal_request.goal_tolerance, self.goal_position_tolerance, self.goal_velocity_tolerance)

    duration = goal_request.goal_time_tolerance
    if duration.sec < 0 or not 0 <= duration.nanosec < 1000000000:
      raise ValueError("终点时间容差不合法")
    goal_time = duration.sec + duration.nanosec * 1e-9
    if goal_time == 0.0:
      goal_time = self.goal_time_tolerance

    data = self.parser.parse(goal_request.trajectory)
    if check_start:
      q_error = np.max(np.abs(data.q[0] - self.q))
      dq_error = np.max(np.abs(data.dq[0] - self.dq))
      if q_error > 0.02:
        raise ValueError( f"当前关节位置未对准轨迹起点: {q_error:.6f}")
      if dq_error > 0.1:
        raise ValueError( f"轨迹起始速度不匹配: {dq_error:.6f}")
    # 末点必须具有零速度，但允许有限的非零加速度
    if np.max(np.abs(data.dq[-1])) > 1e-8:
      raise ValueError("轨迹终点速度必须为零")
    
    sampler = TrajectorySampler(data)
    config = {
      "path_position": path_position,
      "path_velocity": path_velocity,
      "goal_position": goal_position,
      "goal_velocity": goal_velocity,
      "goal_time": goal_time,
    }
    return sampler, config

  # 完成指定 Goal 的 Future
  def resolve_goal_context(self, ctx, outcome):
    if ctx is not None and not ctx["future"].done():
      ctx["future"].set_result(outcome)

  # 将一个完整任务安装为 Active
  def activate_goal_context(self, ctx):
    self.active_context = ctx
    self.active_goal_handle = ctx["handle"]
    self.execution_future = ctx["future"]
    self.active_sampler = None
    self.pending_sampler = ctx["sampler"]
    self.goal_config = ctx["config"]
    self.start_time = None
    self.finish_start_time = None
    self.last_log_time = -1.0
    self.last_feedback_time = -float("inf")
    self.stop_sampler = None
    self.stop_start_time = None
    self.stop_outcome = None
    self.stop_peak_raw = np.zeros(3)
    self.stop_transition_pending = False
    self.stop_transition_previous_torque = None
    self.stop_transition_reason = None
    self.preempt_requested = False
    self.state = "PREPARING"

  # 当前 Goal 结束后，清理旧任务并尝试接管 Pending
  def finish_active_context(self, ctx):
    if self.active_context is not ctx:
      return

    self.active_context = None
    self.active_goal_handle = None
    self.execution_future = None
    self.active_sampler = None
    self.pending_sampler = None
    self.goal_config = None
    self.start_time = None
    self.finish_start_time = None
    self.stop_sampler = None
    self.stop_start_time = None
    self.stop_outcome = None
    self.stop_peak_raw = np.zeros(3)
    self.stop_transition_pending = False
    self.stop_transition_previous_torque = None
    self.stop_transition_reason = None

    # 应急状态必须锁定
    # 不自动进入IDLE或接管Pending
    if (self.state == "FAULT" or self.state in self.emergency_states):
      return

    next_ctx = self.pending_context
    self.pending_context = None
    self.preempt_requested = False

    if next_ctx is None:
      self.state = "IDLE"
      self.get_logger().info("当前无待执行 Goal，进入 IDLE")
      return

    if next_ctx["future"].done():
      self.state = "IDLE"
      return

    # 交接前重新检查新轨迹起点
    q_error = np.max(np.abs(next_ctx["sampler"].data.q[0] - self.q))
    dq_error = np.max(np.abs(next_ctx["sampler"].data.dq[0] - self.dq))

    if q_error > 0.02 or dq_error > 0.1:
      self.resolve_goal_context(next_ctx, {
        "success": False,
        "error_code": FollowJointTrajectory.Result.INVALID_GOAL,
        "message": f"Pending Goal 起点与停止后的实际状态不匹配: q_error={q_error:.6f}, dq_error={dq_error:.6f}",
      })
      self.state = "IDLE"
      self.get_logger().warn("Pending Goal 起点检查失败，拒绝接管")
      return

    self.activate_goal_context(next_ctx)
    self.get_logger().info("Pending -> Active，安全交接完成")

  # 发布关节力矩
  def publish_torque(self, torque):
    msg = Float64MultiArray()
    msg.data = torque.tolist()
    self.tau_pub.publish(msg)

    # 发布 Action 执行反馈
  
  def publish_feedback(self, elapsed, qd, dqd, ddqd, q, dq):
    if self.active_goal_handle is None or self.execution_future is None or self.execution_future.done():
      return
    if elapsed - self.last_feedback_time < self.feedback_period:
      return
    feedback = FollowJointTrajectory.Feedback()
    feedback.header.stamp = self.get_clock().now().to_msg()
    feedback.joint_names = list(self.parser.joint_names)
    # 期望关节状态
    feedback.desired.positions = qd.tolist()
    feedback.desired.velocities = dqd.tolist()
    feedback.desired.accelerations = ddqd.tolist()
    # 实际关节状态
    feedback.actual.positions = q.tolist()
    feedback.actual.velocities = dq.tolist()
    # 关节跟踪误差
    feedback.error.positions = (qd - q).tolist()
    feedback.error.velocities = (dqd - dq).tolist()
    # 当前执行时间
    duration = Duration(seconds=elapsed).to_msg()
    feedback.desired.time_from_start = duration
    feedback.actual.time_from_start = duration
    feedback.error.time_from_start = duration
    self.active_goal_handle.publish_feedback(feedback)
    self.last_feedback_time = elapsed
  
  # 沿用原 Gazebo 实验的故障保护策略
  def fault(self, reason):
    if self.state != "FAULT":
      now_wall = time.monotonic()
      # 距离上次有效关节反馈的时间
      if self.last_joint_wall is None:
        state_age_text = "n/a"
      else:
        state_age_text = (f"{(now_wall - self.last_joint_wall) * 1000.0:.1f}")
      # 两次控制循环进入之间的间隔
      if self.last_loop_gap_ms is None:
        loop_gap_text = "n/a"
      else:
        loop_gap_text = f"{self.last_loop_gap_ms:.1f}"

      self.get_logger().error(
        f"OSC FAULT: {reason} | "
        f"state_age_ms={state_age_text} | "
        f"loop_gap_ms={loop_gap_text} | "
        f"effort_active={self.effort_active} | "
        f"controller_ever_active={self.controller_ever_active}"
      )
    self.state = "FAULT"
    self.preempt_requested = False
    self.publish_torque(np.zeros(3))
    outcome = {"success": False, "error_code": -100, "message": reason}
    if self.active_context is not None:
      self.resolve_goal_context(self.active_context, outcome.copy())
    elif self.execution_future is not None and not self.execution_future.done():
      self.execution_future.set_result(outcome.copy())
    if self.pending_context is not None:
      pending = self.pending_context
      self.pending_context = None
      self.resolve_goal_context(pending, outcome.copy())

  #新增容差解析函数
    # 解析客户端指定的逐关节容差
  def parse_tolerance(self, tolerances, default_position, default_velocity):
    position = default_position.copy()
    velocity = default_velocity.copy()
    names = self.parser.joint_names
    seen = set()
    for item in tolerances:
      if item.name not in names or item.name in seen:
        raise ValueError(f"容差关节名称不合法: {item.name}")
      seen.add(item.name)
      i = names.index(item.name)
      for value, target in ((item.position, position), (item.velocity, velocity)):
        if not np.isfinite(value):
          raise ValueError("容差包含非有限数值")
        if value == -1.0:
          target[i] = np.inf
        elif value > 0.0:
          target[i] = value
        elif value != 0.0:
          raise ValueError("容差数值不合法")
      # 当前没有实际加速度反馈
      if item.acceleration not in (0.0, -1.0):
        raise ValueError("暂不支持指定加速度容差")

    return position, velocity

  #新增路径误差检查函数
    # 检查当前周期的路径跟踪误差
  def check_path_tolerance(self, qd, dqd, q, dq):
    position_error = np.abs(qd - q)
    velocity_error = np.abs(dqd - dq)
    position_bad = np.flatnonzero(position_error > self.goal_config["path_position"])
    velocity_bad = np.flatnonzero(velocity_error > self.goal_config["path_velocity"])
    if position_bad.size > 0:
      i = position_bad[0]
      return f"{self.parser.joint_names[i]} 路径位置误差超限: {position_error[i]:.6f} rad"
    if velocity_bad.size > 0:
      i = velocity_bad[0]
      return f"{self.parser.joint_names[i]} 路径速度误差超限: {velocity_error[i]:.6f} rad/s"
    return None

  #趋势观察函数
  def predict_braking_margin(self, elapsed, sigma):
    """使用滑动窗口估计到达奇异保护线的时间。"""
    elapsed = float(elapsed)
    sigma = float(sigma)
    # 保存本拍奇异值
    self.braking_history.append((elapsed, sigma))
    # 寻找距离当前时刻至少100ms的历史状态
    target = elapsed - self.braking_window
    # 保留窗口边界之前最近的一个样本
    while ( len(self.braking_history) >= 2 and self.braking_history[1][0] <= target + 1e-9):
      self.braking_history.pop(0)
    old_time, old_sigma = self.braking_history[0]
    dt = elapsed - old_time
    # 历史数据不足
    if dt < self.braking_window - 1e-9:
      return None
    # 奇异值下降速度
    closing_rate = (old_sigma - sigma) / dt
    # 未向奇异区域接近
    if closing_rate <= 0.0:
      return None
    # 预计到达奇异保护线的剩余时间
    eta = ( sigma - self.core.MIN_TASK_SIGMA) / closing_rate
    return float(eta)

  def predict_stopping_sigma(self, q, dq):
    """预测STOPPING阶段短时间内的奇异值风险。"""
    # 根据当前关节速度预测未来关节位置
    q_pred = (q[None, :] + self.stopping_prediction_times[:, None] * dq[None, :])
    # 批量计算预测姿态的Jacobian
    J_pred = ( self.core.controller.kinematics.jacobian( q_pred ))
    # 获取各预测姿态的最小奇异值
    sigma_all = np.linalg.svd( J_pred,compute_uv=False)[:, -1]
    # 整个预测区间的最小奇异值
    sigma_pred = float(np.min(sigma_all))
    # 检查预计首次越过保护线的时刻
    hits = np.flatnonzero( sigma_all <= self.core.MIN_TASK_SIGMA)
    hit_time = None
    if hits.size > 0:
      hit_time = float( self.stopping_prediction_times[hits[0]])
    return sigma_pred, hit_time


  #新增应急制动入口
    # 进入独立关节空间应急制动
  def enter_emergency(self, now, reason):
    self.state = "EMERGENCY_BRAKING"
    self.emergency_start_time = now
    self.emergency_low_speed_since = None
    self.emergency_anchor = None
    self.emergency_reason = reason
    self.preempt_requested = False
    # 保存切换前的力矩
    self.stop_transition_previous_torque = (
      None
      if self.last_commanded_torque is None
      else self.last_commanded_torque.copy()
    )
    self.stop_transition_pending = True
    self.stop_transition_reason = reason
    # 应急制动期间禁止Pending自动接管
    if self.pending_context is not None:
      pending = self.pending_context
      self.pending_context = None
      self.resolve_goal_context(pending, {
        "success": False,
        "error_code": -100,
        "message": "进入应急制动，拒绝Pending Goal接管",
      })
    self.get_logger().warn( f"进入 EMERGENCY_BRAKING: {reason}")

  # 独立关节空间应急控制周期
  def emergency_control_step(self, now, q, dq):
    # 保留硬件及反馈安全保护
    if not self.effort_active:
      self.fault("应急制动期间控制器未激活")
      return
    if (
      self.last_joint_wall is None
      or time.monotonic() - self.last_joint_wall > 0.2
    ):
      self.fault("应急制动期间关节反馈超时")
      return
    if (
      not np.all(np.isfinite(q))
      or not np.all(np.isfinite(dq))
    ):
      self.fault("应急制动反馈数据非法")
      return
    # 独立检查关节实际安全边界
    if np.any(np.abs(q) > 3.14):
      self.fault("应急制动关节位置超限")
      return
    # 应急模式采用URDF速度限制
    if np.any(np.abs(dq) > 2.0):
      self.fault("应急制动关节速度超限")
      return
    try:
      result = self.emergency_brake.calculate(q, dq)
      torque = result["torque"]
      raw = result["raw"]
      if (
        not np.all(np.isfinite(raw))
        or not np.all(np.isfinite(torque))
        or np.any(np.abs(torque) > 5.3 + 1e-9)
      ):
        raise ValueError("应急制动力矩异常")
    except (
      ValueError,
      RuntimeError,
      np.linalg.LinAlgError,
      FloatingPointError
    ) as exc:
      self.fault(str(exc))
      return
    # 记录应急切换首拍力矩阶跃
    if self.stop_transition_pending:
      previous = self.stop_transition_previous_torque
      if previous is not None:
        delta_tau = torque - previous
        self.get_logger().info(
          f"应急切换力矩阶跃: "
          f"tau_before={previous.round(6)}, "
          f"tau_after={torque.round(6)}, "
          f"delta_tau={delta_tau.round(6)}, "
          f"max_abs_delta="
          f"{np.max(np.abs(delta_tau)):.6f} N·m"
        )
      self.stop_transition_pending = False
      self.stop_transition_previous_torque = None
      self.stop_transition_reason = None
    # 发布独立应急力矩
    self.publish_torque(torque)
    self.last_raw_effort = raw.copy()
    self.last_commanded_torque = torque.copy()
    self.last_effort_wall = time.monotonic()
    # 保留原来的力矩调试话题
    torque_debug = Float64MultiArray()
    torque_debug.data = np.concatenate(
      [raw, torque]
    ).tolist()
    self.torque_debug_pub.publish(torque_debug)
    # 已报告应急失败后保持锁定
    # 继续限幅减速，不恢复OSC
    if self.state == "EMERGENCY_FAILED":
      return
    # 判断是否满足低速及静态保持条件
    velocity_ok = (
      np.max(np.abs(dq))
      <= self.stop_velocity_tolerance
    )
    hold_ok = result["hold_feasible"]
    if velocity_ok and hold_ok:
      if self.emergency_anchor is None:
        self.emergency_anchor = q.copy()
        self.emergency_low_speed_since = now
      position_ok = (
        np.max(np.abs(q - self.emergency_anchor))
        <= self.stop_position_tolerance
      )
      if not position_ok:
        self.emergency_anchor = None
        self.emergency_low_speed_since = None
    else:
      self.emergency_anchor = None
      self.emergency_low_speed_since = None
    # 已经停止后，如果再次出现明显运动
    # 不允许自动恢复正常控制
    if self.state == "EMERGENCY_HOLD":
      if self.emergency_anchor is None:
        self.state = "EMERGENCY_FAILED"
        self.get_logger().error(
          "应急停止后无法持续保持"
        )
      return
    # 持续满足停止条件
    if self.emergency_low_speed_since is not None:
      hold_elapsed = (now - self.emergency_low_speed_since)
      if hold_elapsed >= self.emergency_hold_duration:
        self.state = "EMERGENCY_HOLD"
        self.get_logger().info(
          f"应急制动完成: "
          f"q={q.round(6)}, "
          f"dq={dq.round(6)}, "
          f"gravity_margin="
          f"{result['gravity_margin'].round(6)}"
        )
        if (
          self.execution_future is not None
          and not self.execution_future.done()
        ):
          self.execution_future.set_result({
            "success": False,
            "error_code": -100,
            "message": "正常制动不可用，已完成应急减速",
          })
        return
    # 未能在规定时间内停稳
    if now - self.emergency_start_time >= self.emergency_timeout:
      self.state = "EMERGENCY_FAILED"
      self.get_logger().error(
        f"应急制动未能按时停稳: "
        f"dq={dq.round(6)}, "
        f"gravity_margin="
        f"{result['gravity_margin'].round(6)}"
      )
      if (
        self.execution_future is not None
        and not self.execution_future.done()
      ):
        self.execution_future.set_result({
          "success": False,
          "error_code": -100,
          "message": "应急制动未能按时停稳",
        })

  # 建立平滑停止轨迹，并返回 STOPPING 当拍参考状态
  def begin_stop(self, now, qd, dqd, ddqd,canceled, reason, error_code=None):
    if self.experimental_adaptive_stop:
      # 使用实测状态作为停止轨迹初始状态
      # 初始加速度采用此前实验的B方案
      q0 = self.q.copy()
      dq0 = self.dq.copy()
      ddq0 = np.zeros(3)
      result = self.stop_search.search( q0, dq0, ddq0, budget_ms=self.stop_search_budget_ms)
      status = result["status"]
      self.get_logger().info(
        f"自适应停止搜索: "
        f"status={status}, "
        f"search_ms={result['search_ms']:.3f}"
      )
      if status == "FEASIBLE":
        sampler = result["sampler"]
        self.get_logger().info(
          f"选中停止时间: "
          f"T={sampler.duration:.3f}s, "
          f"min_sigma={result['min_sigma']:.6f}, "
          f"peak_tau={result['peak_tau'].round(6)}"
        )
      else:
        # 无可行候选或搜索超时
        # 不直接触发普通FAULT
        self.enter_emergency( now, f"{reason}; {status}; " f"{result.get('reason', '')}")
        return q0, dq0, ddq0
    else:
      # 保留原固定时间停止方式
      sampler = StopTrajectorySampler( qd, dqd, ddqd, duration=self.stop_duration)
      sampler.validate_limits()
    self.stop_sampler = sampler
    self.stop_start_time = now
    self.stop_peak_raw = np.zeros(3)
    if error_code is None:
      error_code = (
        FollowJointTrajectory.Result.SUCCESSFUL
        if canceled
        else FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
      )
    self.stop_outcome = {"success": False, "canceled": canceled,"error_code": error_code, "message": reason,
    }
    # 保存上一控制周期已经发布的最终力矩
    self.stop_transition_previous_torque = (
      None
      if self.last_commanded_torque is None
      else self.last_commanded_torque.copy()
    )
    self.stop_transition_reason = reason
    self.stop_transition_pending = True
    self.state = "STOPPING"
    # 关键：立即取得停止轨迹第0秒参考
    q_stop_ref, dq_stop_ref, ddq_stop_ref = (
      self.stop_sampler.sample(0.0)
    )
    self.get_logger().info(
      f"进入 STOPPING: {reason}, "
      f"q_stop={sampler.q_stop.round(6)}, "
      f"首拍参考 q={q_stop_ref.round(6)}, "
      f"dq={dq_stop_ref.round(6)}, "
      f"ddq={ddq_stop_ref.round(6)}"
    )
    return q_stop_ref, dq_stop_ref, ddq_stop_ref

  #编写 Goal 接收回调
  def goal_callback(self, goal_request):
    reason = self.check_ready() if self.state == "IDLE" else self.check_goal_ready()
    if reason is not None:
      self.get_logger().warn(f"拒绝 Goal: {reason}")
      return GoalResponse.REJECT
    try:
      sampler, _ = self.prepare_goal_request(goal_request, check_start=(self.state == "IDLE"))
      self.core.check_reference_singularity(sampler, self.control_period)
    except ValueError as exc:
      self.get_logger().warn(f"拒绝 Goal: {exc}")
      return GoalResponse.REJECT
    return GoalResponse.ACCEPT

  #编写 Goal 接受回调
  def handle_accepted_callback(self, goal_handle):
    try:
      check_start = (self.active_context is None and self.state == "IDLE")
      sampler, config = self.prepare_goal_request(goal_handle.request,check_start=check_start)
    except ValueError as exc:
      ctx = {
        "handle": goal_handle,
        "sampler": None,
        "config": None,
        "future": Future(executor=self.executor),
      }
      self.goal_contexts[id(goal_handle)] = ctx
      self.resolve_goal_context(ctx, {
        "success": False,
        "error_code": FollowJointTrajectory.Result.INVALID_GOAL,
        "message": str(exc),
      })
      goal_handle.execute()
      return
    ctx = {
      "handle": goal_handle,
      "sampler": sampler,
      "config": config,
      "future": Future(executor=self.executor),
    }
    self.goal_contexts[id(goal_handle)] = ctx
    if (self.state == "FAULT" or self.state in self.emergency_states):
      self.resolve_goal_context(ctx, {
        "success": False,
        "error_code": -100,
        "message": f"当前控制状态禁止接管: {self.state}",
      })
    elif self.active_context is None:
      self.activate_goal_context(ctx)
    elif self.state == "PREPARING":
      old = self.active_context
      if old["handle"].is_cancel_requested:
        outcome = {
          "success": False,
          "canceled": True,
          "error_code": FollowJointTrajectory.Result.SUCCESSFUL,
          "message": "尚未启动的 Goal 已取消",
        }
      else:
        outcome = {
          "success": False,
          "error_code": -100,
          "message": "尚未启动的 Goal 被新 Goal 替换",
        }

      self.resolve_goal_context(old, outcome)
      self.active_context = None
      self.active_goal_handle = None
      self.execution_future = None
      self.active_sampler = None
      self.pending_sampler = None
      self.goal_config = None
      self.state = "IDLE"
      self.activate_goal_context(ctx)
    else:
      # Latest Goal Wins：替换旧 Pending
      old = self.pending_context
      if old is not None:
        if old["handle"].is_cancel_requested:
          outcome = {
            "success": False,
            "canceled": True,
            "error_code": FollowJointTrajectory.Result.SUCCESSFUL,
            "message": "Pending Goal 已取消",
          }
        else:
          outcome = {
            "success": False,
            "error_code": -100,
            "message": "Pending Goal 被更新的 Goal 替换",
          }
        self.resolve_goal_context(old, outcome)
      self.pending_context = ctx
      if self.state in ("EXECUTING", "FINISHING") and self.execution_future is not None and not self.execution_future.done():
        self.preempt_requested = True
      self.get_logger().info("新 Goal 已进入 Pending，等待当前任务安全停止")
    goal_handle.execute()

  #编写执行回调
  async def execute_callback(self, goal_handle):
    ctx = self.goal_contexts.get(id(goal_handle))
    if ctx is None:
      result = FollowJointTrajectory.Result()
      result.error_code = -100
      result.error_string = "Goal 上下文不存在"
      goal_handle.abort()
      return result
    self.get_logger().info("等待轨迹执行结果")
    outcome = await ctx["future"]
    if self.state == "FAULT" and (outcome["success"] or outcome.get("canceled", False)):
      outcome = {
        "success": False,
        "error_code": -100,
        "message": "Action 返回前发生控制故障",
      }
    result = FollowJointTrajectory.Result()
    result.error_code = int(outcome["error_code"])
    result.error_string = outcome["message"]
    if outcome["success"]:
      goal_handle.succeed()
    elif outcome.get("canceled", False):
      goal_handle.canceled()
    else:
      goal_handle.abort()
    self.finish_active_context(ctx)
    self.goal_contexts.pop(id(goal_handle), None)
    return result
  
  # 100Hz OSC 在线控制
  def control_loop(self):
   # 记录控制循环两次进入之间的实际间隔
    now_wall = time.monotonic()
    if self.last_control_loop_wall is None:
      self.last_loop_gap_ms = None
    else:
      self.last_loop_gap_ms = (
        now_wall - self.last_control_loop_wall
      ) * 1000.0
    self.last_control_loop_wall = now_wall
    # FAULT 状态保持原来的零力矩保护
    if self.state == "FAULT":
      self.publish_torque(np.zeros(3))
      return
    if self.q is None or self.dq is None:
      return
    if self.last_joint_wall is None:
      return
    # 计算关节反馈实际年龄
    state_age = now_wall - self.last_joint_wall
    # 关节反馈超过200ms
    if state_age > 0.2:
      # 控制器曾经接管过：必须故障锁定
      if self.controller_ever_active:
        self.fault("关节反馈超时")
      else:
        # 控制器尚未接管：进入启动等待，不进入FAULT
        if not self.startup_feedback_waiting:
          loop_gap_text = (
            "n/a"
            if self.last_loop_gap_ms is None
            else f"{self.last_loop_gap_ms:.1f}"
          )
          self.get_logger().warning(
            "启动阶段关节反馈超时，暂缓控制器接管: "
            f"state_age_ms={state_age * 1000.0:.1f}, "
            f"loop_gap_ms={loop_gap_text}"
          )
        self.startup_feedback_waiting = True
        self.valid_joint_streak = 0
      return

    # 反馈恢复后，必须重新累计20条连续有效数据
    if self.startup_feedback_waiting:
      if self.valid_joint_streak < self.startup_feedback_required:
        return
      self.startup_feedback_waiting = False
      self.get_logger().info(
        "启动阶段关节反馈已恢复并稳定: "
        f"{self.valid_joint_streak} 条连续有效反馈"
      )

    # 本拍控制循环的仿真时间
    control_sim_ns = self.get_clock().now().nanoseconds
    now = control_sim_ns * 1e-9
    if now <= 0:
      return
    if self.last_sim is not None and now < self.last_sim:
      self.fault("仿真时钟倒退")
      return
    self.last_sim = now
    q, dq = self.q.copy(), self.dq.copy()
    # 保存本拍实际使用的关节反馈信息
    state_stamp_ns = self.last_joint_stamp_ns
    state_receive_sim_ns = (self.last_joint_receive_sim_ns)
    state_receive_wall = self.last_joint_wall
    state_sample_seq = self.joint_sample_seq
    # 应急模式独立计算，不进入OSC
    if self.state in self.emergency_states:
      self.emergency_control_step(now, q, dq)
      return
    # 首次建立保持姿态
    if self.hold_q is None:
      if np.max(np.abs(dq)) > 0.1:
        return
      self.hold_q = q.copy()
      self.get_logger().info(f"初始化保持姿态: {self.hold_q}")
    # Pending 轨迹交给控制循环
    # 每个控制周期都计算 elapsed
    # 尚未开始执行轨迹时，elapsed 默认为 0
    elapsed = 0.0 if self.start_time is None else max(0.0, now - self.start_time)
    # Pending Goal 收到 Cancel 后，独立取消，不影响 Active
    if self.pending_context is not None and self.pending_context["handle"].is_cancel_requested:
      canceled_ctx = self.pending_context
      self.pending_context = None
      self.preempt_requested = False
      self.resolve_goal_context(canceled_ctx, {
        "success": False,
        "canceled": True,
        "error_code": FollowJointTrajectory.Result.SUCCESSFUL,
        "message": "Pending Goal 已取消",
      })
      self.get_logger().info("Pending Goal 已取消，Active 保持原执行流程")
    if self.state == "PREPARING" and self.active_goal_handle is not None and not self.active_goal_handle.is_cancel_requested:
      if not self.effort_active or np.max(np.abs(q - self.pending_sampler.data.q[0])) > 0.02:
        self.fault("轨迹接管条件不满足")
        return
      self.active_sampler = self.pending_sampler
      self.pending_sampler = None
      self.start_time = now
      self.last_log_time = -1.0
      self.last_feedback_time = -float("inf")
      # 新轨迹重新建立奇异值趋势窗口
      self.braking_history.clear()
      self.state = "EXECUTING"
      self.get_logger().info("Pending -> Active，开始 OSC 控制")
    try:
      if self.state == "EXECUTING":
        # 运动阶段保留 MoveIt 原始轨迹参考
        if elapsed < self.active_sampler.duration:
          qd, dqd, ddqd = self.active_sampler.sample(elapsed)
        else:
          # 规划时间结束，切换为静态终点参考
          qd = self.active_sampler.data.q[-1].copy()
          dqd, ddqd = np.zeros(3), np.zeros(3)
      elif self.state == "STOPPING":
        qd, dqd, ddqd = self.stop_sampler.sample(now - self.stop_start_time)
      else:
        qd = self.hold_q.copy()
        dqd, ddqd = np.zeros(3), np.zeros(3)
      # Cancel 请求优先于路径容差判断
      # 客户端主动 Cancel 优先级最高
      if self.state in ("PREPARING", "EXECUTING", "FINISHING") and self.active_goal_handle is not None and self.active_goal_handle.is_cancel_requested and not self.execution_future.done():
        if self.start_time is None:
          self.start_time = now
          self.last_feedback_time = -float("inf")
        qd, dqd, ddqd = self.begin_stop(now, qd, dqd, ddqd,True, "用户取消轨迹")
      # 新 Goal 到达，要求 Active 安全停止
      elif self.preempt_requested and self.pending_context is not None and self.state in ("EXECUTING", "FINISHING"):
        self.preempt_requested = False
        qd, dqd, ddqd = self.begin_stop(now, qd, dqd, ddqd, False, "被新 Goal 抢占",error_code=-100)
        # 路径容差及主动制动检查
      elif ( self.state == "EXECUTING" and elapsed < self.active_sampler.duration):
        path_failure = self.check_path_tolerance( qd, dqd, q, dq)
        # 保留原有路径容差保护
        if path_failure is not None:
          qd, dqd, ddqd = self.begin_stop( now, qd, dqd, ddqd, False, path_failure)
        # 主动预测奇异区域制动余量
        elif ( self.experimental_adaptive_stop and self.experimental_predictive_braking):
          J = self.core.controller.kinematics.jacobian(q)
          sigma = float( np.linalg.svd( J, compute_uv=False )[-1])
          eta = self.predict_braking_margin( elapsed, sigma)
          # 当前参考停止时间加实验余量
          horizon = ( self.stop_duration + self.braking_reserve)
          # 尚未越过保护线，但预测制动余量不足
          if ( eta is not None and 0.0 <= eta <= horizon):
            reason = (
              "奇异区域主动制动: "
              f"t={elapsed:.3f}s, "
              f"sigma={sigma:.6f}, "
              f"ETA={eta:.6f}s, "
              f"horizon={horizon:.3f}s"
            )
            self.get_logger().warn(reason)
            qd, dqd, ddqd = self.begin_stop( now, qd, dqd, ddqd, False, reason, error_code=-100)
      # 调用 OSC 控制算法
      # begin_stop()可能在本拍切换至应急制动
      if self.state in self.emergency_states:
        self.emergency_control_step(now, q, dq)
        return
      # STOPPING阶段独立奇异风险预测
      if ( self.state == "STOPPING" and self.experimental_adaptive_stop and self.experimental_stopping_guard):
        sigma_pred, hit_time = ( self.predict_stopping_sigma(q, dq))
        # 预计即将越过奇异保护线
        if sigma_pred <= self.core.MIN_TASK_SIGMA:
          reason = (
            "STOPPING 短时奇异风险: "
            f"t={elapsed:.3f}s, "
            f"sigma_pred={sigma_pred:.6f}, "
            f"hit_time_ms={hit_time * 1000:.3f}"
          )
          # 停止当前任务空间制动
          # 切换至独立关节空间应急制动
          self.enter_emergency(now, reason)
          # 本拍立即计算并发布应急力矩
          self.emergency_control_step(now, q, dq)
          return
      # 调用 OSC 控制算法并统计耗时
      # 记录核心计算开始时刻
      core_begin_sim_ns = (self.get_clock().now().nanoseconds)
      core_begin_wall = time.monotonic()
      # 原有OSC核心计算耗时统计
      core_start = time.perf_counter()
      result = self.core.calculate( q, dq, qd, dqd, ddqd)
      core_time_ms = ( time.perf_counter() - core_start) * 1000.0
      torque = result["torque"]
      if self.stop_transition_pending:
        if self.stop_transition_previous_torque is None:
          self.get_logger().warning(
            f"STOPPING 切换力矩阶跃无法计算: "
            f"reason={self.stop_transition_reason}, "
            "切换前尚无已发布力矩"
          )
        else:
          tau_before = self.stop_transition_previous_torque
          delta_tau = torque - tau_before
          self.get_logger().info(
            f"STOPPING 切换力矩阶跃: "
            f"reason={self.stop_transition_reason}, "
            f"tau_before={tau_before.round(6)}, "
            f"tau_after={torque.round(6)}, "
            f"delta_tau={delta_tau.round(6)}, "
            f"max_abs_delta="
            f"{np.max(np.abs(delta_tau)):.6f} N·m, "
            f"l2_delta="
            f"{np.linalg.norm(delta_tau):.6f} N·m"
          )
        self.stop_transition_pending = False
        self.stop_transition_previous_torque = None
        self.stop_transition_reason = None

    except (ValueError,RuntimeError, np.linalg.LinAlgError, FloatingPointError) as exc:
      if self.stop_transition_pending:
        self.get_logger().error(
          f"STOPPING 切换当拍力矩计算失败，无法计算 Δτ: "
          f"reason={self.stop_transition_reason}, error={exc}"
        )
        self.stop_transition_pending = False
        self.stop_transition_previous_torque = None
        self.stop_transition_reason = None
      self.fault(str(exc))
      return
    # 记录力矩发布前的单调时间
    publish_begin_wall = time.monotonic()
    # 发布力矩
    self.publish_torque(torque)
    # 记录力矩发布返回时刻
    publish_end_wall = time.monotonic()
    publish_sim_ns = (self.get_clock().now().nanoseconds)
    self.last_raw_effort = result["raw"].copy()
    # 保存最终发送给控制器的力矩
    self.last_commanded_torque = torque.copy()
    self.last_effort_wall = time.monotonic()
    # 监测限幅前后的关节力矩
    torque_debug = Float64MultiArray()
    torque_debug.data = np.concatenate([result["raw"], torque]).tolist()
    self.torque_debug_pub.publish(torque_debug)
    # 发布 QP 策略与计算性能
    strategy_code = {
      "clip": 0,
      "nominal": 1,
      "hard": 2,
      "soft": 3,
    }

    qp_debug = Float64MultiArray()
    qp_debug.data = [
      float(strategy_code[result["strategy"]]),
      float(result["accel_error"]),
      float(result["torque_margin"]),
      float(result["qp_time_ms"]),
      float(core_time_ms),]
    self.qp_debug_pub.publish(qp_debug)

    # 保持原有 tracking 数据格式
    xd, x = result["xd"], result["x"]
    tracking = np.concatenate([[elapsed], xd, x, xd - x, q, dq, torque])
    msg = Float64MultiArray()
    msg.data = tracking.tolist()
    self.tracking_pub.publish(msg)
    # 当前控制状态编号
    state_code = { "IDLE": 0, "PREPARING": 1, "EXECUTING": 2, "FINISHING": 3,  "STOPPING": 4,}
    # 反馈状态年龄（仿真时钟）
    state_age_core_ms = ( core_begin_sim_ns - state_stamp_ns) * 1e-6
    state_age_publish_ms = ( publish_sim_ns - state_stamp_ns) * 1e-6
    # 反馈接收到核心计算开始的等待时间
    receive_to_core_ms = ( core_begin_wall - state_receive_wall) * 1000.0
    # 控制循环进入到力矩发布完成
    loop_to_publish_ms = ( publish_end_wall - now_wall) * 1000.0
    # ROS发布函数调用耗时
    publish_call_ms = ( publish_end_wall - publish_begin_wall) * 1000.0
    # 构造时间诊断消息
    timing_debug = Float64MultiArray()
    timing_debug.data = [
      float(state_code.get(self.state, -1)),
      float(elapsed),
      float(state_sample_seq),
      # 仿真时间，单位s
      state_stamp_ns * 1e-9,
      state_receive_sim_ns * 1e-9,
      control_sim_ns * 1e-9,
      core_begin_sim_ns * 1e-9,
      publish_sim_ns * 1e-9,
      # 延迟及计算耗时，单位ms
      float(state_age_core_ms),
      float(state_age_publish_ms),
      float(receive_to_core_ms),
      float(core_time_ms),
      float(
        self.last_loop_gap_ms
        if self.last_loop_gap_ms is not None
        else float("nan")
      ),
      float(loop_to_publish_ms),
      float(publish_call_ms),
      float(result["qp_time_ms"]),
      # 关节位置误差，3项
      *(qd - q).tolist(),
      # 关节速度误差，3项
      *(dqd - dq).tolist(),
      # 末端位置误差，2项
      *(xd - x).tolist(),
    ]
    self.timing_debug_pub.publish(timing_debug)

    # 轨迹执行与终点保持期间发布反馈
    if self.state in ("EXECUTING", "FINISHING", "STOPPING"):
      self.publish_feedback(elapsed, qd, dqd, ddqd, q, dq)
    #判断机械臂是否真正停止
    # 停止轨迹执行与收敛检查
    if self.state == "STOPPING":
      self.stop_peak_raw = np.maximum(self.stop_peak_raw, np.abs(result["raw"]))
      stop_elapsed = now - self.stop_start_time
      if stop_elapsed >= self.stop_sampler.duration:
        self.hold_q = self.stop_sampler.q_stop.copy()
        position_error = np.abs(self.hold_q - q)
        velocity_error = np.abs(dq)
        position_ok = np.all(position_error <= self.stop_position_tolerance)
        velocity_ok = np.all(velocity_error <= self.stop_velocity_tolerance)
        deadline = self.stop_sampler.duration + self.stop_time_tolerance
        if self.execution_future is not None and not self.execution_future.done():
          if position_ok and velocity_ok and stop_elapsed <= deadline:
            self.stop_outcome["message"] += "，停止轨迹完成"
            self.execution_future.set_result(self.stop_outcome)
            self.get_logger().info(f"停止完成: eq={position_error}, dq={dq}, peak_raw={self.stop_peak_raw}")
          elif stop_elapsed >= deadline:
            self.fault("停止轨迹收敛超时")
      return
    if self.state == "EXECUTING":
      if elapsed - self.last_log_time >= 0.5:
        self.get_logger().info(f"t={elapsed:.3f}s, qd={qd.round(4)}, q={q.round(4)}, tau={torque.round(4)}")
        self.last_log_time = elapsed
      if elapsed >= self.active_sampler.duration:
        self.hold_q = self.active_sampler.data.q[-1].copy()
        self.state = "FINISHING"
        self.finish_start_time = self.start_time + self.active_sampler.duration
        self.get_logger().info("轨迹采样结束，进入终点保持与容差检查")
    if self.state == "FINISHING" and self.execution_future is not None and not self.execution_future.done():
      position_error = np.abs(self.hold_q - q)
      velocity_error = np.abs(dq)
      position_ok = np.all(position_error <= self.goal_config["goal_position"])
      velocity_ok = np.all(velocity_error <= self.goal_config["goal_velocity"])
      deadline = self.finish_start_time + self.goal_config["goal_time"]
      if position_ok and velocity_ok and now <= deadline:
        if self.execution_future is not None and not self.execution_future.done():
          self.execution_future.set_result({
            "success": True,
            "error_code": FollowJointTrajectory.Result.SUCCESSFUL,
            "message": "终点位置和速度均满足容差",
          })
        self.get_logger().info("终点容差满足，Action 执行成功")
      elif now >= deadline:
        if self.execution_future is not None and not self.execution_future.done():
          self.execution_future.set_result({
            "success": False,
            "error_code": FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED,
            "message": f"终点容差超限: position_error={position_error}, velocity_error={velocity_error}",
          })
        self.get_logger().error("终点容差超时，Action 执行失败")

  #编写取消回调
    # 接收当前任务的取消请求
  def cancel_callback(self, goal_handle):
    # Pending Goal 可以独立取消
    if self.pending_context is not None and goal_handle is self.pending_context["handle"]:
      self.get_logger().info("接受 Pending Goal Cancel 请求")
      return CancelResponse.ACCEPT
    # 只允许取消当前 Active
    if goal_handle is not self.active_goal_handle:
      return CancelResponse.REJECT
    if self.state not in ("PREPARING", "EXECUTING", "FINISHING"):
      return CancelResponse.REJECT
    if self.execution_future is None or self.execution_future.done():
      return CancelResponse.REJECT
    self.get_logger().info("接受 Active Goal Cancel 请求")
    return CancelResponse.ACCEPT

#编写主函数
def main(args=None):
  rclpy.init(args=args)
  node = MoveItOSCActionServer()
  try:
    rclpy.spin(node)
  except KeyboardInterrupt:
    pass
  finally:
    node.destroy_node()
    rclpy.try_shutdown()
if __name__ == "__main__":
  main()

