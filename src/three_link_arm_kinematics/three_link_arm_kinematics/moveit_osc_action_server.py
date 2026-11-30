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
    self.stop_duration = 0.5
    self.stop_time_tolerance = 1.0
    self.stop_position_tolerance = 0.02
    self.stop_velocity_tolerance = 0.02
    self.stop_sampler = None
    self.stop_start_time = None
    self.stop_outcome = None
    self.stop_peak_raw = np.zeros(3)
    # Action Feedback 发布周期
    self.feedback_period = 0.1
    self.last_feedback_time = -float("inf")
    # 初始化 OSC 控制核心
    self.core = OSCControlCore(torque_limit=(5.3, 5.3, 5.3))
    self.q = None
    self.dq = None
    self.hold_q = None
    self.last_joint_wall = None
    self.last_effort_wall = None
    self.last_raw_effort = None
    self.last_sim = None
    self.effort_active = False

    # 订阅实际关节状态
    self.create_subscription(JointState, "/joint_states", self.on_joint_state, 10)
    # 订阅控制器运行状态
    activity_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    self.create_subscription(ControllerManagerActivity, "/controller_manager/activity", self.on_controller_activity, activity_qos)
    # 力矩指令与跟踪日志
    self.tau_pub = self.create_publisher(Float64MultiArray, "/joint_effort_command", 10)
    self.tracking_pub = self.create_publisher(Float64MultiArray, "/osc_tracking", 10)
    self.torque_debug_pub = self.create_publisher(Float64MultiArray, "/osc_torque_debug", 10)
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
    self.create_timer(0.01, self.control_loop)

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
      self.q = q
      self.dq = dq
      self.last_joint_wall = time.monotonic()
  # 获取 effort_controller 激活状态
  def on_controller_activity(self, msg):
    active = any(c.name == "effort_controller" and c.state.label == "active" for c in msg.controllers)
    if self.effort_active and not active:
      self.fault("effort_controller 意外停止")
    self.effort_active = active

  #新增就绪检查与故障处理
      # 检查控制器是否具备执行条件
  def check_ready(self):
    now = time.monotonic()
    if self.state != "IDLE":
      return "OSC 当前非空闲状态"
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
    if self.last_raw_effort is None or np.any(np.abs(self.last_raw_effort) > self.core.torque_limit):
      return "需求力矩超限"
    return None
  
  def on_ready(self, request, response):
    reason = self.check_ready()
    response.success = reason is None
    response.message = reason or "OSC 已就绪"
    return response
  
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
      self.get_logger().error(f"OSC FAULT: {reason}")
    self.state = "FAULT"
    self.publish_torque(np.zeros(3))
    if self.execution_future is not None and not self.execution_future.done():
      self.execution_future.set_result({"success": False,"error_code": -100,"message": reason,})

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

  # 建立平滑停止轨迹
  def begin_stop(self, now, qd, dqd, ddqd, canceled, reason):
    sampler = StopTrajectorySampler(qd, dqd, ddqd, duration=self.stop_duration)
    sampler.validate_limits()

    self.stop_sampler = sampler
    self.stop_start_time = now
    self.stop_peak_raw = np.zeros(3)
    self.stop_outcome = {
      "success": False,
      "canceled": canceled,
      "error_code": FollowJointTrajectory.Result.SUCCESSFUL if canceled else FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED,
      "message": reason,
    }
    self.state = "STOPPING"
    self.get_logger().info(f"进入 STOPPING: {reason}, q_stop={sampler.q_stop.round(6)}")

  #编写 Goal 接收回调
  def goal_callback(self, goal_request):
    reason = self.check_ready()
    if reason is not None or not self.effort_active:
      self.get_logger().warn(f"拒绝 Goal: {reason or 'effort_controller 未激活'}")
      return GoalResponse.REJECT
    try:
      # 当前测试版本仅支持立即执行的普通关节轨迹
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
      # 检查轨迹起点
      if np.max(np.abs(data.q[0] - self.q)) > 0.02:
        raise ValueError("当前关节位置未对准轨迹起点")
      if np.max(np.abs(data.dq[0] - self.dq)) > 0.1:
        raise ValueError("轨迹起始速度不匹配")
      # 当前版本要求轨迹终点静止
      if np.max(np.abs(data.dq[-1])) > 1e-8 or np.max(np.abs(data.ddq[-1])) > 1e-8:
        raise ValueError("轨迹终点必须静止")
      sampler = TrajectorySampler(data)
    except ValueError as exc:
      self.get_logger().warn(f"拒绝 Goal: {exc}")
      return GoalResponse.REJECT
    self.pending_sampler = sampler
    self.goal_config = {
      "path_position": path_position,
      "path_velocity": path_velocity,
      "goal_position": goal_position,
      "goal_velocity": goal_velocity,
      "goal_time": goal_time,
    }
    self.state = "PREPARING"
    self.get_logger().info(f"Pending 轨迹已准备: {len(data.t)} 点, 时长 {sampler.duration:.3f}s")
    return GoalResponse.ACCEPT

  #编写 Goal 接受回调
    # 保存当前任务句柄
  def handle_accepted_callback(self, goal_handle):
    self.active_goal_handle = goal_handle
    self.execution_future = Future(executor=self.executor)
    self.get_logger().info("Goal 已接受，等待控制循环接管")
    goal_handle.execute()

  #编写执行回调
    # 非阻塞等待控制循环完成
  async def execute_callback(self, goal_handle):
    self.get_logger().info("等待轨迹执行结果")
    outcome = await self.execution_future
    # 故障状态优先于成功结果
    if self.state == "FAULT" and (outcome["success"] or outcome.get("canceled", False)):
      outcome = {
        "success": False,
        "error_code": -100,
        "message": "Action 返回成功前发生控制故障",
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
    # 清理任务状态
    self.pending_sampler = None
    self.active_sampler = None
    self.active_goal_handle = None
    self.execution_future = None
    self.start_time = None
    self.finish_start_time = None
    self.goal_config = None
    self.stop_sampler = None
    self.stop_start_time = None
    self.stop_outcome = None
    self.stop_peak_raw = np.zeros(3)
    if self.state != "FAULT":
      self.state = "IDLE"
    return result
  
  # 100Hz OSC 在线控制
  def control_loop(self):
    if self.state == "FAULT":
      self.publish_torque(np.zeros(3))
      return
    if self.q is None or self.dq is None:
      return
    now_wall = time.monotonic()
    if now_wall - self.last_joint_wall > 0.2:
      self.fault("关节反馈超时")
      return
    now = self.get_clock().now().nanoseconds * 1e-9
    if now <= 0:
      return
    if self.last_sim is not None and now < self.last_sim:
      self.fault("仿真时钟倒退")
      return
    self.last_sim = now
    q, dq = self.q.copy(), self.dq.copy()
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
    if self.state == "PREPARING" and self.active_goal_handle is not None and not self.active_goal_handle.is_cancel_requested:
      if not self.effort_active or np.max(np.abs(q - self.pending_sampler.data.q[0])) > 0.02:
        self.fault("轨迹接管条件不满足")
        return
      self.active_sampler = self.pending_sampler
      self.pending_sampler = None
      self.start_time = now
      self.last_log_time = -1.0
      self.last_feedback_time = -float("inf")
      self.state = "EXECUTING"
      self.get_logger().info("Pending -> Active，开始 OSC 控制")
    try:
      # 根据当前状态生成参考轨迹
      if self.state == "EXECUTING":
        t = min(elapsed, self.active_sampler.duration)
        qd, dqd, ddqd = self.active_sampler.sample(t)
      elif self.state == "STOPPING":
        qd, dqd, ddqd = self.stop_sampler.sample(now - self.stop_start_time)
      else:
        qd = self.hold_q.copy()
        dqd, ddqd = np.zeros(3), np.zeros(3)
      # Cancel 请求优先于路径容差判断
      if self.state in ("PREPARING", "EXECUTING", "FINISHING") and self.active_goal_handle is not None and self.active_goal_handle.is_cancel_requested and not self.execution_future.done():
        if self.start_time is None:
          self.start_time = now
          self.last_feedback_time = -float("inf")
        self.begin_stop(now, qd, dqd, ddqd, True, "用户取消轨迹")
      # 路径容差超限也进入平滑停止
      elif self.state == "EXECUTING" and elapsed < self.active_sampler.duration:
        path_failure = self.check_path_tolerance(qd, dqd, q, dq)
        if path_failure is not None:
          self.begin_stop(now, qd, dqd, ddqd, False, path_failure)
      # 调用 OSC 控制算法
      result = self.core.calculate(q, dq, qd, dqd, ddqd)
      torque = result["torque"]
    except (ValueError, np.linalg.LinAlgError, FloatingPointError) as exc:
      self.fault(str(exc))
      return
    # 发布力矩
    self.publish_torque(torque)
    self.last_raw_effort = result["raw"].copy()
    self.last_effort_wall = time.monotonic()
    # 监测限幅前后的关节力矩
    torque_debug = Float64MultiArray()
    torque_debug.data = np.concatenate([result["raw"], torque]).tolist()
    self.torque_debug_pub.publish(torque_debug)
    # 保持原有 tracking 数据格式
    xd, x = result["xd"], result["x"]
    tracking = np.concatenate([[elapsed], xd, x, xd - x, q, dq, torque])
    msg = Float64MultiArray()
    msg.data = tracking.tolist()
    self.tracking_pub.publish(msg)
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
    if self.state == "FINISHING"and self.execution_future is not None and not self.execution_future.done():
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
    if goal_handle is not self.active_goal_handle:
      return CancelResponse.REJECT
    if self.state not in ("PREPARING", "EXECUTING", "FINISHING"):
      return CancelResponse.REJECT
    if self.execution_future is None or self.execution_future.done():
      return CancelResponse.REJECT
    self.get_logger().info("接受 Cancel 请求，等待控制循环处理")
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

