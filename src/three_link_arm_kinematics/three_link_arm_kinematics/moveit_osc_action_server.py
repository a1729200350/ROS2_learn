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
    # 初始化 OSC 控制核心
    self.core = OSCControlCore()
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
  # 沿用原 Gazebo 实验的故障保护策略
  def fault(self, reason):
    if self.state != "FAULT":
      self.get_logger().error(f"OSC FAULT: {reason}")
    self.state = "FAULT"
    self.publish_torque(np.zeros(3))
    if self.execution_future is not None and not self.execution_future.done():
      self.execution_future.set_result(reason)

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
      if goal_request.path_tolerance or goal_request.goal_tolerance or goal_request.component_path_tolerance or goal_request.component_goal_tolerance:
        raise ValueError("暂不支持自定义容差")
      if goal_request.goal_time_tolerance.sec or goal_request.goal_time_tolerance.nanosec:
        raise ValueError("暂不支持自定义终点时间容差")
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
    message = await self.execution_future
    result = FollowJointTrajectory.Result()
    result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
    result.error_string = message
    goal_handle.abort()
    # 清理任务状态
    self.pending_sampler = None
    self.active_sampler = None
    self.active_goal_handle = None
    self.execution_future = None
    self.start_time = None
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
    if self.state == "PREPARING" and self.active_goal_handle is not None:
      if not self.effort_active or np.max(np.abs(q - self.pending_sampler.data.q[0])) > 0.02:
        self.fault("轨迹接管条件不满足")
        return
      self.active_sampler = self.pending_sampler
      self.pending_sampler = None
      self.start_time = now
      self.last_log_time = -1.0
      self.state = "EXECUTING"
      self.get_logger().info("Pending -> Active，开始 OSC 控制")
    elapsed = 0.0
    try:
      # 生成参考状态
      if self.state == "EXECUTING":
        elapsed = now - self.start_time
        t = min(elapsed, self.active_sampler.duration)
        qd, dqd, ddqd = self.active_sampler.sample(t)
      else:
        qd = self.hold_q.copy()
        dqd, ddqd = np.zeros(3), np.zeros(3)
      # 调用原有 OSC 算法
      result = self.core.calculate(q, dq, qd, dqd, ddqd)
      torque = result["torque"]
    except (ValueError, np.linalg.LinAlgError, FloatingPointError) as exc:
      self.fault(str(exc))
      return
    # 发布力矩
    self.publish_torque(torque)
    self.last_raw_effort = result["raw"].copy()
    self.last_effort_wall = time.monotonic()
    # 保持原有 tracking 数据格式
    xd, x = result["xd"], result["x"]
    tracking = np.concatenate([[elapsed], xd, x, xd - x, q, dq, torque])
    msg = Float64MultiArray()
    msg.data = tracking.tolist()
    self.tracking_pub.publish(msg)
    if self.state == "EXECUTING":
      if elapsed - self.last_log_time >= 0.5:
        self.get_logger().info(f"t={elapsed:.3f}s, qd={qd.round(4)}, q={q.round(4)}, tau={torque.round(4)}")
        self.last_log_time = elapsed
      if elapsed >= self.active_sampler.duration:
        self.hold_q = self.active_sampler.data.q[-1].copy()
        self.state = "FINISHING"
        self.execution_future.set_result("OSC 轨迹时间结束，尚未进行终点容差判断")

  #编写取消回调
  def cancel_callback(self, goal_handle):
    self.get_logger().info( "收到取消请求")
    return CancelResponse.REJECT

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

