import argparse
import zipfile
import yaml
import rclpy
import numpy as np
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from std_srvs.srv import Trigger
from rosidl_runtime_py.set_message import set_message_fields
import time
from sensor_msgs.msg import JointState
from rclpy.qos import qos_profile_sensor_data
from moveit_msgs.srv import (GetMotionPlan, GetStateValidity)
from moveit_msgs.msg import (Constraints, JointConstraint, MoveItErrorCodes)
from three_link_arm_kinematics.osc_control_core import (OSCControlCore)
from three_link_arm_kinematics.singularity_path_optimizer import ( SingularityPathOptimizer)
from three_link_arm_kinematics.trajectory_time_scaler import ( TrajectoryTimeScaler)
from three_link_arm_kinematics.trajectory_validator import (TrajectoryValidator)
from copy import deepcopy
from three_link_arm_kinematics.trajectory_sampler import (TrajectorySampler)
# 从 ZIP 中读取原始 MoveIt 规划轨迹
def load_trajectory(filename):
  with zipfile.ZipFile(filename, "r") as z:
    with z.open("moveit_trajectory.yaml") as f:
      documents = [d for d in yaml.safe_load_all(f) if d is not None]
  if len(documents) != 1:
    raise ValueError("轨迹文件必须包含一份有效消息")
  data = documents[0]
  # 兼容 DisplayTrajectory 消息结构
  if "trajectory" in data:
    trajectories = data["trajectory"]
    if not isinstance(trajectories, list) or len(trajectories) != 1:
      raise ValueError("当前只支持单段 MoveIt 轨迹")
    data = trajectories[0]
  # 暂不支持多自由度轨迹
  multi_dof = data.get("multi_dof_joint_trajectory", {})
  if multi_dof.get("points") or multi_dof.get("joint_names"):
    raise ValueError("不支持多自由度轨迹")
  if "joint_trajectory" in data:
    data = data["joint_trajectory"]
  if "joint_names" not in data or "points" not in data:
    raise ValueError("未找到有效的关节轨迹")
  goal = FollowJointTrajectory.Goal()
  set_message_fields(goal.trajectory, data)
  # 清除历史时间戳，表示立即执行
  goal.trajectory.header.stamp.sec = 0
  goal.trajectory.header.stamp.nanosec = 0
  return goal

class MoveItOSCGoalClient(Node):
  def __init__(self):
    super().__init__("moveit_osc_goal_client")
    self.client = ActionClient( self, FollowJointTrajectory,"/osc_goal_probe/follow_joint_trajectory")
    self.ready_client = self.create_client(Trigger, "/osc_ready")
    # MoveIt关节目标规划服务
    self.plan_client = self.create_client(GetMotionPlan, "/plan_kinematic_path")
    # MoveIt机器人状态有效性检查
    self.state_validity_client = self.create_client( GetStateValidity,"/check_state_validity")
    # 规划层使用独立控制核心
    # 不影响正在运行的OSC Action Server
    self.core = OSCControlCore(torque_limit=(5.3, 5.3, 5.3),control_mode="D_qp")
    # 复用已完成的规划优化模块
    self.optimizer = SingularityPathOptimizer(kin=self.core.controller.kinematics, model=self.core.osc.dynamics)
    self.time_scaler = TrajectoryTimeScaler()
    self.validator = TrajectoryValidator(core=self.core)

  # 发送前重新检查 OSC 就绪状态
  def check_ready(self):
    if not self.ready_client.wait_for_service(timeout_sec=5.0):
      raise RuntimeError("OSC 就绪服务不可用")
    future = self.ready_client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
    if not future.done():
      raise RuntimeError("OSC 就绪检查超时")
    response = future.result()
    if not response.success:
      raise RuntimeError(response.message)

  #请求 MoveIt 规划
  def plan_joint_goal(self, q_goal):
    """请求MoveIt生成普通关节目标轨迹。"""

    q_goal = np.asarray(q_goal, dtype=float)
    if ( q_goal.shape != (3,) or not np.all(np.isfinite(q_goal))or np.any(np.abs(q_goal) > 3.14)):
      raise ValueError("目标关节构型不合法")
    if not self.plan_client.wait_for_service( timeout_sec=5.0):
      raise RuntimeError("MoveIt规划服务不可用")
    request = GetMotionPlan.Request()
    plan = request.motion_plan_request
    # 使用当前SRDF中的规划组
    plan.group_name = "arm"
    plan.num_planning_attempts = 1
    plan.allowed_planning_time = 5.0
    # 与当前MoveIt默认缩放一致
    plan.max_velocity_scaling_factor = 0.1
    plan.max_acceleration_scaling_factor = 0.1
    # 使用当前Planning Scene中的机器人状态
    plan.start_state.is_diff = True
    # 构造普通关节位置目标
    constraints = Constraints()
    names = self.validator.parser.joint_names
    for name, position in zip(names, q_goal):
      constraint = JointConstraint()
      constraint.joint_name = name
      constraint.position = float(position)
      constraint.tolerance_above = 1e-4
      constraint.tolerance_below = 1e-4
      constraint.weight = 1.0
      constraints.joint_constraints.append( constraint)
    plan.goal_constraints = [constraints]
    future = self.plan_client.call_async( request)
    rclpy.spin_until_future_complete( self, future, timeout_sec=15.0)
    if not future.done():
      raise RuntimeError("MoveIt规划请求超时")
    response = future.result()
    if response is None:
      raise RuntimeError("MoveIt规划结果为空")
    result = response.motion_plan_response
    if result.error_code.val != MoveItErrorCodes.SUCCESS:
      raise RuntimeError( f"MoveIt规划失败: "f"error_code={result.error_code.val}")
    # 当前系统只支持普通三关节轨迹
    multi_dof = result.trajectory.multi_dof_joint_trajectory
    if multi_dof.points or multi_dof.joint_names:
      raise ValueError("不支持多自由度轨迹")
    trajectory = (result.trajectory.joint_trajectory)
    # 清除规划轨迹的历史时间戳
    trajectory.header.stamp.sec = 0
    trajectory.header.stamp.nanosec = 0
    # 复用原有轨迹解析器
    data = self.validator.parser.parse( trajectory)

    # 检查规划终点是否满足请求
    if np.max( np.abs(data.q[-1] - q_goal) ) > 1e-4 + 1e-9:
      raise ValueError("MoveIt规划终点不匹配")
    return trajectory

  #连接已有碰撞验证模块
  def check_moveit_state(self, joint_names, q):
    """调用MoveIt检查指定关节构型。"""

    request = GetStateValidity.Request()
    # 空组名检查整个机器人
    request.group_name = ""
    request.robot_state.is_diff = True
    request.robot_state.joint_state.name = (list(joint_names))
    request.robot_state.joint_state.position = (list(q))
    future = ( self.state_validity_client.call_async(request))
    rclpy.spin_until_future_complete( self, future,timeout_sec=3.0)
    if not future.done():
      raise RuntimeError("MoveIt碰撞检查超时")
    response = future.result()
    if response is None:
      raise RuntimeError("MoveIt状态检查失败")
    if not response.valid:
      for contact in response.contacts:
        print("碰撞:", contact.contact_body_1,"<->",contact.contact_body_2)
    return bool(response.valid)

  #增加原始轨迹时间缩放函数
  def retime_original(self, trajectory, sampler):
    """保留原始几何路径，仅调整运动时间。"""
    # 复用已有采样器及验证时间网格
    times = self.validator.sample_times(sampler,self.validator.sample_period)
    _, dq, ddq = sampler.sample(times)
    peak_dq = np.max(np.abs(dq))
    peak_ddq = np.max(np.abs(ddq))
    # 计算时间缩放系数
    k = max( 1.0,peak_dq / self.validator.velocity_limit,np.sqrt(peak_ddq / self.validator.acceleration_limit))
    # 保留1%时间余量，避免数值误差导致再次超限
    if k > 1.0:
      k *= 1.01
    print("原始最大速度:", peak_dq)
    print("原始最大加速度:", peak_ddq)
    print("时间缩放系数:", k)
    # 不修改原始MoveIt轨迹
    result = deepcopy(trajectory)
    for point in result.points:
      old_ns = ( point.time_from_start.sec * 1000000000 + point.time_from_start.nanosec )
      new_ns = int(round(old_ns * k))
      sec, nanosec = divmod( new_ns, 1000000000)
      point.time_from_start.sec = sec
      point.time_from_start.nanosec = nanosec
      point.velocities = (np.asarray(point.velocities) / k ).tolist()
      point.accelerations = ( np.asarray(point.accelerations) / k**2).tolist()
    return result

  def read_joint_state(self, timeout_sec=3.0):
    """获取最新实际关节位置和速度。"""

    received = None
    def callback(msg):
      nonlocal received
      received = msg
    # 临时订阅实际关节反馈
    subscription = self.create_subscription(JointState,"/joint_states",callback,qos_profile_sensor_data)
    try:
      deadline = time.monotonic() + timeout_sec
      while received is None:
        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
          raise RuntimeError("获取实际关节状态超时")
        rclpy.spin_once(self,timeout_sec=min(remaining, 0.1))
      names = self.validator.parser.joint_names
      if not all(name in received.name for name in names):
        raise ValueError("实际关节名称不完整")
      indices = [ received.name.index(name) for name in names]
      if (len(received.position) <= max(indices) or len(received.velocity) <= max(indices)):
        raise ValueError("实际关节反馈数据不完整")
      q = np.asarray( received.position,dtype=float)[indices]
      dq = np.asarray(received.velocity, dtype=float)[indices]
      if not all( np.all(np.isfinite(v)) for v in (q, dq)):
        raise ValueError("实际关节状态异常")
      return q, dq
    finally:
      self.destroy_subscription(subscription)

  #串联正式规划优化模块
  def prepare_joint_goal(self, q_goal):
    """生成并验证允许奇异回避的关节目标轨迹。"""

    # 规划前确认OSC处于可执行状态
    self.check_ready()
    # 获取MoveIt原始规划
    original = self.plan_joint_goal(q_goal)
    data = self.validator.parser.parse( original)
    print("\n========== MoveIt原始规划 ==========")
    print("原始轨迹点数:", len(original.points))
    print("原始轨迹时长:", data.t[-1])
    print("起始构型:", data.q[0])
    print("目标构型:", data.q[-1])
    trajectory = original
    strategy = "ORIGINAL"
    # 使用已有采样器分析原始轨迹
    sampler = TrajectorySampler(data)
    times = self.validator.sample_times(sampler,self.validator.sample_period)
    q, _, _ = sampler.sample(times)
    # 复用几何优化器的奇异值计算接口
    sigma = self.optimizer.sigma_values(q)
    if not np.all(np.isfinite(sigma)):
      raise ValueError("原始轨迹奇异值异常")
    min_sigma = float(np.min(sigma))
    print("原始最小sigma:", min_sigma)
    print("原始起点速度:", data.dq[0])
    print("原始终点速度:", data.dq[-1])
    if min_sigma >= self.validator.sigma_target:
      # 几何路径满足奇异值约束
      # 优先保留MoveIt原始路径
      trajectory = self.retime_original(original,sampler)
      if (
        trajectory.points[-1].time_from_start
        != original.points[-1].time_from_start
      ):
        strategy = "RETIME"
    else:
      print("原始轨迹奇异值余量不足")
      print("开始奇异回避路径优化")
       # 获取实际关节状态
      q_actual, dq_actual = self.read_joint_state()
      # 几何重规划入口的实验限制
      start_position_tolerance = 0.005
      stationary_velocity_limit = 0.01
      start_error = np.max(np.abs(q_actual - data.q[0]))
      print("实际起点位置:", q_actual)
      print("实际起点速度:", dq_actual)
      print("规划起点位置误差:", start_error)
      # 确认规划起点仍与实际状态一致
      if start_error > start_position_tolerance:
        raise ValueError("实际状态与规划起点不一致")
      # 确认机械臂处于近似静止状态
      if np.max(np.abs( dq_actual)) > stationary_velocity_limit:
        raise ValueError("机械臂尚未停稳")
      # 不允许将明显的非零参考速度直接清零
      if np.max(np.abs( data.dq[0])) > stationary_velocity_limit:
        raise ValueError("原轨迹参考起点速度过大")
      print("允许采用零速边界重新规划")
      geometry = self.optimizer.optimize(data.q[0],data.q[-1])
      strategy = geometry["strategy"]
      print("优化策略:", strategy)
      print("关键构型:", geometry["waypoints"])
      print("几何最小sigma:", geometry["min_sigma"])
      timed = self.time_scaler.generate(
        geometry["waypoints"],
        joint_names=data.joint_names,
        frame_id=(original.header.frame_id or "base_link"))
      trajectory = timed["trajectory"]
    # 检查最终轨迹的完整参考可行性
    report = self.validator.validate_reference(trajectory)
    # 保留Action Server的终点速度要求
    if np.max(np.abs(trajectory.points[-1].velocities)) > 1e-8:
      raise ValueError("最终轨迹末端速度不为零")
    if not self.state_validity_client.wait_for_service(timeout_sec=5.0):
      raise RuntimeError("MoveIt碰撞检查服务不可用")
    collision = self.validator.validate_collision(report["sampler"], self.check_moveit_state)
    print("\n========== 最终规划结果 ==========")
    print("执行策略:", strategy)
    print("轨迹点数:", len(trajectory.points))
    print("轨迹时长:", report["duration"])
    print("最小参考sigma:", report["min_sigma"])
    print("最大参考速度:", report["peak_dq"])
    print("最大参考加速度:", report["peak_ddq"])
    print("峰值参考力矩:", report["peak_tau"])
    print("力矩余量:", report["torque_margin"])
    print("碰撞检查数量:", collision["sample_count"])
    print("碰撞检查:", collision["collision_valid"])
    # 转换为已有Action接口需要的消息
    goal = FollowJointTrajectory.Goal()
    goal.trajectory = trajectory
    return goal
  
  # 发送完整轨迹并等待 Action 执行结果
  def send_goal(self, goal):
    self.check_ready()
    if not self.client.wait_for_server(timeout_sec=5.0):
      raise RuntimeError("OSC Action Server 不可用")
    future = self.client.send_goal_async(goal)
    rclpy.spin_until_future_complete(self, future)
    handle = future.result()
    if not handle.accepted:
      print("Goal 被拒绝")
      return
    print("Goal 已接受，等待执行结果")
    result_future = handle.get_result_async()
    rclpy.spin_until_future_complete(self, result_future)
    response = result_future.result()
    print("Action 状态:", response.status)
    print("结果码:", response.result.error_code)
    print("结果说明:", response.result.error_string)


def main():
  parser = argparse.ArgumentParser()
  # 保留原有ZIP轨迹文件入口
  parser.add_argument("filename", nargs="?")
  # 新增普通关节目标规划入口
  parser.add_argument( "--joint-goal", nargs=3, type=float, metavar=("Q1", "Q2", "Q3"))
  parser.add_argument( "--send", action="store_true")
  args = parser.parse_args()
  # 必须选择一种输入方式
  if ( (args.filename is None) == (args.joint_goal is None)):
    parser.error( "请指定轨迹文件或--joint-goal，二者只能选择一个")
  # 新增MoveIt关节目标规划流程
  if args.joint_goal is not None:
    rclpy.init()
    node = MoveItOSCGoalClient()
    try:
      goal = node.prepare_joint_goal( args.joint_goal)
      if args.send:
        node.send_goal(goal)
      else:
        print( "\n规划及验证完成，未发送运动指令")
    finally:
      node.destroy_node()
      rclpy.try_shutdown()
    return
  # 保留原有ZIP文件发送流程
  goal = load_trajectory( args.filename)
  points = goal.trajectory.points
  if len(points) < 2:
    raise ValueError("轨迹至少需要两个点")
  duration = points[-1].time_from_start
  print("关节名称:", list(goal.trajectory.joint_names))
  print("轨迹点数:", len(points))
  print("轨迹时长:", duration.sec+ duration.nanosec * 1e-9)
  print("起点位置:", list(points[0].positions))
  print("起点速度:", list(points[0].velocities))
  print("终点位置:", list(points[-1].positions))
  print("终点速度:", list(points[-1].velocities))
  print("终点加速度:", list(points[-1].accelerations))
  if not args.send:
    print("轨迹读取完成，未发送Goal")
    return
  rclpy.init()
  node = MoveItOSCGoalClient()
  try:
    node.send_goal(goal)
  finally:
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
  main()