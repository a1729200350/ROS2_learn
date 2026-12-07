import argparse
import zipfile
import yaml
import rclpy
import numpy as np
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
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
    self.client = ActionClient( self, FollowJointTrajectory,
      "/osc_controller/follow_joint_trajectory"
    )

    self.ready_client = self.create_client( ListControllers,
      "/controller_manager/list_controllers"
    )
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

  # 检查C++原生OSC控制器是否已经激活  
  def check_ready(self):
    if not self.ready_client.wait_for_service( timeout_sec=5.0):
      raise RuntimeError("控制器管理服务不可用")
    future = self.ready_client.call_async( ListControllers.Request())
    rclpy.spin_until_future_complete( self, future, timeout_sec=5.0)
    if not future.done():
      raise RuntimeError("控制器状态查询超时")
    response = future.result()
    if response is None:
      raise RuntimeError("控制器状态查询失败")
    active = any(
      c.name == "osc_controller"
      and c.state == "active"
      for c in response.controller
    )
    if not active:
      raise RuntimeError("原生OSC控制器未激活")
    if not self.client.wait_for_server(
      timeout_sec=5.0
    ):
      raise RuntimeError("原生OSC Action不可用")
    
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

  # 适配C++控制器的静止到静止边界条件
  def adapt_rest_to_rest(self, trajectory):
    data = self.validator.parser.parse(trajectory)
    # 确认实际机械臂处于静止状态
    q_actual, dq_actual = self.read_joint_state()
    if np.max(np.abs(q_actual - data.q[0])) > 0.005:
      raise ValueError("实际位置与规划起点不一致")
    if np.max(np.abs(dq_actual)) > 0.01:
      raise ValueError("机械臂尚未停稳")
    # 不允许直接清除明显的非零边界速度
    if (
      np.max(np.abs(data.dq[0])) > 0.01
      or np.max(np.abs(data.dq[-1])) > 0.01
    ):
      raise ValueError("轨迹边界速度过大")
    # 保留原始MoveIt轨迹
    result = deepcopy(trajectory)
    # 仅调整首尾边界条件
    result.points[0].velocities = [0.0] * 3
    result.points[0].accelerations = [0.0] * 3
    result.points[-1].velocities = [0.0] * 3
    result.points[-1].accelerations = [0.0] * 3
    return result

  # 中间路点非零速度参数化
  def smooth_waypoints(self, trajectory, alpha):
    data = self.validator.parser.parse(trajectory)
    if len(data.q) < 3:
      raise ValueError("平滑轨迹至少需要三个路点")
    if not 0.0 < alpha <= 1.0:
      raise ValueError("平滑系数不合法")
    # 计算每段持续时间
    durations = np.diff(data.t)
    # 计算各段平均关节速度
    slopes = ( np.diff(data.q, axis=0) / durations[:, None] )
    # 保留原始零速轨迹
    result = deepcopy(trajectory)
    # 仅优化内部路点
    for i in range(1, len(data.q) - 1):
      v_left = slopes[i - 1]
      v_right = slopes[i]
      # 判断相邻段运动方向是否一致
      same_direction = v_left * v_right > 0.0
      # 同向关节连续通过
      # 反向关节保持零速
      velocity = np.where(
        same_direction,
        alpha * np.sign(v_left) * np.minimum( np.abs(v_left), np.abs(v_right)), 0.0
      )
      result.points[i].velocities = velocity.tolist()
      # 保持加速度连续
      result.points[i].accelerations = [0.0] * 3
    return result

  # 修改各段持续时间并重新计算中间点速度
  def retime_waypoint_segments(self, trajectory, durations):
    data = self.validator.parser.parse(trajectory)
    durations = np.asarray(durations, dtype=float)
    if durations.shape != (len(data.q) - 1,):
      raise ValueError("分段时间数量错误")
    if (
      not np.all(np.isfinite(durations))
      or np.any(durations <= 0.0)
    ):
      raise ValueError("分段时间不合法")
    result = deepcopy(trajectory)
    # 生成新的累计轨迹时间
    times = np.concatenate([ [0.0], np.cumsum(durations)])
    for i, point in enumerate(result.points):
      total_ns = int(round(times[i] * 1e9))
      sec, nanosec = divmod( total_ns, 1000000000)
      point.time_from_start.sec = sec
      point.time_from_start.nanosec = nanosec
      # 重新初始化边界条件
      point.velocities = [0.0] * 3
      point.accelerations = [0.0] * 3
    # 根据新的分段时间重新计算切向速度
    return self.smooth_waypoints( result, alpha=1.0)

  # 搜索更短且满足全部约束的多段轨迹
  def try_optimize_waypoint_times( self, trajectory):
    data = self.validator.parser.parse( trajectory)
    # 当前只处理两段三路点轨迹
    if len(data.q) != 3:
      return None
    base_durations = np.diff(data.t)
    base_duration = float( np.sum(base_durations))
    print("\n========== 分段时间优化 ==========")
    print("原始分段时间:", base_durations)
    print("原始总时间:", base_duration)
    # 搜索原时间的75%至100%
    factors = np.linspace( 0.75, 1.0, 11)
    candidates = []
    for f1 in factors:
      for f2 in factors:
        durations = ( base_durations * np.array([f1, f2]))
        total = float( np.sum(durations) )
        # 只考虑比当前轨迹更短的候选
        if total >= base_duration - 1e-9:
          continue
        candidates.append( (total, durations) )
    # 优先验证总时间较短的候选
    candidates.sort( key=lambda item: item[0])
    checked = 0
    for total, durations in candidates:
      checked += 1
      try:
        candidate = ( self.retime_waypoint_segments( trajectory, durations ) )
        # 保证中间路点仍然能够连续通过
        middle_speed = np.linalg.norm( candidate.points[1].velocities )
        if middle_speed <= 1e-8:
          continue
        # 验证完整插值轨迹及参考力矩
        report = ( self.validator.validate_reference( candidate) )
        # 只有动力学检查通过才检查碰撞
        collision = ( self.validator.validate_collision( report["sampler"], self.check_moveit_state))
      except ValueError:
        continue
      new_duration = report["duration"]
      reduction = ( 1.0 - new_duration / base_duration ) * 100.0
      print("已搜索候选数量:", checked)
      print("优化后分段时间:", durations)
      print("优化后总时间:", new_duration)
      print("时间缩短比例(%):", reduction)
      print("中间点速度范数:", middle_speed)
      print("时间优化候选通过全部检查")
      return candidate, report, collision

    # 保留已经验证通过的平滑轨迹
    print("已搜索候选数量:", checked)
    print("未找到更短的可行轨迹")
    print("保留原平滑轨迹")

    return None

  # 搜索满足约束的非零速路点轨迹
  def try_smooth_waypoints(self, trajectory):
    print("\n========== 路点平滑优化 ==========")
    # 优先尝试较大的中间点速度
    for alpha in (1.0, 0.5, 0.25, 0.125):
      candidate = self.smooth_waypoints( trajectory, alpha )
      # 确认至少一个内部路点实现非零速度
      peak_internal_speed = max( np.linalg.norm(p.velocities) for p in candidate.points[1:-1])
      if peak_internal_speed <= 1e-8:
        continue
      try:
        # 检查真实五次插值轨迹
        report = self.validator.validate_reference( candidate)
        # 平滑改变了几何曲线
        # 必须重新进行碰撞检查
        collision = self.validator.validate_collision( report["sampler"], self.check_moveit_state)
      except ValueError as exc:
        print( f"alpha={alpha}: 候选不可行: {exc}")
        continue
      print("平滑系数:", alpha)
      for i, point in enumerate( candidate.points[1:-1], start=1):
        print( f"中间路点{i}速度:", list(point.velocities))
        print( f"中间路点{i}速度范数:", np.linalg.norm(point.velocities) )
      print("平滑候选通过全部检查")
      return candidate, report, collision
    print("未找到可行平滑候选，回退至零速路点")
    return None

  # 按关节目标请求MoveIt规划
  def prepare_joint_goal( self, q_goal, smooth=False, optimize_time=False):
    self.check_ready()
    original = self.plan_joint_goal(q_goal)
    return self.prepare_trajectory( original, smooth=smooth, optimize_time=optimize_time)
  
  # 统一轨迹优化与安全验证入口
  def prepare_trajectory(self, original, smooth=False, optimize_time=False):
    # 复制输入轨迹并清除历史时间戳
    original = deepcopy(original)
    original.header.stamp.sec = 0
    original.header.stamp.nanosec = 0
    data = self.validator.parser.parse(original)
    print("\n========== MoveIt原始规划 ==========")
    print("原始轨迹点数:", len(original.points))
    print("原始轨迹时长:", data.t[-1])
    print("起始构型:", data.q[0])
    print("目标构型:", data.q[-1])
    # 先适配原生控制器的边界条件
    trajectory = self.adapt_rest_to_rest(original)
    strategy = "REST_TO_REST"
    # 使用适配后的轨迹重新生成五次插值
    adapted_data = self.validator.parser.parse(trajectory)
    sampler = TrajectorySampler(adapted_data)
    times = self.validator.sample_times(sampler,self.validator.sample_period)
    q, _, _ = sampler.sample(times)
    # 复用几何优化器的奇异值计算接口
    sigma = self.optimizer.sigma_values(q)
    if not np.all(np.isfinite(sigma)):
      raise ValueError("原始轨迹奇异值异常")
    min_sigma = float(np.min(sigma))
    print("边界适配后最小sigma:", min_sigma)
    print("原始起点速度:", data.dq[0])
    print("原始终点速度:", data.dq[-1])
    if min_sigma >= self.validator.sigma_target:
      # 几何路径满足奇异值约束
      # 优先保留MoveIt原始路径
      trajectory = self.retime_original(trajectory, sampler)
      if (
        trajectory.points[-1].time_from_start
        != original.points[-1].time_from_start
      ):
        strategy = "REST_TO_REST+RETIME"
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
        # 确认碰撞检查服务可用
    if not self.state_validity_client.wait_for_service( timeout_sec=5.0):
      raise RuntimeError("MoveIt碰撞检查服务不可用")
    report = None
    collision = None
    # 仅对奇异回避多段路径进行平滑
    if smooth and strategy == "WAYPOINT":
      result = self.try_smooth_waypoints( trajectory )
      if result is not None:
        trajectory, report, collision = result
        strategy = "WAYPOINT_SMOOTH"
    # 普通轨迹或平滑失败后的回退轨迹
    if report is None:
      report = self.validator.validate_reference( trajectory)
      collision = self.validator.validate_collision(  report["sampler"], self.check_moveit_state)
    # 对已通过验证的平滑轨迹进行时间优化
    if ( optimize_time and strategy == "WAYPOINT_SMOOTH" ):
      result = self.try_optimize_waypoint_times( trajectory )
      if result is not None:
        trajectory, report, collision = result
        strategy = "WAYPOINT_SMOOTH_TIME"
    # 保留原生控制器的静止到静止边界要求
    for point in (
      trajectory.points[0],
      trajectory.points[-1]
    ):
      if np.max(np.abs(point.velocities)) > 1e-8:
        raise ValueError("最终轨迹边界速度不为零")
      if np.max(np.abs(point.accelerations)) > 1e-8:
        raise ValueError("最终轨迹边界加速度不为零")

    print("最终起点速度:", trajectory.points[0].velocities)
    print("最终起点加速度:", trajectory.points[0].accelerations)
    print("最终终点速度:", trajectory.points[-1].velocities)
    print("最终终点加速度:", trajectory.points[-1].accelerations)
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
  parser.add_argument( "--smooth", action="store_true", help="启用中间路点非零速度平滑")
  parser.add_argument( "--optimize-time", action="store_true", help="启用多段轨迹时间优化")
  args = parser.parse_args()
  # 必须选择一种输入方式
  if ( (args.filename is None) == (args.joint_goal is None)):
    parser.error( "请指定轨迹文件或--joint-goal，二者只能选择一个")
  # 新增MoveIt关节目标规划流程
  if args.joint_goal is not None:
    rclpy.init()
    node = MoveItOSCGoalClient()
    try:
      goal = node.prepare_joint_goal(
        args.joint_goal,
        smooth=( args.smooth or args.optimize_time),
        optimize_time=args.optimize_time
      )
      if args.send:
        node.send_goal(goal)
      else:
        print( "\n规划及验证完成，未发送运动指令")
    finally:
      node.destroy_node()
      rclpy.try_shutdown()
    return
  # ZIP轨迹尚未接入原生规划验证流程
  # 暂时仅允许读取，不允许直接执行
  if args.send:
    parser.error( "ZIP轨迹尚未完成原生安全适配，" "请使用--joint-goal进行在线规划执行")
  # 保留ZIP轨迹读取功能
  goal = load_trajectory(args.filename)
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
  print("轨迹读取完成，未发送Goal")


if __name__ == "__main__":
  main()