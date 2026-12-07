import time
import numpy as np
import rclpy
from copy import deepcopy
from moveit_msgs.msg import DisplayTrajectory
from rclpy.qos import ( QoSProfile, ReliabilityPolicy, DurabilityPolicy)
from send_moveit_cpp_osc_goal import ( MoveItOSCGoalClient)

# 接收RViz产生的新规划轨迹
def receive_rviz_trajectory(node):
  received = None
  def callback(msg):
    nonlocal received
    if received is not None:
      return
    # 当前仅支持一条完整关节轨迹
    if len(msg.trajectory) != 1:
      return
    robot_trajectory = msg.trajectory[0]
    multi_dof = ( robot_trajectory.multi_dof_joint_trajectory )
    if multi_dof.points or multi_dof.joint_names:
      return
    trajectory = robot_trajectory.joint_trajectory
    if len(trajectory.points) < 2:
      return
    received = deepcopy(trajectory)

  # 只接收订阅建立后的新轨迹
  qos = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE
  )

  subscription = node.create_subscription(
    DisplayTrajectory,
    "/display_planned_path",
    callback,
    qos
  )
  print("等待RViz发布新轨迹")
  print("请在RViz中设置目标并点击Plan")
  deadline = time.monotonic() + 120.0
  try:

    while rclpy.ok() and received is None:
      if time.monotonic() >= deadline:
        raise RuntimeError("等待RViz轨迹超时")
      rclpy.spin_once( node, timeout_sec=0.1)
    if received is None:
      raise RuntimeError("未收到轨迹")
    return received
  finally:
    node.destroy_subscription(subscription)

def main():
  rclpy.init()
  node = MoveItOSCGoalClient()
  try:
    # 确认C++控制器已激活
    node.check_ready()
    # 接收RViz产生的轨迹
    original = receive_rviz_trajectory(node)
    print("已收到RViz轨迹")
    print("轨迹点数:", len(original.points))
    # 复用现有全部规划优化模块
    goal = node.prepare_trajectory(
      original,
      smooth=True,
      optimize_time=True
    )
    print("\n轨迹优化及安全验证完成")
    # 每条轨迹均需要明确确认
    answer = input( "输入 y 执行轨迹，其他输入取消: ")
    if answer.strip().lower() != "y":
      print("已取消执行")
      return
    # 确认等待期间机械臂没有发生移动
    data = node.validator.parser.parse( goal.trajectory)
    q_actual, dq_actual = node.read_joint_state()
    if np.max(np.abs(q_actual - data.q[0])) > 0.005:
      raise ValueError("实际状态已偏离轨迹起点")
    if np.max(np.abs(dq_actual)) > 0.01:
      raise ValueError("机械臂尚未停稳")
    # 发送给原生C++ OSC控制器
    node.send_goal(goal)
  except KeyboardInterrupt:
    print("\n退出RViz轨迹执行工具")
  finally:
    node.destroy_node()
    rclpy.try_shutdown()
    
if __name__ == "__main__":
  main()