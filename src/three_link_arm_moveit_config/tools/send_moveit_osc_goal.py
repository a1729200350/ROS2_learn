import argparse
import zipfile
import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from std_srvs.srv import Trigger
from rosidl_runtime_py.set_message import set_message_fields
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
    self.client = ActionClient(
      self, FollowJointTrajectory,
      "/osc_goal_probe/follow_joint_trajectory"
    )
    self.ready_client = self.create_client(
      Trigger, "/osc_ready"
    )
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
  parser.add_argument("filename")
  parser.add_argument("--send", action="store_true")
  args = parser.parse_args()
  goal = load_trajectory(args.filename)
  points = goal.trajectory.points
  if len(points) < 2:
    raise ValueError("轨迹至少需要两个点")
  duration = points[-1].time_from_start
  print("关节名称:", list(goal.trajectory.joint_names))
  print("轨迹点数:", len(points))
  print("轨迹时长:", duration.sec + duration.nanosec * 1e-9)
  print("起点位置:", list(points[0].positions))
  print("起点速度:", list(points[0].velocities))
  print("终点位置:", list(points[-1].positions))
  print("终点速度:", list(points[-1].velocities))
  print("终点加速度:", list(points[-1].accelerations))
  # 默认只解析，不发送运动指令
  if not args.send:
    print("轨迹读取完成，未发送 Goal")
    return
  rclpy.init()
  node = MoveItOSCGoalClient()
  try:
    node.send_goal(goal)
  finally:
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
  main()