import threading
import numpy as np
import rclpy
from copy import deepcopy
from rclpy.node import Node
from trajectory_visualizer import TrajectoryVisualizer
from rclpy.action import ( ActionServer, GoalResponse, CancelResponse)
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from send_moveit_cpp_osc_goal import MoveItOSCGoalClient

class RVizOSCExecutor(Node):
  def __init__(self):
    super().__init__("rviz_osc_executor")
    # 独立规划优化节点
    self.helper = MoveItOSCGoalClient()
    # 创建独立的轨迹显示模块
    self.visualizer = TrajectoryVisualizer( self.helper)
    # 防止多个执行任务同时进入
    self.lock = threading.Lock()
    self.busy = False
    # 允许执行期间处理取消请求
    self.callback_group = ReentrantCallbackGroup()
    self.server = ActionServer(
      self,
      FollowJointTrajectory,
      "/osc_safe_executor/follow_joint_trajectory",
      execute_callback=self.execute_callback,
      goal_callback=self.goal_callback,
      cancel_callback=self.cancel_callback,
      callback_group=self.callback_group
    )
    self.get_logger().info( "RViz OSC安全执行代理已启动")

  # 可视化异常与执行控制隔离
  def show(self, method, *args):
    try:
      getattr( self.visualizer, method )(*args)
    except Exception as exc:
      self.get_logger().warning( f"轨迹显示异常: {exc}")

  # 接收MoveIt执行请求
  def goal_callback(self, request):
    with self.lock:
      if self.busy:
        return GoalResponse.REJECT
      if len(request.trajectory.points) < 2:
        return GoalResponse.REJECT
      # 当前仅支持普通三关节轨迹
      if (
        request.multi_dof_trajectory.points
        or request.multi_dof_trajectory.joint_names
      ):
        return GoalResponse.REJECT

      # 本阶段使用原生控制器默认容差
      if (
        request.path_tolerance
        or request.goal_tolerance
        or request.component_path_tolerance
        or request.component_goal_tolerance
        or request.goal_time_tolerance.sec
        or request.goal_time_tolerance.nanosec
      ):
        return GoalResponse.REJECT
      self.busy = True
    return GoalResponse.ACCEPT

  # 接收RViz停止请求
  def cancel_callback(self, goal_handle):
    self.get_logger().info( "收到MoveIt取消请求")
    return CancelResponse.ACCEPT
  # 等待底层Action通信结果
  def wait_future(self, future):
    while rclpy.ok() and not future.done():
      rclpy.spin_once( self.helper, timeout_sec=0.05)
    if not future.done():
      raise RuntimeError("底层Action通信中断")
    return future.result()
  # 执行经过验证的轨迹
  def execute_callback(self, goal_handle):
    result = FollowJointTrajectory.Result()
    # 标记底层是否可能仍存在执行任务
    in_flight = False
    display_status = "FAILED"
    try:
      self.helper.check_ready()
      original = deepcopy( goal_handle.request.trajectory )
      # 显示MoveIt原始规划路径
      self.show("start_plan", original)
      # 复用已有轨迹优化与验证模块
      goal = self.helper.prepare_trajectory( original, smooth=True, optimize_time=True )
      # 如果规划期间用户取消，则不发送轨迹
      if goal_handle.is_cancel_requested:
        goal_handle.canceled()
        display_status = "CANCELED"
        result.error_code = -1
        result.error_string = "规划阶段已取消"
        return result
      # 重新读取实际机械臂状态
      data = self.helper.validator.parser.parse( goal.trajectory)
      q_actual, dq_actual = ( self.helper.read_joint_state())
      if np.max( np.abs(q_actual - data.q[0]) ) > 0.005:
        raise ValueError("实际位置偏离轨迹起点")
      if np.max(np.abs(dq_actual)) > 0.01:
        raise ValueError("机械臂尚未停稳")
      if goal_handle.is_cancel_requested:
        goal_handle.canceled()
        display_status = "CANCELED"
        result.error_code = -1
        result.error_string = "发送前已取消"
        return result

      # 转发C++控制器反馈
      def feedback_callback(msg):
        if goal_handle.is_active:
          goal_handle.publish_feedback( msg.feedback)
      # 显示最终验证通过的参考轨迹
      # 并开始记录实际运动路径
      self.show( "start_execution", goal.trajectory, q_actual)
      self.get_logger().info( "轨迹验证通过，发送至C++ OSC" )
      # 从发送开始，直到确认底层终止
      # 都不允许接收新的执行任务
      in_flight = True
      send_future = (
        self.helper.client.send_goal_async( goal, feedback_callback=feedback_callback)
      )
      native_handle = self.wait_future( send_future )
      if not native_handle.accepted:
        in_flight = False
        raise RuntimeError("原生OSC拒绝轨迹")

      result_future = ( native_handle.get_result_async() )
      cancel_future = None
      # 等待底层执行完成
      while ( rclpy.ok() and not result_future.done() ):
        # 将RViz Stop请求转发至C++控制器
        if (
          goal_handle.is_cancel_requested
          and cancel_future is None
        ):
          cancel_future = ( native_handle.cancel_goal_async())
          self.get_logger().info( "已向C++ OSC发送取消请求" )
        rclpy.spin_once( self.helper, timeout_sec=0.05)
      if not result_future.done():
        raise RuntimeError("未收到底层执行结果")
      response = result_future.result()
      in_flight = False
      result = response.result
      # 根据真实底层执行结果更新MoveIt状态
      if (
        response.status == GoalStatus.STATUS_SUCCEEDED
        and result.error_code == 0
      ):
        goal_handle.succeed()
        display_status = "SUCCEEDED"
      elif (
        response.status == GoalStatus.STATUS_CANCELED
        and goal_handle.is_cancel_requested
      ):
        goal_handle.canceled()
        display_status = "CANCELED"
      else:
        goal_handle.abort()
        display_status = "FAILED"
      self.get_logger().info( f"执行结束: {result.error_string}")
      return result
    except Exception as exc:
      self.get_logger().error(str(exc))
      result.error_code = -1
      result.error_string = str(exc)
      if goal_handle.is_active:
        goal_handle.abort()
      return result
    finally:
      # 底层状态不明确时显示UNKNOWN
      if in_flight:
        display_status = "UNKNOWN"
      # 保留本次运动路径和执行状态
      self.show( "finish",  display_status)
      with self.lock:
        self.busy = in_flight


def main():
  rclpy.init()
  node = RVizOSCExecutor()
  # 一个线程执行任务
  # 另一个线程处理取消等请求
  executor = MultiThreadedExecutor( num_threads=2)
  executor.add_node(node)
  try:
    executor.spin()
  except KeyboardInterrupt:
    pass
  finally:
    executor.shutdown()
    node.server.destroy()
    node.helper.destroy_node()
    node.destroy_node()
    rclpy.try_shutdown()

if __name__ == "__main__":
  main()