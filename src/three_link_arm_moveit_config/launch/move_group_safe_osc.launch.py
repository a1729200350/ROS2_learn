from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
  # 加载C++原生OSC控制器映射
  moveit_config = (
    MoveItConfigsBuilder(
      "three_link_arm",
      package_name="three_link_arm_moveit_config"
    )
    .trajectory_execution(
      file_path="config/moveit_controllers_safe_osc.yaml",
      moveit_manage_controllers=False,
    )
    .to_moveit_configs()
  )

  # 仅启动MoveIt规划组件
  move_group_node = Node(
    package="moveit_ros_move_group",
    executable="move_group",
    output="screen",
    parameters=[
      moveit_config.to_dict(),
      {
        # 使用Gazebo仿真时间
        "use_sim_time": True,

        # 禁止绕过规划优化层直接执行
        "allow_trajectory_execution": True,

        # 禁止MoveIt自动切换控制器
        "moveit_manage_controllers": False,

        # 发布机器人语义模型与规划场景
        "publish_robot_description_semantic": True,
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,

        # 保留MoveIt执行超时监控
        "trajectory_execution.execution_duration_monitoring": True,

        # 为轨迹优化和重新时间参数化预留时间
        "trajectory_execution.allowed_execution_duration_scaling": 3.0,
        "trajectory_execution.allowed_goal_duration_margin": 120.0,
      },
    ],
  )

  return LaunchDescription([move_group_node])