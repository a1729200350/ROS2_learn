from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
def generate_launch_description():
  # 加载独立的 OSC 控制器映射
  moveit_config = (
    MoveItConfigsBuilder("three_link_arm", package_name="three_link_arm_moveit_config")
    .trajectory_execution(
      file_path="config/moveit_controllers_osc.yaml",
      moveit_manage_controllers=False,
    )
    .to_moveit_configs()
  )

  # 只启动 MoveIt 规划组件，不创建第二套控制器
  move_group_node = Node(
    package="moveit_ros_move_group",
    executable="move_group",
    output="screen",
    parameters=[
      moveit_config.to_dict(),
      {
        "use_sim_time": True,
        "allow_trajectory_execution": True,
        "publish_robot_description_semantic": True,
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
      },
    ],
  )

  return LaunchDescription([move_group_node])