from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launch_utils import DeclareBooleanLaunchArg, add_debuggable_node
def generate_launch_description():
  config = MoveItConfigsBuilder(
    "three_link_arm", package_name="three_link_arm_moveit_config"
  ).to_moveit_configs()
  launch = LaunchDescription([
    DeclareBooleanLaunchArg("debug", default_value=False),
    DeclareLaunchArgument(
      "rviz_config",
      default_value=str(config.package_path / "config/moveit.rviz"),
    ),
    DeclareLaunchArgument("use_sim_time", default_value="false"),
  ])

  add_debuggable_node(
    launch,
    package="rviz2",
    executable="rviz2",
    output="log",
    arguments=["-d", LaunchConfiguration("rviz_config")],
    parameters=[
      config.robot_description,
      config.robot_description_semantic,
      config.planning_pipelines,
      config.robot_description_kinematics,
      config.joint_limits,
      {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)},
    ],
  )
  return launch