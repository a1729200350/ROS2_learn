"""启动Gazebo并通过OSC回放已保存的NPZ轨迹。"""

import runpy
from pathlib import Path
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
  build_launch = runpy.run_path(
    str( Path(__file__).with_name( "osc_gazebo_common.py"))
  )["build_osc_gazebo_launch"]
  trajectory_file_arg = DeclareLaunchArgument(
    "trajectory_file",
    default_value="",
    description="MoveIt 100Hz NPZ trajectory path"
  )
  # NPZ轨迹回放控制器
  osc_node = Node(
    package="three_link_arm_kinematics",
    executable="moveit_osc_effort_monitor",
    output="screen",
    parameters=[{
      "trajectory_file": LaunchConfiguration( "trajectory_file"),
      "use_sim_time": True,
      "task_kp": [10.0, 10.0],
      "task_kd": [4.43, 4.43],
      "gravity": 9.8,
      "posture_kp": 1.0,
      "posture_kd": 0.5,
      "torque_limit": [10.0, 10.0, 10.0]
    }],
    remappings=[ ( "/joint_effort_command", "/effort_controller/commands")]
  )
  return build_launch( osc_node,launch_arguments=[trajectory_file_arg])