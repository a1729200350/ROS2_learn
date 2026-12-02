"""启动Gazebo与在线MoveIt OSC Action控制器。"""

import runpy
from pathlib import Path
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ( ParameterValue)
from launch_ros.actions import Node

def generate_launch_description():
  build_launch = runpy.run_path(
    str(Path(__file__).with_name( "osc_gazebo_common.py")))["build_osc_gazebo_launch"]
  control_mode_arg = DeclareLaunchArgument(
    "control_mode",
    default_value="A_strict",
    description="OSC control mode: A_strict or D_qp"
  )
  adaptive_stop_arg = DeclareLaunchArgument( "experimental_adaptive_stop", default_value="false")
  # 在线Action OSC控制器
  osc_node = Node(
    package="three_link_arm_kinematics",
    executable="moveit_osc_action_server",
    output="screen",
    parameters=[{
      "use_sim_time": True,
      "control_mode": LaunchConfiguration( "control_mode"),
      "experimental_adaptive_stop": ParameterValue(
        LaunchConfiguration( "experimental_adaptive_stop" ),
        value_type=bool
      )
    }],
    remappings=[
      (
        "/joint_effort_command",
        "/effort_controller/commands"
      )
    ]
  )

  return build_launch(
    osc_node,
    launch_arguments=[control_mode_arg, adaptive_stop_arg]
  )