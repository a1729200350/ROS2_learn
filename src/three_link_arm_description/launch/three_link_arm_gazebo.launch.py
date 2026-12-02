"""启动Gazebo经典OSC任务空间控制实验。"""

import os
import runpy
from pathlib import Path
from ament_index_python.packages import ( get_package_share_directory)
from launch_ros.actions import Node

def generate_launch_description():
  # 加载公共启动函数
  build_launch = runpy.run_path(str( Path(__file__).with_name( "osc_gazebo_common.py")))["build_osc_gazebo_launch"]
  description_share = get_package_share_directory("three_link_arm_description")
  osc_params_path = os.path.join(
    description_share,
    "config",
    "osc_params.yaml"
  )

  # 经典OSC使用独立YAML配置
  osc_node = Node(
    package="three_link_arm_kinematics",
    executable="operational_space_control_monitor",
    output="screen",
    parameters=[ osc_params_path, {"use_sim_time": True}],
    remappings=[
      ( "/joint_effort_command", "/effort_controller/commands")
    ]
  )

  return build_launch(osc_node)