"""启动Gazebo与C++原生OSC控制器实验环境。"""

import os
from ament_index_python.packages import (get_package_share_directory)
from launch import LaunchDescription
from launch.actions import ( IncludeLaunchDescription, RegisterEventHandler)
from launch.event_handlers import ( OnProcessExit)
from launch.launch_description_sources import ( PythonLaunchDescriptionSource)
from launch_ros.actions import Node

def generate_launch_description():
  description_share = get_package_share_directory("three_link_arm_description")
  gazebo_share = get_package_share_directory("ros_gz_sim")
  urdf_path = os.path.join( description_share, "urdf", "three_link_arm_gazebo.urdf" )
  # 读取现有URDF
  with open( urdf_path, "r", encoding="utf-8") as file:
    robot_description = file.read()
  # 转换配置文件路径
  robot_description = robot_description.replace( "$(find three_link_arm_description)", description_share)
  # 启动Gazebo
  gazebo = IncludeLaunchDescription(
    PythonLaunchDescriptionSource(
      os.path.join( gazebo_share, "launch", "gz_sim.launch.py")
    ),
    launch_arguments={ "gz_args": "-r empty.sdf"}.items()
  )

  # 发布机器人描述和TF
  robot_state_publisher = Node(
    package="robot_state_publisher",
    executable="robot_state_publisher",
    output="screen",
    parameters=[{ "robot_description": robot_description, "use_sim_time": True}]
  )
  # 生成机器人模型
  spawn_robot = Node(
    package="ros_gz_sim",
    executable="create",
    arguments=[
      "-topic",
      "robot_description",
      "-name",
      "three_link_arm"
    ],
    output="screen"
  )

  # 桥接仿真时钟
  clock_bridge = Node(
    package="ros_gz_bridge",
    executable="parameter_bridge",
    arguments=[ "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
    output="screen"
  )

  # 启动关节状态广播器
  joint_state_spawner = Node(
    package="controller_manager",
    executable="spawner",
    arguments=[
      "joint_state_broadcaster",
      "--controller-manager",
      "/controller_manager",
      "--controller-manager-timeout",
      "120"
    ],
    output="screen"
  )

  # 加载C++ OSC插件，但暂不激活
  osc_spawner = Node(
    package="controller_manager",
    executable="spawner",
    arguments=[
      "osc_controller",
      "--controller-manager",
      "/controller_manager",
      "--controller-manager-timeout",
      "120",
      "--param-file",
      os.path.join(
        description_share,
        "config",
        "three_link_arm_controllers.yaml"
      ),
      "--inactive"
    ],
    output="screen"
  )
  # 独立监控C++原生OSC控制器
  osc_watchdog = Node(
    package="three_link_arm_kinematics",
    executable="osc_controller_state_watch",
    output="screen",
    parameters=[{
      "use_sim_time": False,
      "controller_name": "osc_controller"
    }]
  )
  return LaunchDescription([
    gazebo,
    clock_bridge,
    robot_state_publisher,
    osc_watchdog,
    # 机器人创建成功后启动广播器
    RegisterEventHandler(
      OnProcessExit(
        target_action=spawn_robot,
        on_exit=lambda event, context: (
          [joint_state_spawner]
          if event.returncode == 0
          else []
        )
      )
    ),

    # 广播器启动成功后加载C++ OSC
    RegisterEventHandler(
      OnProcessExit(
        target_action=joint_state_spawner,
        on_exit=lambda event, context: (
          [osc_spawner]
          if event.returncode == 0
          else []
        )
      )
    ),
    spawn_robot
  ])