import os
from ament_index_python.packages import ( get_package_share_directory)
from launch import LaunchDescription
from launch.actions import (IncludeLaunchDescription,RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import (PythonLaunchDescriptionSource)
from launch_ros.actions import Node

def build_osc_gazebo_launch(osc_node, launch_arguments=()):
  """构建三连杆Gazebo OSC公共启动流程。"""

  description_share = get_package_share_directory("three_link_arm_description")
  gazebo_share = get_package_share_directory("ros_gz_sim")
  urdf_path = os.path.join(description_share,"urdf","three_link_arm_gazebo.urdf")
  with open(urdf_path, "r", encoding="utf-8") as file:
    robot_description = file.read()
  # 将URDF包路径转换为实际安装路径
  robot_description = robot_description.replace("$(find three_link_arm_description)",description_share)
  # 启动Gazebo空世界
  gazebo = IncludeLaunchDescription(
    PythonLaunchDescriptionSource(os.path.join( gazebo_share, "launch","gz_sim.launch.py")),
    launch_arguments={"gz_args": "-r empty.sdf"}.items())

  # 发布机器人描述与TF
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
    arguments=[ "-topic", "robot_description", "-name", "three_link_arm"],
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

  # 加载力矩控制器，保持未激活状态
  effort_spawner = Node(
    package="controller_manager",
    executable="spawner",
    arguments=[
      "effort_controller",
      "--controller-manager",
      "/controller_manager",
      "--controller-manager-timeout",
      "120",
      "--inactive"
    ],
    output="screen"
  )

  # OSC就绪后自动接管力矩控制器
  auto_activator_node = Node(
    package="three_link_arm_kinematics",
    executable="osc_auto_activator",
    output="screen"
  )

  # 使用独立节点监控控制活动
  osc_watchdog = Node(
    package="three_link_arm_kinematics",
    executable="osc_controller_state_watch",
    output="screen",
    parameters=[{
      "use_sim_time": False
    }]
  )

  return LaunchDescription([
    *launch_arguments,
    gazebo,
    clock_bridge,
    robot_state_publisher,
    osc_watchdog,
    # 机器人生成成功后启动状态广播器
    RegisterEventHandler(
      OnProcessExit(
        target_action=spawn_robot,
        on_exit=lambda event, context: (
          [joint_state_spawner]
          if event.returncode == 0 else []
        )
      )
    ),

    # 状态广播器启动成功后加载力矩控制器
    RegisterEventHandler(
      OnProcessExit(
        target_action=joint_state_spawner,
        on_exit=lambda event, context: (
          [effort_spawner]
          if event.returncode == 0 else []
        )
      )
    ),

    # 力矩控制器加载成功后启动OSC
    RegisterEventHandler(
      OnProcessExit(
        target_action=effort_spawner,
        on_exit=lambda event, context: (
          [osc_node, auto_activator_node]
          if event.returncode == 0 else []
        )
      )
    ),

    spawn_robot
  ])