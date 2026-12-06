cmake_minimum_required(VERSION 3.16)
project(three_link_arm_controller)

# 使用C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(osqp_vendor REQUIRED)
find_package(osqp REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)

# 三连杆机械臂公共数学库
add_library(three_link_arm_math SHARED
  src/operational_space_kinematics.cpp
  src/dynamics_model.cpp
  src/operational_space_dynamics.cpp
  src/osc_control_core.cpp
  src/osqp_solver_wrapper.cpp
  src/osc_torque_qp.cpp
)
# 原生OSC控制器插件
add_library(three_link_arm_osc_controller SHARED
  src/osc_controller.cpp
)
target_link_libraries(three_link_arm_osc_controller
  three_link_arm_math
)
ament_target_dependencies(three_link_arm_osc_controller
  controller_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  rclcpp_action
  control_msgs
  std_msgs
)

target_include_directories(three_link_arm_math PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(three_link_arm_math PUBLIC
  PUBLIC
    Eigen3::Eigen
  PRIVATE
    osqp::osqp
)

# 运动学数值测试程序
add_executable(kinematics_probe
  test/kinematics_probe.cpp
)
target_link_libraries(kinematics_probe PRIVATE
  three_link_arm_math
)

# 动力学数值测试程序
add_executable(dynamics_probe
  test/dynamics_probe.cpp
)
target_link_libraries(dynamics_probe PRIVATE
  three_link_arm_math
)

# 操作空间动力学数值测试程序
add_executable(operational_dynamics_probe
  test/operational_dynamics_probe.cpp
)
target_link_libraries(operational_dynamics_probe PRIVATE
  three_link_arm_math
)

# OSC控制核心数值测试程序
add_executable(osc_core_probe
  test/osc_core_probe.cpp
)
target_link_libraries(osc_core_probe PRIVATE
  three_link_arm_math
)

# 轨迹插值测试程序
add_executable(trajectory_sampler_probe
  test/trajectory_sampler_probe.cpp
)
target_link_libraries(trajectory_sampler_probe PRIVATE
  three_link_arm_math
)

# 停止轨迹测试程序
add_executable(stop_trajectory_sampler_probe
  test/stop_trajectory_sampler_probe.cpp
)
target_link_libraries(stop_trajectory_sampler_probe PRIVATE
  three_link_arm_math
)

# 自适应停止轨迹搜索测试程序
add_executable(stop_trajectory_search_probe
  test/stop_trajectory_search_probe.cpp
)
target_link_libraries(stop_trajectory_search_probe PRIVATE
  three_link_arm_math
)

# 应急制动及奇异性保护测试
add_executable(protection_probe
  test/protection_probe.cpp
)
target_link_libraries(protection_probe PRIVATE
  three_link_arm_math
)

# Action轨迹准备测试
add_executable(trajectory_goal_probe
  test/trajectory_goal_probe.cpp
)
target_link_libraries(trajectory_goal_probe
  three_link_arm_math
)
ament_target_dependencies(trajectory_goal_probe
  control_msgs
)

# 安装公共数学库
install(
  TARGETS three_link_arm_math
  EXPORT export_three_link_arm_math
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# 安装头文件
install(
  DIRECTORY include/
  DESTINATION include
)

# 安装测试程序
install(
  TARGETS 
  kinematics_probe
  dynamics_probe
  operational_dynamics_probe
  osc_core_probe
  trajectory_sampler_probe
  stop_trajectory_sampler_probe
  stop_trajectory_search_probe
  protection_probe
  trajectory_goal_probe
  DESTINATION lib/${PROJECT_NAME}
)
#安装控制器共享库
install(
  TARGETS three_link_arm_osc_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
# 导出公共库及依赖
ament_export_targets(
  export_three_link_arm_math
  HAS_LIBRARY_TARGET
)

ament_export_dependencies(Eigen3)

pluginlib_export_plugin_description_file(
  controller_interface
  osc_controller_plugin.xml
)

ament_package()