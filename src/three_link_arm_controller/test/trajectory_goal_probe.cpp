#include "three_link_arm_controller/trajectory_goal.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace three_link_arm_controller;
using Goal = TrajectoryGoal::Action::Goal;
int main()
{
  const DynamicsModel model(9.8);
  const OperationalSpaceKinematics kin;
  Goal goal;
  // 故意使用不同的关节顺序
  goal.trajectory.joint_names = {
    "joint3",
    "joint1",
    "joint2"
  };
  goal.trajectory.points.resize(2);
  auto & p0 = goal.trajectory.points[0];
  auto & p1 = goal.trajectory.points[1];

  // 对应标准姿态[0.5,-0.8,1.2]
  p0.positions = {1.2, 0.5, -0.8};
  p0.velocities = {0.0, 0.0, 0.0};
  p0.accelerations = {0.0, 0.0, 0.0};
  p0.time_from_start.sec = 0;
  p1 = p0;

  // 与之前通过的Demo轨迹保持一致
  p1.positions = {1.2, 0.45, -0.8};
  p1.time_from_start.sec = 2;
  // 指定joint1的终点位置容差
  control_msgs::msg::JointTolerance tolerance;
  tolerance.name = "joint1";
  tolerance.position = 0.01;
  tolerance.velocity = -1.0;
  goal.goal_tolerance.push_back(tolerance);

  // 1. 正常Goal解析
  const auto prepared =
    TrajectoryGoal::prepare( goal, model, kin);

  if (
    !prepared.start.q.isApprox(
      Eigen::Vector3d(0.5, -0.8, 1.2),
      1e-12) ||
    !prepared.end.q.isApprox(
      Eigen::Vector3d(0.45, -0.8, 1.2),
      1e-12)
  ) {
    throw std::runtime_error( "Joint mapping failed");
  }

  if (
    std::abs(
      prepared.tolerances.goal_position(0)
      - 0.01
    ) > 1e-12 ||
    !std::isinf(
      prepared.tolerances.goal_velocity(0)) ||
    prepared.tolerances.goal_position(1)
      != 0.02
  ) {
    throw std::runtime_error( "Tolerance parsing failed");
  }

  if (!prepared.start_matches(
      Eigen::Vector3d(0.5, -0.8, 1.2),
      Eigen::Vector3d::Zero()))
  {
    throw std::runtime_error( "Start matching failed");
  }

  std::cout << "normal_goal PASS\n";
  std::cout
    << "duration: "
    << prepared.sampler.duration() << '\n';

  std::cout
    << "start: "
    << prepared.start.q.transpose() << '\n';

  std::cout
    << "end: "
    << prepared.end.q.transpose() << '\n';

  std::cout
    << "min_sigma: "
    << prepared.min_sigma << '\n';

  std::cout
    << "peak_tau: "
    << prepared.peak_tau.transpose() << '\n';

  // 2. 路点合法但插值过程超限
  Goal fast_goal = goal;
  fast_goal.trajectory.points[1]
    .time_from_start.sec = 0;
  fast_goal.trajectory.points[1]
    .time_from_start.nanosec = 100000000;
  bool rejected = false;
  try {
    TrajectoryGoal::prepare(fast_goal, model, kin);

  } catch (const std::invalid_argument & e) {
    rejected = true;
    std::cout
      << "fast_goal rejected: "
      << e.what() << '\n';
  }

  if (!rejected) {
    throw std::runtime_error("Unsafe interpolation was accepted");
  }

  // 3. 非法关节名称
  Goal invalid_goal = goal;
  invalid_goal.trajectory.joint_names[0] =
    "unknown_joint";
  rejected = false;

  try {
    TrajectoryGoal::prepare( invalid_goal, model, kin);

  } catch (const std::invalid_argument & e) {
    rejected = true;
    std::cout
      << "invalid_goal rejected: "
      << e.what() << '\n';
  }
  if (!rejected) {
    throw std::runtime_error("Invalid joint names were accepted");
  }

  std::cout
    << "\nTrajectory goal preparation PASS\n";
  return 0;
}