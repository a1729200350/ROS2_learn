#pragma once

#include "three_link_arm_controller/trajectory_sampler.hpp"
#include "three_link_arm_controller/dynamics_model.hpp"
#include "three_link_arm_controller/operational_space_kinematics.hpp"
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace three_link_arm_controller
{
class TrajectoryGoal
{
public:
  using Action = control_msgs::action::FollowJointTrajectory;
  using Vector = Eigen::Vector3d;
  using Sampler = TrajectorySampler<3>;
  using State = Sampler::State;

  // 当前机械臂的标准关节顺序
  inline static const std::array<std::string, 3>
    JOINT_NAMES{
      "joint1",
      "joint2",
      "joint3"
    };

  static constexpr double POSITION_LIMIT = 3.14;
  static constexpr double VELOCITY_LIMIT = 2.0;
  static constexpr double ACCELERATION_LIMIT = 1.0;
  static constexpr double MIN_SIGMA = 0.005;
  static constexpr double START_POSITION_TOL = 0.02;
  static constexpr double START_VELOCITY_TOL = 0.1;

  // 限制非实时轨迹准备的计算规模
  static constexpr double MAX_DURATION = 120.0;
  static constexpr std::size_t MAX_POINTS = 10000;
  // 每个Goal独立保存自己的容差配置
  struct Tolerances
  {
    Vector path_position = Vector::Constant(0.05);
    Vector path_velocity = Vector::Constant(0.2);
    Vector goal_position = Vector::Constant(0.02);
    Vector goal_velocity = Vector::Constant(0.05);
    double goal_time = 1.0;
  };

  // 已完成解析及预计算的轨迹对象
  struct Prepared
  {
    Sampler sampler;
    State start;
    State end;
    Tolerances tolerances;
    double min_sigma;
    Vector peak_tau;
    // 当前实际状态能否接管该轨迹
    bool start_matches(
      const Vector & q,
      const Vector & dq) const
    {
      return
        q.allFinite() &&
        dq.allFinite() &&
        (start.q - q)
          .cwiseAbs().maxCoeff()
          <= START_POSITION_TOL &&
        (start.dq - dq)
          .cwiseAbs().maxCoeff()
          <= START_VELOCITY_TOL;
    }
  };

  // 非实时线程调用
  static Prepared prepare(
    const Action::Goal & goal,
    const DynamicsModel & model,
    const OperationalSpaceKinematics & kin,
    const Vector & torque_limit = Vector::Constant(5.3))
  {
    if (
      !torque_limit.allFinite() ||
      torque_limit.minCoeff() <= 0.0
    ) {
      throw std::invalid_argument(
        "Invalid torque limits");
    }
    const auto & trajectory = goal.trajectory;
    // 1. 暂不支持预约启动时间
    const auto & stamp = trajectory.header.stamp;
    if (stamp.sec != 0 || stamp.nanosec != 0) {
      throw std::invalid_argument(
        "Nonzero trajectory header stamp");
    }

    // 2. 当前仅支持旋转关节轨迹
    if (
      !goal.multi_dof_trajectory.points.empty() ||
      !goal.multi_dof_trajectory.joint_names.empty() ||
      !goal.component_path_tolerance.empty() ||
      !goal.component_goal_tolerance.empty()
    ) {
      throw std::invalid_argument( "Multi-DOF trajectory is not supported");
    }

    // 3. 检查轨迹规模
    if (
      trajectory.points.size() < 2 ||
      trajectory.points.size() > MAX_POINTS
    ) {
      throw std::invalid_argument( "Invalid number of trajectory points");
    }
    if (trajectory.joint_names.size() != 3) {
      throw std::invalid_argument( "Invalid number of joints");
    }

    // 4. 建立输入关节顺序映射
    std::array<std::size_t, 3> indices{};
    for (std::size_t i = 0; i < 3; ++i) {
      const auto it = std::find(
        trajectory.joint_names.begin(),
        trajectory.joint_names.end(),
        JOINT_NAMES[i]
      );
      if (it == trajectory.joint_names.end()) {
        throw std::invalid_argument( "Invalid joint names");
      }
      indices[i] = static_cast<std::size_t>( it - trajectory.joint_names.begin());
    }

    // 5. 解析Action容差
    Tolerances tolerances;
    parse_tolerances(
      goal.path_tolerance,
      tolerances.path_position,
      tolerances.path_velocity
    );
    parse_tolerances(
      goal.goal_tolerance,
      tolerances.goal_position,
      tolerances.goal_velocity
    );
    const double goal_time =
      duration_seconds( goal.goal_time_tolerance);

    if (goal_time > 0.0) {
      tolerances.goal_time = goal_time;
    }

    // 6. 转换成公共轨迹数据结构
    std::vector<Sampler::Point> points;
    points.reserve( trajectory.points.size());

    for (const auto & p : trajectory.points) {
      if (
        p.positions.size() != 3 ||
        p.velocities.size() != 3 ||
        p.accelerations.size() != 3 ||
        !p.effort.empty()
      ) {
        throw std::invalid_argument( "Invalid trajectory point fields");
      }
      Sampler::Point point;
      point.t =  duration_seconds(p.time_from_start);
      if (point.t > MAX_DURATION) {
        throw std::invalid_argument( "Trajectory duration exceeds limit");
      }
      // 重排为动力学模型使用的标准关节顺序
      for (int i = 0; i < 3; ++i) {
        const auto index = indices[i];
        point.state.q(i) = p.positions[index];
        point.state.dq(i) = p.velocities[index];
        point.state.ddq(i) = p.accelerations[index];
      }
      check_reference_limits(point.state);
      points.push_back(point);
    }

    // 7. 终点速度必须为零或接近零
    if (
      points.back().state.dq .cwiseAbs().maxCoeff() > 1e-8
    ) {
      throw std::invalid_argument("Final velocity must be zero");
    }

    // 8. 创建插值器
    // 插值器内部检查时间顺序并预计算系数
    Sampler sampler(points);
    double min_sigma = std::numeric_limits<double>::infinity();
    Vector peak_tau = Vector::Zero();
    // 9. 公共参考状态验证函数
    const auto check_sample =
      [&](double t)
    {
      State state;
      if (!sampler.sample(t, state)) {
        throw std::invalid_argument( "Trajectory sampling failed");
      }

      // 检查真实插值状态而不只是路点
      check_reference_limits(state);
      // 检查参考构型奇异性
      const double sigma =
        kin.min_sigma(state.q);
      if (
        !std::isfinite(sigma) ||
        sigma < MIN_SIGMA
      ) {
        throw std::invalid_argument(
          "Reference singularity at t=" +
          std::to_string(t));
      }
      min_sigma = std::min( min_sigma, sigma);

      // 检查参考逆动力学力矩
      const Vector tau =
        model.calculate_inverse_dynamics( state.q, state.dq, state.ddq);
      if (
        !tau.allFinite() ||
        (tau.cwiseAbs().array() >
          torque_limit.array()).any()
      ) {
        throw std::invalid_argument(
          "Reference torque limit at t=" +
          std::to_string(t));
      }
      peak_tau = peak_tau.cwiseMax(
        tau.cwiseAbs());
    };

    // 10. 每隔1ms验证实际插值轨迹
    const double duration = sampler.duration();
    for (
      std::size_t k = 0;
      k*0.001 < duration;
      ++k
    ) {
      check_sample(k*0.001);
    }

    // 11. 确保所有原始路点及终点均被检查
    for (const auto & point : points) {
      check_sample(point.t);
    }

    return Prepared{
      std::move(sampler),
      points.front().state,
      points.back().state,
      tolerances,
      min_sigma,
      peak_tau
    };
  }

private:
  // 检查ROS Duration格式并转换为秒
  static double duration_seconds(
    const builtin_interfaces::msg::Duration & d)
  {
    if (
      d.sec < 0 ||
      d.nanosec >= 1000000000u
    ) {
      throw std::invalid_argument("Invalid duration");
    }
    return
      static_cast<double>(d.sec) +
      static_cast<double>(d.nanosec)*1e-9;
  }

  // 检查参考状态安全边界
  static void check_reference_limits(
    const State & state)
  {
    if (
      !state.q.allFinite() ||
      !state.dq.allFinite() ||
      !state.ddq.allFinite()
    ) {
      throw std::invalid_argument( "Non-finite reference state");
    }
    if (
      state.q.cwiseAbs().maxCoeff()
        > POSITION_LIMIT
    ) {
      throw std::invalid_argument( "Reference position limit");
    }

    if (
      state.dq.cwiseAbs().maxCoeff()
        > VELOCITY_LIMIT
    ) {
      throw std::invalid_argument( "Reference velocity limit");
    }

    if (
      state.ddq.cwiseAbs().maxCoeff()
        > ACCELERATION_LIMIT
    ) {
      throw std::invalid_argument( "Reference acceleration limit");
    }
  }

  // 应用单项ROS容差
  static void apply_tolerance(
    double value,
    double & target)
  {
    if (!std::isfinite(value)) {

      throw std::invalid_argument( "Non-finite tolerance");
    }

    if (value == -1.0) {

      // -1表示禁用该项跟踪容差
      target =
        std::numeric_limits<double>::infinity();

    } else if (value > 0.0) {
      target = value;
    } else if (value != 0.0) {

      throw std::invalid_argument( "Invalid tolerance");
    }

    // 0保留默认配置
  }
  // 按关节名称解析容差
  static void parse_tolerances(
    const std::vector<
      control_msgs::msg::JointTolerance
    > & input,
    Vector & position,
    Vector & velocity)
  {
    std::array<bool, 3> seen{};
    for (const auto & item : input) {
      const auto it = std::find(
        JOINT_NAMES.begin(),
        JOINT_NAMES.end(),
        item.name
      );
      if (it == JOINT_NAMES.end()) {
        throw std::invalid_argument( "Unknown tolerance joint");
      }
      const auto index =
        static_cast<std::size_t>( it - JOINT_NAMES.begin());
      if (seen[index]) {
        throw std::invalid_argument( "Duplicate joint tolerance");
      }
      seen[index] = true;
      apply_tolerance( item.position, position(index));
      apply_tolerance( item.velocity, velocity(index));
      // 当前没有实际关节加速度反馈
      if (
        item.acceleration != 0.0 &&
        item.acceleration != -1.0
      ) {
        throw std::invalid_argument(
          "Acceleration tolerance is unsupported");
      }
    }
  }
};

}  // namespace three_link_arm_controller