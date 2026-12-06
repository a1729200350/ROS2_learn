#pragma once
#include "three_link_arm_controller/operational_space_kinematics.hpp"
#include "three_link_arm_controller/operational_space_dynamics.hpp"
#include "three_link_arm_controller/osc_torque_qp.hpp"
#include <memory>
namespace three_link_arm_controller
{
class OSCControlCore
{
public:
  using Vector2 = Eigen::Vector2d;
  using Vector3 = Eigen::Vector3d;
  using Matrix23 = Eigen::Matrix<double, 2, 3>;
  // 与Python在线核心保持一致
  static constexpr double MIN_TASK_SIGMA = 0.005;
  static constexpr double POSITION_LIMIT = 3.14;
  static constexpr double VELOCITY_LIMIT = 10.0;
  static constexpr double TRACKING_ERROR_LIMIT = 1.0;
  static constexpr double RAW_TORQUE_LIMIT = 100.0;
  // 控制器配置参数
  //增加控制模式
  enum class ControlMode
  {
    A_strict,
    D_qp
  };
  struct Config
  {
    Vector2 kp = Vector2(10.0, 10.0);
    Vector2 kd = Vector2(4.43, 4.43);
    double gravity = 9.8;
    double posture_kp = 1.0;
    double posture_kd = 0.5;
    Vector3 torque_limit = Vector3::Constant(10.0);
    ControlMode control_mode = ControlMode::A_strict;
  };

  // 故障位掩码
  enum Fault : unsigned
  {
    NONE           = 0,
    SINGULARITY    = 1u << 0,
    POSITION       = 1u << 1,
    VELOCITY       = 1u << 2,
    TRACKING_ERROR = 1u << 3,
    RAW_TORQUE     = 1u << 4,
    INVALID_INPUT  = 1u << 5,
    DYNAMICS_ERROR = 1u << 6,
    QP_ERROR       = 1u << 7
  };

  // 控制策略，后续增加QP相关策略
  enum class Strategy
  {
    None,
    Clip,
    Nominal,
    Hard,
    Soft
  };
  // 单次控制计算结果
  struct Result
  {
    unsigned faults = NONE;
    Strategy strategy = Strategy::None;
    Vector2 x = Vector2::Zero();
    Vector2 xd = Vector2::Zero();
    Vector2 x_ddot_command = Vector2::Zero();
    Vector3 raw = Vector3::Zero();
    Vector3 torque = Vector3::Zero();
    // 后续总力矩QP使用的等式约束
    Matrix23 D = Matrix23::Zero();
    Vector2 b = Vector2::Zero();
    double sigma_min = 0.0;
    double accel_error = 0.0;
    double torque_margin = 0.0;
    bool ok() const
    {
      return faults == NONE;
    }
  };

  explicit OSCControlCore(
    const Config & config);
  Result calculate(
    const Vector3 & q,
    const Vector3 & dq,
    const Vector3 & qd,
    const Vector3 & dqd,
    const Vector3 & ddqd);

private:
  Config config_;
  OperationalSpaceKinematics kin_;
  OperationalSpaceDynamics osc_;
  std::unique_ptr<OSCTorqueQP> qp_;
};

}  // namespace three_link_arm_controller