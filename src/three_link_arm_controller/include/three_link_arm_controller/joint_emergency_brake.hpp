#pragma once
#include <Eigen/Core>
#include <cmath>
#include <exception>
#include <stdexcept>
namespace three_link_arm_controller
{
template<int DOF, typename Model>
class JointEmergencyBrake
{
public:
  static_assert(DOF > 0, "Invalid DOF");
  using Vector = Eigen::Matrix<double, DOF, 1>;
  // 应急制动计算结果
  struct Result
  {
    bool valid = false;
    Vector raw = Vector::Zero();
    Vector torque = Vector::Zero();
    Vector ddq_c = Vector::Zero();
    Vector gravity = Vector::Zero();
    Vector gravity_margin = Vector::Zero();
    bool hold_feasible = false;
    bool saturated = false;
  };

  JointEmergencyBrake(
    const Model & model,
    const Vector & torque_limit =Vector::Constant(5.3),
    double kv = 10.0)
  : model_(model),
    torque_limit_(torque_limit),
    kv_(kv)
  {
    if (
      !torque_limit_.allFinite() ||
      torque_limit_.minCoeff() <= 0.0 ||
      !std::isfinite(kv_) ||
      kv_ <= 0.0
    ) {
      throw std::invalid_argument( "Invalid emergency brake configuration");
    }
  }

  Result calculate( const Vector & q,const Vector & dq) const
  {
    Result result;
    // 1. 检查输入是否合法
    if (
      !q.allFinite() ||
      !dq.allFinite()
    ) {
      return result;
    }

    // 2. 独立检查实际关节安全边界
    if (
      q.cwiseAbs().maxCoeff() > 3.14 ||
      dq.cwiseAbs().maxCoeff() > 2.0
    ) {
      return result;
    }

    try {
      // 3. 获取关节空间动力学量
      const auto M = model_.calculate_mass_matrix(q);

      const Vector V = model_.calculate_velocity_term(q, dq);

      const Vector G = model_.calculate_gravity(q);

      if (
        !M.allFinite() ||
        !V.allFinite() ||
        !G.allFinite()
      ) {
        return result;
      }
      // 4. 构造期望减速度
      result.ddq_c = -kv_*dq;
      // 5. 计算应急制动原始力矩
      result.raw = M*result.ddq_c + V + G;
      if (!result.raw.allFinite()) {
        return result;
      }

      // 6. 逐关节力矩限幅
      result.torque = result.raw
        .cwiseMax(-torque_limit_)
        .cwiseMin(torque_limit_);

      // 7. 计算静态重力力矩余量
      result.gravity = G;
      result.gravity_margin = torque_limit_ - G.cwiseAbs();

      // 8. 判断当前构型能否静态保持
      result.hold_feasible =
        (result.gravity_margin.array() >= 0.0).all();

      // 9. 判断是否出现力矩饱和
      result.saturated =
        (result.raw.cwiseAbs().array() > torque_limit_.array()).any();
      result.valid = true;
    } catch (const std::exception &) { return Result{};}
    return result;
  }
private:
  const Model & model_;
  Vector torque_limit_;
  double kv_;
};
}  // namespace three_link_arm_controller