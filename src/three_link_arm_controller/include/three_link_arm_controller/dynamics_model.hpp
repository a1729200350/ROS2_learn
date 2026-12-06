#pragma once
#include <Eigen/Core>
namespace three_link_arm_controller
{
class DynamicsModel
{
public:
  using Vector3 = Eigen::Vector3d;
  using Matrix3 = Eigen::Matrix3d;
  explicit DynamicsModel(double gravity = 9.81);
  // 关节空间惯性矩阵
  Matrix3 calculate_mass_matrix(const Vector3 & q) const;
  // 重力补偿力矩
  Vector3 calculate_gravity(const Vector3 & q) const;
  // 科里奥利与离心力矩
  Vector3 calculate_velocity_term(
    const Vector3 & q,
    const Vector3 & dq,
    double epsilon = 1e-6) const;
  // 逆动力学
  Vector3 calculate_inverse_dynamics(
    const Vector3 & q,
    const Vector3 & dq,
    const Vector3 & ddq) const;
  // 正动力学
  Vector3 calculate_forward_dynamics(
    const Vector3 & q,
    const Vector3 & dq,
    const Vector3 & tau) const;
private:
  using Jacobian = Eigen::Matrix<double, 2, 3>;
  void center_of_mass_jacobians(
    const Vector3 & q,
    Jacobian & J1,
    Jacobian & J2,
    Jacobian & J3) const;
  double g_;
};
}  // namespace three_link_arm_controller