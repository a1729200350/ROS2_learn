#pragma once
#include "three_link_arm_controller/operational_space_kinematics.hpp"
#include "three_link_arm_controller/dynamics_model.hpp"
namespace three_link_arm_controller
{
class OperationalSpaceDynamics
{
public:
  using Vector2 = Eigen::Vector2d;
  using Vector3 = Eigen::Vector3d;
  using Matrix2 = Eigen::Matrix2d;
  using Matrix3 = Eigen::Matrix3d;
  using Jacobian = Eigen::Matrix<double, 2, 3>;
  using Matrix32 = Eigen::Matrix<double, 3, 2>;
  // 操作空间动力学公共计算结果
  struct Result
  {
    Jacobian J, J_dot, D;
    Matrix3 M, N, N_T;
    Matrix32 M_inv_JT, J_bar;
    Matrix2 task_inverse_inertia, Lambda;
    Vector3 V, G;
    Vector2 mu, p;
  };

  // 任务空间力及对应关节力矩
  struct TaskForce
  {
    Vector2 F;
    Vector3 tau;
  };

  explicit OperationalSpaceDynamics(
    double gravity = 9.81);
  Result calculate_operational_bias(
    const Vector3 & q,
    const Vector3 & dq) const;
  TaskForce calculate_task_force(
    const Result & dyn,
    const Vector2 & x_ddot_command) const;
private:
  OperationalSpaceKinematics kin_;
  DynamicsModel dynamics_;
};

}  // namespace three_link_arm_controller