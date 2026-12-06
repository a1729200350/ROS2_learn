#include "three_link_arm_controller/operational_space_dynamics.hpp"
#include <Eigen/Cholesky>
#include <Eigen/LU>
#include <stdexcept>

namespace three_link_arm_controller
{
OperationalSpaceDynamics::OperationalSpaceDynamics(
  double gravity)
: dynamics_(gravity)
{
}

// 统一计算操作空间动力学与零空间投影
OperationalSpaceDynamics::Result
OperationalSpaceDynamics::calculate_operational_bias(
  const Vector3 & q,
  const Vector3 & dq) const
{
  if (!q.allFinite() || !dq.allFinite()) {
    throw std::invalid_argument("Invalid joint state");
  }

  Result r;
  // 复用运动学及关节空间动力学模块
  r.J = kin_.jacobian(q);
  r.J_dot = kin_.jacobian_dot(q, dq);
  r.M = dynamics_.calculate_mass_matrix(q);
  // 对惯性矩阵进行一次LDLT分解
  const Eigen::LDLT<Matrix3> mass_solver(r.M);

  if (
    mass_solver.info() != Eigen::Success ||
    !mass_solver.isPositive() ||
    mass_solver.vectorD().minCoeff() <= 0.0
  ) {
    throw std::runtime_error("Invalid mass matrix");
  }

  // 求解 M X = J^T
  // X = M^-1 J^T
  r.M_inv_JT = mass_solver.solve( r.J.transpose());
  // 利用M的对称性获得总力矩任务映射矩阵
  r.D = r.M_inv_JT.transpose();
  // 操作空间逆惯性矩阵
  r.task_inverse_inertia =
    r.J*r.M_inv_JT;
  // 检查任务逆惯性矩阵是否可逆
  const Eigen::FullPivLU<Matrix2> task_solver( r.task_inverse_inertia);
  if (!task_solver.isInvertible()) {
    throw std::domain_error( "Singular task inertia");
  }
  // 操作空间惯性矩阵
  r.Lambda = task_solver.solve( Matrix2::Identity());
  // 动态一致广义逆
  r.J_bar = r.M_inv_JT*r.Lambda;
  // 零空间投影与力矩投影
  r.N = Matrix3::Identity() - r.J_bar*r.J;
  r.N_T = r.N.transpose();
  // 关节空间偏置项
  r.V = dynamics_.calculate_velocity_term(q, dq);
  r.G = dynamics_.calculate_gravity(q);
  // 操作空间速度相关偏置
  r.mu = r.Lambda*( r.D*r.V - r.J_dot*dq);
  // 操作空间重力偏置
  r.p = r.Lambda*r.D*r.G;
  return r;
}

// 使用已经计算完成的动力学结果生成任务力矩
OperationalSpaceDynamics::TaskForce
OperationalSpaceDynamics::calculate_task_force(
  const Result & dyn,
  const Vector2 & x_ddot_command) const
{
  TaskForce result;
  result.F =
    dyn.Lambda*x_ddot_command +
    dyn.mu +
    dyn.p;
  result.tau = dyn.J.transpose()*result.F;
  return result;
}
}  // namespace three_link_arm_controller