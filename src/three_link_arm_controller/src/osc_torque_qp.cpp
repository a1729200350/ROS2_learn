#include "three_link_arm_controller/osc_torque_qp.hpp"
#include <cmath>
#include <stdexcept>

namespace three_link_arm_controller
{
OSCTorqueQP::OSCTorqueQP(
  int joint_count,
  int task_dim)
: n_(joint_count),
  m_(task_dim),
  hard_solver_(joint_count, joint_count + task_dim),
  soft_solver_(joint_count, joint_count)
{
  if (n_ <= 0 || m_ <= 0) {
    throw std::invalid_argument(
      "Invalid OSC QP dimensions");
  }

  // Hard QP使用单位Hessian
  identity_ = Eigen::MatrixXd::Identity(n_, n_);

  // Hard QP约束矩阵
  hard_A_ = Eigen::MatrixXd::Zero(
    n_ + m_, n_);
  hard_A_.topRows(n_) = identity_;

  // Soft QP Hessian
  soft_P_.resize(n_, n_);

  // 初始化所有向量
  hard_f_.resize(n_);
  hard_lower_.resize(n_ + m_);
  hard_upper_.resize(n_ + m_);

  soft_f_.resize(n_);
  soft_lower_.resize(n_);
  soft_upper_.resize(n_);

  warm_start_.resize(n_);
  residual_.resize(m_);
}


// 检查求解器输出并消除微小力矩越界
bool OSCTorqueQP::validate_torque(
  Eigen::Ref<Eigen::VectorXd> torque,
  const Eigen::Ref<const Eigen::VectorXd> & limit) const
{
  if (!torque.allFinite()) {
    return false;
  }

  if (
    (torque.cwiseAbs() - limit)
      .maxCoeff() > BOUND_TOL
  ) {
    return false;
  }

  // 消除求解器容差导致的微小越界
  torque = torque
    .cwiseMax(-limit)
    .cwiseMin(limit);
  return true;
}


// 总力矩QP策略入口
OSCTorqueQP::Result OSCTorqueQP::solve_total_torque_step(
  const Eigen::Ref<const Eigen::MatrixXd> & D,
  const Eigen::Ref<const Eigen::VectorXd> & b,
  const Eigen::Ref<const Eigen::VectorXd> & tau_nom,
  const Eigen::Ref<const Eigen::VectorXd> & torque_limit,
  Eigen::Ref<Eigen::VectorXd> torque)
{
  Result result;
  // 检查问题维度
  if (
    D.rows() != m_ ||
    D.cols() != n_ ||
    b.size() != m_ ||
    tau_nom.size() != n_ ||
    torque_limit.size() != n_ ||
    torque.size() != n_
  ) {
    return result;
  }

  // 检查输入数值
  if (
    !D.allFinite() ||
    !b.allFinite() ||
    !tau_nom.allFinite() ||
    !torque_limit.allFinite() ||
    torque_limit.minCoeff() <= 0.0
  ) {
    return result;
  }

  // 计算原始OSC任务残差
  residual_.noalias() = D*tau_nom;
  residual_ -= b;
  const double nominal_error =
    residual_.norm();
  if (!std::isfinite(nominal_error)) {
    return result;
  }

  // 1. Nominal：原始力矩满足全部条件
  if (
    nominal_error <= TASK_TOL &&
    (tau_nom.cwiseAbs().array()
      <= torque_limit.array()).all()
  ) {
    torque = tau_nom;
    result.strategy = Strategy::Nominal;
    result.accel_error = nominal_error;
    return result;
  }

  // 使用限幅后的原始力矩进行热启动
  warm_start_ = tau_nom
    .cwiseMax(-torque_limit)
    .cwiseMin(torque_limit);

  // 2. Hard QP
  // min 0.5*||tau-tau_nom||^2
  // s.t. D*tau=b
  //      -limit<=tau<=limit

  hard_f_ = -tau_nom;
  hard_A_.bottomRows(m_) = D;
  hard_lower_.head(n_) = -torque_limit;
  hard_upper_.head(n_) = torque_limit;
  hard_lower_.tail(m_) = b;
  hard_upper_.tail(m_) = b;

  const auto hard_status = hard_solver_.solve(
    identity_,
    hard_f_,
    hard_A_,
    hard_lower_,
    hard_upper_,
    warm_start_,
    torque
  );

  using Status = OSQPSolverWrapper::Status;

  // Hard QP求解成功
  if (hard_status == Status::Solved) {

    if (!validate_torque(torque, torque_limit)) {
      return result;
    }
    residual_.noalias() = D*torque;
    residual_ -= b;
    const double error = residual_.norm();

    if (
      !std::isfinite(error) ||
      error > TASK_TOL
    ) {
      return result;
    }
    result.strategy = Strategy::Hard;
    result.accel_error = error;
    return result;
  }

  // 只有原始问题不可行才允许进入Soft
  if (
    hard_status != Status::PrimalInfeasible &&
    hard_status != Status::PrimalInfeasibleInaccurate
  ) {
    return result;
  }

  // 3. Soft QP
  // min 0.5*||D*tau-b||^2
  //   + 0.5*rho*||tau-tau_nom||^2
  // s.t. -limit<=tau<=limit

  soft_P_.noalias() = D.transpose()*D;
  soft_P_.diagonal().array() += RHO;
  soft_f_.noalias() = -D.transpose()*b;
  soft_f_ -= RHO*tau_nom;
  soft_lower_ = -torque_limit;
  soft_upper_ = torque_limit;

  const auto soft_status = soft_solver_.solve(
    soft_P_,
    soft_f_,
    identity_,
    soft_lower_,
    soft_upper_,
    warm_start_,
    torque
  );

  if (soft_status != Status::Solved) {  return result;}

  if (!validate_torque(torque, torque_limit)) { return result;}

  residual_.noalias() = D*torque;
  residual_ -= b;

  const double error = residual_.norm();

  if (!std::isfinite(error)) {
    return result;
  }

  result.strategy = Strategy::Soft;
  result.accel_error = error;

  return result;
}

}  // namespace three_link_arm_controller