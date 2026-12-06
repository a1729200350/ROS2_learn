#pragma once

#include "three_link_arm_controller/osqp_solver_wrapper.hpp"
namespace three_link_arm_controller
{

class OSCTorqueQP
{
public:
  static constexpr double RHO = 1e-4;
  static constexpr double TASK_TOL = 1e-4;
  static constexpr double BOUND_TOL = 1e-5;
  enum class Strategy
  {
    Failed,
    Nominal,
    Hard,
    Soft
  };

  // 返回求解状态，不动态创建力矩向量
  struct Result
  {
    Strategy strategy = Strategy::Failed;
    double accel_error = 0.0;
    bool ok() const
    {
      return strategy != Strategy::Failed;
    }
  };

  OSCTorqueQP(
    int joint_count,
    int task_dim);
  Result solve_total_torque_step(
    const Eigen::Ref<const Eigen::MatrixXd> & D,
    const Eigen::Ref<const Eigen::VectorXd> & b,
    const Eigen::Ref<const Eigen::VectorXd> & tau_nom,
    const Eigen::Ref<const Eigen::VectorXd> & torque_limit,
    Eigen::Ref<Eigen::VectorXd> torque);

private:
  int n_;
  int m_;
  // 两个独立的OSQP工作空间
  OSQPSolverWrapper hard_solver_;
  OSQPSolverWrapper soft_solver_;
  // 初始化时分配矩阵及向量
  Eigen::MatrixXd identity_;
  Eigen::MatrixXd hard_A_;
  Eigen::MatrixXd soft_P_;
  Eigen::VectorXd hard_f_;
  Eigen::VectorXd hard_lower_;
  Eigen::VectorXd hard_upper_;
  Eigen::VectorXd soft_f_;
  Eigen::VectorXd soft_lower_;
  Eigen::VectorXd soft_upper_;
  Eigen::VectorXd warm_start_;
  Eigen::VectorXd residual_;

  bool validate_torque(
    Eigen::Ref<Eigen::VectorXd> torque,
    const Eigen::Ref<const Eigen::VectorXd> & limit) const;
};

}  // namespace three_link_arm_controller