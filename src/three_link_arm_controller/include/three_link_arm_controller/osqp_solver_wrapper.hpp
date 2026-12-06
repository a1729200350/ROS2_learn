#pragma once
#include <Eigen/Core>
#include <memory>
namespace three_link_arm_controller
{
class OSQPSolverWrapper
{
public:
  enum class Status
  {
    Solved,
    PrimalInfeasible,
    PrimalInfeasibleInaccurate,
    Failed
  };

  // 初始化变量数量和约束数量
  OSQPSolverWrapper(
    int variables,
    int constraints);
  ~OSQPSolverWrapper();

  // 禁止复制求解器，避免重复释放资源
  OSQPSolverWrapper( const OSQPSolverWrapper &) = delete;
  OSQPSolverWrapper & operator=( const OSQPSolverWrapper &) = delete;
  // 更新已有QP问题并求解
  Status solve(
    const Eigen::Ref<const Eigen::MatrixXd> & P,
    const Eigen::Ref<const Eigen::VectorXd> & f,
    const Eigen::Ref<const Eigen::MatrixXd> & A,
    const Eigen::Ref<const Eigen::VectorXd> & lower,
    const Eigen::Ref<const Eigen::VectorXd> & upper,
    const Eigen::Ref<const Eigen::VectorXd> & warm_start,
    Eigen::Ref<Eigen::VectorXd> solution);
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace three_link_arm_controller