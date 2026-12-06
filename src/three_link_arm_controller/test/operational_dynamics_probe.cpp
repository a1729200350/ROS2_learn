#include "three_link_arm_controller/operational_space_dynamics.hpp"
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
using three_link_arm_controller::OperationalSpaceDynamics;
// 按行输出矩阵
template<typename Derived>
void print_matrix(
  const Eigen::MatrixBase<Derived> & value)
{
  for (Eigen::Index i = 0; i < value.rows(); ++i) {
    for (Eigen::Index j = 0; j < value.cols(); ++j) {
      std::cout << value(i, j) << ' ';
    }
  }
}

int main()
{
  double gravity;
  Eigen::Vector3d q, dq;
  Eigen::Vector2d x_ddot_command;
  if (!(std::cin >> gravity)) {
    return 1;
  }
  // 读取实际关节状态
  for (auto * v : {&q, &dq}) {
    for (Eigen::Index i = 0; i < 3; ++i) {
      if (!(std::cin >> (*v)(i))) {
        return 1;
      }
    }
  }
  // 读取任务空间加速度指令
  for (Eigen::Index i = 0; i < 2; ++i) {
    if (!(std::cin >> x_ddot_command(i))) {
      return 1;
    }
  }

  const OperationalSpaceDynamics osc(gravity);
  try {
    const auto dyn =
      osc.calculate_operational_bias(q, dq);
    const auto task =
      osc.calculate_task_force(
        dyn, x_ddot_command);
    std::cout << std::setprecision(
      std::numeric_limits<double>::max_digits10);
    print_matrix(dyn.Lambda);
    print_matrix(dyn.J_bar);
    print_matrix(dyn.N);
    print_matrix(dyn.N_T);
    print_matrix(dyn.mu);
    print_matrix(dyn.p);
    print_matrix(dyn.D);
    print_matrix(task.F);
    print_matrix(task.tau);
    std::cout << '\n';

  } catch (const std::domain_error &) {
    // 数学奇异构型无法建立操作空间惯性
    std::cout << "SINGULAR\n";
  }
  return 0;
}