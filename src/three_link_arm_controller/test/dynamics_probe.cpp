#include "three_link_arm_controller/dynamics_model.hpp"
#include <iomanip>
#include <iostream>
#include <limits>
#include <cmath>

using three_link_arm_controller::DynamicsModel;
// 按行输出矩阵或向量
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
  Eigen::Vector3d q, dq, ddq;
  // 读取回归样本中的重力参数
  if (
    !(std::cin >> gravity) ||
    !std::isfinite(gravity)
  ) {
    return 1;
  }

  // 读取实际位置、速度及测试加速度
  for (auto * v : {&q, &dq, &ddq}) {
    for (Eigen::Index i = 0; i < 3; ++i) {
      if (!(std::cin >> (*v)(i))) {
        return 1;
      }
    }

    if (!v->allFinite()) {
      return 1;
    }
  }

  const DynamicsModel model(gravity);
  std::cout << std::setprecision(
    std::numeric_limits<double>::max_digits10);
  print_matrix(model.calculate_mass_matrix(q));
  print_matrix(model.calculate_velocity_term(q, dq));
  print_matrix(model.calculate_gravity(q));
  const Eigen::Vector3d tau =
    model.calculate_inverse_dynamics(q, dq, ddq);
  print_matrix(tau);
  print_matrix( model.calculate_forward_dynamics(q, dq, tau));
  std::cout << '\n';
  return 0;
}