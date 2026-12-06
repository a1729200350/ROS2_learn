#include "three_link_arm_controller/operational_space_kinematics.hpp"
#include <iomanip>
#include <iostream>
#include <limits>

using three_link_arm_controller::OperationalSpaceKinematics;
// 按行输出矩阵或向量
template<typename Derived>
void print_matrix(const Eigen::MatrixBase<Derived> & value)
{
  for (Eigen::Index i = 0; i < value.rows(); ++i) {
    for (Eigen::Index j = 0; j < value.cols(); ++j) { std::cout << value(i, j) << ' ';}
  }
}

int main()
{
  OperationalSpaceKinematics kin;
  Eigen::Vector3d q, dq, ddq;
  // 读取关节位置、速度和加速度
  for (auto * v : {&q, &dq, &ddq}) {
    for (Eigen::Index i = 0; i < 3; ++i) {
      if (!(std::cin >> (*v)(i))) { return 1;}
    }
    if (!v->allFinite()) {return 1;}
  }

  // 保留double的完整数值精度
  std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
  print_matrix(kin.forward_kinematics(q));
  print_matrix(kin.jacobian(q));
  print_matrix(kin.jacobian_dot(q, dq));
  std::cout << kin.min_sigma(q) << ' ';
  print_matrix(kin.task_velocity(q, dq));
  print_matrix(kin.task_acceleration(q, dq, ddq));
  std::cout << '\n';
  return 0;
}