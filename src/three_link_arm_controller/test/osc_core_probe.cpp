#include "three_link_arm_controller/osc_control_core.hpp"
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
using three_link_arm_controller::OSCControlCore;
// 从标准输入读取向量
template<typename Vector>
bool read_vector(Vector & value)
{
  for (Eigen::Index i = 0; i < value.size(); ++i) {
    if (!(std::cin >> value(i))) {
      return false;
    }
  }
  return true;
}

// 输出矩阵或向量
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
  OSCControlCore::Config config;
  std::string mode;

  if (!(std::cin >> mode)) {
    return 1;
  }
  if (mode == "A_strict") {
    config.control_mode =
      OSCControlCore::ControlMode::A_strict;
  } else if (mode == "D_qp") {
    config.control_mode =
      OSCControlCore::ControlMode::D_qp;
  } else {
    return 1;
  }
  // 读取冻结回归样本中的控制参数
  if (
    !(std::cin >> config.gravity) ||
    !read_vector(config.kp) ||
    !read_vector(config.kd) ||
    !(std::cin >> config.posture_kp) ||
    !(std::cin >> config.posture_kd) ||
    !read_vector(config.torque_limit)
  ) {
    return 1;
  }
  Eigen::Vector3d q, dq, qd, dqd, ddqd;
  // 读取实际反馈与参考轨迹
  for (auto * v : {&q, &dq, &qd, &dqd, &ddqd}) {
    if (!read_vector(*v)) {
      return 1;
    }
  }
  OSCControlCore core(config);
  const auto result = core.calculate(q, dq, qd, dqd, ddqd);
  // 输出故障状态，不输出无效力矩
  if (!result.ok()) {
    std::cout
      << "REJECTED "
      << result.faults
      << '\n';
    return 0;
  }
  const char * strategy = nullptr;
  switch (result.strategy) {
    case OSCControlCore::Strategy::Clip:
      strategy = "clip";
      break;
    case OSCControlCore::Strategy::Nominal:
      strategy = "nominal";
      break;
    case OSCControlCore::Strategy::Hard:
      strategy = "hard";
      break;
    case OSCControlCore::Strategy::Soft:
      strategy = "soft";
      break;
    default:
      return 1;
  }
  std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
  std::cout << "OK " << strategy << ' ';
  print_matrix(result.raw);
  print_matrix(result.torque);
  print_matrix(result.x);
  print_matrix(result.xd);
  std::cout
    << result.sigma_min << ' '
    << result.accel_error << ' '
    << result.torque_margin << '\n';
  return 0;
}