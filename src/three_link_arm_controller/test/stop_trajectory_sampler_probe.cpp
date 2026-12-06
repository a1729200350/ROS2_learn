#include "three_link_arm_controller/stop_trajectory_sampler.hpp"
#include <iomanip>
#include <iostream>
#include <limits>
using three_link_arm_controller::StopTrajectorySampler;
using Sampler = StopTrajectorySampler<3>;
// 读取关节向量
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

// 输出关节向量
template<typename Vector>
void print_vector(const Vector & value)
{
  for (Eigen::Index i = 0; i < value.size(); ++i) {
    std::cout << value(i) << ' ';
  }
}

// 将限位状态转换为测试输出
const char * status_name(
  Sampler::LimitStatus status)
{
  switch (status) {
    case Sampler::LimitStatus::Ok:
      return "OK";
    case Sampler::LimitStatus::Position:
      return "POSITION";
    case Sampler::LimitStatus::Velocity:
      return "VELOCITY";
    case Sampler::LimitStatus::Acceleration:
      return "ACCELERATION";
    case Sampler::LimitStatus::InvalidLimits:
      return "INVALID_LIMITS";
    default:
      return "NUMERICAL_ERROR";
  }
}

int main()
{
  double duration;
  Eigen::Vector3d q0, dq0, ddq0;
  // 读取停止轨迹初始状态
  if (
    !(std::cin >> duration) ||
    !read_vector(q0) ||
    !read_vector(dq0) ||
    !read_vector(ddq0)
  ) {
    return 1;
  }
  const Sampler sampler(
    q0, dq0, ddq0, duration);
  std::cout << std::setprecision(
    std::numeric_limits<double>::max_digits10);
  // 第一行输出限位检查结果和停止位置
  std::cout
    << status_name(sampler.validate_limits())
    << ' ';
  print_vector(sampler.q_stop());
  std::cout << '\n';
  // 连续采样停止轨迹
  double t;
  while (std::cin >> t) {
    Sampler::State state;
    if (!sampler.sample(t, state)) {
      std::cout << "REJECTED\n";
      continue;
    }

    print_vector(state.q);
    print_vector(state.dq);
    print_vector(state.ddq);
    std::cout << '\n';
  }

  return 0;
}