#include "three_link_arm_controller/trajectory_sampler.hpp"
#include <iomanip>
#include <iostream>
#include <limits>

using three_link_arm_controller::TrajectorySampler;
using Sampler = TrajectorySampler<3>;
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

int main()
{
  std::size_t point_count;
  if (
    !(std::cin >> point_count) ||
    point_count < 2
  ) {
    return 1;
  }

  std::vector<Sampler::Point> points(point_count);
  // 读取全部轨迹点
  for (auto & point : points) {
    if (
      !(std::cin >> point.t) ||
      !read_vector(point.state.q) ||
      !read_vector(point.state.dq) ||
      !read_vector(point.state.ddq)
    ) {
      return 1;
    }
  }

  // 只初始化一次轨迹插值器
  const Sampler sampler(points);
  std::cout << std::setprecision(
    std::numeric_limits<double>::max_digits10);
  // 连续读取不同采样时间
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