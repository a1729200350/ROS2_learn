#include "three_link_arm_controller/stop_trajectory_search.hpp"
#include "three_link_arm_controller/dynamics_model.hpp"
#include "three_link_arm_controller/operational_space_kinematics.hpp"
#include <iomanip>
#include <iostream>
#include <limits>
using namespace three_link_arm_controller;
// 当前使用三自由度机械臂
using Search = StopTrajectorySearch<
  3,
  DynamicsModel,
  OperationalSpaceKinematics
>;

template<typename Vector>
bool read_vector(Vector & value)
{
  for (Eigen::Index i = 0; i < value.size(); ++i) {
    if (!(std::cin >> value(i))) { return false;}
  }
  return true;
}

template<typename Vector>
void print_vector(const Vector & value)
{
  for (Eigen::Index i = 0; i < value.size(); ++i) {
    std::cout << value(i) << ' ';
  }
}

// 将搜索状态转换为输出字符串
const char * status_name(Search::Status status)
{
  switch (status) {
    case Search::Status::Feasible:
      return "FEASIBLE";
    case Search::Status::SearchTimeout:
      return "SEARCH_TIMEOUT";
    case Search::Status::NoFeasibleDuration:
      return "NO_FEASIBLE_DURATION";
    case Search::Status::InvalidInput:
      return "INVALID_INPUT";
    default:
      return "NUMERICAL_ERROR";
  }
}

int main()
{
  double gravity;
  double budget;
  Eigen::Vector3d q0, dq0, ddq0;
  // 读取重力、时间预算和初始状态
  if (
    !(std::cin >> gravity >> budget) ||
    !read_vector(q0) ||
    !read_vector(dq0) ||
    !read_vector(ddq0)
  ) {
    return 1;
  }

  const DynamicsModel model(gravity);
  const OperationalSpaceKinematics kin;
  const Search searcher(model, kin, 5.3);
  // 测试入口约定budget=0表示关闭时间预算
  const auto result = searcher.search(
    q0,
    dq0,
    ddq0,
    budget == 0.0
      ? std::nullopt
      : std::optional<double>(budget)
  );

  std::cout << std::setprecision(
    std::numeric_limits<double>::max_digits10);
  // 首先输出搜索状态和实际耗时
  std::cout
    << status_name(result.status)
    << ' '
    << result.search_ms
    << ' ';
  // 只有成功时才输出有效轨迹数据
  if (result.ok()) {
    std::cout
      << result.duration
      << ' '
      << result.min_sigma
      << ' ';
    print_vector(result.peak_tau);
    print_vector(result.gravity);
    print_vector(result.gravity_margin);
    print_vector(result.sampler->q_stop());
  }
  std::cout << '\n';
  return 0;
}