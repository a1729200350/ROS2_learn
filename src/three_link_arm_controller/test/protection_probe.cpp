#include "three_link_arm_controller/joint_emergency_brake.hpp"
#include "three_link_arm_controller/singularity_predictor.hpp"
#include "three_link_arm_controller/dynamics_model.hpp"
#include "three_link_arm_controller/operational_space_kinematics.hpp"
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
using namespace three_link_arm_controller;
using Brake = JointEmergencyBrake<3, DynamicsModel>;
using Guard = StoppingSingularityGuard<  3, OperationalSpaceKinematics>;
using Trend = SingularityTrendPredictor<256>;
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

template<typename Vector>
void print_vector(const Vector & value)
{
  for (Eigen::Index i = 0; i < value.size(); ++i) {
    std::cout << value(i) << ' ';
  }
}

int main()
{
  std::cout << std::setprecision( std::numeric_limits<double>::max_digits10);
  const DynamicsModel model(9.8);
  const OperationalSpaceKinematics kin;
  const Brake brake(model);
  const Guard guard(kin);
  Trend trend;
  std::string mode;

  // 允许同一进程连续执行多次计算
  while (std::cin >> mode) {
    if (mode == "BRAKE") {
      Eigen::Vector3d q, dq;
      if (
        !read_vector(q) ||
        !read_vector(dq)
      ) {
        return 1;
      }
      const auto r = brake.calculate(q, dq);
      if (!r.valid) {
        std::cout << "REJECTED\n";
        continue;
      }
      std::cout << "OK ";
      print_vector(r.raw);
      print_vector(r.torque);
      print_vector(r.ddq_c);
      print_vector(r.gravity);
      print_vector(r.gravity_margin);
      std::cout
        << r.hold_feasible << ' '
        << r.saturated << '\n';

    } else if (mode == "GUARD") {
      Eigen::Vector3d q, dq;
      if (
        !read_vector(q) ||
        !read_vector(dq)
      ) {
        return 1;
      }
      const auto r = guard.predict(q, dq);
      if (!r.valid) {
        std::cout << "REJECTED\n";
        continue;
      }
      std::cout
        << "OK "
        << r.min_sigma << ' '
        << r.hit_time.value_or(-1.0) << ' '
        << r.emergency_required() << '\n';

    } else if (mode == "TREND") {
      double t, sigma;
      if (!(std::cin >> t >> sigma)) { return 1;}
      const auto r = trend.update(t, sigma);
      if (!r.valid) {
        std::cout << "REJECTED\n";
        continue;
      }
      std::cout << "OK ";
      if (r.eta.has_value()) {
        std::cout << r.eta.value();
      } else {
        std::cout << "NONE";
      }
      std::cout
        << ' '
        << Trend::should_brake(r)
        << '\n';
    } else if (mode == "RESET") {
      trend.reset();
      std::cout << "OK\n";
    } else {
      return 1;
    }
  }

  return 0;
}