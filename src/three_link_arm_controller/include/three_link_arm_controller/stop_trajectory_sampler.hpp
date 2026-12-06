#pragma once
#include "three_link_arm_controller/trajectory_sampler.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace three_link_arm_controller
{
template<int DOF>
class StopTrajectorySampler
{
public:
  static_assert(DOF > 0, "Invalid DOF");
  using Vector = Eigen::Matrix<double, DOF, 1>;
  // 复用普通轨迹插值器的状态类型
  using State = typename TrajectorySampler<DOF>::State;
  // 限位检查结果
  enum class LimitStatus
  {
    Ok,
    Position,
    Velocity,
    Acceleration,
    InvalidLimits,
    NumericalError
  };

  // 初始化停止轨迹
  StopTrajectorySampler(
    const Vector & q0,
    const Vector & dq0,
    const Vector & ddq0,
    double duration = 0.5)
  : q0_(q0),
    dq0_(dq0),
    ddq0_(ddq0),
    duration_(duration)
  {
    if (
      !q0_.allFinite() ||
      !dq0_.allFinite() ||
      !ddq0_.allFinite() ||
      !std::isfinite(duration_) ||
      duration_ <= 0.0
    ) {
      throw std::invalid_argument(
        "Invalid stop trajectory input");
    }

    const double T = duration_;
    const double T2 = T*T;
    if (!std::isfinite(T2) || T2 <= 0.0) {
      throw std::invalid_argument(
        "Invalid stop duration");
    }

    // 计算最终停止位置
    q_stop_ =
      q0_ +
      T*dq0_/2.0 +
      T2*ddq0_/12.0;
    if (!q_stop_.allFinite()) {
      throw std::invalid_argument(
        "Invalid stop position");
    }
  }

  // 获取停止时间
  double duration() const
  {
    return duration_;
  }

  // 获取最终停止位置
  const Vector & q_stop() const
  {
    return q_stop_;
  }

  // 检查整个停止轨迹的参考状态限位
  LimitStatus validate_limits(
    double position_limit = 3.14,
    double velocity_limit = 2.0,
    double acceleration_limit = 1.0) const
  {
    // 检查限位参数
    if (
      !std::isfinite(position_limit) ||
      !std::isfinite(velocity_limit) ||
      !std::isfinite(acceleration_limit) ||
      position_limit <= 0.0 ||
      velocity_limit <= 0.0 ||
      acceleration_limit <= 0.0
    ) {
      return LimitStatus::InvalidLimits;
    }

    const double T = duration_;
    // 位置与速度Bernstein控制点
    const Vector q1 =
      q0_ + T*dq0_/4.0;
    const Vector v1 =
      dq0_ + T*ddq0_/3.0;

    if (
      !q1.allFinite() ||
      !v1.allFinite()
    ) {
      return LimitStatus::NumericalError;
    }

    // 1. 位置限位检查
    if (
      q0_.cwiseAbs().maxCoeff() > position_limit ||
      q1.cwiseAbs().maxCoeff() > position_limit ||
      q_stop_.cwiseAbs().maxCoeff() > position_limit
    ) {
      return LimitStatus::Position;
    }

    // 2. 速度限位检查
    if (
      dq0_.cwiseAbs().maxCoeff() > velocity_limit ||
      v1.cwiseAbs().maxCoeff() > velocity_limit
    ) {
      return LimitStatus::Velocity;
    }

    // 3. 加速度解析极值检查
    // ddq(s) = a*s^2 + b*s + c
    const Vector a =
      6.0*dq0_/T + 3.0*ddq0_;
    const Vector b =
      -6.0*dq0_/T - 4.0*ddq0_;
    const Vector c = ddq0_;

    if (
      !a.allFinite() ||
      !b.allFinite() ||
      !c.allFinite()
    ) {
      return LimitStatus::NumericalError;
    }

    for (int i = 0; i < DOF; ++i) {
      // 检查区间端点
      double max_abs = std::max(
        std::abs(c(i)),
        std::abs(a(i) + b(i) + c(i))
      );
      // 检查区间内部极值点
      if (std::abs(a(i)) > 1e-12) {
        const double s_peak =
          -b(i)/(2.0*a(i));
        if (s_peak > 0.0 && s_peak < 1.0) {
          const double peak =
            a(i)*s_peak*s_peak +
            b(i)*s_peak +
            c(i);
          if (!std::isfinite(peak)) {
            return LimitStatus::NumericalError;
          }
          max_abs = std::max(
            max_abs,
            std::abs(peak)
          );
        }
      }

      if (!std::isfinite(max_abs)) {
        return LimitStatus::NumericalError;
      }
      // 保留原Python的加速度容差
      if (max_abs > acceleration_limit + 1e-9) {
        return LimitStatus::Acceleration;
      }
    }

    return LimitStatus::Ok;
  }

  // 根据实际时间采样停止轨迹
  bool sample( double t, State & output) const
  {
    if (!std::isfinite(t)) {
      return false;
    }

    // 保留Python的时间截断行为
    if (t <= 0.0) {
      output.q = q0_;
      output.dq = dq0_;
      output.ddq = ddq0_;
      return true;
    }

    // 到达停止时间后保持最终参考状态
    if (t >= duration_) {
      output.q = q_stop_;
      output.dq.setZero();
      output.ddq.setZero();
      return true;
    }

    const double T = duration_;
    const double s = t/T;
    return evaluate_stop_polynomial( q0_, dq0_, ddq0_, T, s, output);
  }

  // 公共停止多项式
  // 供停止采样器及后续搜索模块共同调用
  static bool evaluate_stop_polynomial(
    const Vector & q0,
    const Vector & dq0,
    const Vector & ddq0,
    double T,
    double s,
    State & output)
  {
    if (
      !std::isfinite(T) ||
      T <= 0.0 ||
      !std::isfinite(s) ||
      s < 0.0 ||
      s > 1.0
    ) {
      return false;
    }
    const double s2 = s*s;
    const double s3 = s2*s;
    const double s4 = s3*s;
    State result;

    // 位置参考
    result.q = q0 + T*dq0*(s - s3 + 0.5*s4) + T*T*ddq0*( 0.5*s2 - 2.0*s3/3.0 +  0.25*s4);

    // 速度参考
    result.dq =
      dq0*(1.0 - 3.0*s2 + 2.0*s3) +
      T*ddq0*(s - 2.0*s2 + s3);

    // 加速度参考
    result.ddq =
      dq0/T*(-6.0*s + 6.0*s2) +
      ddq0*(1.0 - 4.0*s + 3.0*s2);

    if (
      !result.q.allFinite() ||
      !result.dq.allFinite() ||
      !result.ddq.allFinite()
    ) {
      return false;
    }
    output = result;
    return true;
  }

private:
  Vector q0_;
  Vector dq0_;
  Vector ddq0_;
  double duration_;
  Vector q_stop_;
};

}  // namespace three_link_arm_controller