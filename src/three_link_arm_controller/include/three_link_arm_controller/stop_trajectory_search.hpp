#pragma once

#include "three_link_arm_controller/stop_trajectory_sampler.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <limits>
#include <optional>
#include <stdexcept>

namespace three_link_arm_controller
{
template<int DOF, typename Model, typename Kinematics>
class StopTrajectorySearch
{
public:
  using Vector = Eigen::Matrix<double, DOF, 1>;
  using Sampler = StopTrajectorySampler<DOF>;
  using State = typename Sampler::State;
  using Clock = std::chrono::steady_clock;

  // 保持原Python搜索参数
  static constexpr int MIN_DURATION_MS = 500;
  static constexpr int MAX_DURATION_MS = 3000;
  static constexpr int DURATION_STEP_MS = 5;
  static constexpr double MIN_SIGMA = 0.005;
  static constexpr double POSITION_LIMIT = 3.14;
  static constexpr double VELOCITY_LIMIT = 2.0;
  static constexpr double ACCELERATION_LIMIT = 1.0;

  // 搜索状态
  enum class Status
  {
    Feasible,
    SearchTimeout,
    NoFeasibleDuration,
    InvalidInput,
    NumericalError
  };

  // 搜索结果
  struct Result
  {
    Status status = Status::NoFeasibleDuration;

    // 只有找到可行轨迹时才包含采样器
    std::optional<Sampler> sampler;
    double duration = 0.0;
    double min_sigma = 0.0;
    Vector peak_tau = Vector::Zero();
    Vector gravity = Vector::Zero();
    Vector gravity_margin = Vector::Zero();
    double search_ms = 0.0;
    bool ok() const
    {
      return
        status == Status::Feasible &&
        sampler.has_value();
    }
  };

  // 复用外部运动学和动力学对象
  StopTrajectorySearch(
    const Model & model,
    const Kinematics & kin,
    double torque_limit = 5.3)
  : model_(model),
    kin_(kin),
    torque_limit_(torque_limit)
  {
    if (
      !std::isfinite(torque_limit_) ||
      torque_limit_ <= 0.0
    ) {
      throw std::invalid_argument( "Invalid stop torque limit");
    }
  }

  // 自适应停止时间搜索
  Result search(
    const Vector & q0,
    const Vector & dq0,
    const Vector & ddq0,
    std::optional<double> budget_ms = 5.0) const
  {
    const auto start = Clock::now();
    Result result;
    // 获取已经消耗的搜索时间
    const auto elapsed_ms = [&]() -> double
    {
      return std::chrono::duration<double, std::milli>(
        Clock::now() - start
      ).count();
    };

    // 检查搜索时间预算
    const auto expired = [&]() -> bool
    {
      return
        budget_ms.has_value() &&
        elapsed_ms() >= budget_ms.value();
    };

    // 统一返回搜索结果
    const auto finish = [&](Status status) -> Result
    {
      result.search_ms = elapsed_ms();
      // 防止已经超时的候选被当作正常结果
      if (
        budget_ms.has_value() &&
        result.search_ms >= budget_ms.value() &&
        (
          status == Status::Feasible ||
          status == Status::NoFeasibleDuration
        )
      ) { status = Status::SearchTimeout; }

      result.status = status;
      // 失败时不得返回有效停止轨迹
      if (status != Status::Feasible) {
        result.sampler.reset();
        result.duration = 0.0;
        result.min_sigma = 0.0;
        result.peak_tau.setZero();
        result.gravity.setZero();
        result.gravity_margin.setZero();
      }
      return result;
    };

    // 1. 检查输入状态
    if (
      !q0.allFinite() ||
      !dq0.allFinite() ||
      !ddq0.allFinite()
    ) {
      return finish(Status::InvalidInput);
    }

    // 允许std::nullopt关闭时间预算
    if (budget_ms.has_value()) {
      if (
        !std::isfinite(budget_ms.value()) ||
        budget_ms.value() <= 0.0
      ) {
        return finish(Status::InvalidInput);
      }
    }

    // 2. 检查初始状态限位
    // 所有候选都共享相同的初始状态
    if (
      q0.cwiseAbs().maxCoeff() > POSITION_LIMIT ||
      dq0.cwiseAbs().maxCoeff() > VELOCITY_LIMIT ||
      ddq0.cwiseAbs().maxCoeff() >
        ACCELERATION_LIMIT + 1e-9
    ) {
      return finish(Status::NoFeasibleDuration);
    }

    if (expired()) { return finish(Status::SearchTimeout);}

    try {
      // 3. 提前检查初始构型的奇异性
      const double sigma0 =
        kin_.min_sigma(q0);

      if (expired()) { return finish(Status::SearchTimeout);}
      if (!std::isfinite(sigma0)) { return finish(Status::NumericalError);}
      if (sigma0 < MIN_SIGMA) {return finish(Status::NoFeasibleDuration);}

      // 4. 初始状态所需逆动力学力矩
      const Vector tau0 =
        model_.calculate_inverse_dynamics( q0, dq0, ddq0);
      if (expired()) { return finish(Status::SearchTimeout);}
      if (!tau0.allFinite()) { return finish(Status::NumericalError);}
      if (
        tau0.cwiseAbs().maxCoeff() >
        torque_limit_
      ) {
        return finish(Status::NoFeasibleDuration);
      }

      // 5. 按停止时间从短到长搜索
      for (
        int ms = MIN_DURATION_MS;
        ms <= MAX_DURATION_MS;
        ms += DURATION_STEP_MS
      ) {
        if (expired()) {
          return finish(Status::SearchTimeout);
        }
        const double T = ms/1000.0;
        // 创建当前候选停止轨迹
        const Sampler sampler( q0, dq0, ddq0, T);

        // 6. 检查完整参考轨迹的运动学限位
        const auto limit_status =
          sampler.validate_limits(
            POSITION_LIMIT,
            VELOCITY_LIMIT,
            ACCELERATION_LIMIT
          );

        if (
          limit_status ==
          Sampler::LimitStatus::NumericalError ||
          limit_status ==
          Sampler::LimitStatus::InvalidLimits
        ) {
          return finish(Status::NumericalError);
        }

        if ( limit_status != Sampler::LimitStatus::Ok
        ) {
          continue;
        }

        // 7. 检查停止位置静态保持能力
        const Vector G =
          model_.calculate_gravity(
            sampler.q_stop());

        if (expired()) { return finish(Status::SearchTimeout);}

        if (!G.allFinite()) { return finish(Status::NumericalError);}

        if ( G.cwiseAbs().maxCoeff() > torque_limit_
        ) {
          continue;
        }

        // 初始状态已完成检查
        double min_sigma = sigma0;
        Vector peak_tau = tau0.cwiseAbs();
        bool feasible = true;

        // 8. 完整1ms参考采样
        // 第0个采样点即初始状态，已经检查
        for (int k = 1; k <= ms; ++k) {
          if (expired()) {
            return finish(Status::SearchTimeout);
          }

          // 最后一个采样点精确对应停止时间
          const double t =
            k == ms ? T : k/1000.0;
          State state;

          if (!sampler.sample(t, state)) { return finish(Status::NumericalError);}

          // 9. 当前采样点奇异性检查
          const double sigma = kin_.min_sigma(state.q);
          if (expired()) { return finish(Status::SearchTimeout);}

          if (!std::isfinite(sigma)) { return finish(Status::NumericalError);}

          min_sigma = std::min( min_sigma, sigma);
          if (sigma < MIN_SIGMA) {
            feasible = false;
            break;
          }

          // 10. 当前采样点逆动力学力矩
          const Vector tau =
            model_.calculate_inverse_dynamics( state.q, state.dq, state.ddq);
          if (expired()) { return finish(Status::SearchTimeout);}
          if (!tau.allFinite()) { return finish(Status::NumericalError);}
          peak_tau = peak_tau.cwiseMax( tau.cwiseAbs());
          if (tau.cwiseAbs().maxCoeff() > torque_limit_) {
            feasible = false;
            break;
          }
        }

        // 当前候选不可行，尝试更长停止时间
        if (!feasible) { continue;}
        // 11. 返回第一个完整可行的停止轨迹
        result.sampler.emplace(sampler);
        result.duration = T;
        result.min_sigma = min_sigma;
        result.peak_tau = peak_tau;
        result.gravity = G;
        result.gravity_margin =
          Vector::Constant(torque_limit_) - G.cwiseAbs();
        return finish(Status::Feasible);
      }
    } catch (const std::exception &) { return finish(Status::NumericalError);}
    // 12. 全部候选均不可行
    return finish(Status::NoFeasibleDuration);
  }

private:
  // 不复制模型，只保存引用
  const Model & model_;
  const Kinematics & kin_;
  double torque_limit_;
};

}  // namespace three_link_arm_controller