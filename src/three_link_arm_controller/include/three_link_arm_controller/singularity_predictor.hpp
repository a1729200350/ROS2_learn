#pragma once
#include <Eigen/Core>
#include <array>
#include <cmath>
#include <cstddef>
#include <exception>
#include <limits>
#include <optional>
#include <stdexcept>

namespace three_link_arm_controller
{
// EXECUTING阶段的奇异值趋势预测
template<std::size_t Capacity = 256>
class SingularityTrendPredictor
{
public:
  static_assert( Capacity >= 2,"Invalid history capacity");
  struct Result
  {
    bool valid = false;
    // 历史不足或未接近奇异区域时为空
    std::optional<double> eta;
  };
  static constexpr double WINDOW = 0.1;
  static constexpr double RESERVE = 0.02;
  explicit SingularityTrendPredictor( double min_sigma = 0.005)
  : min_sigma_(min_sigma)
  {
    if (
      !std::isfinite(min_sigma_) ||
      min_sigma_ <= 0.0
    ) {
      throw std::invalid_argument( "Invalid singularity threshold");
    }
  }

  // 新轨迹开始时清空历史记录
  void reset()
  {
    head_ = 0;
    count_ = 0;
  }

  // 更新当前时刻的奇异值
  Result update(double elapsed, double sigma)
  {
    Result result;
    if (
      !std::isfinite(elapsed) ||
      !std::isfinite(sigma) ||
      elapsed < 0.0 ||
      sigma < 0.0
    ) {
      return result;
    }
    // 时间必须单调递增
    if ( count_ > 0 && elapsed <= at(count_ - 1).time
    ) {
      return result;
    }

    const double target =
      elapsed - WINDOW;
    // 保留窗口边界之前最近的样本
    while (
      count_ >= 2 &&
      at(1).time <= target + 1e-9
    ) {
      head_ = (head_ + 1) % Capacity;
      --count_;
    }

    // 防止覆盖仍然有效的历史记录
    if (count_ == Capacity) { return result;}

    // 记录当前样本
    const std::size_t index =(head_ + count_) % Capacity;
    history_[index] = {elapsed, sigma};
    ++count_;
    result.valid = true;
    const auto & old = at(0);
    const double dt = elapsed - old.time;
    // 历史窗口不足100ms
    if (dt < WINDOW - 1e-9) {
     return result;
    }
    // 奇异值下降速度
    const double closing_rate = (old.sigma - sigma)/dt;
    // 未向奇异区域接近
    if (closing_rate <= 0.0) {
      return result;
    }

    const double eta = (sigma - min_sigma_)/closing_rate;

    if (!std::isfinite(eta)) {
      result.valid = false;
      return result;
    }
    result.eta = eta;
    return result;
  }

  // 判断是否满足主动制动触发条件
  static bool should_brake( const Result & result, double stop_duration = 0.5)
  {
    if (
      !result.valid ||
      !result.eta.has_value() ||
      !std::isfinite(stop_duration) ||
      stop_duration <= 0.0
    ) {
      return false;
    }
    const double eta = result.eta.value();
    return
      eta >= 0.0 &&
      eta <= stop_duration + RESERVE;
  }
private:
  struct Sample
  {
    double time;
    double sigma;
  };

  const Sample & at( std::size_t index) const
  {
    return history_[ (head_ + index) % Capacity];
  }

  // 固定容量环形缓冲区
  std::array<Sample, Capacity> history_{};
  std::size_t head_ = 0;
  std::size_t count_ = 0;
  double min_sigma_;
};


// STOPPING阶段的短时奇异性预测
template<int DOF, typename Kinematics>
class StoppingSingularityGuard
{
public:
  static_assert(DOF > 0, "Invalid DOF");
  using Vector =
    Eigen::Matrix<double, DOF, 1>;
  static constexpr int PREDICTION_MS = 30;
  struct Result
  {
    bool valid = false;
    double min_sigma =
      std::numeric_limits<double>::infinity();
    // 第一次触及奇异保护线的预测时间
    std::optional<double> hit_time;
    bool emergency_required() const
    {
      return valid && hit_time.has_value();
    }
  };

  explicit StoppingSingularityGuard( const Kinematics & kin, double min_sigma = 0.005)
  : kin_(kin),
    min_sigma_(min_sigma)
  {
    if (
      !std::isfinite(min_sigma_) || min_sigma_ <= 0.0
    ) {
      throw std::invalid_argument( "Invalid singularity threshold");
    }
  }

  Result predict( const Vector & q, const Vector & dq) const
  {
    Result result;
    if (
      !q.allFinite() || !dq.allFinite()
    ) {
      return result;
    }

    try {
      // 预测未来0~30ms
      for (
        int ms = 0;
        ms <= PREDICTION_MS;
        ++ms
      ) {
        const double t = ms*0.001;
        const Vector q_pred =
          q + t*dq;
        if (!q_pred.allFinite()) {  return Result{}; }
        const double sigma = kin_.min_sigma(q_pred);

        if ( !std::isfinite(sigma) || sigma < 0.0
        ) {
          return Result{};
        }
        // 记录整个预测区间最小奇异值
        if (sigma < result.min_sigma) {
          result.min_sigma = sigma;
        }
        // 记录首次触及保护线的时刻
        if ( sigma <= min_sigma_ && !result.hit_time.has_value()
        ) {
          result.hit_time = t;
        }
      }
      result.valid = true;
    } catch (const std::exception &) {
      return Result{};
    }
    return result;
  }
private:
  const Kinematics & kin_;
  double min_sigma_;
};

}  // namespace three_link_arm_controller