#pragma once
#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace three_link_arm_controller
{
template<int DOF>
class TrajectorySampler
{
public:
  static_assert(DOF > 0, "Invalid DOF");
  using Vector = Eigen::Matrix<double, DOF, 1>;
  // 轨迹参考状态
  struct State
  {
    Vector q = Vector::Zero();
    Vector dq = Vector::Zero();
    Vector ddq = Vector::Zero();
  };

  // 包含时间信息的轨迹点
  struct Point
  {
    double t = 0.0;
    State state;
  };

  // 初始化阶段预计算所有区间的插值系数
  explicit TrajectorySampler(
    const std::vector<Point> & points)
  {
    if (points.size() < 2) {
      throw std::invalid_argument(
        "Insufficient trajectory points");
    }
    if (points.front().t != 0.0) {
      throw std::invalid_argument(
        "Trajectory must start at zero");
    }
    // 检查轨迹点数值及时间顺序
    for (std::size_t i = 0; i < points.size(); ++i) {
      const auto & p = points[i];
      if (
        !std::isfinite(p.t) ||
        !p.state.q.allFinite() ||
        !p.state.dq.allFinite() ||
        !p.state.ddq.allFinite()
      ) {
        throw std::invalid_argument( "Invalid trajectory point");
      }

      if (i > 0 && p.t <= points[i - 1].t) {
        throw std::invalid_argument( "Invalid trajectory time");
      }
    }

    // 提前分配全部区间存储空间
    segments_.resize(points.size() - 1);
    for (std::size_t k = 0; k < segments_.size(); ++k) {
      const auto & start = points[k];
      const auto & end = points[k + 1];
      auto & seg = segments_[k];
      seg.t0 = start.t;
      seg.t1 = end.t;
      seg.h = seg.t1 - seg.t0;
      const double h = seg.h;
      const double h2 = h*h;

      if (!std::isfinite(h2) || h2 <= 0.0) {
        throw std::invalid_argument("Invalid segment duration");
      }

      const Vector & q0 = start.state.q;
      const Vector & q1 = end.state.q;
      const Vector & v0 = start.state.dq;
      const Vector & v1 = end.state.dq;
      const Vector & acc0 = start.state.ddq;
      const Vector & acc1 = end.state.ddq;
      const Vector delta = q1 - q0;
      auto & a = seg.coefficients;

      // 五次Hermite插值系数
      a[0] = q0;
      a[1] = h*v0;
      a[2] = 0.5*h2*acc0;
      a[3] =
        10.0*delta
        - 6.0*h*v0
        - 4.0*h*v1
        - 1.5*h2*acc0
        + 0.5*h2*acc1;

      a[4] =
        -15.0*delta
        + 8.0*h*v0
        + 7.0*h*v1
        + 1.5*h2*acc0
        - h2*acc1;

      a[5] =
        6.0*delta
        - 3.0*h*(v0 + v1)
        - 0.5*h2*acc0
        + 0.5*h2*acc1;

      // 检查预计算结果
      for (const auto & coefficient : a) {
        if (!coefficient.allFinite()) {
          throw std::invalid_argument(
            "Invalid trajectory coefficients");
        }
      }
    }
  }

  // 获取轨迹总时长
  double duration() const
  {
    return segments_.back().t1;
  }

  // 获取轨迹区间数量
  std::size_t segment_count() const
  {
    return segments_.size();
  }

  // 在线轨迹采样
  bool sample(
    double t,
    State & output) const
  {
    // 非法采样时间直接返回失败
    if (
      !std::isfinite(t) ||
      t < 0.0 ||
      t > duration()
    ) {
      return false;
    }

    // 二分查找当前轨迹区间
    auto it = std::upper_bound(
      segments_.begin(),
      segments_.end(),
      t,
      [](double value, const Segment & seg) { return value < seg.t1;}
    );

    // 最后一个轨迹点使用最后一个区间
    if (it == segments_.end()) {
      --it;
    }

    const auto & seg = *it;
    const double h = seg.h;
    const double s = (t - seg.t0)/h;
    const auto & a = seg.coefficients;

    State result;

    // Horner方法计算关节位置
    result.q =
      (((((a[5]*s + a[4])*s + a[3])*s
      + a[2])*s + a[1])*s + a[0]);

    // 对时间求一阶导数
    result.dq =
      ((((5.0*a[5]*s + 4.0*a[4])*s
      + 3.0*a[3])*s + 2.0*a[2])*s
      + a[1])/h;

    // 对时间求二阶导数
    result.ddq =
      (((20.0*a[5]*s + 12.0*a[4])*s
      + 6.0*a[3])*s + 2.0*a[2])/(h*h);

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
  struct Segment
  {
    double t0;
    double t1;
    double h;
    std::array<Vector, 6> coefficients;
  };

  std::vector<Segment> segments_;
};

}  // namespace three_link_arm_controller