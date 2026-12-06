#pragma once
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
namespace three_link_arm_controller
{
// 单周期原生控制器诊断数据
struct NativeDiagnosticSample
{
  using Clock = std::chrono::steady_clock;
  // 固定长度诊断数据
  static constexpr std::size_t FIELD_COUNT = 38;
  std::array<double, FIELD_COUNT> data{};
  // 用于判断诊断消息是否已经过期
  Clock::time_point command_time{};
  // 关联当前Action任务，0表示没有执行任务
  std::uint64_t goal_id = 0;
  // 自适应停止搜索诊断
  double stop_duration = 0.0;
  double stop_search_ms = 0.0;
};


// 单生产者、单消费者环形缓冲区
template<std::size_t Capacity = 256>
class NativeDiagnosticBuffer
{
public:
  static_assert(Capacity >= 2);
  static_assert(
    std::atomic<std::size_t>::is_always_lock_free);
  static_assert(
    std::atomic<std::uint64_t>::is_always_lock_free);
  // 仅允许控制线程调用
  bool push(const NativeDiagnosticSample & sample)
  {
    const auto write = write_.load(std::memory_order_relaxed);
    const auto next = (write + 1) % Capacity;
    // 缓冲区已满，不等待消费者
    if (
      next ==
      read_.load(std::memory_order_acquire)
    ) {
      dropped_.fetch_add( 1, std::memory_order_relaxed);
      return false;
    }

    buffer_[write] = sample;
    // 数据写入完成后发布新索引
    write_.store( next, std::memory_order_release);
    return true;
  }

  // 仅允许非实时诊断线程调用
  bool pop(NativeDiagnosticSample & sample)
  {
    const auto read = read_.load(std::memory_order_relaxed);
    // 缓冲区为空
    if (
      read == write_.load(std::memory_order_acquire)
    ) {
      return false;
    }
    sample = buffer_[read];
    // 读取完成后释放当前位置
    read_.store(
      (read + 1) % Capacity,
      std::memory_order_release
    );
    return true;
  }

  std::uint64_t dropped() const
  {
    return dropped_.load( std::memory_order_relaxed);
  }

private:
  std::array<
    NativeDiagnosticSample,
    Capacity
  > buffer_{};

  std::atomic<std::size_t> write_{0};
  std::atomic<std::size_t> read_{0};
  std::atomic<std::uint64_t> dropped_{0};
};

}  // namespace three_link_arm_controller