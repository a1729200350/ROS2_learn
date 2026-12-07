#pragma once
#include "three_link_arm_controller/osc_control_core.hpp"
#include <controller_interface/controller_interface.hpp>
#include "three_link_arm_controller/trajectory_sampler.hpp"
#include "three_link_arm_controller/native_diagnostics.hpp"
#include <std_msgs/msg/float64_multi_array.hpp>
#include "three_link_arm_controller/trajectory_goal.hpp"
#include "three_link_arm_controller/stop_trajectory_search.hpp"
#include "three_link_arm_controller/singularity_predictor.hpp"
#include "three_link_arm_controller/joint_emergency_brake.hpp"
#include <rclcpp_action/rclcpp_action.hpp>
#include <optional>
#include <atomic>
#include <array>
#include <memory>
#include <string>
#include <chrono>
#include <cstdint>

namespace three_link_arm_controller
{
class OSCController
  : public controller_interface::ControllerInterface
{
public:
  using CallbackReturn = controller_interface::CallbackReturn;
  using ReturnType = controller_interface::return_type;
  using Vector3 = Eigen::Vector3d;
  using DebugMsg = std_msgs::msg::Float64MultiArray;
  using Clock = std::chrono::steady_clock;
  using Action = TrajectoryGoal::Action;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
  using Prepared = TrajectoryGoal::Prepared;
  using Sampler = TrajectoryGoal::Sampler;
  using StopSearch = StopTrajectorySearch< 3, DynamicsModel, OperationalSpaceKinematics>;
  using StopSampler = StopSearch::Sampler;
  // 控制器初始化
  CallbackReturn on_init() override;
  // 声明需要使用的命令接口
  controller_interface::InterfaceConfiguration
  command_interface_configuration() const override;
  // 声明需要使用的状态接口
  controller_interface::InterfaceConfiguration
  state_interface_configuration() const override;
  // 配置控制器
  CallbackReturn on_configure( const rclcpp_lifecycle::State & previous_state) override;
  // 激活控制器
  CallbackReturn on_activate( const rclcpp_lifecycle::State & previous_state ) override;

  // 停用控制器
  CallbackReturn on_deactivate( const rclcpp_lifecycle::State & previous_state ) override;
  // 同步实时控制入口
  ReturnType update( const rclcpp::Time & time, const rclcpp::Duration & period ) override;
private:
  // 当前三连杆机械臂的关节名称及顺序
  const std::array<std::string, 3> joints_{
    "joint1",
    "joint2",
    "joint3"
  };
  // 状态接口和命令接口的索引映射
  std::array<std::size_t, 3> position_index_{};
  std::array<std::size_t, 3> velocity_index_{};
  std::array<std::size_t, 3> effort_index_{};
  // 已经通过数值回归的OSC核心
  std::unique_ptr<OSCControlCore> core_;
  // 静态保持参考位置
  Vector3 q_hold_ = Vector3::Zero();
  // 当前是否已经激活
  bool active_ = false;
  // Action任务执行状态
  enum class ActionPhase
  {
    Idle,
    Preparing,
    Pending,
    Running,
    Settling,
    Succeeded,
    StartMismatch,
    PathViolation,
    GoalTimeout,
    Fault,
    CancelRequested,
    Stopping,
    Canceled,
    StopFailed,
    PreemptRequested,
    Preempted,
    SingularityStop,
    Emergency,
    EmergencyStopped,
    EmergencyFailed
  };
  std::atomic<ActionPhase> action_phase_{ ActionPhase::Idle };
  // 奇数表示当前控制器允许执行任务
  // 偶数表示控制器已经停用
  std::atomic<std::uint64_t> action_epoch_{0};
  // 非实时线程创建和释放轨迹对象
  // 控制线程只读取
  std::unique_ptr<const Prepared> prepared_goal_;
  // Action任务句柄，仅非实时线程使用
  std::shared_ptr<GoalHandle> goal_handle_;
  // 等待接管的新任务
  // 以下成员仅由非实时Action及诊断回调访问
  std::unique_ptr<const Prepared> waiting_goal_;
  std::shared_ptr<GoalHandle> waiting_handle_;
  // 等待任务所属的控制器激活批次
  std::uint64_t waiting_epoch_ = 0;
  // 任务所属的控制器激活批次
  std::uint64_t goal_epoch_ = 0;
  // 内部任务编号
  std::uint64_t next_goal_id_ = 0;
  std::uint64_t goal_id_ = 0;
  // 实际轨迹执行时间
  double trajectory_elapsed_ = 0.0;
  // 自适应停止使用的独立数学对象
  DynamicsModel stop_model_{9.8};
  OperationalSpaceKinematics stop_kin_;
  StopSearch stop_search_{ stop_model_, stop_kin_, 5.3};
  // 当前停止轨迹
  std::optional<StopSampler> stop_sampler_;
  // 停止轨迹执行时间
  double stop_elapsed_ = 0.0;
  // 自适应停止搜索耗时
  double stop_search_ms_ = 0.0;
  // 当前停止是否由新任务抢占引起
  // 停止轨迹完成后应返回的Action状态
  ActionPhase stop_outcome_ = ActionPhase::Canceled;
  // 停止控制参数
  static constexpr double STOP_SEARCH_BUDGET_MS = 2.0;
  static constexpr double STOP_POSITION_TOL = 0.02;
  static constexpr double STOP_VELOCITY_TOL = 0.02;
  static constexpr double STOP_TIME_TOL = 1.0;
  // 奇异性趋势预测
  SingularityTrendPredictor<256> braking_predictor_{0.005};
  // STOPPING阶段短时奇异性保护
  StoppingSingularityGuard< 3, OperationalSpaceKinematics > stopping_guard_{stop_kin_, 0.005};

  // 独立关节空间应急制动
  JointEmergencyBrake<3, DynamicsModel> emergency_brake_{ stop_model_, Vector3::Constant(5.3),  10.0 };
  // 独立保护状态
  enum class ProtectionState
  {
    Normal = 0,
    EmergencyBraking = 8,
    EmergencyHold = 9,
    EmergencyFailed = 10,
    Fault = 11
  };
  std::atomic<ProtectionState> protection_state_{
   ProtectionState::Normal
  };

  // 保护触发原因
  enum class ProtectionReason
  {
    None = 0,
    ActualSingularity = 1,
    TrendInvalid = 2,
    StopSearchFailed = 3,
    StoppingSingularity = 4,
    StopExecutionFailed = 5,
    OSCFailure = 6,
    InvalidReference = 7,
    InterfaceOrState = 8,
    BrakeFailure = 9,
    ControllerInactive = 10,
    InvalidPeriod = 11,
    StateReadFailed = 12,
    ActualPositionLimit = 13,
    ActualVelocityLimit = 14,
    TorqueWriteFailed = 15,
    GoalStateInvalid = 16
  };

  std::atomic<ProtectionReason> protection_reason_{
    ProtectionReason::None
  };

  // 应急制动开始时刻
  double emergency_start_time_ = 0.0;
  // 持续低速确认的起始时刻
  std::optional<double> emergency_low_speed_since_;
  // 应急停止位置监测锚点
  std::optional<Vector3> emergency_anchor_;
  // 应急制动参数
  static constexpr double EMERGENCY_HOLD_DURATION = 2.0;
  static constexpr double EMERGENCY_TIMEOUT = 3.0;
  // 仅非实时诊断线程使用
  ProtectionState last_reported_protection_ = ProtectionState::Normal;
  // 已经输出停止搜索日志的任务编号
  // 仅非实时诊断线程使用
  std::uint64_t last_stop_logged_goal_id_ = 0;
  // Action服务器
  rclcpp_action::Server<Action>::SharedPtr
    action_server_;
  // 初始化Action服务器
  void init_action();
  // 将等待任务交给控制线程
  void dispatch_waiting_goal();
  // 结束尚未接管的等待任务
  void discard_waiting_goal( const char * reason);
  // 禁止接收任务并终止正在执行的任务
  void disable_action(
    ActionPhase terminal = ActionPhase::Fault);
  // 发布反馈及处理任务结束
  void publish_action_status(
    const NativeDiagnosticSample * sample);
  // 原生控制器诊断缓冲区
  NativeDiagnosticBuffer<256> diagnostic_buffer_;
  // 是否允许发布正常控制心跳
  std::atomic<bool> diagnostic_active_{false};
  // 控制周期序号
  std::uint64_t diagnostic_sequence_ = 0;
  // 上一次进入update的墙钟时间
  Clock::time_point last_update_wall_{};
  bool has_last_update_ = false;
  // 上一个控制周期是否为零
  // 仅由控制线程及激活流程访问
  bool last_period_was_zero_{false};
  // 累计出现的零周期次数
  std::atomic<std::uint64_t> zero_period_count_{0};
  // 触发周期故障时的原始纳秒值
  std::atomic<std::int64_t> invalid_period_ns_{0};
  // 非实时线程使用，避免重复输出零周期日志
  bool zero_period_reported_ = false;
  // 非实时诊断发布器
  rclcpp::Publisher<DebugMsg>::SharedPtr
    native_debug_pub_;
  rclcpp::Publisher<DebugMsg>::SharedPtr
    torque_debug_pub_;
  // 非实时诊断定时器
  rclcpp::TimerBase::SharedPtr
    diagnostic_timer_;
  // 初始化诊断模块
  void init_diagnostics();
  // 从缓冲区读取并发布诊断
  void publish_diagnostics();
  // 根据接口名称建立索引映射
  bool bind_interfaces();
  // 直接读取关节状态接口
  bool read_state( Vector3 & q, Vector3 & dq) const;
  // 直接写入力矩命令接口
  bool write_torque( const Vector3 & torque);
  // 仅用于当前Gazebo测试的输出清理
  bool clear_commands();
  // 不具备可靠制动条件时的最终故障处理
  ReturnType hard_fault(
    ProtectionReason reason = ProtectionReason::InterfaceOrState);
  // 进入应急制动并锁定新任务
  void enter_emergency(
    const rclcpp::Time & time,
    ProtectionReason reason);
  // 执行独立关节空间应急控制
  ReturnType emergency_control_step(
    const rclcpp::Time & time,
    double dt,
    double wall_gap_ms,
    const Clock::time_point & update_begin,
    const Vector3 & q,
    const Vector3 & dq);
  // 非实时保护状态日志
  void report_protection_state();
};

}  // namespace three_link_arm_controller