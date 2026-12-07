#include "three_link_arm_controller/osc_controller.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/create_publisher.hpp>
#include <cmath>
#include <exception>
#include <algorithm>
#include <vector>
#include <utility>
namespace three_link_arm_controller
{
// 1. 初始化控制器
OSCController::CallbackReturn
OSCController::on_init()
{
  try {
    // 默认使用严格OSC模式
    auto_declare<std::string>(
      "control_mode", "A_strict");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "OSC initialization failed: %s",
      e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}


// 2. 声明需要占用的力矩命令接口
controller_interface::InterfaceConfiguration
OSCController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & joint : joints_) {
    config.names.push_back( joint + "/effort");
  }
  return config;
}


// 3. 声明需要读取的关节状态接口
controller_interface::InterfaceConfiguration
OSCController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & joint : joints_) {
    config.names.push_back( joint + "/position");
    config.names.push_back( joint + "/velocity");
  }
  return config;
}

// 初始化原生FollowJointTrajectory服务器
void OSCController::init_action()
{
  if (action_server_) {
    return;
  }
  action_server_ =
    rclcpp_action::create_server<Action>(
      get_node()->get_node_base_interface(),
      get_node()->get_node_clock_interface(),
      get_node()->get_node_logging_interface(),
      get_node()->get_node_waitables_interface(),
      "~/follow_joint_trajectory",
      // 1. Goal接收及轨迹预验证
      [this](
        const rclcpp_action::GoalUUID &,
        std::shared_ptr<const Action::Goal> goal)
        -> rclcpp_action::GoalResponse
      {
        const auto epoch = action_epoch_.load();
        if (
          epoch % 2 == 0 || protection_state_.load() != ProtectionState::Normal
        ) {
          return rclcpp_action::GoalResponse::REJECT;
        }

        // 最多允许一个等待任务
        if (waiting_goal_ || waiting_handle_) {
          return rclcpp_action::GoalResponse::REJECT;
        }
        const ActionPhase phase = action_phase_.load();
        // 空闲或正常执行期间允许接收新任务
        if (
          phase != ActionPhase::Idle &&
          phase != ActionPhase::Pending &&
          phase != ActionPhase::Running &&
          phase != ActionPhase::Settling
        ) {
          return rclcpp_action::GoalResponse::REJECT;
        }
        try {
          const DynamicsModel model(9.8);
          const OperationalSpaceKinematics kin;
          auto prepared =
            TrajectoryGoal::prepare( *goal, model, kin, Vector3::Constant(5.3));
          // 当前只支持静止到静止轨迹
          if (
            prepared.start.dq .cwiseAbs().maxCoeff() > 1e-8 ||
            prepared.start.ddq .cwiseAbs().maxCoeff() > 1e-8 ||
            prepared.end.ddq .cwiseAbs().maxCoeff() > 1e-8
          ) {
            throw std::invalid_argument( "Rest-to-rest trajectory required");
          }
          // 检查终点静态保持能力
          const Vector3 G = model.calculate_gravity( prepared.end.q);
          if (
            !G.allFinite() ||
            G.cwiseAbs().maxCoeff() >= 5.3
          ) {
            throw std::invalid_argument( "Final posture cannot be held");
          }
          // 验证期间控制器不能改变激活批次
          if (
            action_epoch_.load() != epoch ||
            protection_state_.load() != ProtectionState::Normal) {
            throw std::runtime_error( "Controller activation changed");
          }

          // 先存入独立等待槽位
          // 不覆盖正在执行的轨迹
          waiting_goal_ =
            std::make_unique<const Prepared>( std::move(prepared));
          waiting_epoch_ = epoch;
          RCLCPP_INFO(
            get_node()->get_logger(),
            "Goal prepared, duration=%.3f s",
            waiting_goal_->sampler.duration());
        } catch (const std::exception & e) {
          waiting_goal_.reset();
          RCLCPP_WARN(
            get_node()->get_logger(),
            "Goal rejected: %s",
            e.what());
          return rclcpp_action::GoalResponse::REJECT;
        }
        return
          rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      // 2. Cancel请求
      [this](const std::shared_ptr<GoalHandle> handle)
        -> rclcpp_action::CancelResponse
      {
        // 等待任务可以独立取消
        if (
          waiting_handle_ &&
          handle->get_goal_id() == waiting_handle_->get_goal_id()
        ) {
          return rclcpp_action::CancelResponse::ACCEPT;
        }
        // 检查是否为当前任务
        if (
          !goal_handle_ ||
          handle->get_goal_id() != goal_handle_->get_goal_id()
        ) {
          return rclcpp_action::CancelResponse::REJECT;
        }
        if (
          action_epoch_.load() != goal_epoch_
        ) {
          return rclcpp_action::CancelResponse::REJECT;
        }
        ActionPhase phase = action_phase_.load();
        while (
          phase == ActionPhase::Pending ||
          phase == ActionPhase::Running ||
          phase == ActionPhase::Settling
        ) {
          if (action_phase_.compare_exchange_strong( phase, ActionPhase::CancelRequested))
          {
            RCLCPP_INFO(
              get_node()->get_logger(),
              "Cancel request accepted");
            return
              rclcpp_action::CancelResponse::ACCEPT;
          }
        }
        return rclcpp_action::CancelResponse::REJECT;
      },

      // 3. Goal接受后的任务交接
      [this](const std::shared_ptr<GoalHandle> handle)
      {
        waiting_handle_ = handle;
        // 没有旧任务时直接接管
        if (!goal_handle_) {
          dispatch_waiting_goal();
          return;
        }
        // 存在旧任务时请求主动停止
        ActionPhase phase = action_phase_.load();
        while (
          phase == ActionPhase::Pending ||
          phase == ActionPhase::Running ||
          phase == ActionPhase::Settling
        ) {
          if (action_phase_.compare_exchange_strong( phase, ActionPhase::PreemptRequested))
          {
            RCLCPP_INFO(
              get_node()->get_logger(),
              "Preempt requested, new goal waiting");
            return;
          }
        }
        // 若旧任务恰好结束，由诊断回调统一回收
        // 不覆盖旧任务已经产生的执行结果
      }
    );
}

// 结束尚未接管的等待任务
void OSCController::discard_waiting_goal(
  const char * reason)
{
  if (waiting_handle_) {
    auto result = std::make_shared<Action::Result>();
    if (waiting_handle_->is_canceling()) {
      result->error_code = Action::Result::SUCCESSFUL;
      result->error_string = "Waiting goal canceled";
      waiting_handle_->canceled(result);
    } else {
      result->error_code = -100;
      result->error_string = reason;
      waiting_handle_->abort(result);
    }
    RCLCPP_INFO(
      get_node()->get_logger(),
      "Waiting goal finished: %s",
      result->error_string.c_str());
  }
  // 只在非实时线程释放轨迹内存
  waiting_handle_.reset();
  waiting_goal_.reset();
  waiting_epoch_ = 0;
}

// 将等待任务正式交给控制线程
void OSCController::dispatch_waiting_goal()
{
  // 旧任务尚未回收时不允许接管
  if (goal_handle_) {
    return;
  }
  if (
    !waiting_handle_ || !waiting_goal_
  ) {

    discard_waiting_goal("Waiting goal unavailable");
    action_phase_.store(ActionPhase::Idle);
    return;
  }

  // 等待期间可能收到独立取消请求
  if (waiting_handle_->is_canceling()) {
    discard_waiting_goal( "Waiting goal canceled");
    action_phase_.store(ActionPhase::Idle);
    return;
  }

  // 防止停用控制器后接管旧任务
  if (
    action_epoch_.load() != waiting_epoch_ ||
    waiting_epoch_ % 2 == 0 ||
    protection_state_.load() != ProtectionState::Normal
  ) {
    discard_waiting_goal( "Controller activation changed");
    action_phase_.store(ActionPhase::Idle);
    return;
  }

  // 此阶段控制线程只能执行保持
  action_phase_.store(ActionPhase::Preparing);
  // 转移等待任务的所有权
  prepared_goal_ = std::move(waiting_goal_);
  goal_handle_ = std::move(waiting_handle_);
  goal_epoch_ = waiting_epoch_;
  goal_id_ = ++next_goal_id_;
  waiting_epoch_ = 0;
  // 数据准备完成后，再发布任务就绪状态
  action_phase_.store(ActionPhase::Pending);
  RCLCPP_INFO(
    get_node()->get_logger(),
    "Goal dispatched, id=%llu",
    static_cast<unsigned long long>(goal_id_));
}

// 禁止接收任务，并标记未完成的任务
void OSCController::disable_action( ActionPhase terminal)
{
  const auto epoch = action_epoch_.load();
  // 将当前激活批次标记为失效
  if (epoch % 2 != 0) {
    action_epoch_.fetch_add(1);
  }
  ActionPhase phase = action_phase_.load();
  while (
    phase == ActionPhase::Pending ||
    phase == ActionPhase::Running ||
    phase == ActionPhase::Settling||
    phase == ActionPhase::CancelRequested ||
    phase == ActionPhase::PreemptRequested ||
    phase == ActionPhase::Stopping ||
    phase == ActionPhase::Emergency

  ) {
    if (action_phase_.compare_exchange_strong( phase, terminal))
    {
      break;
    }
  }
}

// 仅在非实时诊断线程中调用
void OSCController::publish_action_status( const NativeDiagnosticSample * sample)
{

  // 进入独立保护状态后禁止等待任务接管
  if (
    protection_state_.load() != ProtectionState::Normal && waiting_handle_
  ) {
    discard_waiting_goal( "Controller protection locked");
  }

  // 独立处理等待任务的取消
  if (
    waiting_handle_ &&
    waiting_handle_->is_canceling()
  ) {
    discard_waiting_goal( "Waiting goal canceled");
  }

  if (!goal_handle_) {
    return;
  }
  ActionPhase phase =action_phase_.load();
  // 处理任务交接期间发生的控制器停用
  if (
    phase == ActionPhase::Pending &&
    action_epoch_.load() != goal_epoch_
  ) {
    action_phase_.compare_exchange_strong( phase,ActionPhase::Fault);
    phase = action_phase_.load();
  }

  // 1. 发布当前任务的反馈
  if (
    sample != nullptr &&
    sample->goal_id == goal_id_ &&
    goal_handle_->is_executing() &&
    (
      phase == ActionPhase::Running ||
      phase == ActionPhase::Settling
    )
  ) {
    const auto & data = sample->data;
    auto feedback = std::make_shared<Action::Feedback>();
    feedback->header.stamp =
      rclcpp::Time(
        static_cast<std::int64_t>(
          std::llround(data[0]*1e9)),
        RCL_ROS_TIME
      );
    // 统一使用动力学模型的关节顺序
    feedback->joint_names.assign(
      TrajectoryGoal::JOINT_NAMES.begin(),
      TrajectoryGoal::JOINT_NAMES.end()
    );
    // 实际关节反馈
    feedback->actual.positions.assign(
      data.begin() + 12,
      data.begin() + 15
    );
    feedback->actual.velocities.assign(
      data.begin() + 15,
      data.begin() + 18
    );
    // 参考轨迹状态
    feedback->desired.positions.assign(
      data.begin() + 18,
      data.begin() + 21
    );
    feedback->desired.velocities.assign(
      data.begin() + 21,
      data.begin() + 24
    );
    feedback->desired.accelerations.assign(
      data.begin() + 24,
      data.begin() + 27
    );
    // 参考状态减去实际状态
    for (int i = 0; i < 3; ++i) {
      feedback->error.positions.push_back( data[18 + i] - data[12 + i]);
      feedback->error.velocities.push_back( data[21 + i] - data[15 + i]);
    }
    feedback->actual.time_from_start =
      rclcpp::Duration::from_seconds( data[3]);
    feedback->desired.time_from_start =
      rclcpp::Duration::from_seconds(
        std::min(
          data[3],
          prepared_goal_->sampler.duration()
        )
      );

    goal_handle_->publish_feedback(feedback);
  }

  // 2. 检查是否已经进入终止状态
  phase = action_phase_.load();
  if (
    phase != ActionPhase::Succeeded &&
    phase != ActionPhase::StartMismatch &&
    phase != ActionPhase::PathViolation &&
    phase != ActionPhase::GoalTimeout &&
    phase != ActionPhase::Fault &&
    phase != ActionPhase::Canceled &&
    phase != ActionPhase::StopFailed &&
    phase != ActionPhase::Preempted &&
    phase != ActionPhase::SingularityStop &&
    phase != ActionPhase::EmergencyStopped &&
    phase != ActionPhase::EmergencyFailed
  ) {
    return;
  }
  auto result = std::make_shared<Action::Result>();

  switch (phase) {
    case ActionPhase::Succeeded:
      result->error_code = Action::Result::SUCCESSFUL;

      result->error_string = "Trajectory completed";
      goal_handle_->succeed(result);
      break;

    case ActionPhase::StartMismatch:
      result->error_code = Action::Result::INVALID_GOAL;
      result->error_string = "Actual state does not match trajectory start";
      goal_handle_->abort(result);
      break;
    case ActionPhase::PathViolation:
      result->error_code = Action::Result::PATH_TOLERANCE_VIOLATED;
      result->error_string = "Path tolerance violated, controlled stop completed";
      goal_handle_->abort(result);
      break;
    case ActionPhase::GoalTimeout:
      result->error_code = Action::Result::GOAL_TOLERANCE_VIOLATED;
      result->error_string = "Goal tolerance timeout, controlled stop completed";
      goal_handle_->abort(result);
      break;
    case ActionPhase::Canceled:
    if (goal_handle_->is_canceling()) {
      result->error_code = Action::Result::SUCCESSFUL;
      result->error_string = "Trajectory canceled after controlled stop";
      goal_handle_->canceled(result);
    } else {
      result->error_code = Action::Result::INVALID_GOAL;
      result->error_string = "Unexpected cancellation state";
      goal_handle_->abort(result);
    }
    break;
    case ActionPhase::StopFailed:
      result->error_code = Action::Result::PATH_TOLERANCE_VIOLATED;
      result->error_string = "Controlled stop failed";
      goal_handle_->abort(result);
      break;
    
    case ActionPhase::Preempted:
      result->error_code = -100;
      result->error_string = "Trajectory preempted after controlled stop";
      goal_handle_->abort(result);
      break;

    case ActionPhase::SingularityStop:
      result->error_code = -100;
      result->error_string = "Predictive singularity stop completed";
      goal_handle_->abort(result);
      break;
    case ActionPhase::EmergencyStopped:
      result->error_code = -100;
      result->error_string = "Emergency braking completed, controller locked";
      goal_handle_->abort(result);
      break;
    case ActionPhase::EmergencyFailed:
      result->error_code = -100;
      result->error_string = "Emergency braking failed to settle, controller locked";
      goal_handle_->abort(result);
      break;
    default:
      result->error_code = Action::Result::INVALID_GOAL;
      result->error_string = "Controller execution fault";
      goal_handle_->abort(result);
      break;
  }

  RCLCPP_INFO(
    get_node()->get_logger(),
    "Action finished: %s",
    result->error_string.c_str());

  // 3. 非实时线程回收已结束的旧任务
  goal_handle_.reset();
  prepared_goal_.reset();
  // 只有正常完成或成功抢占制动后
  // 才允许等待任务接管
  const bool allow_next = phase == ActionPhase::Succeeded || phase == ActionPhase::Preempted;
  if (
    allow_next && waiting_handle_ && waiting_goal_
  ) {
    dispatch_waiting_goal();
  } else {
    discard_waiting_goal( "Previous goal did not finish safely");
    action_phase_.store(ActionPhase::Idle);
  }
}

// 初始化非实时诊断发布器
void OSCController::init_diagnostics()
{
  // 避免重复创建定时器
  if (diagnostic_timer_) {
    return;
  }
  // 原生诊断允许丢包，不能拖累控制
  native_debug_pub_ =
    rclcpp::create_publisher<DebugMsg>(
      *get_node(),
      "/osc_native_debug",
      rclcpp::QoS(256).best_effort()
    );
  // 保持原watchdog的可靠通信兼容性
  torque_debug_pub_ =
    rclcpp::create_publisher<DebugMsg>(
      *get_node(),
      "/osc_torque_debug",
      rclcpp::QoS(10).reliable()
    );
  // 使用墙钟定时器，不受仿真时间暂停影响
  diagnostic_timer_ =
    get_node()->create_wall_timer(
      std::chrono::milliseconds(20),
      [this]() {
        publish_diagnostics();
      }
    );
}
// 非实时诊断发布
void OSCController::publish_diagnostics()
{
  report_protection_state();
  NativeDiagnosticSample sample;
  NativeDiagnosticSample latest;
  bool received = false;
  // 限制每次回调处理的最大记录数量
  for (int i = 0; i < 64; ++i) {
    if (!diagnostic_buffer_.pop(sample)) {
      break;
    }

    // 每个任务只输出一次停止搜索结果
    if (
      sample.stop_duration > 0.0 &&
      sample.goal_id != 0 &&
      sample.goal_id != last_stop_logged_goal_id_
    ) {
      last_stop_logged_goal_id_ = sample.goal_id;
      RCLCPP_INFO(
        get_node()->get_logger(),
        "Adaptive stop: T=%.3f s, search=%.3f ms",
        sample.stop_duration,
        sample.stop_search_ms
      );
    }

    DebugMsg msg;
    msg.data.assign( sample.data.begin(), sample.data.end());
    native_debug_pub_->publish(msg);
    latest = sample;
    received = true;
  }

  // 即使没有新诊断，也需要处理Action终止结果
  publish_action_status( received ? &latest : nullptr);

  // 没有新的有效控制周期，不发布心跳
  if ( !received || !diagnostic_active_.load()
  ) {
    return;
  }
  // 不允许积压的旧数据维持watchdog心跳
  const double age_ms =
    std::chrono::duration<double, std::milli>(
      Clock::now() - latest.command_time
    ).count();
  if (age_ms > 100.0) {
    return;
  }
  DebugMsg torque_msg;
  // 第27~29项为raw
  // 第30~32项为最终torque
  torque_msg.data.assign(
    latest.data.begin() + 27,
    latest.data.begin() + 33
  );
  torque_debug_pub_->publish(torque_msg);
}
OSCController::CallbackReturn
OSCController::on_configure( const rclcpp_lifecycle::State &)
{
  active_ = false;
  diagnostic_active_.store(false);
  disable_action();
  trajectory_elapsed_ = 0.0;
  try {
    OSCControlCore::Config config;
    // 使用已经通过回归测试的参数
    config.kp = Eigen::Vector2d(10.0, 10.0);
    config.kd = Eigen::Vector2d(4.43, 4.43);
    config.gravity = 9.8;
    config.posture_kp = 1.0;
    config.posture_kd = 0.5;
    config.torque_limit = Vector3::Constant(5.3);
    const std::string mode =
      get_node()
      ->get_parameter("control_mode")
      .as_string();
    if (mode == "A_strict") {
      config.control_mode = OSCControlCore::ControlMode::A_strict;
    } else if (mode == "D_qp") {
      config.control_mode = OSCControlCore::ControlMode::D_qp;
    } else {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Invalid control mode: %s",
        mode.c_str());
      return CallbackReturn::ERROR;
    }
    // 在配置阶段创建控制核心
    core_ = std::make_unique<OSCControlCore>(config);
    // 初始化Action服务器及非实时诊断
    init_action();
    // 创建非实时诊断发布模块
    init_diagnostics();
    RCLCPP_INFO(
      get_node()->get_logger(),
      "OSC configured, mode=%s",
      mode.c_str());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "OSC configuration failed: %s",
      e.what());

    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

// 5. 按接口名称建立索引映射
bool OSCController::bind_interfaces()
{
  if (
    command_interfaces_.size() != 3 ||
    state_interfaces_.size() != 6
  ) {
    return false;
  }

  for (std::size_t i = 0; i < joints_.size(); ++i) {
    bool position_found = false;
    bool velocity_found = false;
    bool effort_found = false;
    // 查找状态接口
    for (
      std::size_t k = 0;
      k < state_interfaces_.size();
      ++k
    ) {
      const auto & name = state_interfaces_[k].get_name();
      if (name == joints_[i] + "/position") {
        position_index_[i] = k;
        position_found = true;
      }

      if (name == joints_[i] + "/velocity") {
        velocity_index_[i] = k;
        velocity_found = true;
      }
    }

    // 查找力矩命令接口
    for (
      std::size_t k = 0;
      k < command_interfaces_.size();
      ++k
    ) {

      const auto & name = command_interfaces_[k].get_name();
      if (name == joints_[i] + "/effort") {
        effort_index_[i] = k;
        effort_found = true;
      }
    }
    if (
      !position_found ||
      !velocity_found ||
      !effort_found
    ) {
      return false;
    }
  }
  return true;
}


// 6. 直接读取状态接口
bool OSCController::read_state( Vector3 & q, Vector3 & dq) const
{
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const auto position =
      state_interfaces_[position_index_[i]]
      .get_optional(1);
    const auto velocity =
      state_interfaces_[velocity_index_[i]]
      .get_optional(1);
    if (
      !position.has_value() ||
      !velocity.has_value()
    ) {
      return false;
    }
    q(i) = position.value();
    dq(i) = velocity.value();
  }

  return
    q.allFinite() &&
    dq.allFinite();
}


// 7. 直接写入力矩命令接口
bool OSCController::write_torque(
  const Vector3 & torque)
{
  if (
    !torque.allFinite() ||
    torque.cwiseAbs().maxCoeff() > 5.3 + 1e-12
  ) {
    return false;
  }

  for (std::size_t i = 0; i < joints_.size(); ++i) {
    if (
      !command_interfaces_[effort_index_[i]]
      .set_value(torque(i), 1)
    ) {
      return false;
    }
  }
  return true;
}


// 8. 清理力矩输出
// 注意：仅用于本阶段Gazebo测试
bool OSCController::clear_commands()
{
  bool success = true;
  for (auto & interface : command_interfaces_) {
    if (!interface.set_value(0.0, 1)) {
      success = false;
    }
  }
  return success;
}


// 9. 激活控制器
OSCController::CallbackReturn
OSCController::on_activate(
  const rclcpp_lifecycle::State &)
{
  active_ = false;
  // 保护锁定后不允许通过普通激活流程恢复OSC
  if (
    protection_state_.load() != ProtectionState::Normal
  ) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Controller protection locked");
    return CallbackReturn::ERROR;
  }
  // 上一任务必须已经完成结果回收
  if (action_phase_.load() != ActionPhase::Idle
  ) {
    return CallbackReturn::ERROR;
  }
  if (!core_ || !bind_interfaces()) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "OSC interface binding failed");
    return CallbackReturn::ERROR;
  }

  Vector3 q, dq;
  if (!read_state(q, dq)) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Invalid initial joint state");
    return CallbackReturn::ERROR;
  }

  // 本阶段仅允许在已验证的初始姿态附近启动
  const Vector3 initial_q(
    0.5, -0.8, 1.2);
  if (
    (q - initial_q).cwiseAbs().maxCoeff() > 0.05 ||
    dq.cwiseAbs().maxCoeff() > 0.02
  ) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Initial posture or velocity outside hold test limits");
    return CallbackReturn::ERROR;
  }

  // 将激活瞬间的实际位置作为保持目标
  q_hold_ = q;
  const Vector3 zero = Vector3::Zero();
  // 检查静态保持力矩是否可行
  const auto hold_result =
    core_->calculate(
      q_hold_, zero,
      q_hold_, zero, zero);
  if (
    !hold_result.ok() ||
    hold_result.torque_margin <= 0.0
  ) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Initial posture cannot be held safely");
    return CallbackReturn::ERROR;
  }

  // 根据当前实际状态计算初始力矩
  const auto result =
    core_->calculate( q, dq, q_hold_, zero, zero);
  if (
    !result.ok() ||
    !write_torque(result.torque)
  ) {
    clear_commands();
    return CallbackReturn::ERROR;
  }

  active_ = true;
  trajectory_elapsed_ = 0.0;
  // 开启新的控制器激活批次
  if (action_epoch_.load() % 2 == 0) {
    action_epoch_.fetch_add(1);
  }
  // 新一次激活重新计算周期间隔
  has_last_update_ = false;
  // 新一次激活重新判断连续零周期
  last_period_was_zero_ = false;
  // 允许正常控制诊断心跳
  diagnostic_active_.store(true);
  RCLCPP_INFO(
    get_node()->get_logger(),
    "OSC activated, q_hold=[%.6f, %.6f, %.6f]",
    q_hold_(0),
    q_hold_(1),
    q_hold_(2));
  return CallbackReturn::SUCCESS;
}


// 10. 停用控制器
OSCController::CallbackReturn
OSCController::on_deactivate( const rclcpp_lifecycle::State &)
{
  diagnostic_active_.store(false);
  disable_action();
  active_ = false;
  const bool cleared = clear_commands();
  RCLCPP_INFO(
    get_node()->get_logger(),
    "OSC deactivated");
  return cleared
    ? CallbackReturn::SUCCESS
    : CallbackReturn::ERROR;
}

// 无法可靠执行制动时的最终故障处理
OSCController::ReturnType
OSCController::hard_fault(ProtectionReason reason)
{
  protection_reason_.store(reason);
  protection_state_.store( ProtectionState::Fault);
  // 禁止正常力矩心跳
  diagnostic_active_.store(false);
  // 禁止任务接管并结束当前任务
  disable_action(ActionPhase::Fault);
  active_ = false;
  // 仅用于当前Gazebo实验
  clear_commands();
  return ReturnType::ERROR;
}

// 进入独立关节空间应急制动
void OSCController::enter_emergency( const rclcpp::Time & time, ProtectionReason reason)
{
  if (
    protection_state_.load() != ProtectionState::Normal
  ) {
    return;
  }
  emergency_start_time_ = time.seconds();
  emergency_anchor_.reset();
  emergency_low_speed_since_.reset();
  stop_sampler_.reset();
  braking_predictor_.reset();
  protection_reason_.store(reason);
  protection_state_.store( ProtectionState::EmergencyBraking);
  // 关闭新任务接管权限
  // Emergency是中间状态，不是Action终止状态
  disable_action(ActionPhase::Emergency);
}

// 独立关节空间应急控制周期
OSCController::ReturnType
OSCController::emergency_control_step(
  const rclcpp::Time & time,
  double dt,
  double wall_gap_ms,
  const Clock::time_point & update_begin,
  const Vector3 & q,
  const Vector3 & dq)
{
  const double now = time.seconds();
  const double elapsed = now - emergency_start_time_;
  if (
    !std::isfinite(elapsed) || elapsed < 0.0
  ) {
    return hard_fault();
  }
  // 1. 计算独立关节空间制动力矩
  const auto core_begin = Clock::now();
  const auto result = emergency_brake_.calculate(q, dq);
  const auto core_end = Clock::now();
  if (
    !result.valid ||
    !result.raw.allFinite() ||
    !result.torque.allFinite()
  ) {
    return hard_fault( ProtectionReason::BrakeFailure);
  }
  // 2. 持续写入有效的限幅制动力矩
  if (!write_torque(result.torque)) {
    return hard_fault();
  }
  const auto command_end = Clock::now();
  ProtectionState state =  protection_state_.load();
  // 3. 判断持续稳定条件
  if (
    state == ProtectionState::EmergencyBraking ||
    state == ProtectionState::EmergencyHold
  ) {

    const bool velocity_ok = dq.cwiseAbs().maxCoeff() <= STOP_VELOCITY_TOL;
    if (velocity_ok && result.hold_feasible) {
      if (!emergency_anchor_) {
        // 第一次进入低速区域
        emergency_anchor_ = q;
        emergency_low_speed_since_ = now;
      }
      // 检查持续保持期间的位置漂移
      if (
        (q - *emergency_anchor_)
          .cwiseAbs().maxCoeff()
        > STOP_POSITION_TOL
      ) {
        emergency_anchor_.reset();
        emergency_low_speed_since_.reset();
      }

    } else {
      emergency_anchor_.reset();
      emergency_low_speed_since_.reset();
    }
    if (
      state == ProtectionState::EmergencyHold
    ) {
      // 已经停稳后再次发生明显运动
      if (!emergency_anchor_) {
        state = ProtectionState::EmergencyFailed;
      }

    } else {

      const bool stable =
        emergency_low_speed_since_.has_value() &&
        now - *emergency_low_speed_since_
          >= EMERGENCY_HOLD_DURATION;

      if (
        stable && elapsed <= EMERGENCY_TIMEOUT
      ) {
        state = ProtectionState::EmergencyHold;
      } else if (
        elapsed >= EMERGENCY_TIMEOUT
      ) {
        state = ProtectionState::EmergencyFailed;
      }
    }
  }
  protection_state_.store(state);
  // 4. 继续记录有效力矩诊断
  NativeDiagnosticSample sample;
  sample.command_time = command_end;
  // 应急控制独立于Action轨迹
  sample.goal_id = 0;
  auto & data = sample.data;
  data[0] = now;
  data[1] = static_cast<double>( ++diagnostic_sequence_);
  data[2] = static_cast<double>(state);
  data[3] = elapsed;
  data[4] = dt*1000.0;
  data[5] = wall_gap_ms;
  data[6] =
    std::chrono::duration<double, std::milli>( core_end - core_begin ).count();
  data[7] =
    std::chrono::duration<double, std::milli>( command_end - update_begin ).count();
  data[8] = static_cast<double>( diagnostic_buffer_.dropped());
  // 应急模式不依赖任务空间奇异值
  data[9] = -1.0;
  data[10] = (Vector3::Constant(5.3) - result.torque.cwiseAbs()).minCoeff();
  // 应急模式不计算OSC任务加速度残差
  data[11] = -1.0;
  for (int i = 0; i < 3; ++i) {
    data[12 + i] = q(i);
    data[15 + i] = dq(i);
    // 应急模式不存在正常位置轨迹参考
    data[18 + i] = q(i);
    data[21 + i] = 0.0;
    data[24 + i] = result.ddq_c(i);
    data[27 + i] = result.raw(i);
    data[30 + i] = result.torque(i);
  }

  // 正运动学仅用于诊断，不参与制动控制
  const auto x = stop_kin_.forward_kinematics(q);
  for (int i = 0; i < 2; ++i) {
    data[33 + i] = x(i);
    data[35 + i] = x(i);
  }

  // -1表示独立关节空间控制
  data[37] = -1.0;
  diagnostic_buffer_.push(sample);
  // 5. 应急结果通知非实时Action管理线程
  if (
    state == ProtectionState::EmergencyHold
  ) {

    ActionPhase expected = ActionPhase::Emergency;
    action_phase_.compare_exchange_strong(
      expected,
      ActionPhase::EmergencyStopped
    );
  } else if (
    state == ProtectionState::EmergencyFailed
  ) {
    ActionPhase expected = ActionPhase::Emergency;
    action_phase_.compare_exchange_strong(
      expected,
      ActionPhase::EmergencyFailed
    );
  }
  // 即使应急停止失败，也继续尝试限幅减速
  // 不恢复正常OSC，不自动接受新任务
  return ReturnType::OK;
}

// 非实时线程输出保护状态变化及周期异常
void OSCController::report_protection_state()
{
  // 1. 记录首次出现的零周期
  const auto zero_count = zero_period_count_.load( std::memory_order_relaxed);
  if (
    !zero_period_reported_ &&
    zero_count > 0
  ) {
    zero_period_reported_ = true;
    RCLCPP_WARN(
      get_node()->get_logger(),
      "Zero control period detected: "
      "trajectory time frozen, "
      "control calculation continued. "
      "Total=%llu",
      static_cast<unsigned long long>( zero_count)
    );
  }

  // 2. 检查保护状态是否发生变化
  const auto state = protection_state_.load();
  if (state == last_reported_protection_) {
    return;
  }
  last_reported_protection_ = state;
  const char * name = "UNKNOWN";
  switch (state) {
    case ProtectionState::Normal:
      name = "NORMAL";
      break;
    case ProtectionState::EmergencyBraking:
      name = "EMERGENCY_BRAKING";
      break;
    case ProtectionState::EmergencyHold:
      name = "EMERGENCY_HOLD";
      break;
    case ProtectionState::EmergencyFailed:
      name = "EMERGENCY_FAILED";
      break;
    case ProtectionState::Fault:
      name = "FAULT";
      break;
  }

  // 3. 输出保护状态及触发原因
  const auto reason = protection_reason_.load();
  RCLCPP_WARN(
    get_node()->get_logger(),
    "Protection: %s, reason=%d",
    name,
    static_cast<int>(reason)
  );
  // 4. 周期故障时输出实际周期及累计次数
  if (
    state == ProtectionState::Fault &&
    reason == ProtectionReason::InvalidPeriod
  ) {

    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Invalid control period: %lld ns, "
      "total zero periods=%llu",
      static_cast<long long>( invalid_period_ns_.load()),
      static_cast<unsigned long long>( zero_period_count_.load())
    );
  }
}

// 原生Action轨迹执行及诊断采集
OSCController::ReturnType
OSCController::update(const rclcpp::Time & time, const rclcpp::Duration & period)
{
  const auto update_begin = Clock::now();
  if (!active_ || !core_) {
    return hard_fault(ProtectionReason::ControllerInactive);
  }

  // 1. 控制周期统计
  double wall_gap_ms = -1.0;
  if (has_last_update_) {
    wall_gap_ms =
      std::chrono::duration<double, std::milli>(
        update_begin - last_update_wall_
      ).count();
  }
  last_update_wall_ = update_begin;
  has_last_update_ = true;

  // 获取控制管理器传入的实际控制周期
  const auto period_ns = period.nanoseconds();
  const double dt = period.seconds();
  // 判断当前周期是否为零
  const bool zero_period = (period_ns == 0);
  // 统计所有零周期，包括触发故障的零周期
  if (zero_period) {
    zero_period_count_.fetch_add( 1, std::memory_order_relaxed);
  }
  // 负周期、非法周期或连续两次零周期
  // 均触发时序故障保护
  if (
    !std::isfinite(dt) || period_ns < 0 ||
    (zero_period && last_period_was_zero_)
  ) {
    // 保存导致故障的实际周期
    invalid_period_ns_.store(period_ns);
    return hard_fault( ProtectionReason::InvalidPeriod);
  }
  // 保存当前周期状态，供下一拍判断
  last_period_was_zero_ = zero_period;
  // 单次零周期允许继续执行控制
  // 不修改dt，不提前返回

  // 2. 直接读取实际关节反馈
  Vector3 q, dq;
  if (!read_state(q, dq)) {
    return hard_fault(ProtectionReason::StateReadFailed);
  }

  // 实际关节位置超限
  if (q.cwiseAbs().maxCoeff() > 3.14) {
    return hard_fault( ProtectionReason::ActualPositionLimit);}

  // 实际关节速度超限
  if (dq.cwiseAbs().maxCoeff() > 2.0) {
    return hard_fault( ProtectionReason::ActualVelocityLimit);
  }

  // 2.1 已进入应急保护时，不再执行正常OSC
  const auto protection = protection_state_.load();
  if (protection == ProtectionState::Fault) {
    return hard_fault( protection_reason_.load());
  }
  if (protection != ProtectionState::Normal) {
    return emergency_control_step( time, dt, wall_gap_ms, update_begin, q, dq);
  }
  // 统一应急制动入口
  const auto emergency =
    [&](ProtectionReason reason) -> ReturnType
    {
      enter_emergency(time, reason);
      return emergency_control_step( time, dt, wall_gap_ms, update_begin, q, dq );
    };
  // 2.2 实际关节构型奇异性检查
  const double sigma = stop_kin_.min_sigma(q);
  if (
    !std::isfinite(sigma) || sigma <= 0.005
  ) {
    return emergency( ProtectionReason::ActualSingularity);
  }

  // 3. 默认执行静态保持
  Vector3 qd = q_hold_;
  Vector3 dqd = Vector3::Zero();
  Vector3 ddqd = Vector3::Zero();
  ActionPhase phase = action_phase_.load();
  bool just_started = false;
  bool start_rejected = false;
  bool goal_reached = false;
  bool stop_reached = false;
  // 保护逻辑产生的主动停止原因
  std::optional<ActionPhase> protective_stop;

  // 4. 接管新的Action任务
  if (phase == ActionPhase::Pending) {
    // 先取得轨迹对象的读取权
    if (action_phase_.compare_exchange_strong( phase, ActionPhase::Running))
    {
      phase = ActionPhase::Running;
      if (
        !prepared_goal_ || goal_epoch_ != action_epoch_.load()
      ) {
        return hard_fault(ProtectionReason::GoalStateInvalid);
      }
      // 使用当前周期的真实状态检查起点
      if (
        !prepared_goal_->start_matches(q, dq) ||
        dq.cwiseAbs().maxCoeff() > 0.02 ||
        ( prepared_goal_->start.q - q_hold_ ).cwiseAbs().maxCoeff() > 0.02
      ) {
        // 起点不匹配时继续保持旧目标
        start_rejected = true;
      } else {
        trajectory_elapsed_ = 0.0;
        just_started = true;
        // 新任务重新建立100ms奇异值历史窗口
        braking_predictor_.reset();
      }

    } else {
      // 本周期没有取得任务，继续保持
      phase = ActionPhase::Idle;
    }
  }
  std::uint64_t current_goal_id = 0;
  double diagnostic_phase = 1.0;
  double diagnostic_elapsed = 0.0;
  // 5. 正常执行或终点收敛
  if (
    !start_rejected &&
    (
      phase == ActionPhase::Running ||
      phase == ActionPhase::Settling
    )
  ) {
    if (!prepared_goal_) {
      return hard_fault(ProtectionReason::GoalStateInvalid);
    }
    const auto & task = *prepared_goal_;
    current_goal_id = goal_id_;
    if (!just_started) {
      trajectory_elapsed_ += dt;
    }
    const double T = task.sampler.duration();
    diagnostic_elapsed = trajectory_elapsed_;
    if (trajectory_elapsed_ < T) {
      // 5.1 正常轨迹采样
      Sampler::State reference;
      if (!task.sampler.sample(  trajectory_elapsed_, reference))
      {
        return hard_fault();
      }

      qd = reference.q;
      dqd = reference.dq;
      ddqd = reference.ddq;
      diagnostic_phase = 3.0;
      // 检查路径位置及速度跟踪误差
      const Vector3 position_error = (qd - q).cwiseAbs();
      const Vector3 velocity_error = (dqd - dq).cwiseAbs();
      if (
        (
          position_error.array() >
          task.tolerances.path_position.array()
        ).any() ||
        (
          velocity_error.array() >
          task.tolerances.path_velocity.array()
        ).any()
      ) {
        protective_stop =  ActionPhase::PathViolation;
      }
      // 正常运动期间的奇异性趋势预测
      // 零周期不重复写入相同时间的历史数据
      if (!protective_stop.has_value() && dt > 0.0) {
        const auto prediction = braking_predictor_.update( trajectory_elapsed_, sigma);
        if (!prediction.valid) {
          return emergency( ProtectionReason::TrendInvalid);
        }
        // 预测剩余时间不足0.5s+0.02s时主动停止
        if ( SingularityTrendPredictor<256>::should_brake( prediction, 0.5)
        ) {

          protective_stop = ActionPhase::SingularityStop;
        }
      }
    } 
    else {

      // 5.2 参考轨迹结束，进入终点保持
      qd = task.end.q;
      dqd.setZero();
      ddqd.setZero();
      // 防止覆盖非实时线程刚刚设置的CancelRequested
      ActionPhase expected = ActionPhase::Running;
      action_phase_.compare_exchange_strong( expected, ActionPhase::Settling);
      diagnostic_phase = 5.0;
      const Vector3 position_error = (qd - q).cwiseAbs();
      const Vector3 velocity_error = dq.cwiseAbs();
      const bool position_ok =
        (
          position_error.array() <=
          task.tolerances.goal_position.array()
        ).all();

      const bool velocity_ok =
        (
          velocity_error.array() <=
          task.tolerances.goal_velocity.array()
        ).all();

      // 只有实际状态满足容差才允许成功
      if ( trajectory_elapsed_ > T + task.tolerances.goal_time
      ) {
        protective_stop = ActionPhase::GoalTimeout;
      } else if (position_ok && velocity_ok) {
        goal_reached = true;
        diagnostic_phase = 4.0;
      }
    }
  }

  // 5.3 统一处理所有正常停止请求
  if (
    protective_stop.has_value() ||
    phase == ActionPhase::CancelRequested ||
    phase == ActionPhase::PreemptRequested
  ) {
    // 保护性停止优先于客户端停止请求
    if (protective_stop.has_value()) {
      stop_outcome_ = *protective_stop;
    } 
    else if (
      phase == ActionPhase::PreemptRequested
    ) {
      stop_outcome_ = ActionPhase::Preempted;
    } 
    else {
      stop_outcome_ = ActionPhase::Canceled;
    }
    // 开始停止后不能再返回正常轨迹成功
    goal_reached = false;
    start_rejected = false;
    // 从当前真实关节反馈生成停止轨迹
    const auto search_result =
      stop_search_.search( q, dq, Vector3::Zero(), STOP_SEARCH_BUDGET_MS);
    if (!search_result.ok()) {
      // 停止搜索失败时立即执行独立应急制动
      return emergency( ProtectionReason::StopSearchFailed);
    }
    stop_sampler_ = search_result.sampler;
    stop_elapsed_ = 0.0;
    stop_search_ms_ = search_result.search_ms;
    action_phase_.store( ActionPhase::Stopping);
    phase = ActionPhase::Stopping;
  } else if (
    phase == ActionPhase::Stopping
  ) {
    stop_elapsed_ += dt;
  }

  // 5.4 执行停止轨迹
  if (phase == ActionPhase::Stopping) {

    // 预测未来30ms内是否会进入奇异区域
    const auto guard = stopping_guard_.predict(q, dq);
    if (
      !guard.valid || guard.emergency_required()
    ) {
      return emergency( ProtectionReason::StoppingSingularity);
    }
    if (!stop_sampler_) {
      return emergency(ProtectionReason::StopExecutionFailed);
    }
    current_goal_id = goal_id_;
    diagnostic_phase = 6.0;
    diagnostic_elapsed = stop_elapsed_;
    Sampler::State reference;
    if (!stop_sampler_->sample( stop_elapsed_, reference))
    {
      return emergency(ProtectionReason::StopExecutionFailed);
    }
    // 覆盖原来的正常轨迹参考
    qd = reference.q;
    dqd = reference.dq;
    ddqd = reference.ddq;
    const double T = stop_sampler_->duration();
    // 停止轨迹结束后检查真实状态
    if (stop_elapsed_ >= T) {
      const Vector3 position_error = (stop_sampler_->q_stop() - q).cwiseAbs();
      const Vector3 velocity_error = dq.cwiseAbs();
      const bool position_ok = position_error.maxCoeff() <= STOP_POSITION_TOL;
      const bool velocity_ok = velocity_error.maxCoeff() <= STOP_VELOCITY_TOL;
      // 超过停止收敛时间则报告失败
      if (stop_elapsed_ > T + STOP_TIME_TOL) {
        return emergency(ProtectionReason::StopExecutionFailed);
      }
      if (position_ok && velocity_ok) {
        stop_reached = true;
        diagnostic_phase = 7.0;
      }
    }
  }

  // 6. 在线参考状态检查
  if (
    !qd.allFinite() ||
    !dqd.allFinite() ||
    !ddqd.allFinite() ||
    qd.cwiseAbs().maxCoeff() > 3.14 ||
    dqd.cwiseAbs().maxCoeff() > 2.0 ||
    ddqd.cwiseAbs().maxCoeff() > 1.0
  ) {
    return emergency( ProtectionReason::InvalidReference);
  }

  // 7. OSC核心计算
  const auto core_begin = Clock::now();
  const auto result = core_->calculate( q, dq, qd, dqd, ddqd);
  const auto core_end = Clock::now();
  if (!result.ok()) {
    return emergency(ProtectionReason::OSCFailure);
  }

  // 8. 直接写入力矩接口
  if (!write_torque(result.torque)) {
    return hard_fault(ProtectionReason::TorqueWriteFailed);
  }
  const auto command_end = Clock::now();
  // 9. 保存本周期诊断
  NativeDiagnosticSample sample;
  sample.command_time = command_end;
  sample.goal_id = current_goal_id;
  if (
    phase == ActionPhase::Stopping &&
    stop_sampler_.has_value()
  ) {
    sample.stop_duration = stop_sampler_->duration();
    sample.stop_search_ms = stop_search_ms_;
  }
  auto & data = sample.data;
  data[0] = time.seconds();
  data[1] = static_cast<double>(
    ++diagnostic_sequence_);
  data[2] = diagnostic_phase;
  data[3] = diagnostic_elapsed;
  data[4] = dt*1000.0;
  data[5] = wall_gap_ms;
  data[6] = std::chrono::duration<double, std::milli>( core_end - core_begin).count();
  data[7] =  std::chrono::duration<double, std::milli>( command_end - update_begin ).count();
  data[8] = static_cast<double>( diagnostic_buffer_.dropped());
  data[9] = result.sigma_min;
  data[10] = result.torque_margin;
  data[11] = result.accel_error;
  for (int i = 0; i < 3; ++i) {
    data[12 + i] = q(i);
    data[15 + i] = dq(i);
    data[18 + i] = qd(i);
    data[21 + i] = dqd(i);
    data[24 + i] = ddqd(i);
    data[27 + i] = result.raw(i);
    data[30 + i] = result.torque(i);
  }

  for (int i = 0; i < 2; ++i) {
    data[33 + i] = result.x(i);
    data[35 + i] = result.xd(i);
  }
  data[37] = static_cast<double>( result.strategy);
  diagnostic_buffer_.push(sample);

  // 10. 完成任务
  // 必须在最后一次使用任务对象之后
  // 才能通知非实时线程回收任务
  if (stop_reached) {
    // 取消成功后保持实际停止轨迹的终点
    q_hold_ = stop_sampler_->q_stop();
    stop_sampler_.reset();
    // 根据停止原因确定旧任务的最终状态
    action_phase_.store(stop_outcome_);
  } else if (start_rejected) {
    ActionPhase expected = ActionPhase::Running;
    action_phase_.compare_exchange_strong(
      expected,
      ActionPhase::StartMismatch
    );
  } else if (goal_reached) {
    // 正常完成时保持原轨迹终点
    q_hold_ = qd;
    // 如果Cancel已经被接受，则不能返回正常成功
    ActionPhase expected = ActionPhase::Settling;
    action_phase_.compare_exchange_strong( expected, ActionPhase::Succeeded);
  }

  return ReturnType::OK;
  }

}  // namespace three_link_arm_controller

// 注册ros2_control控制器插件
PLUGINLIB_EXPORT_CLASS(
  three_link_arm_controller::OSCController,
  controller_interface::ControllerInterface
)