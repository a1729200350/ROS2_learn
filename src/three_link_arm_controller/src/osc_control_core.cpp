#include "three_link_arm_controller/osc_control_core.hpp"
#include <cmath>
#include <exception>
#include <stdexcept>
namespace three_link_arm_controller
{
OSCControlCore::OSCControlCore(
  const Config & config)
: config_(config),
  osc_(config.gravity)
{
  // 控制器初始化时检查配置参数
  if (
    !config_.kp.allFinite() ||
    !config_.kd.allFinite() ||
    !config_.torque_limit.allFinite() ||
    config_.torque_limit.minCoeff() <= 0.0 ||
    !std::isfinite(config_.gravity) ||
    !std::isfinite(config_.posture_kp) ||
    !std::isfinite(config_.posture_kd)
  ) {
    throw std::invalid_argument(
      "Invalid OSC configuration");
  }
  // 仅在D_qp模式下初始化QP
  if (config_.control_mode == ControlMode::D_qp) {

    qp_ = std::make_unique<OSCTorqueQP>(3, 2);

  } 
  else if (
    config_.control_mode != ControlMode::A_strict
  ) {
    throw std::invalid_argument(
      "Invalid OSC control mode");
  }
}

OSCControlCore::Result OSCControlCore::calculate(
  const Vector3 & q,
  const Vector3 & dq,
  const Vector3 & qd,
  const Vector3 & dqd,
  const Vector3 & ddqd) 
{
  Result r;
  // 1. 检查输入是否为有限数值
  if (
    !q.allFinite() ||
    !dq.allFinite() ||
    !qd.allFinite() ||
    !dqd.allFinite() ||
    !ddqd.allFinite()
  ) {
    r.faults |= INVALID_INPUT;
    return r;
  }

  // 2. 奇异性保护
  r.sigma_min = kin_.min_sigma(q);
  if (!std::isfinite(r.sigma_min)) {
    r.faults |= DYNAMICS_ERROR;
    return r;
  }
  if (r.sigma_min < MIN_TASK_SIGMA) {
    r.faults |= SINGULARITY;
  }
  // 3. 关节位置保护
  if (q.cwiseAbs().maxCoeff() > POSITION_LIMIT) {
    r.faults |= POSITION;
  }
  // 4. 关节速度保护
  if (dq.cwiseAbs().maxCoeff() > VELOCITY_LIMIT) {
    r.faults |= VELOCITY;
  }
  // 5. 关节位置跟踪误差保护
  if ((q - qd).norm() > TRACKING_ERROR_LIMIT) {
    r.faults |= TRACKING_ERROR;
  }
  // 存在任何故障时拒绝正常OSC计算
  if (!r.ok()) {
    return r;
  }
  try {

    // 6. 统一计算操作空间动力学
    const auto dyn =
      osc_.calculate_operational_bias(q, dq);
    // 7. 实际任务空间位置及速度
    r.x = kin_.forward_kinematics(q);
    const Vector2 dx = dyn.J*dq;
    // 8. 关节参考转换为任务空间参考
    r.xd = kin_.forward_kinematics(qd);
    const Matrix23 Jd = kin_.jacobian(qd);
    const Vector2 dxd = Jd*dqd;
    const Vector2 ddxd =
      Jd*ddqd +
      kin_.jacobian_dot(qd, dqd)*dqd;
    // 9. 任务空间PD加速度指令
    const Vector2 e = r.xd - r.x;
    const Vector2 de = dxd - dx;
    r.x_ddot_command =
      ddxd +
      config_.kd.cwiseProduct(de) +
      config_.kp.cwiseProduct(e);
    // 10. 主任务空间力与力矩
    const auto task =
      osc_.calculate_task_force(
        dyn, r.x_ddot_command);
    // 11. 零空间逆动力学前馈
    const Vector3 tau_id =
      dyn.M*ddqd +
      dyn.V +
      dyn.G;
    // 12. 零空间姿态恢复力矩
    const Vector3 tau_0 =
      tau_id +
      config_.posture_kp*(qd - q) +
      config_.posture_kd*(dqd - dq);
    // 13. 主任务与零空间力矩合成
    r.raw =
      task.tau +
      dyn.N_T*tau_0;
    // 14. 原始力矩异常保护
    if (
      !r.raw.allFinite() ||
      r.raw.cwiseAbs().maxCoeff() > RAW_TORQUE_LIMIT
    ) {
      r.faults |= RAW_TORQUE;
      return r;
    }

    // 15. 构造总力矩任务等式约束
    r.D = dyn.D;
    const Vector3 h = dyn.V + dyn.G;
    r.b =
      r.x_ddot_command -
      dyn.J_dot*dq +
      r.D*h;
    if (!r.D.allFinite() || !r.b.allFinite()) {
      r.faults |= DYNAMICS_ERROR;
      return r;
    }

    // 16. 根据控制模式选择力矩策略
    if (config_.control_mode == ControlMode::A_strict) {
      r.torque = r.raw
        .cwiseMax(-config_.torque_limit)
        .cwiseMin(config_.torque_limit);
      r.strategy = Strategy::Clip;

    } else if (
      config_.control_mode == ControlMode::D_qp
    ) {
      const auto qp_result =
        qp_->solve_total_torque_step(
          r.D,
          r.b,
          r.raw,
          config_.torque_limit,
          r.torque
        );
      if (!qp_result.ok()) {
        r.faults |= QP_ERROR;
        return r;
      }
      switch (qp_result.strategy) {
        case OSCTorqueQP::Strategy::Nominal:
          r.strategy = Strategy::Nominal;
          break;
        case OSCTorqueQP::Strategy::Hard:
          r.strategy = Strategy::Hard;
          break;
        case OSCTorqueQP::Strategy::Soft:
          r.strategy = Strategy::Soft;
          break;
        default:
          r.faults |= QP_ERROR;
          return r;
      }
    } else {
      r.faults |= INVALID_INPUT;
      return r;
    }
    // 17. 计算最终任务加速度残差
    r.accel_error =
      (r.D*r.torque - r.b).norm();

    // 18. 计算最小力矩余量
    r.torque_margin = (
      config_.torque_limit -
      r.torque.cwiseAbs()
    ).minCoeff();

    if (
      !r.torque.allFinite() ||
      !std::isfinite(r.accel_error) ||
      !std::isfinite(r.torque_margin)
    ) {
      r.faults |= DYNAMICS_ERROR;
      return r;
    }
  } catch (const std::exception &) {

    // 将底层数学模块异常转换为故障状态
    r.faults |= DYNAMICS_ERROR;
  }
  return r;
}

}  // namespace three_link_arm_controller