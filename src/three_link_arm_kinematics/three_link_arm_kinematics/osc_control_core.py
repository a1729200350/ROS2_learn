import numpy as np
import time
from .operational_space_controller import OperationalSpaceController
from .operational_space_dynamics import OperationalSpaceDynamics

class OSCControlCore:
  MIN_TASK_SIGMA = 0.005

  def __init__(
    self,
    kp=(10.0, 10.0),
    kd=(4.43, 4.43),
    gravity=9.8,
    posture_kp=1.0,
    posture_kd=0.5,
    torque_limit=(10.0, 10.0, 10.0),
    control_mode="A_strict",
):
    self.controller = OperationalSpaceController(kp=tuple(kp), kd=tuple(kd))
    self.osc = OperationalSpaceDynamics()
    self.osc.dynamics.g = gravity
    self.Kp0 = np.eye(3) * posture_kp
    self.Kd0 = np.eye(3) * posture_kd
    self.torque_limit = np.asarray(torque_limit, dtype=float)
    if self.torque_limit.shape != (3,) or not np.all(np.isfinite(self.torque_limit)) or np.any(self.torque_limit <= 0):
      raise ValueError("力矩限制配置错误")
        # 选择严格 OSC 裁剪或总力矩 QP
    if control_mode not in ("A_strict", "D_qp"):
      raise ValueError("未知 OSC 控制模式")
    self.control_mode = control_mode
    self.qp_solver = None
    if self.control_mode == "D_qp":
      from .osc_torque_qp import solve_total_torque_step
      self.qp_solver = solve_total_torque_step

  def check_reference_singularity(self, sampler, sample_period):
    """检查控制采样点、原始路点及终点，返回采样得到的最小奇异值。"""
    if not np.isfinite(sample_period) or sample_period <= 0:
      raise ValueError("预检查采样周期必须为正且有限")
    times = np.union1d(sampler.t, np.arange(0.0, sampler.duration, sample_period))
    q, _, _ = sampler.sample(times)
    if not np.all(np.isfinite(q)):
      raise ValueError("轨迹插值得到了非有限关节位置")
    J = self.controller.kinematics.jacobian(q)
    try:
      sigma = np.linalg.svd(J, compute_uv=False)[:, -1]
    except np.linalg.LinAlgError as exc:
      raise ValueError("轨迹雅可比奇异值计算失败") from exc
    minimum = float(np.min(sigma))
    below = np.flatnonzero(sigma < self.MIN_TASK_SIGMA)
    if below.size:
      raise ValueError(
        f"轨迹进入 OSC 奇异保护区：首次检出 t={times[below[0]]:.3f} s，"
        f"最小值={minimum:.6f}，阈值={self.MIN_TASK_SIGMA:.6f}"
      )
    return minimum

  # 根据关节参考与实际反馈计算 OSC 力矩
  def calculate(self, q, dq, qd, dqd, ddqd):
    kin = self.controller.kinematics
    J = kin.jacobian(q)
    sigma_min = np.linalg.svd(J, compute_uv=False)[-1]
    # 保留原有 OSC 安全检查
    if sigma_min < self.MIN_TASK_SIGMA or np.max(np.abs(q)) > 3.14 or np.max(np.abs(dq)) > 10.0 or np.linalg.norm(q - qd) > 1.0:
      raise ValueError(f"OSC 安全边界触发: sigma={sigma_min:.6f}")
    # 关节空间参考转换为任务空间参考
    Jd = kin.jacobian(qd)
    xd = kin.forward_kinematics(qd)
    dxd = Jd @ dqd
    ddxd = Jd @ ddqd + kin.jacobian_dot(qd, dqd) @ dqd
    # 任务空间 PD 加速度指令
    task_cmd = self.controller.calculate_task_acceleration_command(q, dq, xd, dxd, ddxd)
    # 严格 OSC 与动态一致零空间
    dyn = self.osc.calculate_task_force(q, dq, task_cmd["x_ddot_command"])
    N_T = self.osc.calculate_null_space_projector(q)["N_T"]
    # 零空间逆动力学前馈与姿态恢复
    tau_id = dyn["M"] @ ddqd + dyn["V"] + dyn["G"]
    tau_0 = tau_id + self.Kp0 @ (qd - q) + self.Kd0 @ (dqd - dq)
    raw = dyn["tau"] + N_T @ tau_0
    if not np.all(np.isfinite(raw)) or np.max(np.abs(raw)) > 100.0:
      raise ValueError("OSC 力矩异常")
    
    # 总力矩任务动力学矩阵 D = J M^-1
    D = np.linalg.solve(dyn["M"].T, J.T).T
    # 完整动力学偏置
    h = dyn["V"] + dyn["G"]
    # 总力矩等式约束 D tau = b
    b = task_cmd["x_ddot_command"] - dyn["J_dot"] @ dq + D @ h
    qp_start = time.perf_counter()
    if self.control_mode == "D_qp":
      torque, strategy, accel_error = self.qp_solver(
        D, b, raw, self.torque_limit,
      )
    else:
      torque = np.clip(raw, -self.torque_limit, self.torque_limit)
      strategy = "clip"
      accel_error = np.linalg.norm(D @ torque - b)
    qp_time_ms = (time.perf_counter() - qp_start) * 1000.0
    return {
      "raw": raw,
      "torque": torque,
      "xd": xd,
      "x": task_cmd["x"],
      "sigma_min": sigma_min,
      "strategy": strategy,
      "accel_error": accel_error,
      "qp_time_ms": qp_time_ms,
      "torque_margin": np.min(self.torque_limit - np.abs(torque)),
    }