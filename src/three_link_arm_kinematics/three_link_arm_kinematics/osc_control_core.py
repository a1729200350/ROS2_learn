import numpy as np
from .operational_space_controller import OperationalSpaceController
from .operational_space_dynamics import OperationalSpaceDynamics

class OSCControlCore:
  def __init__(self, kp=(10.0, 10.0), kd=(4.43, 4.43), gravity=9.8, posture_kp=1.0, posture_kd=0.5, torque_limit=(10.0, 10.0, 10.0)):
    self.controller = OperationalSpaceController(kp=tuple(kp), kd=tuple(kd))
    self.osc = OperationalSpaceDynamics()
    self.osc.dynamics.g = gravity
    self.Kp0 = np.eye(3) * posture_kp
    self.Kd0 = np.eye(3) * posture_kd
    self.torque_limit = np.asarray(torque_limit, dtype=float)
    if self.torque_limit.shape != (3,) or not np.all(np.isfinite(self.torque_limit)) or np.any(self.torque_limit <= 0):
      raise ValueError("力矩限制配置错误")

  # 根据关节参考与实际反馈计算 OSC 力矩
  def calculate(self, q, dq, qd, dqd, ddqd):
    kin = self.controller.kinematics
    J = kin.jacobian(q)
    sigma_min = np.linalg.svd(J, compute_uv=False)[-1]
    # 保留原有 OSC 安全检查
    if sigma_min < 0.005 or np.max(np.abs(q)) > 3.14 or np.max(np.abs(dq)) > 10.0 or np.linalg.norm(q - qd) > 1.0:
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
    torque = np.clip(raw, -self.torque_limit, self.torque_limit)
    x = task_cmd["x"]
    return {"raw": raw, "torque": torque, "xd": xd, "x": x, "sigma_min": sigma_min}