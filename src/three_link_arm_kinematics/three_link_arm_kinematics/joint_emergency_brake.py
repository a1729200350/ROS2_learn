import numpy as np
class JointEmergencyBrake:
  """独立于操作空间控制的关节空间应急制动。"""
  def __init__(self, model, torque_limit=5.3, kv=10.0):
    self.model = model
    self.torque_limit = np.asarray(torque_limit, dtype=float)
    self.kv = float(kv)
  def calculate(self, q, dq):
    q = np.asarray(q, dtype=float)
    dq = np.asarray(dq, dtype=float)
    # 获取机器人动力学量
    M = self.model.calculate_mass_matrix(q)
    V = self.model.calculate_velocity_term(q, dq)
    G = self.model.calculate_gravity(q)
    # 构造关节空间期望减速度
    ddq_c = -self.kv * dq
    # 计算应急制动力矩
    tau_raw = M @ ddq_c + V + G
    # 总力矩限幅
    torque = np.clip(
      tau_raw,
      -self.torque_limit,
      self.torque_limit
    )
    # 计算当前姿态静态保持力矩余量
    gravity_margin = (self.torque_limit - np.abs(G))
    return {
      "raw": tau_raw,
      "torque": torque,
      "ddq_c": ddq_c,
      "gravity": G,
      "gravity_margin": gravity_margin,
      "hold_feasible": bool(np.all(gravity_margin >= 0)),
      "saturated": bool(np.any(np.abs(tau_raw) > self.torque_limit)),
    }