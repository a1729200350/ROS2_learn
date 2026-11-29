import numpy as np
class StopTrajectorySampler:
  def __init__(self, q0, dq0, ddq0, duration=0.5):
    self.q0 = np.asarray(q0, dtype=float).copy()
    self.dq0 = np.asarray(dq0, dtype=float).copy()
    self.ddq0 = np.asarray(ddq0, dtype=float).copy()
    self.duration = float(duration)
    # 检查停止轨迹初始条件
    for data in (self.q0, self.dq0, self.ddq0):
      if data.shape != (3,) or not np.all(np.isfinite(data)):
        raise ValueError("停止轨迹初始状态不合法")
    if not np.isfinite(self.duration) or self.duration <= 0.0:
      raise ValueError("停止时间不合法")
    T = self.duration
    # 计算最终停止姿态
    self.q_stop = self.q0 + T * self.dq0 / 2.0 + T**2 * self.ddq0 / 12.0

  #补充停止轨迹限位检查
    # 检查整个停止轨迹的参考状态限位
  def validate_limits(self, position_limit=3.14, velocity_limit=2.0, acceleration_limit=1.0):
    T = self.duration
    v1 = self.dq0 + T * self.ddq0 / 3.0
    # Bézier 控制点
    q1 = self.q0 + T * self.dq0 / 4.0
    q_points = np.stack([self.q0, q1, self.q_stop])
    dq_points = np.stack([self.dq0, v1, np.zeros(3)])
    ddq_points = np.stack([self.ddq0, -3.0 * v1 / T, np.zeros(3)])
    if np.any(np.abs(q_points) > position_limit):
      raise ValueError("停止轨迹位置限位检查失败")
    if np.any(np.abs(dq_points) > velocity_limit):
      raise ValueError("停止轨迹速度限位检查失败")
    if np.any(np.abs(ddq_points) > acceleration_limit):
      raise ValueError("停止轨迹加速度限位检查失败")
  
  # 采样停止轨迹
  def sample(self, t):
    if not np.isfinite(t):
      raise ValueError("停止轨迹采样时间不合法")
    T = self.duration
    s = np.clip(t / T, 0.0, 1.0)
    q = self.q0 + T * self.dq0 * (s - s**3 + 0.5*s**4) + T**2 * self.ddq0 * (0.5*s**2 - 2.0*s**3/3.0 + 0.25*s**4)
    dq = self.dq0 * (1.0 - 3.0*s**2 + 2.0*s**3) + T * self.ddq0 * (s - 2.0*s**2 + s**3)
    ddq = self.dq0 / T * (-6.0*s + 6.0*s**2) + self.ddq0 * (1.0 - 4.0*s + 3.0*s**2)
    return q, dq, ddq