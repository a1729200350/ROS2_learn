import numpy as np
def evaluate_stop_polynomial(q0, dq0, ddq0, T, s):
  """计算停止轨迹参考状态，支持单点与批量广播计算。"""

  q = ( q0 + T*dq0*(s - s**3 + 0.5*s**4)+ T**2*ddq0*(0.5*s**2 - 2.0*s**3/3.0 + 0.25*s**4))
  dq = (dq0*(1.0 - 3.0*s**2 + 2.0*s**3) + T*ddq0*(s - 2.0*s**2 + s**3))
  ddq = ( dq0/T*(-6.0*s + 6.0*s**2) + ddq0*(1.0 - 4.0*s + 3.0*s**2))
  return q, dq, ddq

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
    # 位置与速度控制点
    q1 = self.q0 + T * self.dq0 / 4.0
    q_points = np.stack([self.q0, q1, self.q_stop])
    dq_points = np.stack([self.dq0, v1, np.zeros(3)])
    if np.any(np.abs(q_points) > position_limit):
      raise ValueError("停止轨迹位置限位检查失败")
    if np.any(np.abs(dq_points) > velocity_limit):
      raise ValueError("停止轨迹速度限位检查失败")
    # 根据实际停止轨迹的解析加速度计算最大值
    # ddq(s) = a*s^2 + b*s + c
    a = 6.0 * self.dq0 / T + 3.0 * self.ddq0
    b = -6.0 * self.dq0 / T - 4.0 * self.ddq0
    c = self.ddq0
    # 二次函数在区间 [0,1] 的端点值
    max_abs_ddq = np.maximum( np.abs(c), np.abs(a + b + c))
    # 检查区间内部的极值点
    for i in range(3):
      if abs(a[i]) > 1e-12:
        s_peak = -b[i] / (2.0 * a[i])
        if 0.0 < s_peak < 1.0:
          peak = ( a[i] * s_peak**2 + b[i] * s_peak + c[i])
          max_abs_ddq[i] = max(max_abs_ddq[i],abs(peak))
    if np.any(max_abs_ddq > acceleration_limit + 1e-9):
      i = int(np.argmax(max_abs_ddq))
      raise ValueError(
        f"停止轨迹加速度限位检查失败: "
        f"joint_index={i}, "
        f"max_abs={max_abs_ddq[i]:.6f}, "
        f"limit={acceleration_limit:.6f}"
      )

  # 采样停止轨迹
  def sample(self, t):
    """根据实际时间采样停止轨迹。"""

    if not np.isfinite(t):
      raise ValueError("停止轨迹采样时间不合法")
    T = self.duration
    s = np.clip(t / T, 0.0, 1.0)
    return evaluate_stop_polynomial(self.q0, self.dq0, self.ddq0, T, s)