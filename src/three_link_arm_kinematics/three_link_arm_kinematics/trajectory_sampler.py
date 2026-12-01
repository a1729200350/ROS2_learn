import numpy as np
from .trajectory_parser import TrajectoryData

class TrajectorySampler:
  def __init__(self, data: TrajectoryData):
    self.data = data
    self.t = data.t
    self.duration = float(self.t[-1])
    self.segment_count = len(self.t) - 1
    self.coefficients = self.prepare_segments()
  #预计算全部插值系数
    # 预计算所有区间的五次 Hermite 系数
  def prepare_segments(self):
    coefficients = np.zeros((self.segment_count, 6, 3))

    for k in range(self.segment_count):
      h = self.t[k + 1] - self.t[k]
      q0, q1 = self.data.q[k], self.data.q[k + 1]
      v0, v1 = self.data.dq[k], self.data.dq[k + 1]
      acc0, acc1 = self.data.ddq[k], self.data.ddq[k + 1]
      delta = q1 - q0

      a0 = q0
      a1 = h * v0
      a2 = 0.5 * h**2 * acc0
      a3 = 10 * delta - 6 * h * v0 - 4 * h * v1 - 1.5 * h**2 * acc0 + 0.5 * h**2 * acc1
      a4 = -15 * delta + 8 * h * v0 + 7 * h * v1 + 1.5 * h**2 * acc0 - h**2 * acc1
      a5 = 6 * delta - 3 * h * (v0 + v1) - 0.5 * h**2 * acc0 + 0.5 * h**2 * acc1

      coefficients[k] = np.array([a0, a1, a2, a3, a4, a5])

    if not np.all(np.isfinite(coefficients)):
      raise ValueError("插值系数包含非法数值")

    return coefficients
  #实现在线采样函数
    # 根据当前轨迹时间计算期望状态
  def sample(self, t):
    t = np.asarray(t, dtype=float)
    if t.ndim > 1 or not np.all(np.isfinite(t)) or np.any(t < self.t[0]) or np.any(t > self.t[-1]):
      raise ValueError("采样时间超出轨迹范围")

    k = np.minimum(np.searchsorted(self.t, t, side="right") - 1, self.segment_count - 1)
    h = self.t[k + 1] - self.t[k]
    s = ((t - self.t[k]) / h)[..., None]
    h = h[..., None]
    a0, a1, a2, a3, a4, a5 = np.moveaxis(self.coefficients[k], -2, 0)

    q = (((((a5 * s + a4) * s + a3) * s + a2) * s + a1) * s + a0)
    dq = ((((5*a5 * s + 4*a4) * s + 3*a3) * s + 2*a2) * s + a1) / h
    ddq = (((20*a5 * s + 12*a4) * s + 6*a3) * s + 2*a2) / h**2

    return q, dq, ddq