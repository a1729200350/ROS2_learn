import time
import numpy as np
from .stop_trajectory_sampler import StopTrajectorySampler
class StopTrajectorySearch:
  """自适应停止时间搜索与参考轨迹可行性检查。"""
  def __init__(self, model, kin, torque_limit=5.3):
    self.model = model
    self.kin = kin
    self.torque_limit = float(torque_limit)
    self.min_sigma = 0.005
    self.min_duration_ms = 500
    self.max_duration_ms = 3000
    self.duration_step_ms = 5

  # 批量停止轨迹采样
  def sample_batch(self, q0, dq0, ddq0, T, s):
    q = (q0+ T*dq0*(s-s**3+0.5*s**4)+ T**2*ddq0*(0.5*s**2-2*s**3/3+0.25*s**4))
    dq = (dq0*(1-3*s**2+2*s**3) + T*ddq0*(s-2*s**2+s**3))
    ddq = (dq0/T*(-6*s+6*s**2) + ddq0*(1-4*s+3*s**2))
    return q, dq, ddq

  # 批量逆动力学计算
  def inverse_dynamics_batch(self, q, dq, ddq):
    model = self.model
    theta = np.cumsum(q, axis=1)
    omega = np.cumsum(dq, axis=1)
    alpha = np.cumsum(ddq, axis=1)

    e = np.stack([np.cos(theta), np.sin(theta)], axis=-1)
    n = np.stack([ -np.sin(theta), np.cos(theta)], axis=-1)
    acc = ( alpha[..., None]*n - omega[..., None]**2*e)
    weights = np.array([
      [model.r1, 0, 0],
      [model.L1, model.r2, 0],
      [model.L1, model.L2, model.r3]
    ])
    masses = [model.m1, model.m2, model.m3]
    inertia = [model.I1, model.I2, model.I3]
    tau = np.zeros_like(q)
    for i in range(3):
      w = weights[i, :i+1]
      a = np.einsum("k,nkd->nd", w, acc[:, :i+1])
      F = masses[i]*( a + np.array([model.g, 0.0]))
      moment = w*np.einsum( "nkd,nd->nk", n[:, :i+1], F)
      tau[:, :i+1] += (
        np.cumsum( moment[:, ::-1], axis=1)[:, ::-1]
        + inertia[i]*alpha[:, i, None]
      )
    return tau
  # 解析最小奇异值，用于快速排除候选
  def min_sigma_batch(self, q):
    L1 = self.kin.L1
    L2 = self.kin.L2
    L3 = self.kin.L3
    q2 = q[..., 1]
    q3 = q[..., 2]
    u = L1*L2*np.sin(q2)
    v = L1*L3*np.sin(q2+q3)
    w = L2*L3*np.sin(q3)
    det = ( (u+v)**2 + (v+w)**2 + w**2)
    trace = (
      L1**2 + 2*L2**2 + 3*L3**2
      + 2*L1*L2*np.cos(q2)
      + 2*L1*L3*np.cos(q2+q3)
      + 4*L2*L3*np.cos(q3)
    )
    lambda_max = 0.5*(trace + np.sqrt( np.maximum(trace**2-4*det, 0)))
    return np.sqrt(det/lambda_max)

  # 单个候选完整可行性检查
  def check_candidate(self, q0, dq0, ddq0, ms):
    T = ms/1000.0
    sampler = StopTrajectorySampler( q0, dq0, ddq0, duration=T)
    # 位置、速度、加速度限制
    try:
      sampler.validate_limits()
    except ValueError:
      return None
    # 停止目标静态保持能力
    G = self.model.calculate_gravity(sampler.q_stop)
    if np.any(np.abs(G) > self.torque_limit):
      return None
    # 完整1ms参考采样
    s = np.linspace(0, 1, ms+1)[:, None]
    q, dq, ddq = self.sample_batch( q0, dq0, ddq0, T, s)
    # 完整奇异性检查保留原SVD方法
    sigma = np.linalg.svd(self.kin.jacobian(q),compute_uv=False)[:, -1]
    min_sigma = float(np.min(sigma))
    if min_sigma < self.min_sigma:
      return None
    # 动态力矩检查
    tau = self.inverse_dynamics_batch( q, dq, ddq)
    peak_tau = np.max(np.abs(tau), axis=0)
    if np.any(peak_tau > self.torque_limit):
      return None
    return {
      "status": "FEASIBLE",
      "sampler": sampler,
      "duration": T,
      "min_sigma": min_sigma,
      "peak_tau": peak_tau,
      "gravity": G,
      "gravity_margin":
        self.torque_limit-np.abs(G)
    }

  # 自适应停止时间搜索
  def search(self, q0, dq0, ddq0, budget_ms=5.0):
    start = time.perf_counter()
    q0, dq0, ddq0 = [
      np.asarray(v, dtype=float)
      for v in (q0, dq0, ddq0)
    ]

    # 检查输入是否合法
    for v in (q0, dq0, ddq0):
      if v.shape != (3,) or not np.all(np.isfinite(v)):
        raise ValueError("停止搜索初始状态不合法")
    if budget_ms is not None:
      if not np.isfinite(budget_ms) or budget_ms <= 0:
        raise ValueError("搜索时间预算不合法")
    def elapsed_ms():
      return (time.perf_counter()-start)*1000
    def expired():
      return (
        budget_ms is not None
        and elapsed_ms() >= budget_ms
      )
    def finish(result):
      result["search_ms"] = elapsed_ms()
      return result
    def timeout():
      return finish({
        "status": "SEARCH_TIMEOUT",
        "sampler": None,
        "reason": "停止候选搜索预算耗尽"
      })
    def no_feasible(reason):
      return finish({
        "status": "NO_FEASIBLE_DURATION",
        "sampler": None,
        "reason": reason
      })
    # 初始状态超限，延长停止时间也无法消除
    if np.any(np.abs(q0) > 3.14):
      return no_feasible("初始位置超限")
    if np.any(np.abs(dq0) > 2.0):
      return no_feasible("初始速度超限")
    if np.any(np.abs(ddq0) > 1.0+1e-9):
      return no_feasible("初始加速度超限")
    if expired():
      return timeout()
    # 优先检查最短候选
    result = self.check_candidate( q0, dq0, ddq0, self.min_duration_ms)
    if expired():
      return timeout()
    if result is not None:
      return finish(result)

    # 剩余停止时间候选
    ms = np.arange(
      self.min_duration_ms+self.duration_step_ms,
      self.max_duration_ms+1,
      self.duration_step_ms
    )
    T = ms[:, None, None]/1000.0
    # 41点必须取自原始1ms采样网格
    s = (
      np.round(
        ms[:, None]*np.linspace(0, 1, 41)
      )/ms[:, None]
    )[..., None]
    q, _, _ = self.sample_batch(q0, dq0, ddq0, T, s)
    sigma = self.min_sigma_batch(q)
    # 数值余量仅用于预筛查
    mask = ( np.min(sigma, axis=1) >= self.min_sigma-1e-12)
    if expired():
      return timeout()
    # 按时间从短到长进行完整检查
    for duration_ms in ms[mask]:
      if expired():
        return timeout()
      result = self.check_candidate( q0, dq0, ddq0,int(duration_ms))
      if expired():
        return timeout()
      if result is not None:
        return finish(result)
    return no_feasible( "全部停止时间候选未通过可行性检查")
