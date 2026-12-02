
"""
关节空间奇异回避路径优化器。

负责：
1. 关节空间几何路径生成
2. 最小奇异值检查
3. 静态重力力矩检查
4. 中间构型搜索

不负责时间参数化、碰撞检查和实时控制。
"""
import numpy as np
class SingularityPathOptimizer:
  def __init__( self, kin, model, sigma_target=0.08, gravity_limit=5.0, joint_limit=3.14,grid_limit=1.5,grid_step=0.1,sample_count=201):
    self.kin = kin
    self.model = model
    self.sigma_target = float(sigma_target)
    self.gravity_limit = float(gravity_limit)
    self.joint_limit = float(joint_limit)
    self.grid_limit = float(grid_limit)
    self.grid_step = float(grid_step)
    # 几何路径采样参数
    self.s = np.linspace( 0.0, 1.0, sample_count)
    # 中间构型搜索网格
    self.grid = np.linspace( -self.grid_limit,self.grid_limit,int(round( 2 * self.grid_limit / self.grid_step)) + 1)
  @staticmethod
  def _joint_vector(q):
    q = np.asarray(q, dtype=float)
    if q.shape != (3,):
      raise ValueError("关节构型必须包含三个元素")
    if not np.all(np.isfinite(q)):
      raise ValueError("关节构型包含非法数值")
    return q
  
  def line_path(self, qa, qb):
    """生成两个关节构型之间的直线路径。"""
    return ( qa[None, :] + self.s[:, None] * (qb - qa)[None, :])
  
  def make_path(self, waypoints):
    """将多个关键构型连接为几何路径。"""
    segments = []
    for i in range(len(waypoints) - 1):
      segment = self.line_path( waypoints[i], waypoints[i + 1])
      # 避免重复记录连接点
      if i > 0:
        segment = segment[1:]
      segments.append(segment)
    return np.vstack(segments)
  
  def sigma_values(self, q_path):
    """批量计算路径上的最小奇异值。"""

    return np.linalg.svd(
      self.kin.jacobian(q_path),
      compute_uv=False
    )[..., -1]

  def gravity_values(self, q_path):
    """计算路径上的静态重力力矩。"""

    return np.stack([
      self.model.calculate_gravity(q)
      for q in q_path
    ])

  def evaluate_path(self, waypoints):
    """检查整条离散几何路径。"""

    waypoints = np.asarray( waypoints, dtype=float)
    path = self.make_path(waypoints)
    sigma = self.sigma_values(path)
    gravity = self.gravity_values(path)
    peak_q = np.max( np.abs(path), axis=0)
    peak_gravity = np.max(np.abs(gravity), axis=0)
    min_sigma = float(np.min(sigma))
    length = float(np.sum( np.linalg.norm(np.diff(waypoints, axis=0), axis=1)))
    feasible = bool(
      np.all(np.isfinite(sigma))
      and np.all(np.isfinite(gravity))
      and np.all(peak_q <= self.joint_limit)
      and min_sigma >= self.sigma_target
      and np.all( peak_gravity <= self.gravity_limit))
    return {
      "feasible": feasible,
      "waypoints": waypoints.copy(),
      "min_sigma": min_sigma,
      "peak_gravity": peak_gravity,
      "path_length": length
    }

  def optimize(self, q_start, q_goal):
    """生成满足几何约束的候选路径。"""

    q_start = self._joint_vector(q_start)
    q_goal = self._joint_vector(q_goal)
    # 首先检查起点和终点
    endpoints = np.stack([q_start, q_goal])
    if np.any( np.abs(endpoints) > self.joint_limit):
      raise ValueError("起终点关节位置超限")
    if np.min( self.sigma_values(endpoints)) < self.sigma_target:
      raise ValueError("起终点奇异值余量不足")
    if np.max(np.abs(self.gravity_values(endpoints))) > self.gravity_limit:
      raise ValueError("起终点静态重力力矩超限")
    # 直接路径已经满足约束时，不增加中间点
    direct = self.evaluate_path(endpoints)
    if direct["feasible"]:
      direct["strategy"] = "DIRECT"
      direct["candidate_count"] = 0
      return direct
    # 第一关节暂时固定为起终点平均值
    q1_mid = 0.5 * ( q_start[0] + q_goal[0])
    candidates = []
    # 搜索第二、第三关节中间构型
    for q2 in self.grid:
      for q3 in self.grid:
        q_mid = np.array([ q1_mid, q2, q3])
        waypoints = np.stack([ q_start, q_mid, q_goal])
        path = self.make_path(waypoints)
        if np.max(np.abs(path)) > self.joint_limit:
          continue
        sigma = self.sigma_values(path)
        if not np.all(np.isfinite(sigma)):
          continue
        min_sigma = float(np.min(sigma))
        if min_sigma < self.sigma_target:
          continue
        length = float(np.linalg.norm(q_mid - q_start)+ np.linalg.norm(q_goal - q_mid))
        candidates.append((length, min_sigma, waypoints))
    # 优先选择较短的路径
    # 相同长度时优先选择奇异值余量大的路径
    candidates.sort( key=lambda item: (item[0], -item[1]))
    # 对候选路径进行静态重力检查
    for _, _, waypoints in candidates:
      result = self.evaluate_path(waypoints)
      if result["feasible"]:
        result["strategy"] = "WAYPOINT"
        result["candidate_count"] = len(candidates)
        return result
    # 不允许自动降低安全约束
    raise RuntimeError("当前搜索范围内没有可行的几何路径")
