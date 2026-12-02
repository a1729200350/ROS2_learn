
"""
正常规划轨迹的统一验证模块。

复用已有轨迹解析、采样、
奇异值检查及批量逆动力学算法。

不负责轨迹执行和实时控制。
"""

import numpy as np
from .trajectory_parser import TrajectoryParser
from .trajectory_sampler import TrajectorySampler
class TrajectoryValidator:
  def __init__(self,core,sigma_target=0.08,velocity_limit=0.2, acceleration_limit=0.1,sample_period=0.001,collision_period=0.05):

    # 复用已有控制核心的模型和检查接口
    self.core = core
    self.model = core.osc.dynamics
    self.parser = TrajectoryParser()
    self.sigma_target = float(sigma_target)
    self.velocity_limit = min( float(velocity_limit), self.parser.velocity_limit)
    self.acceleration_limit = min(float(acceleration_limit),self.parser.acceleration_limit)
    self.sample_period = float(sample_period)
    self.collision_period = float(collision_period)
    # 规划目标不能低于控制器保护线
    if (
      not np.isfinite(self.sigma_target)
      or self.sigma_target < core.MIN_TASK_SIGMA
    ):
      raise ValueError("规划奇异值阈值不合法")
    for value in (
      self.velocity_limit,
      self.acceleration_limit,
      self.sample_period,
      self.collision_period
    ):
      if not np.isfinite(value) or value <= 0:
        raise ValueError("轨迹验证参数不合法")
      
  @staticmethod
  def sample_times(sampler, period):
    """生成检查时间，包含所有路点及终点。"""

    return np.union1d(
      sampler.t,
      np.arange(
        0.0,
        sampler.duration,
        period
      )
    )

  def validate_reference(self, trajectory):
    """检查轨迹实际插值及逆动力学需求。"""

    # 复用轨迹解析器
    data = self.parser.parse(trajectory)
    # 复用已有五次Hermite采样器
    sampler = TrajectorySampler(data)
    # 复用原有参考轨迹奇异值检查
    min_sigma = (self.core.check_reference_singularity( sampler,self.sample_period))
    # 规划层采用更高的奇异值余量
    if (not np.isfinite(min_sigma) or min_sigma < self.sigma_target):
      raise ValueError( f"规划奇异值余量不足: " f"{min_sigma:.6f}")
    # 使用实际插值轨迹进行检查
    times = self.sample_times( sampler,self.sample_period)
    q, dq, ddq = sampler.sample(times)
    if not all(np.all(np.isfinite(a)) for a in (q, dq, ddq)):
      raise ValueError("参考轨迹包含非法数值")
    peak_q = np.max(np.abs(q), axis=0)
    peak_dq = np.max(np.abs(dq), axis=0)
    peak_ddq = np.max(np.abs(ddq), axis=0)
    # 检查整个插值轨迹，而不只是关键点
    if np.any( peak_q > self.parser.position_limit + 1e-9):
      raise ValueError("插值轨迹关节位置超限")
    if np.any( peak_dq > self.velocity_limit + 1e-9):
      raise ValueError("插值轨迹关节速度超限")
    if np.any( peak_ddq > self.acceleration_limit + 1e-9):
      raise ValueError("插值轨迹关节加速度超限")
    # 复用公共批量逆动力学
    tau = (self.model.calculate_inverse_dynamics_batch( q, dq, ddq ) )
    if not np.all(np.isfinite(tau)):
      raise ValueError("参考力矩包含非法数值")
    peak_tau = np.max(np.abs(tau), axis=0)
    # 直接使用控制核心的力矩限制
    torque_margin = (self.core.torque_limit - peak_tau)
    if np.any(torque_margin < 0.0):
      raise ValueError("参考逆动力学力矩超限")
    return {
      "reference_valid": True,
      "sampler": sampler,
      "duration": sampler.duration,
      "sample_count": len(times),
      "min_sigma": min_sigma,
      "peak_q": peak_q,
      "peak_dq": peak_dq,
      "peak_ddq": peak_ddq,
      "peak_tau": peak_tau,
      "torque_margin": torque_margin
    }

  def validate_collision(self, sampler, check_state):
    """
    检查离散轨迹状态的碰撞约束。

    check_state由MoveIt接口提供，
    接收关节名称和位置，
    返回状态是否有效。
    """

    times = self.sample_times( sampler,self.collision_period)
    q, _, _ = sampler.sample(times)
    joint_names = list( self.parser.joint_names)
    for t, qi in zip(times, q):
      valid = check_state(joint_names, qi.tolist())
      # 服务异常或无效状态均不允许执行
      if valid is not True:
        raise ValueError( f"MoveIt状态检查未通过: " f"t={t:.3f}s, " f"q={qi.round(6)}")
    return {"collision_valid": True,"sample_count": len(times)}
