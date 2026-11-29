import numpy as np
from dataclasses import dataclass
@dataclass #@dataclass 定义一个专门存储轨迹数据的类，以后可以直接传递trajectory_data
class TrajectoryData:
  t: np.ndarray
  q: np.ndarray
  dq: np.ndarray
  ddq: np.ndarray
  joint_names: tuple

#创建 Parser 类
class TrajectoryParser:
  def __init__(self):
    self.joint_names = ("joint1", "joint2", "joint3")
    self.position_limit = 3.14
    self.velocity_limit = 2.0
    self.acceleration_limit = 1.0

  #实现轨迹解析函数
    # 解析并检查关节轨迹
  def parse(self, trajectory):
    names = list(trajectory.joint_names)
    points = trajectory.points

    # 检查关节名称和轨迹点数
    if len(names) != 3 or set(names) != set(self.joint_names):
      raise ValueError("关节名称不合法")
    if len(points) < 2:
      raise ValueError("轨迹点数量不足")

    # 建立关节顺序映射
    indices = [names.index(name) for name in self.joint_names]

    # 检查每个轨迹点的数据长度
    for p in points:
      if len(p.positions) != 3 or len(p.velocities) != 3 or len(p.accelerations) != 3:
        raise ValueError("轨迹点数据长度错误")
      if len(p.effort) != 0:
        raise ValueError("当前不支持外部力矩参考")

    # 转换为 NumPy 数组并重排关节顺序
    t = np.array([p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in points])
    q = np.array([p.positions for p in points])[:, indices]
    dq = np.array([p.velocities for p in points])[:, indices]
    ddq = np.array([p.accelerations for p in points])[:, indices]

    # 检查数值有效性
    if not all(np.all(np.isfinite(a)) for a in (t, q, dq, ddq)):
      raise ValueError("轨迹包含 NaN 或 Inf")

    # 检查时间
    if t[0] != 0.0 or np.any(np.diff(t) <= 0):
      raise ValueError("轨迹时间不合法")

    # 检查关节参考限制
    if np.any(np.abs(q) > self.position_limit + 1e-9):
      raise ValueError("关节位置超限")
    if np.any(np.abs(dq) > self.velocity_limit + 1e-9):
      raise ValueError("关节速度超限")
    if np.any(np.abs(ddq) > self.acceleration_limit + 1e-9):
      raise ValueError("关节加速度超限")

    return TrajectoryData(t, q, dq, ddq, self.joint_names)  