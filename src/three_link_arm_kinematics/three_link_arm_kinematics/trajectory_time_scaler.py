
"""
几何路径时间参数化模块。

采用分段五次多项式，
生成位置、速度、加速度连续的ROS2轨迹。

各段连接点速度和加速度均为零。
"""

import numpy as np
from trajectory_msgs.msg import ( JointTrajectory, JointTrajectoryPoint)
class TrajectoryTimeScaler:
  def __init__( self, velocity_limit=0.2, acceleration_limit=0.1, sample_period_ms=100):
    self.velocity_limit = float(velocity_limit)
    self.acceleration_limit = float(acceleration_limit)
    self.sample_period_ms = int( sample_period_ms)
    if (
      not np.isfinite(self.velocity_limit)
      or not np.isfinite(self.acceleration_limit)
      or self.velocity_limit <= 0.0
      or self.acceleration_limit <= 0.0
      or self.sample_period_ms <= 0
    ):
      raise ValueError("时间参数化配置不合法")

  def segment_duration_ms(self, qa, qb):
    """根据速度和加速度约束计算分段时间。"""

    delta = np.abs(qb - qa)
    # 五次多项式最大速度约束
    Tv = np.max( 1.875 * delta / self.velocity_limit)
    # 五次多项式最大加速度约束
    Ta = np.max( np.sqrt((10.0 / np.sqrt(3.0)) * delta / self.acceleration_limit))
    duration_ms = max(Tv, Ta) * 1000.0
    # 向上取整，保证不会因时间舍入而超限
    steps = max( 1, int(np.ceil( duration_ms / self.sample_period_ms)))
    return steps * self.sample_period_ms

  def generate( self, waypoints, joint_names=None, frame_id="base_link"):
    """生成带时间信息的关键轨迹点。"""

    waypoints = np.asarray(waypoints, dtype=float)
    if ( waypoints.ndim != 2 or waypoints.shape[1] != 3 or len(waypoints) < 2):
      raise ValueError("几何路径格式不正确")
    if not np.all(np.isfinite(waypoints)):
      raise ValueError("几何路径包含非法数值")
    # 几何优化器始终使用固定关节顺序
    expected_names = ( "joint1", "joint2", "joint3")
    if joint_names is None:
      joint_names = expected_names
    if tuple(joint_names) != expected_names:
      raise ValueError("关节顺序不正确")
    trajectory = JointTrajectory()
    trajectory.header.frame_id = frame_id
    trajectory.joint_names = list(joint_names)
    offset_ms = 0
    segment_durations = []
    # 只生成关键点，不重复实现五次插值
    for i, q in enumerate(waypoints):
      if i > 0:
        T_ms = self.segment_duration_ms( waypoints[i - 1], q)
        segment_durations.append( T_ms / 1000.0)
        offset_ms += T_ms
      point = JointTrajectoryPoint()
      point.positions = q.tolist()
      point.velocities = [0.0] * 3
      point.accelerations = [0.0] * 3
      sec, remainder_ms = divmod(offset_ms, 1000)
      point.time_from_start.sec = sec
      point.time_from_start.nanosec = ( remainder_ms * 1000000)
      trajectory.points.append(point)
    return { "trajectory": trajectory, "duration": offset_ms / 1000.0,"segment_durations": segment_durations}
  