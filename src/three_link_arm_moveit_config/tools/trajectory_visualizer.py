import time
import numpy as np
from collections import deque
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.qos import ( QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data)
from three_link_arm_kinematics.trajectory_sampler import ( TrajectorySampler)

class TrajectoryVisualizer:
  def __init__(self, node):
    self.node = node
    # 复用现有正运动学模型
    self.kin = node.core.controller.kinematics
    self.parser = node.validator.parser
    self.frame_id = "arm_base"
    # 三种末端轨迹
    self.original_points = []
    self.reference_points = []
    self.actual_points = deque(maxlen=3000)
    # 执行状态
    self.status = "IDLE"
    self.recording = False
    # 实际路径显示频率20Hz
    self.sample_period = 0.05
    self.last_sample_time = 0.0
    # 保留最近一次可视化消息
    qos = QoSProfile(
      depth=1,
      reliability=ReliabilityPolicy.RELIABLE,
      durability=DurabilityPolicy.TRANSIENT_LOCAL
    )

    self.publisher = node.create_publisher( MarkerArray, "/osc_trajectory_markers", qos)
    # 接收实际关节反馈
    self.subscription = node.create_subscription(
      JointState,
      "/joint_states",
      self.joint_state_callback,
      qos_profile_sensor_data
    )

  # 通过正运动学获得末端坐标
  def make_point(self, q):
    xy = self.kin.forward_kinematics(q)
    if not np.all(np.isfinite(xy)):
      raise ValueError("末端坐标包含非法数值")
    point = Point()
    point.x = float(xy[0])
    point.y = float(xy[1])
    point.z = 0.0
    return point

  # 对完整五次插值轨迹进行采样
  def sample_trajectory(self, trajectory):
    data = self.parser.parse(trajectory)
    sampler = TrajectorySampler(data)
    # 显示采样间隔20ms
    times = self.node.validator.sample_times( sampler, 0.02)
    q, _, _ = sampler.sample(times)
    return [ self.make_point(qi) for qi in q]
  
  # 开始新的规划显示
  def start_plan(self, trajectory):
    self.recording = False
    self.original_points = []
    self.reference_points = []
    self.actual_points.clear()
    self.status = "VALIDATING"
    self.original_points = ( self.sample_trajectory(trajectory))
    self.publish()

  # 设置优化轨迹并开始记录实际路径
  def start_execution(self, trajectory, q_actual):
    self.reference_points = ( self.sample_trajectory(trajectory) )
    self.actual_points.clear()
    self.actual_points.append( self.make_point(q_actual) )
    self.status = "EXECUTING"
    self.last_sample_time = time.monotonic()
    self.recording = True
    self.publish()

  # 接收实际关节反馈
  def joint_state_callback(self, msg):
    if not self.recording:
      return

    now = time.monotonic()
    if now - self.last_sample_time < self.sample_period:
      return

    try:
      indices = [ msg.name.index(name) for name in self.parser.joint_names ]
      q = np.array([ msg.position[i] for i in indices ])
      if not np.all(np.isfinite(q)):
        return

      point = self.make_point(q)
      self.actual_points.append(point)
      self.last_sample_time = now
      self.publish()

    except (ValueError, IndexError):
      return
    except Exception as exc:
      # 可视化异常不影响控制任务
      self.recording = False
      self.node.get_logger().warning( f"轨迹显示已暂停: {exc}")

  # 创建末端路径线条
  def make_line( self, namespace, points, color, width):

    marker = Marker()
    marker.header.frame_id = self.frame_id
    marker.ns = namespace
    marker.id = 0
    marker.type = Marker.LINE_STRIP
    marker.pose.orientation.w = 1.0
    if len(points) < 2:
      marker.action = Marker.DELETE
      return marker
    marker.action = Marker.ADD
    marker.scale.x = float(width)
    marker.color.r = float(color[0])
    marker.color.g = float(color[1])
    marker.color.b = float(color[2])
    marker.color.a = 1.0
    marker.points = list(points)
    return marker

  # 创建执行状态文字
  def make_status(self):
    marker = Marker()
    marker.header.frame_id = self.frame_id
    marker.ns = "execution_status"
    marker.id = 0
    marker.type = Marker.TEXT_VIEW_FACING
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    # 状态文字放在机械臂基座附近
    marker.pose.position.x = 0.15
    marker.pose.position.y = 0.15
    marker.pose.position.z = 0.05
    marker.scale.z = 0.055
    colors = {
      "IDLE": (0.7, 0.7, 0.7),
      "VALIDATING": (1.0, 0.7, 0.1),
      "EXECUTING": (0.2, 0.6, 1.0),
      "SUCCEEDED": (0.1, 0.8, 0.2),
      "CANCELED": (1.0, 0.7, 0.1),
      "FAILED": (1.0, 0.2, 0.2),
      "UNKNOWN": (1.0, 0.2, 0.2)
    }

    color = colors.get( self.status, colors["UNKNOWN"] )
    marker.color.r = color[0]
    marker.color.g = color[1]
    marker.color.b = color[2]
    marker.color.a = 1.0
    marker.text = self.status
    return marker

  # 发布完整可视化消息
  def publish(self):
    message = MarkerArray()
    message.markers = [
      # 灰色：原始规划路径
      self.make_line( "original_path", self.original_points, (0.6, 0.6, 0.6), 0.014),
      # 蓝色：优化参考路径
      self.make_line( "reference_path", self.reference_points, (0.1, 0.4, 1.0), 0.009),
      # 绿色：实际运动路径
      self.make_line( "actual_path", self.actual_points, (0.1, 1.0, 0.2), 0.004),
      self.make_status()
    ]
    self.publisher.publish(message)
    
  # 结束记录并保留最终路径
  def finish(self, status):
    self.recording = False
    self.status = status
    self.publish()