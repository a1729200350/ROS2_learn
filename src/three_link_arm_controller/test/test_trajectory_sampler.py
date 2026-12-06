"""对照Python与C++五次Hermite轨迹插值。"""

import subprocess
import sys
import numpy as np
from three_link_arm_kinematics.trajectory_parser import (TrajectoryData)
from three_link_arm_kinematics.trajectory_sampler import ( TrajectorySampler)

def main():
  executable = sys.argv[1]
  # 三个轨迹点，两个不等长的插值区间
  t = np.array([ 0.0, 0.6, 1.4])
  q = np.array([
    [0.5, -0.8, 1.2],
    [0.56, -0.73, 1.15],
    [0.62, -0.68, 1.10]
  ])
  dq = np.array([
    [0.0, 0.0, 0.0],
    [0.10, 0.08, -0.06],
    [0.0, 0.0, 0.0]
  ])
  ddq = np.array([
    [0.0, 0.0, 0.0],
    [0.02, -0.03, 0.04],
    [0.0, 0.0, 0.0]
  ])
  data = TrajectoryData(
    t=t,
    q=q,
    dq=dq,
    ddq=ddq,
    joint_names=( "joint1", "joint2", "joint3")
  )

  # 原有Python插值器作为数值参考
  python_sampler = TrajectorySampler(data)
  # 包含均匀采样点及全部轨迹节点
  sample_times = np.unique(
    np.concatenate([
      np.linspace(0.0, 1.4, 141),
      t,
      [0.599999, 0.600001]
    ])
  )

  # 增加两个非法采样时间
  all_times = np.concatenate([ sample_times, [-0.01, 1.41]])

  # 组织C++程序输入
  values = [len(t)]
  for i in range(len(t)):
    values.extend([ t[i], *q[i], *dq[i], *ddq[i]])

  values.extend(all_times)
  result = subprocess.run(
    [executable],
    input=" ".join(map(str, values)),
    text=True,
    capture_output=True,
    check=True
  )

  lines = result.stdout.strip().splitlines()
  if len(lines) != len(all_times):
    raise AssertionError("采样输出数量异常")
  errors = np.zeros(3)
  for sample_t, line in zip(all_times, lines):
    # 检查非法采样时间
    if sample_t < t[0] or sample_t > t[-1]:
      if line.strip() != "REJECTED":
        raise AssertionError("非法采样时间未拒绝")
      continue
    actual = np.array([ float(v) for v in line.split()])
    if (
      actual.shape != (9,)
      or not np.all(np.isfinite(actual))
    ):
      raise AssertionError("C++采样输出异常")
    expected = np.concatenate( python_sampler.sample(sample_t))

    difference = np.abs( actual - expected).reshape(3, 3)
    errors = np.maximum( errors, np.max(difference, axis=1))
  # 位置、速度及加速度误差
  tolerances = np.array([ 1e-10, 1e-10, 1e-9])
  if np.any(errors > tolerances):
    raise AssertionError( f"Trajectory regression failed: {errors}")
  print("正常采样数量:", len(sample_times))
  print("非法时间拒绝数量: 2")
  print("\n最大绝对误差:")
  for name, error in zip( ("q", "dq", "ddq"), errors):
    print(f"{name}: {error:.3e}")
  print("\nTrajectory sampler PASS")

if __name__ == "__main__":
  main()