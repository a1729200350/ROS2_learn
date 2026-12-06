"""对照Python与C++停止轨迹及限位检查。"""

import subprocess
import sys
import numpy as np
from three_link_arm_kinematics.stop_trajectory_sampler import (StopTrajectorySampler)

def python_limit_status(sampler):
  """获取原Python限位检查结果。"""
  try:
    sampler.validate_limits()
    return "OK"

  except ValueError as exc:
    message = str(exc)
    # 优先判断加速度，避免被速度限位匹配
    if "加速度限位" in message:
      return "ACCELERATION"

    if "速度限位" in message:
      return "VELOCITY"

    if "位置限位" in message:
      return "POSITION"
    raise


def main():
  executable = sys.argv[1]
  q = [0.5, -0.8, 1.2]
  zero = [0.0, 0.0, 0.0]
  # 名称、初始位置、初始速度、
  # 初始加速度、停止时间、预期限位状态
  cases = [
    ( "normal", q, [0.12, -0.18, 0.09], [0.02, -0.03, 0.04], 0.5, "OK"),
    ("reverse", q, [0.05, -0.02, 0.0], [-0.8, 0.4, 0.2], 1.0, "OK"),
    ( "stationary", q, zero, zero,  0.5, "OK"),
    ( "position_limit", [3.13, -0.8, 1.2], [0.1, 0.0, 0.0], zero, 0.5, "POSITION"),
    ( "velocity_limit", q,[2.1, 0.0, 0.0], zero,  0.5, "VELOCITY"),
    ( "acceleration_limit", q, [0.5, 0.0, 0.0], zero, 0.5, "ACCELERATION")
  ]

  errors = np.zeros(3)
  stop_error = 0.0
  sample_count = 0
  for ( name,q0,dq0,ddq0,duration, expected_status) in cases:

    # 原Python停止采样器
    python_sampler = StopTrajectorySampler( q0, dq0, ddq0, duration=duration)

    ref_status = python_limit_status( python_sampler)

    if ref_status != expected_status:
      raise AssertionError(
        f"{name}: Python限位状态异常, "
        f"expected={expected_status}, "
        f"actual={ref_status}, "
        f"dq0={dq0}, ddq0={ddq0}, "
        f"duration={duration}"
      )

    # 101个区间内采样点
    # 加上两个区间外采样点
    times = np.concatenate([[-0.01], np.linspace(0.0, duration, 101), [duration + 0.01]])

    values = [duration, *q0, *dq0, *ddq0, *times]
    result = subprocess.run(
      [executable],
      input=" ".join(map(str, values)),
      text=True,
      capture_output=True,
      check=True
    )
    lines = result.stdout.strip().splitlines()
    if len(lines) != len(times) + 1:
      raise AssertionError(f"{name}: 输出数量异常")
    # 第一行是限位结果和停止位置
    header = lines[0].split()
    if len(header) != 4:
      raise AssertionError("停止位置输出异常")
    actual_status = header[0]
    if actual_status != ref_status:
      raise AssertionError(
        f"{name}: 限位状态不一致，"
        f"Python={ref_status}, "
        f"C++={actual_status}"
      )
    actual_stop = np.array([ float(v) for v in header[1:]])
    if not np.all(np.isfinite(actual_stop)):
      raise AssertionError("停止位置非有限值")
    stop_error = max(
      stop_error,
      float(np.max(np.abs( actual_stop - python_sampler.q_stop)))
    )

    # 比较全部采样结果
    for t, line in zip(times, lines[1:]):
      actual = np.array([ float(v) for v in line.split() ])

      if ( actual.shape != (9,)or not np.all(np.isfinite(actual))):
        raise AssertionError("采样输出异常")
      expected = np.concatenate( python_sampler.sample(t))
      difference = np.abs( actual - expected).reshape(3, 3)
      errors = np.maximum( errors, np.max(difference, axis=1))
      sample_count += 1
    print( name, actual_status,"PASS")

  tolerances = np.array([ 1e-10,1e-10, 1e-9])

  if np.any(errors > tolerances):
    raise AssertionError( f"停止轨迹回归失败: {errors}")
  if stop_error > 1e-10:
    raise AssertionError( "最终停止位置不一致")
  print("\n采样总数:", sample_count)
  print("\n最大绝对误差:")
  for name, error in zip( ("q", "dq", "ddq"), errors):
    print(f"{name}: {error:.3e}")

  print(f"q_stop: {stop_error:.3e}")
  print( f"\n{len(cases)} / {len(cases)} cases PASS")

if __name__ == "__main__":
  main()