"""对照Python与C++自适应停止轨迹搜索。"""

import subprocess
import sys
import numpy as np
from three_link_arm_kinematics.dynamics_model import ( DynamicsModel)
from three_link_arm_kinematics.operational_space_kinematics import ( OperationalSpaceKinematics)
from three_link_arm_kinematics.stop_trajectory_search import ( StopTrajectorySearch)

def probe( executable, q0, dq0, ddq0, budget=0.0):
  values = [ 9.8, budget,*q0, *dq0, *ddq0]
  process = subprocess.run(
    [executable],
    input=" ".join(map(str, values)),
    text=True,
    capture_output=True,
    check=True
  )
  tokens = process.stdout.split()
  if len(tokens) < 2:
    raise AssertionError("C++搜索输出异常")
  result = {
    "status": tokens[0],
    "search_ms": float(tokens[1])
  }
  if (
    not np.isfinite(result["search_ms"])
    or result["search_ms"] < 0.0
  ):
    raise AssertionError("搜索耗时异常")
  if result["status"] != "FEASIBLE":
    if len(tokens) != 2:
      raise AssertionError("失败时返回了无效轨迹")
    return result
  if len(tokens) != 16:
    raise AssertionError("搜索结果维度异常")
  data = np.array([
    float(v) for v in tokens[2:]
  ])
  if not np.all(np.isfinite(data)):
    raise AssertionError("搜索结果包含非有限值")

  result.update({
    "duration": data[0],
    "min_sigma": data[1],
    "peak_tau": data[2:5],
    "gravity": data[5:8],
    "gravity_margin": data[8:11],
    "q_stop": data[11:14]
  })
  return result

def main():
  executable = sys.argv[1]
  model = DynamicsModel()
  # 与在线OSC保持一致
  model.g = 9.8
  kin = OperationalSpaceKinematics()
  python_search = StopTrajectorySearch( model=model, kin=kin,torque_limit=5.3)
  q = [0.5, -0.8, 1.2]
  zero = [0.0, 0.0, 0.0]
  cases = [
    ( "normal", q, [0.12, -0.18, 0.09], [0.02, -0.03, 0.04], "FEASIBLE", 0.5),
    ( "extended", q, [-0.4, 0.0, 0.0], zero,"FEASIBLE", 0.6),
    ( "singularity", zero, zero, zero, "NO_FEASIBLE_DURATION", None),
    ("initial_limit",  [3.15, -0.8, 1.2], zero, zero, "NO_FEASIBLE_DURATION", None)
  ]

  tolerances = {
    "duration": 1e-12,
    "min_sigma": 1e-10,
    "peak_tau": 1e-7,
    "gravity": 1e-10,
    "gravity_margin": 1e-10,
    "q_stop": 1e-10
  }

  errors = { name: 0.0 for name in tolerances}
  for ( name, q0, dq0, ddq0, expected_status, expected_duration) in cases:

    # 关闭预算，只比较数学搜索结果
    expected = python_search.search( q0, dq0, ddq0, budget_ms=None)
    actual = probe( executable, q0, dq0, ddq0, budget=0.0)
    if expected["status"] != expected_status:
      raise AssertionError(f"{name}: Python搜索状态异常")
    if actual["status"] != expected["status"]:
      raise AssertionError(
        f"{name}: "
        f"Python={expected['status']}, "
        f"C++={actual['status']}"
      )

    if actual["status"] == "FEASIBLE":
      expected["q_stop"] = ( expected["sampler"].q_stop)
      if abs( actual["duration"] - expected_duration) > 1e-12:
        raise AssertionError( f"{name}: 停止时间不一致")
      for field, tolerance in tolerances.items():
        a = np.asarray(actual[field])
        b = np.asarray(expected[field])
        error = float(np.max(np.abs(a-b)))
        if (
          not np.isfinite(error)
          or error > tolerance
        ):
          raise AssertionError(
            f"{name} {field}: "
            f"error={error:.3e}"
          )
        errors[field] = max(errors[field], error)
      print( name, actual["status"],f"T={actual['duration']:.3f}s","PASS")
      print(
        "  Python search_ms="
        f"{expected['search_ms']:.3f}, "
        "C++ search_ms="
        f"{actual['search_ms']:.3f}"
      )
      print(
        "  min_sigma=",
        f"{actual['min_sigma']:.9f}"
      )
      print(
        "  peak_tau=",
        actual["peak_tau"].round(8)
      )
    else:
      print( name,  actual["status"], "PASS")

  # 单独检查预算耗尽行为
  # 使用极小预算使搜索无法完整执行
  timeout_result = probe(
    executable,
    q,
    [0.12, -0.18, 0.09],
    [0.02, -0.03, 0.04],
    budget=1e-12
  )

  if timeout_result["status"] != "SEARCH_TIMEOUT":
    raise AssertionError( "搜索预算耗尽未正确处理")
  print("timeout SEARCH_TIMEOUT PASS")
  print("\n最大绝对误差:")
  for name, error in errors.items():
    print(f"{name}: {error:.3e}")
  print(
    f"\n{len(cases)+1} / "
    f"{len(cases)+1} cases PASS"
  )


if __name__ == "__main__":
  main()