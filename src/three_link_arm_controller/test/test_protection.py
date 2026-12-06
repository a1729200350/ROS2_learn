"""验证C++应急制动及奇异性预测。"""

import subprocess
import sys
import numpy as np
from three_link_arm_kinematics.dynamics_model import ( DynamicsModel)
from three_link_arm_kinematics.operational_space_kinematics import (OperationalSpaceKinematics)
from three_link_arm_kinematics.joint_emergency_brake import ( JointEmergencyBrake)

def run_probe(executable, commands):
  result = subprocess.run(
    [executable],
    input="\n".join(commands),
    text=True,
    capture_output=True,
    check=True
  )
  lines = result.stdout.strip().splitlines()
  if len(lines) != len(commands):
    raise AssertionError("保护模块输出数量异常")
  return lines
def make_command(mode, *values):
  return mode + " " + " ".join(map(str, values))
def check_error(actual, expected, tolerance):
  actual = np.asarray(actual, dtype=float)
  expected = np.asarray(expected, dtype=float)
  if actual.shape != expected.shape:
    raise AssertionError("输出维度不一致")
  error = float(np.max(np.abs(actual - expected)))
  if not np.isfinite(error) or error > tolerance:
    raise AssertionError(f"数值误差超限: {error:.3e}")
  return error
def test_brake(executable, model):
  brake = JointEmergencyBrake( model=model, torque_limit=5.3, kv=10.0)
  cases = [
    (
      "stationary",
      [0.5, -0.8, 1.2],
      [0.0, 0.0, 0.0]
    ),

    (
      "moving_saturated",
      [0.5, -0.8, 1.2],
      [0.12, -0.18, 0.09]
    ),

    (
      "singular_braking",
      [0.0, 0.0, 0.0],
      [0.2, 0.0, 0.0]
    ),

    (
      "gravity_infeasible",
      [1.5, 0.0, 0.0],
      [0.0, 0.0, 0.0]
    )
  ]

  commands = [ make_command("BRAKE", *q, *dq) for _, q, dq in cases]
  lines = run_probe(executable, commands)
  fields = ( "raw", "torque", "ddq_c", "gravity", "gravity_margin")
  errors = { field: 0.0 for field in fields}
  for (name, q, dq), line in zip(cases, lines):
    expected = brake.calculate(q, dq)
    tokens = line.split()
    if len(tokens) != 18 or tokens[0] != "OK":
      raise AssertionError(f"{name}: 输出异常")
    values = np.array([ float(v) for v in tokens[1:16]]).reshape(5, 3)
    for field, actual in zip(fields, values):
      error = check_error( actual,expected[field], 1e-8)
      errors[field] = max(errors[field], error)
    hold_feasible = bool(int(tokens[16]))
    saturated = bool(int(tokens[17]))
    if hold_feasible != expected["hold_feasible"]:
      raise AssertionError("静态保持状态不一致")
    if saturated != expected["saturated"]:
      raise AssertionError("力矩饱和状态不一致")
    print( name, f"hold={hold_feasible}", f"saturated={saturated}", "PASS")
  # 应急控制的实际反馈安全边界
  rejected = run_probe(executable, [
    "BRAKE 3.15 0 0 0 0 0",
    "BRAKE 0.5 -0.8 1.2 2.1 0 0"
  ])

  if rejected != ["REJECTED", "REJECTED"]:
    raise AssertionError("应急反馈限位未正确拒绝")
  print("emergency feedback limits PASS")
  print("\nBrake 最大绝对误差:")
  for field, error in errors.items():
    print(f"{field}: {error:.3e}")

def test_guard(executable, kin):
  cases = [
    (
      "safe_prediction",
      [0.5, -0.8, 1.2],
      [0.12, -0.18, 0.09]
    ),
    (
      "approaching_singularity",
      [0.0, 0.03, 0.0],
      [0.0, -1.0, 0.0]
    ),
    (
      "already_singular",
      [0.0, 0.0, 0.0],
      [0.0, 0.0, 0.0]
    )
  ]

  times = np.arange(31, dtype=float)*0.001
  commands = [make_command("GUARD", *q, *dq) for _, q, dq in cases]
  lines = run_probe(executable, commands)
  max_error = 0.0
  for (name, q, dq), line in zip(cases, lines):
    # 按原Action Server的预测方式计算
    q_pred = ( np.asarray(q)[None, :] + times[:, None]*np.asarray(dq)[None, :])
    J_pred = kin.jacobian(q_pred)
    sigmas = np.linalg.svd( J_pred, compute_uv=False)[:, -1]
    expected_sigma = np.min(sigmas)
    hits = np.flatnonzero(sigmas <= 0.005)
    expected_hit = ( times[hits[0]] if hits.size > 0 else -1.0)
    tokens = line.split()
    if len(tokens) != 4 or tokens[0] != "OK":
      raise AssertionError(f"{name}: 输出异常")
    sigma = float(tokens[1])
    hit = float(tokens[2])
    emergency = bool(int(tokens[3]))
    error = check_error( sigma, expected_sigma, 1e-10)
    max_error = max(max_error, error)
    check_error(hit, expected_hit, 1e-12)
    if emergency != bool(hits.size > 0):
      raise AssertionError("应急触发状态不一致")
    hit_text = (
      "NONE"
      if hit < 0.0
      else f"{hit*1000:.0f}ms"
    )
    print(
      name,
      f"hit={hit_text}",
      f"emergency={emergency}",
      "PASS"
    )
  print(f"\nGuard sigma error: {max_error:.3e}")


def test_trend(executable):
  # 使用非均匀时间间隔覆盖历史窗口更新
  samples = [
    (0.00, 0.065),
    (0.04, 0.061),
    (0.10, 0.055),
    (0.13, 0.052),
    (0.18, 0.047),
    (0.25, 0.080)
  ]

  commands = [
    make_command("TREND", t, sigma)
    for t, sigma in samples
  ]

  # 验证新轨迹开始后清除历史记录
  commands.extend(["RESET", "TREND 0.0 0.065"])
  lines = run_probe(executable, commands)
  history = []
  max_error = 0.0
  for (t, sigma), line in zip(samples, lines):
    # 按原Action Server的趋势算法计算
    history.append((t, sigma))
    target = t - 0.1
    while (
      len(history) >= 2
      and history[1][0] <= target + 1e-9
    ):
      history.pop(0)
    old_t, old_sigma = history[0]
    dt = t - old_t
    expected_eta = None
    if dt >= 0.1 - 1e-9:
      rate = (old_sigma - sigma)/dt
      if rate > 0.0:
        expected_eta = (sigma - 0.005)/rate
    tokens = line.split()
    if len(tokens) != 3 or tokens[0] != "OK":
      raise AssertionError("趋势预测输出异常")
    if expected_eta is None:
      if tokens[1] != "NONE":
        raise AssertionError("ETA空状态不一致")
    else:
      error = check_error( float(tokens[1]), expected_eta,  1e-10)
      max_error = max(max_error, error)
    expected_trigger = (
      expected_eta is not None
      and 0.0 <= expected_eta <= 0.52
    )
    if bool(int(tokens[2])) != expected_trigger:
      raise AssertionError("主动制动条件不一致")

    print(
      f"trend t={t:.3f}",
      f"ETA={tokens[1]}",
      f"trigger={expected_trigger}",
      "PASS"
    )

  if lines[-2:] != ["OK", "OK NONE 0"]:
    raise AssertionError("趋势历史未正确重置")
  print("trend reset PASS")
  print(f"\nTrend ETA error: {max_error:.3e}")


def main():
  executable = sys.argv[1]
  model = DynamicsModel()
  model.g = 9.8
  kin = OperationalSpaceKinematics()
  print("=== Joint Emergency Brake ===")
  test_brake(executable, model)
  print("\n=== Stopping Singularity Guard ===")
  test_guard(executable, kin)
  print("\n=== Singularity Trend Predictor ===")
  test_trend(executable)
  print("\nProtection regression PASS")

if __name__ == "__main__":
  main()