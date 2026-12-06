"""验证C++ A_strict与在线Python控制核心的一致性。"""

import json
import subprocess
import sys
from pathlib import Path
import numpy as np

def probe(executable, config, inputs, mode):
  # 按固定顺序组织控制参数及关节状态
  values = np.concatenate([
    [config["gravity"]],
    config["kp"],
    config["kd"],
    [config["posture_kp"]],
    [config["posture_kd"]],
    config["torque_limit"],
    inputs["q"],
    inputs["dq"],
    inputs["qd"],
    inputs["dqd"],
    inputs["ddqd"]
  ])

  result = subprocess.run(
    [executable],
    input=mode + " " + " ".join(map(str, values)),
    text=True,
    capture_output=True,
    check=True, 

  )
  tokens = result.stdout.split()
  if len(tokens) == 2 and tokens[0] == "REJECTED":
    return {
      "status": "REJECTED",
      "faults": int(tokens[1])
    }
  if len(tokens) != 15 or tokens[0] != "OK":
    raise ValueError("C++控制核心输出格式异常")
  data = np.array([ float(v) for v in tokens[2:]])
  if not np.all(np.isfinite(data)):
    raise ValueError("C++控制核心输出非有限值")
  return {
    "status": "OK",
    "strategy": tokens[1],
    "raw": data[:3],
    "torque": data[3:6],
    "x": data[6:8],
    "xd": data[8:10],
    "sigma_min": data[10],
    "accel_error": data[11],
    "torque_margin": data[12]
  }

def main():
  executable, baseline_path = sys.argv[1:]
  baseline = json.loads(
    Path(baseline_path).read_text( encoding="utf-8")
  )
  config = baseline["config"]
  # 同时验证两种控制模式
  cases = baseline["cases"]
  if len(cases) != 10:
    raise AssertionError("回归样本数量异常")
  tolerances = {
    "raw": 1e-6,
    "torque": 1e-6,
    "x": 1e-10,
    "xd": 1e-10,
    "sigma_min": 1e-10,
    "accel_error": 1e-5,
    "torque_margin": 1e-6
  }
  errors = {}
  for case in cases:
    actual = probe(
    executable,
    config,
    case["input"],
    case["control_mode"]
  )
    if actual["status"] != case["status"]:
      raise AssertionError(f"{case['name']}: 保护状态不一致")
    if case["status"] == "REJECTED":
      if case["protection"] != "SINGULARITY":
        raise AssertionError("未知保护类型")
      # SINGULARITY对应故障位1
      if actual["faults"] != 1:
        raise AssertionError("奇异保护类型不一致")
    else:
      expected = case["output"]
      if actual["strategy"] != expected["strategy"]:
        raise AssertionError("控制策略不一致")
      for name, tolerance in tolerances.items():
        a = np.asarray(actual[name])
        b = np.asarray(expected[name])
        if a.shape != b.shape:
          raise ValueError(f"{name}: 维度不一致")
        error = float(np.max(np.abs(a - b)))
        if ( not np.isfinite(error) or error > tolerance):
          raise AssertionError(
            f"{case['name']} {name}: "
            f"error={error:.3e}"
          )
        errors[name] = max( errors.get(name, 0.0), error)
      # 最终力矩不能超过配置上限
      if np.any(
        np.abs(actual["torque"]) > np.asarray(config["torque_limit"]) + 1e-12
      ):
        raise AssertionError("最终力矩超限")
    print( case["control_mode"], case["name"], "PASS")
  print("\n最大绝对误差:")
  for name, error in errors.items():
    print(f"{name}: {error:.3e}")
  print( f"\n{len(cases)} / {len(cases)} records PASS")

if __name__ == "__main__":
  main()