"""读取已冻结的Python结果，对照C++运动学。"""

import json
import subprocess
import sys
from pathlib import Path
import numpy as np

def probe(executable, q, dq, ddq):
  # 按固定顺序传入9个关节状态数值
  values = np.concatenate([q, dq, ddq])
  result = subprocess.run(
    [executable],
    input=" ".join(map(str, values)),
    text=True,
    capture_output=True,
    check=True
  )
  data = np.array([ float(v) for v in result.stdout.split()])
  if (data.shape != (19,) or not np.all(np.isfinite(data))):
    raise ValueError("C++运动学输出格式异常")
  return {
    "x": data[:2],
    "J": data[2:8].reshape(2, 3),
    "J_dot": data[8:14].reshape(2, 3),
    "sigma_min": data[14],
    "velocity": data[15:17],
    "acceleration": data[17:19]
  }

def main():
  executable, baseline_path = sys.argv[1:]
  baseline = json.loads(
    Path(baseline_path).read_text( encoding="utf-8")
  )
  errors = {}
  def compare(name, actual, expected):
    actual = np.asarray(actual)
    expected = np.asarray(expected)
    if actual.shape != expected.shape:
      raise ValueError(f"{name}: 维度不一致")
    error = float( np.max(np.abs(actual - expected)))
    if not np.isfinite(error) or error > 1e-10:
      raise AssertionError( f"{name}: error={error:.3e}")
    errors[name] = max( errors.get(name, 0.0), error)

  for case in baseline["cases"]:
    values = case["input"]
    q, dq, qd, dqd, ddqd = (
       np.asarray(values[key], dtype=float)
      for key in ("q", "dq", "qd", "dqd", "ddqd")
    )
    # 使用ddqd作为运动学加速度测试输入
    # 不代表实际测得的关节加速度
    actual = probe( executable, q, dq, ddqd)
    if case["status"] == "REJECTED":
      if case["protection"] != "SINGULARITY":
        raise AssertionError("未知拒绝类型")
      compare( "singular_sigma", actual["sigma_min"], 0.0)
      compare( "singular_x", actual["x"], [1.3, 0.0])
      if not actual["sigma_min"] < baseline["min_task_sigma"]:
        raise AssertionError("未识别奇异构型")
    else:
      ref = case["intermediate"]
      out = case["output"]
      J = np.asarray(ref["J"])
      J_dot = np.asarray(ref["J_dot"])
      compare("x", actual["x"], out["x"])
      compare("J", actual["J"], J)
      compare("J_dot", actual["J_dot"], J_dot)
      compare( "sigma_min", actual["sigma_min"],out["sigma_min"])
      compare("velocity", actual["velocity"], J @ dq)
      compare("acceleration", actual["acceleration"], J @ ddqd + J_dot @ dq)
      desired = probe( executable, qd, dqd, ddqd)
      compare( "xd", desired["x"], out["xd"])
    print( case["control_mode"],case["name"],"PASS")
  print("\n最大绝对误差:")
  for name, error in errors.items():
    print(f"{name}: {error:.3e}")
  print( f"\n{len(baseline['cases'])} / " f"{baseline['sample_count']} records PASS")


if __name__ == "__main__":
  main()