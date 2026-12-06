"""生成在线OSC控制核心的固定数值回归样本。"""

import json
import inspect
from pathlib import Path
import numpy as np
from three_link_arm_kinematics.osc_control_core import (OSCControlCore)
CONFIG = {
  "kp": [10.0, 10.0],
  "kd": [4.43, 4.43],
  "gravity": 9.8,
  "posture_kp": 1.0,
  "posture_kd": 0.5,
  "torque_limit": [5.3, 5.3, 5.3]
}
def make_case(name,q,dq,qd,dqd,ddqd,expected_strategy=None):
  """构造固定关节参考与实际反馈。"""

  return {
    "name": name,
    "input": {"q": q, "dq": dq, "qd": qd, "dqd": dqd, "ddqd": ddqd},
    "expected_strategy": expected_strategy
  }

def make_cases():
  """构造正常、约束及保护回归样本。"""

  q = [0.5, -0.8, 1.2]
  zero = [0.0, 0.0, 0.0]
  return [
    make_case("nominal",q, zero, q, zero, zero,"nominal"),
    make_case("hard",q, zero, q, zero,[-0.5, 0.0, 0.0],"hard"),
    make_case("soft",q, zero, q, zero,[20.0, 0.0, 0.0],"soft"),
    make_case("singularity",zero, zero, zero, zero,zero),
    make_case("moving",
      [0.5, -0.8, 1.2],
      [0.12, -0.18, 0.09],
      [0.51, -0.79, 1.19],
      [0.10, -0.15, 0.07],
      [0.02, 0.03, -0.04]
    )
  ]

def calculate_case(core, case, mode):
  """直接调用正式在线控制核心。"""
  inputs = {key: np.asarray(value, dtype=float)for key, value in case["input"].items()}
  record = { "name": case["name"],"control_mode": mode,"input": case["input"]}
  # 正式控制核心是最终输出的唯一依据
  try:
    result = core.calculate(**inputs)
  except ValueError as exc:
    # 只允许预期的奇异保护异常
    if ( case["name"] != "singularity" or "奇异值下限" not in str(exc)):
      raise
    record["status"] = "REJECTED"
    record["protection"] = "SINGULARITY"
    record["message"] = str(exc)
    print(mode, case["name"], "SINGULARITY REJECTED")
    return record
  # 奇异样本必须被拒绝
  if case["name"] == "singularity":
    raise AssertionError("奇异保护未触发")
  # 检查控制策略是否符合预期
  expected = ("clip" if mode == "A_strict" else case["expected_strategy"])
  if ( expected is not None and result["strategy"] != expected):
    raise AssertionError(
      f"{case['name']} 策略不一致: "
      f"expected={expected}, "
      f"actual={result['strategy']}"
    )
  # 保存数学模块中间结果
  q = inputs["q"]
  dq = inputs["dq"]
  bias = core.osc.calculate_operational_bias(q, dq)
  projector = (core.osc.calculate_null_space_projector(q))
  intermediate = {
    "J": bias["J"],
    "J_dot": bias["J_dot"],
    "M": bias["M"],
    "V": bias["V"],
    "G": bias["G"],
    "Lambda": bias["Lambda"],
    "mu": bias["mu"],
    "p": bias["p"],
    "J_bar": projector["J_bar"],
    "N_T": projector["N_T"]
  }
  record["status"] = "OK"
  record["intermediate"] = { key: np.asarray(value).tolist() for key, value in intermediate.items()}
  # 保存在线核心全精度数值结果
  record["output"] = {
    "raw": result["raw"].tolist(),
    "torque": result["torque"].tolist(),
    "x": result["x"].tolist(),
    "xd": result["xd"].tolist(),
    "sigma_min": float(result["sigma_min"]),
    "strategy": result["strategy"],
    "accel_error": float(result["accel_error"]),
    "torque_margin": float(result["torque_margin"])
  }
  print( mode, case["name"], result["strategy"], result["torque"])
  return record


def main():
  print("在线核心来源:", inspect.getfile(OSCControlCore))
  records = []
  for mode in ("A_strict", "D_qp"):
    core = OSCControlCore( **CONFIG, control_mode=mode)
    for case in make_cases():
      record = calculate_case( core, case, mode)
      records.append(record)
  baseline = {
    "schema_version": 1,
    "source": "OSCControlCore.calculate",
    "numpy_version": np.__version__,
    "config": CONFIG,
    "min_task_sigma": OSCControlCore.MIN_TASK_SIGMA,
    "sample_count": len(records),
    "cases": records
  }

  output_path = Path(__file__).with_name("osc_core_regression.json")
  # 不允许无意覆盖已经固定的回归基线
  with output_path.open( "x", encoding="utf-8") as file:
    json.dump( baseline, file, ensure_ascii=False, indent=2, allow_nan=False)
  print("\n回归样本数量:", len(records))
  print("保存路径:", output_path)

if __name__ == "__main__":
  main()