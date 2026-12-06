"""使用冻结的Python基线验证C++操作空间动力学。"""

import json
import subprocess
import sys
from pathlib import Path
import numpy as np

def probe(executable, gravity, q, dq, command):
  values = np.concatenate([[gravity], q, dq, command])
  result = subprocess.run(
    [executable],
    input=" ".join(map(str, values)),
    text=True,
    capture_output=True,
    check=True
  )
  if result.stdout.strip() == "SINGULAR":
    return None
  data = np.array([ float(v) for v in result.stdout.split()])
  if (
    data.shape != (43,)
    or not np.all(np.isfinite(data))
  ):
    raise ValueError("C++操作空间动力学输出异常")
  return {
    "Lambda": data[:4].reshape(2, 2),
    "J_bar": data[4:10].reshape(3, 2),
    "N": data[10:19].reshape(3, 3),
    "N_T": data[19:28].reshape(3, 3),
    "mu": data[28:30],
    "p": data[30:32],
    "D": data[32:38].reshape(2, 3),
    "F": data[38:40],
    "tau": data[40:43]
  }

def main():
  executable, baseline_path = sys.argv[1:]
  baseline = json.loads(
    Path(baseline_path).read_text( encoding="utf-8")
  )
  gravity = baseline["config"]["gravity"]
  # 固定任务加速度测试输入
  command = np.array([0.2, -0.1])
  errors = {}

  def compare(name, actual, expected, tolerance):
    actual = np.asarray(actual)
    expected = np.asarray(expected)
    if actual.shape != expected.shape:
      raise ValueError(f"{name}: 维度不一致")
    error = float( np.max(np.abs(actual - expected)))
    if ( not np.isfinite(error) or error > tolerance):
      raise AssertionError( f"{name}: error={error:.3e}")
    errors[name] = max(errors.get(name, 0.0), error)
  for case in baseline["cases"]:
    values = case["input"]
    q = np.asarray(values["q"])
    dq = np.asarray(values["dq"])
    actual = probe( executable, gravity, q, dq, command)
    if case["status"] == "REJECTED":
      if case["protection"] != "SINGULARITY":
        raise AssertionError("未知拒绝类型")
      if actual is not None:
        raise AssertionError("奇异矩阵未被拒绝")
    elif case["status"] == "OK":
      if actual is None:
        raise AssertionError("正常构型被错误拒绝")
      ref = {
        key: np.asarray(value)
        for key, value
        in case["intermediate"].items()
      }
      # 与冻结的Python中间结果比较
      for name in ( "Lambda", "J_bar", "N_T", "mu", "p"):
        compare(  name,actual[name], ref[name], 1e-8)
      compare( "N", actual["N"], ref["N_T"].T, 1e-8)
      # 使用固定Python矩阵计算D的期望值
      D_expected = np.linalg.solve( ref["M"].T, ref["J"].T).T
      compare( "D",actual["D"], D_expected, 1e-8)
      # 任务力及对应关节力矩
      F_expected = ( ref["Lambda"] @ command + ref["mu"] + ref["p"])
      compare( "F", actual["F"], F_expected, 1e-8)
      compare( "tau_task", actual["tau"],ref["J"].T @ F_expected, 1e-8)
      # 动态一致广义逆的基本性质
      compare( "J_J_bar", ref["J"] @ actual["J_bar"], np.eye(2), 1e-8)
      # 零空间投影幂等性
      compare( "N_idempotence", actual["N"] @ actual["N"], actual["N"], 1e-8)
      # 零空间力矩不影响主任务加速度
      compare( "dynamic_consistency", actual["D"] @ actual["N_T"], np.zeros((2, 3)), 1e-8)
    else:
      raise ValueError("未知回归样本状态")
    print( case["control_mode"], case["name"],"PASS")
  print("\n最大绝对误差:")
  for name, error in errors.items():
    print(f"{name}: {error:.3e}")
  print(
    f"\n{len(baseline['cases'])} / "
    f"{baseline['sample_count']} records PASS"
  )

if __name__ == "__main__":
  main()