"""使用冻结的Python回归样本验证C++动力学。"""

import json
import subprocess
import sys
from pathlib import Path
import numpy as np

def probe(executable, gravity, q, dq, ddq):
  values = np.concatenate([[gravity], q, dq, ddq])
  result = subprocess.run(
    [executable],
    input=" ".join(map(str, values)),
    text=True,
    capture_output=True,
    check=True
  )
  data = np.array([ float(v) for v in result.stdout.split()])
  if (
    data.shape != (21,)
    or not np.all(np.isfinite(data))
  ):
    raise ValueError("C++动力学输出异常")
  return {
    "M": data[:9].reshape(3, 3),
    "V": data[9:12],
    "G": data[12:15],
    "tau": data[15:18],
    "ddq": data[18:21]
  }

def main():
  executable, baseline_path = sys.argv[1:]
  baseline = json.loads(
    Path(baseline_path).read_text(encoding="utf-8")
  )
  gravity = baseline["config"]["gravity"]
  errors = {}
  def compare(name, actual, expected, tolerance):
    actual = np.asarray(actual)
    expected = np.asarray(expected)
    if actual.shape != expected.shape:
      raise ValueError(f"{name}: 维度不一致")
    error = float( np.max(np.abs(actual - expected)))
    if (
      not np.isfinite(error)
      or error > tolerance
    ):
      raise AssertionError( f"{name}: error={error:.3e}")
    errors[name] = max( errors.get(name, 0.0), error)
  for case in baseline["cases"]:
    values = case["input"]
    q, dq, ddq = (
      np.asarray(values[key], dtype=float)
      for key in ("q", "dq", "ddqd")
    )
    actual = probe( executable, gravity, q, dq, ddq)
    M = actual["M"]
    # 惯性矩阵必须对称正定
    compare( "M_symmetry", M, M.T, 1e-10)
    if np.min(np.linalg.eigvalsh(M)) <= 0.0:
      raise AssertionError("惯性矩阵非正定")
    if case["status"] == "OK":
      ref = case["intermediate"]
      compare( "M", M,ref["M"],1e-9)
      compare( "V",actual["V"], ref["V"], 1e-7)
      compare( "G", actual["G"], ref["G"], 1e-9)

      # 利用冻结的动力学中间结果
      # 计算逆动力学期望输出
      tau_expected = (
        np.asarray(ref["M"]) @ ddq
        + np.asarray(ref["V"])
        + np.asarray(ref["G"])
      )
      compare( "inverse_dynamics", actual["tau"],tau_expected, 1e-7)
    elif case["status"] == "REJECTED":
      # 运动学奇异不代表惯性矩阵奇异
      # 当前奇异样本q=dq=ddq=0
      compare("singular_V", actual["V"], np.zeros(3), 1e-10)
      compare( "singular_G", actual["G"], np.zeros(3), 1e-10)
      compare( "singular_tau", actual["tau"], np.zeros(3), 1e-10)
    else:
      raise ValueError("未知回归样本状态")
    # 逆动力学与正动力学互相对照
    compare( "forward_dynamics", actual["ddq"], ddq, 1e-9 )
    print(case["control_mode"], case["name"], "PASS")
  print("\n最大绝对误差:")
  for name, error in errors.items():
    print(f"{name}: {error:.3e}")
  print(
    f"\n{len(baseline['cases'])} / "
    f"{baseline['sample_count']} records PASS"
  )

if __name__ == "__main__":
  main()