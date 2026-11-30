import numpy as np
import scipy.sparse as sp
import osqp
def solve_qp(P, f, A, lower, upper, warm_start):
  # 创建并求解单周期 QP
  solver = osqp.OSQP()
  solver.setup(
    P=sp.csc_matrix(P),
    q=f,
    A=sp.csc_matrix(A),
    l=lower,
    u=upper,
    verbose=False,
    eps_abs=1e-6,
    eps_rel=1e-6,
    max_iter=20000,
    polishing=True,
    adaptive_rho=True,
  )
  solver.warm_start(x=warm_start)
  return solver.solve()
def get_solved_torque(result, torque_limit):
  # 检查求解状态与输出力矩
  if result.info.status_val != 1:
    raise RuntimeError(f"QP 求解失败: {result.info.status}")
  tau = np.asarray(result.x, dtype=float)
  if tau.shape != torque_limit.shape or not np.all(np.isfinite(tau)):
    raise RuntimeError("QP 输出力矩异常")
  if np.any(np.abs(tau) > torque_limit + 1e-5):
    raise RuntimeError("QP 输出力矩超限")
  # 消除求解器容差导致的微小越界
  return np.clip(tau, -torque_limit, torque_limit)
def solve_total_torque_step(D, b, tau_nom, torque_limit, *, rho=1e-4, task_tol=1e-4):
  # 检查输入
  if not all(np.all(np.isfinite(v)) for v in (D, b, tau_nom, torque_limit)):
    raise ValueError("QP 输入包含非法数值")
  if np.any(torque_limit <= 0):
    raise ValueError("力矩限制必须为正数")
  n = len(tau_nom)
  nominal_error = np.linalg.norm(D @ tau_nom - b)
  # 原始 OSC 力矩可行时直接使用
  if nominal_error <= task_tol and np.all(np.abs(tau_nom) <= torque_limit):
    return tau_nom.copy(), "nominal", nominal_error
  warm_start = np.clip(tau_nom, -torque_limit, torque_limit)
  # Hard QP：严格满足主任务加速度等式
  hard = solve_qp(
    np.eye(n),
    -tau_nom,
    np.vstack([np.eye(n), D]),
    np.concatenate([-torque_limit, b]),
    np.concatenate([torque_limit, b]),
    warm_start,
  )
  if hard.info.status_val == 1:
    tau = get_solved_torque(hard, torque_limit)
    error = np.linalg.norm(D @ tau - b)
    if error > task_tol:
      raise RuntimeError(f"Hard QP 任务残差超限: {error}")
    return tau, "hard", error

  # 只有硬任务被判定不可行才允许降级
  if hard.info.status_val not in (3, 4):
    raise RuntimeError(f"Hard QP 求解异常: {hard.info.status}")

  # Soft QP：保留总力矩硬约束，放宽任务加速度等式
  soft = solve_qp(
    D.T @ D + rho * np.eye(n),
    -D.T @ b - rho * tau_nom,
    np.eye(n),
    -torque_limit,
    torque_limit,
    warm_start,
  )
  tau = get_solved_torque(soft, torque_limit)
  error = np.linalg.norm(D @ tau - b)
  return tau, "soft", error