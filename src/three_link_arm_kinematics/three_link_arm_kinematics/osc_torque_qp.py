"""在线三关节总力矩约束 QP 求解器。"""

import time

import numpy as np
import osqp
import scipy.sparse as sp


class TotalTorqueQPSolver:
    """使用持久化 OSQP 求解器执行 nominal/hard/soft 总力矩分配。"""

    def __init__(
        self,
        torque_limit,
        *,
        rho=1e-4,
        task_tolerance=1e-4,
        max_iter=20000,
    ):
        self.torque_limit = np.asarray(torque_limit, dtype=float)
        if (
            self.torque_limit.shape != (3,)
            or not np.all(np.isfinite(self.torque_limit))
            or np.any(self.torque_limit <= 0.0)
        ):
            raise ValueError("力矩限制必须是三个有限正数")

        if not np.isfinite(rho) or rho <= 0.0:
            raise ValueError("软任务权重 rho 必须是有限正数")
        if not np.isfinite(task_tolerance) or task_tolerance <= 0.0:
            raise ValueError("任务残差容差必须是有限正数")
        if not isinstance(max_iter, int) or max_iter <= 0:
            raise ValueError("QP 最大迭代次数必须是正整数")

        self.rho = float(rho)
        self.task_tolerance = float(task_tolerance)
        self.max_iter = max_iter

        hard_matrix = self._hard_constraint_matrix(np.zeros((2, 3)))
        hard_lower = np.concatenate((-self.torque_limit, np.zeros(2)))
        hard_upper = np.concatenate((self.torque_limit, np.zeros(2)))

        self._hard_solver = osqp.OSQP()
        self._soft_solver = osqp.OSQP()
        try:
            self._hard_solver.setup(
                P=sp.eye(3, format="csc"),
                q=np.zeros(3),
                A=hard_matrix,
                l=hard_lower,
                u=hard_upper,
                verbose=False,
                eps_abs=1e-6,
                eps_rel=1e-6,
                max_iter=self.max_iter,
                polishing=True,
                adaptive_rho=True,
            )
            self._soft_solver.setup(
                P=self._soft_hessian(np.eye(3) * self.rho),
                q=np.zeros(3),
                A=sp.eye(3, format="csc"),
                l=-self.torque_limit,
                u=self.torque_limit,
                verbose=False,
                eps_abs=1e-6,
                eps_rel=1e-6,
                max_iter=self.max_iter,
                polishing=True,
                adaptive_rho=True,
            )
        except Exception as exc:
            raise RuntimeError(f"OSQP 持久化求解器初始化失败: {exc}") from exc

    @staticmethod
    def _hard_constraint_matrix(matrix):
        """构造稀疏模式固定的 [I; D]，供 OSQP 在线更新数值。"""
        matrix = np.asarray(matrix, dtype=float)
        indices = np.array(
            [0, 3, 4, 1, 3, 4, 2, 3, 4],
            dtype=np.int32,
        )
        indptr = np.array([0, 3, 6, 9], dtype=np.int32)
        data = np.array(
            [
                1.0, matrix[0, 0], matrix[1, 0],
                1.0, matrix[0, 1], matrix[1, 1],
                1.0, matrix[0, 2], matrix[1, 2],
            ],
            dtype=float,
        )
        return sp.csc_matrix(
            (data, indices, indptr),
            shape=(5, 3),
        )

    @staticmethod
    def _hard_constraint_values(matrix):
        """按固定 CSC 列顺序生成 [I; D] 的数值数组。"""
        return np.array(
            [
                value
                for column in range(3)
                for value in (
                    1.0,
                    matrix[0, column],
                    matrix[1, column],
                )
            ],
            dtype=float,
        )

    @staticmethod
    def _soft_hessian(hessian):
        """构造具有完整上三角稀疏模式的软任务 Hessian。"""
        indices = np.array([0, 0, 1, 0, 1, 2], dtype=np.int32)
        indptr = np.array([0, 1, 3, 6], dtype=np.int32)
        data = np.array(
            [
                hessian[0, 0],
                hessian[0, 1],
                hessian[1, 1],
                hessian[0, 2],
                hessian[1, 2],
                hessian[2, 2],
            ],
            dtype=float,
        )
        return sp.csc_matrix(
            (data, indices, indptr),
            shape=(3, 3),
        )

    @staticmethod
    def _soft_hessian_values(hessian):
        """按固定 CSC 列顺序生成 Hessian 上三角数值。"""
        return np.array(
            [
                hessian[0, 0],
                hessian[0, 1],
                hessian[1, 1],
                hessian[0, 2],
                hessian[1, 2],
                hessian[2, 2],
            ],
            dtype=float,
        )

    def _validate_inputs(self, matrix, target, reference):
        matrix = np.asarray(matrix, dtype=float)
        target = np.asarray(target, dtype=float)
        reference = np.asarray(reference, dtype=float)

        if matrix.shape != (2, 3):
            raise ValueError("任务动力学矩阵 D 必须为 2x3")
        if target.shape != (2,):
            raise ValueError("任务加速度等式右端 b 必须为二维向量")
        if reference.shape != (3,):
            raise ValueError("参考总力矩必须包含三个关节")
        if not all(
            np.all(np.isfinite(value))
            for value in (matrix, target, reference)
        ):
            raise ValueError("QP 输入包含非有限数值")

        return matrix, target, reference

    @staticmethod
    def _solution(result, torque_limit):
        """验证 OSQP 解的状态、有限性和总力矩边界。"""
        if result.info.status_val != 1:
            raise RuntimeError(
                f"QP 未达到要求精度: {result.info.status}"
            )

        torque = np.asarray(result.x, dtype=float)
        if torque.shape != (3,) or not np.all(np.isfinite(torque)):
            raise RuntimeError("QP 输出力矩包含非法数值")
        if np.any(np.abs(torque) > torque_limit + 1e-5):
            raise RuntimeError("QP 输出超过关节总力矩限制")
        return torque

    @staticmethod
    def _diagnostics(
        torque,
        strategy,
        error,
        torque_limit,
        solve_time_ms,
        result=None,
        hard_status_val=0,
    ):
        """整理统一的在线诊断字段。"""
        if result is None:
            status_val = 0
            iterations = 0
            primal_residual = 0.0
            dual_residual = 0.0
            status = "not_run"
        else:
            status_val = int(result.info.status_val)
            iterations = int(result.info.iter)
            primal_residual = float(result.info.prim_res)
            dual_residual = float(result.info.dual_res)
            status = str(result.info.status)

        return {
            "torque": torque,
            "strategy": strategy,
            "strategy_code": {
                "nominal": 1,
                "hard": 2,
                "soft": 3,
            }[strategy],
            "accel_error": float(error),
            "min_torque_margin": float(
                np.min(torque_limit - np.abs(torque))
            ),
            "solve_time_ms": float(solve_time_ms),
            "solver_status": status,
            "solver_status_val": status_val,
            "hard_status_val": int(hard_status_val),
            "iterations": iterations,
            "primal_residual": primal_residual,
            "dual_residual": dual_residual,
        }

    def solve(self, matrix, target, reference):
        """优先采用 nominal；超限时依次尝试 hard 和 soft QP。"""
        matrix, target, reference = self._validate_inputs(
            matrix,
            target,
            reference,
        )

        nominal_error = float(
            np.linalg.norm(matrix @ reference - target)
        )
        nominal_feasible = np.all(
            np.abs(reference) <= self.torque_limit
        )
        if (
            nominal_error <= self.task_tolerance
            and nominal_feasible
        ):
            return self._diagnostics(
                reference.copy(),
                "nominal",
                nominal_error,
                self.torque_limit,
                0.0,
            )

        warm_start = np.clip(
            reference,
            -self.torque_limit,
            self.torque_limit,
        )
        hard_lower = np.concatenate((-self.torque_limit, target))
        hard_upper = np.concatenate((self.torque_limit, target))

        start = time.perf_counter()
        try:
            self._hard_solver.update(
                Ax=self._hard_constraint_values(matrix),
                q=-reference.copy(),
                l=hard_lower,
                u=hard_upper,
            )
            self._hard_solver.warm_start(x=warm_start)
            hard_result = self._hard_solver.solve()
        except Exception as exc:
            raise RuntimeError(f"硬任务 QP 求解异常: {exc}") from exc

        hard_time_ms = (time.perf_counter() - start) * 1000.0
        hard_status = int(hard_result.info.status_val)

        if hard_status == 1:
            torque = self._solution(hard_result, self.torque_limit)
            error = float(np.linalg.norm(matrix @ torque - target))
            if error > self.task_tolerance:
                raise RuntimeError(
                    f"硬任务 QP 加速度残差超限: {error:.9g}"
                )
            return self._diagnostics(
                torque,
                "hard",
                error,
                self.torque_limit,
                hard_time_ms,
                hard_result,
                hard_status,
            )

        if hard_status not in (3, 4):
            raise RuntimeError(
                f"硬任务 QP 数值求解异常: {hard_result.info.status}"
            )

        hessian = matrix.T @ matrix + self.rho * np.eye(3)
        gradient = -matrix.T @ target - self.rho * reference
        start = time.perf_counter()
        try:
            self._soft_solver.update(
                Px=self._soft_hessian_values(hessian),
                q=gradient,
            )
            self._soft_solver.warm_start(x=warm_start)
            soft_result = self._soft_solver.solve()
        except Exception as exc:
            raise RuntimeError(f"软任务 QP 求解异常: {exc}") from exc

        soft_time_ms = (time.perf_counter() - start) * 1000.0
        torque = self._solution(soft_result, self.torque_limit)
        error = float(np.linalg.norm(matrix @ torque - target))
        return self._diagnostics(
            torque,
            "soft",
            error,
            self.torque_limit,
            hard_time_ms + soft_time_ms,
            soft_result,
            hard_status,
        )
