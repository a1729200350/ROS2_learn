"""平面三连杆机械臂的 OSC 与总力矩约束 QP 控制核心。"""

import numpy as np

from .operational_space_controller import OperationalSpaceController
from .operational_space_dynamics import OperationalSpaceDynamics
from .osc_torque_qp import TotalTorqueQPSolver


class OSCControlCore:
    """计算严格 OSC 参考力矩，并通过总力矩 QP 分配可执行指令。"""

    def __init__(
        self,
        kp=(10.0, 10.0),
        kd=(4.43, 4.43),
        gravity=9.8,
        posture_kp=1.0,
        posture_kd=0.5,
        torque_limit=(10.0, 10.0, 10.0),
        *,
        use_qp=True,
        qp_rho=1e-4,
        qp_task_tolerance=1e-4,
    ):
        self.controller = OperationalSpaceController(
            kp=tuple(kp),
            kd=tuple(kd),
        )
        self.osc = OperationalSpaceDynamics()
        self.osc.dynamics.g = gravity
        self.Kp0 = np.eye(3) * posture_kp
        self.Kd0 = np.eye(3) * posture_kd
        self.torque_limit = np.asarray(torque_limit, dtype=float)
        if (
            self.torque_limit.shape != (3,)
            or not np.all(np.isfinite(self.torque_limit))
            or np.any(self.torque_limit <= 0.0)
        ):
            raise ValueError("力矩限制配置错误")

        self.use_qp = bool(use_qp)
        self.qp_solver = (
            TotalTorqueQPSolver(
                self.torque_limit,
                rho=qp_rho,
                task_tolerance=qp_task_tolerance,
            )
            if self.use_qp
            else None
        )

    def calculate(self, q, dq, qd, dqd, ddqd):
        """计算 OSC 参考力矩，并执行 nominal/hard/soft 总力矩分配。"""
        q = np.asarray(q, dtype=float)
        dq = np.asarray(dq, dtype=float)
        qd = np.asarray(qd, dtype=float)
        dqd = np.asarray(dqd, dtype=float)
        ddqd = np.asarray(ddqd, dtype=float)

        if any(
            value.shape != (3,) or not np.all(np.isfinite(value))
            for value in (q, dq, qd, dqd, ddqd)
        ):
            raise ValueError("OSC 输入必须是三个有限关节量")

        kin = self.controller.kinematics
        J = kin.jacobian(q)
        singular_values = np.linalg.svd(J, compute_uv=False)
        sigma_min = float(singular_values[-1])

        if (
            sigma_min < 0.005
            or np.max(np.abs(q)) > 3.14
            or np.max(np.abs(dq)) > 10.0
            or np.linalg.norm(q - qd) > 1.0
        ):
            raise ValueError(
                f"OSC 安全边界触发: sigma={sigma_min:.6f}"
            )

        Jd = kin.jacobian(qd)
        xd = kin.forward_kinematics(qd)
        dxd = Jd @ dqd
        ddxd = (
            Jd @ ddqd
            + kin.jacobian_dot(qd, dqd) @ dqd
        )
        task_cmd = self.controller.calculate_task_acceleration_command(
            q, dq, xd, dxd, ddxd
        )

        # 严格 OSC 主任务力矩与动态一致零空间投影。
        dyn = self.osc.calculate_task_force(
            q, dq, task_cmd["x_ddot_command"]
        )
        null_space = self.osc.calculate_null_space_projector(q)
        N_T = null_space["N_T"]

        tau_id = dyn["M"] @ ddqd + dyn["V"] + dyn["G"]
        tau_0 = (
            tau_id
            + self.Kp0 @ (qd - q)
            + self.Kd0 @ (dqd - dq)
        )
        raw = dyn["tau"] + N_T @ tau_0

        if not np.all(np.isfinite(raw)) or np.max(np.abs(raw)) > 100.0:
            raise ValueError("OSC 力矩异常")

        qp_diagnostics = {
            "strategy": "clip",
            "strategy_code": 0,
            "accel_error": float("nan"),
            "min_torque_margin": float(
                np.min(self.torque_limit - np.abs(raw))
            ),
            "solve_time_ms": 0.0,
            "solver_status": "disabled",
            "solver_status_val": 0,
            "hard_status_val": 0,
            "iterations": 0,
            "primal_residual": 0.0,
            "dual_residual": 0.0,
        }

        if self.use_qp:
            M = dyn["M"]
            bias = dyn["V"] + dyn["G"]
            D = J @ np.linalg.solve(M, np.eye(3))
            Jdot_dq = kin.jacobian_dot(q, dq) @ dq
            b = (
                task_cmd["x_ddot_command"]
                - Jdot_dq
                + D @ bias
            )
            qp_result = self.qp_solver.solve(D, b, raw)
            torque = qp_result["torque"]
            qp_diagnostics = {
                key: value
                for key, value in qp_result.items()
                if key != "torque"
            }
        else:
            torque = np.clip(
                raw,
                -self.torque_limit,
                self.torque_limit,
            )

        if not np.all(np.isfinite(torque)):
            raise ValueError("OSC 输出力矩包含非有限数值")
        if np.any(np.abs(torque) > self.torque_limit + 1e-5):
            raise ValueError("OSC 输出超过总力矩限制")

        return {
            "raw": raw,
            "torque": torque,
            "xd": xd,
            "x": task_cmd["x"],
            "sigma_min": sigma_min,
            **qp_diagnostics,
        }
