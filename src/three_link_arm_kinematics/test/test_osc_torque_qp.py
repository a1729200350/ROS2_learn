"""在线总力矩 QP 求解器的回归测试。"""

import numpy as np
import pytest

from three_link_arm_kinematics.osc_control_core import OSCControlCore
from three_link_arm_kinematics.osc_torque_qp import TotalTorqueQPSolver


LIMIT = np.array([1.0, 1.0, 1.0])
MATRIX = np.array([
    [1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
])


def test_nominal_path_skips_optimizer():
    solver = TotalTorqueQPSolver(LIMIT)
    reference = np.array([0.2, -0.3, 0.4])

    result = solver.solve(
        MATRIX,
        MATRIX @ reference,
        reference,
    )

    assert result["strategy"] == "nominal"
    assert result["iterations"] == 0
    np.testing.assert_allclose(result["torque"], reference)
    assert result["min_torque_margin"] > 0.0


def test_hard_qp_preserves_task_and_torque_bounds():
    solver = TotalTorqueQPSolver(LIMIT)
    reference = np.array([2.0, -0.3, 0.4])
    target = np.array([0.5, -0.2])

    result = solver.solve(MATRIX, target, reference)

    assert result["strategy"] == "hard"
    assert result["solver_status_val"] == 1
    assert result["accel_error"] <= solver.task_tolerance
    assert np.all(np.abs(result["torque"]) <= LIMIT + 1e-5)
    np.testing.assert_allclose(
        MATRIX @ result["torque"],
        target,
        atol=solver.task_tolerance,
    )


def test_soft_fallback_only_after_hard_infeasible():
    solver = TotalTorqueQPSolver(LIMIT)
    reference = np.array([2.0, -0.3, 0.4])
    target = np.array([2.0, -0.2])

    result = solver.solve(MATRIX, target, reference)

    assert result["strategy"] == "soft"
    assert result["hard_status_val"] in (3, 4)
    assert np.all(np.abs(result["torque"]) <= LIMIT + 1e-5)
    assert result["accel_error"] > solver.task_tolerance


def test_persistent_solver_accepts_updated_problem():
    solver = TotalTorqueQPSolver(LIMIT)
    reference = np.array([2.0, 0.1, 0.2])

    first = solver.solve(
        MATRIX,
        np.array([0.4, 0.1]),
        reference,
    )
    second = solver.solve(
        MATRIX,
        np.array([0.6, -0.1]),
        reference,
    )

    assert first["strategy"] == "hard"
    assert second["strategy"] == "hard"
    np.testing.assert_allclose(
        MATRIX @ first["torque"],
        [0.4, 0.1],
        atol=solver.task_tolerance,
    )
    np.testing.assert_allclose(
        MATRIX @ second["torque"],
        [0.6, -0.1],
        atol=solver.task_tolerance,
    )


@pytest.mark.parametrize(
    "matrix,target,reference",
    [
        (np.zeros((2, 2)), np.zeros(2), np.zeros(3)),
        (MATRIX, np.zeros(3), np.zeros(3)),
        (MATRIX, np.zeros(2), np.zeros(2)),
        (np.full((2, 3), np.nan), np.zeros(2), np.zeros(3)),
    ],
)
def test_rejects_invalid_inputs(matrix, target, reference):
    solver = TotalTorqueQPSolver(LIMIT)
    with pytest.raises(ValueError):
        solver.solve(matrix, target, reference)


def test_rejects_invalid_torque_limit():
    with pytest.raises(ValueError):
        TotalTorqueQPSolver([1.0, 0.0, 1.0])


def test_osc_core_returns_qp_control_at_hold_pose():
    core = OSCControlCore(torque_limit=(5.3, 5.3, 5.3))
    position = np.array([0.5, -0.8, 1.2])
    velocity = np.zeros(3)

    result = core.calculate(
        position,
        velocity,
        position,
        velocity,
        velocity,
    )

    assert result["strategy"] == "nominal"
    assert np.all(np.isfinite(result["torque"]))
    assert np.all(np.abs(result["torque"]) <= core.torque_limit)
    assert result["min_torque_margin"] >= 0.0
