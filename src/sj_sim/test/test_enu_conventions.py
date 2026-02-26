import math

import numpy as np
import pytest

from sj_sim.fossen import Fossen6DOF, rotation_matrix_from_quaternion_wxyz


@pytest.mark.parametrize(
    ("psi", "u", "v", "expected_dx", "expected_dy"),
    [
        (0.0, 1.0, 0.5, 1.0, 0.5),
        (math.pi / 2.0, 1.0, 0.0, 0.0, 1.0),
        (-math.pi / 2.0, 1.0, 0.0, 0.0, -1.0),
        (math.pi, 1.0, 0.0, -1.0, 0.0),
        (math.pi / 2.0, 0.0, 1.0, -1.0, 0.0),
    ],
)
def test_fossen6dof_planar_kinematics_enu(psi, u, v, expected_dx, expected_dy):
    model = Fossen6DOF(
        mass_kg=10.0,
        inertia_cg_kgm2=np.diag([1.0, 1.0, 1.0]),
    )
    state = np.zeros(13, dtype=float)
    state[3] = math.cos(psi / 2.0)
    state[6] = math.sin(psi / 2.0)
    state[7] = u
    state[8] = v
    dx = model.state_derivative(state, np.zeros(6, dtype=float))

    assert math.isclose(dx[0], expected_dx, abs_tol=1e-6)
    assert math.isclose(dx[1], expected_dy, abs_tol=1e-6)


@pytest.mark.parametrize("psi", [0.0, math.pi / 2.0, -math.pi / 2.0])
def test_rotation_matrix_enu_yaw(psi):
    q = np.array(
        [math.cos(psi / 2.0), 0.0, 0.0, math.sin(psi / 2.0)],
        dtype=float,
    )
    r = rotation_matrix_from_quaternion_wxyz(q)
    forward_world = r @ np.array([1.0, 0.0, 0.0], dtype=float)
    expected = np.array([math.cos(psi), math.sin(psi), 0.0], dtype=float)
    np.testing.assert_allclose(forward_world, expected, atol=1e-6)
