import math

import numpy as np

from sj_sim.fossen import Fossen6DOF, coriolis_from_mass_matrix


def _make_model():
    return Fossen6DOF(
        mass_kg=70.0,
        inertia_cg_kgm2=np.diag([10.0, 10.0, 10.0]),
        linear_damping=np.diag([5.0, 40.0, 0.0, 0.0, 0.0, 40.0]),
        quadratic_damping=np.diag([1.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    )


def _tau_from_rotor(thrust: float, delta: float, rotor_arm: float = 0.5) -> np.ndarray:
    x_force = thrust * math.cos(delta)
    y_force = thrust * math.sin(delta)
    return np.array(
        [x_force, y_force, 0.0, 0.0, 0.0, -rotor_arm * y_force],
        dtype=float,
    )


def _step_with_rotor(model: Fossen6DOF, thrust: float, delta: float, steps: int, dt: float):
    state = np.zeros(13, dtype=float)
    state[3] = 1.0
    tau = _tau_from_rotor(thrust, delta)
    for _ in range(steps):
        state = model.step(state, tau, dt, method="expmap")
    return state


def test_phase_fundamental_fossen_core_properties_hold():
    model = _make_model()
    nu = np.array([1.1, -0.6, 0.2, 0.1, -0.05, 0.3], dtype=float)
    c_rb = coriolis_from_mass_matrix(model.m_rb, nu)

    np.testing.assert_allclose(c_rb + c_rb.T, 0.0, atol=1e-12)
    power = float(nu.T @ (c_rb @ nu))
    assert abs(power) < 1e-12

    tau = np.zeros(6, dtype=float)
    nu_dot = model.dynamics(nu, tau)
    assert nu_dot.shape == (6,)
    assert np.all(np.isfinite(nu_dot))


def test_phase_critical_straight_command_builds_forward_speed():
    model = _make_model()
    state = _step_with_rotor(model, thrust=20.0, delta=0.0, steps=120, dt=0.02)
    u = float(state[7])
    v = float(state[8])
    r = float(state[12])

    assert u > 0.05
    assert abs(v) < 0.3
    assert abs(r) < 0.3


def test_phase_advanced_steering_sign_changes_yaw_direction():
    model = _make_model()
    left_state = _step_with_rotor(model, thrust=20.0, delta=-0.3, steps=180, dt=0.02)
    model = _make_model()
    right_state = _step_with_rotor(model, thrust=20.0, delta=0.3, steps=180, dt=0.02)

    left_r = float(left_state[12])
    right_r = float(right_state[12])

    assert left_r > 0.0
    assert right_r < 0.0
    max_abs = max(abs(left_r), abs(right_r))
    assert max_abs > 0.01
    assert abs(abs(left_r) - abs(right_r)) / max_abs < 0.35
