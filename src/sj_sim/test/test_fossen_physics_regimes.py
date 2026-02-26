import math

import numpy as np

from sj_sim.fossen import Fossen6DOF, rotation_matrix_from_quaternion_wxyz


def _quaternion_from_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Return q_WB=[w, x, y, z] from ZYX yaw-pitch-roll angles."""
    half_roll = 0.5 * roll
    half_pitch = 0.5 * pitch
    half_yaw = 0.5 * yaw
    cr = math.cos(half_roll)
    sr = math.sin(half_roll)
    cp = math.cos(half_pitch)
    sp = math.sin(half_pitch)
    cy = math.cos(half_yaw)
    sy = math.sin(half_yaw)
    return np.array(
        [
            cy * cp * cr + sy * sp * sr,
            cy * cp * sr - sy * sp * cr,
            cy * sp * cr + sy * cp * sr,
            sy * cp * cr - cy * sp * sr,
        ],
        dtype=float,
    )


def _tilt_angle_rad(quaternion_wxyz: np.ndarray) -> float:
    """
    Return the body tilt from world-up using acos(R_zz), in [0, pi].

    This avoids Euler-angle wrapping artifacts for large-angle responses.
    """
    rotation = rotation_matrix_from_quaternion_wxyz(quaternion_wxyz)
    return math.acos(max(-1.0, min(1.0, float(rotation[2, 2]))))


def _make_restoring_model() -> Fossen6DOF:
    mass = 70.0
    return Fossen6DOF(
        mass_kg=mass,
        inertia_cg_kgm2=np.diag([12.0, 12.0, 10.0]),
        linear_damping=np.diag([0.0, 0.0, 0.0, 1.0, 1.0, 0.0]),
        quadratic_damping=np.zeros((6, 6), dtype=float),
        r_g_m=[0.0, 0.0, 0.0],
        r_b_m=[0.0, 0.0, -0.2],
        weight_n=mass * 9.81,
        buoyancy_n=mass * 9.81,
    )


def test_restoring_acceleration_opposes_roll_and_pitch_displacements():
    model = _make_restoring_model()
    zero_tau = np.zeros(6, dtype=float)
    zero_nu = np.zeros(6, dtype=float)

    positive_roll = 0.25
    negative_roll = -0.25
    positive_pitch = 0.20
    negative_pitch = -0.20

    roll_up_nu_dot = model.dynamics(
        zero_nu,
        zero_tau,
        quaternion_wxyz=_quaternion_from_rpy(positive_roll, 0.0, 0.0),
    )
    roll_down_nu_dot = model.dynamics(
        zero_nu,
        zero_tau,
        quaternion_wxyz=_quaternion_from_rpy(negative_roll, 0.0, 0.0),
    )
    pitch_up_nu_dot = model.dynamics(
        zero_nu,
        zero_tau,
        quaternion_wxyz=_quaternion_from_rpy(0.0, positive_pitch, 0.0),
    )
    pitch_down_nu_dot = model.dynamics(
        zero_nu,
        zero_tau,
        quaternion_wxyz=_quaternion_from_rpy(0.0, negative_pitch, 0.0),
    )

    assert roll_up_nu_dot[3] < 0.0
    assert roll_down_nu_dot[3] > 0.0
    assert pitch_up_nu_dot[4] < 0.0
    assert pitch_down_nu_dot[4] > 0.0


def test_large_roll_initial_condition_is_bounded_and_decays():
    mass = 70.0
    model = Fossen6DOF(
        mass_kg=mass,
        inertia_cg_kgm2=np.diag([12.0, 12.0, 10.0]),
        linear_damping=np.diag([0.0, 0.0, 0.0, 3.0, 3.0, 0.0]),
        quadratic_damping=np.diag([0.0, 0.0, 0.0, 0.6, 0.6, 0.0]),
        r_g_m=[0.0, 0.0, 0.0],
        r_b_m=[0.0, 0.0, -0.2],
        weight_n=mass * 9.81,
        buoyancy_n=mass * 9.81,
    )
    state = np.zeros(13, dtype=float)
    state[3:7] = _quaternion_from_rpy(math.radians(70.0), 0.0, 0.0)
    state[10] = 1.5

    dt = 0.01
    steps = 4000
    tau = np.zeros(6, dtype=float)
    tilt_history = np.empty(steps, dtype=float)
    roll_rate_history = np.empty(steps, dtype=float)

    for idx in range(steps):
        state = model.step(state, tau, dt, method="expmap")
        tilt_history[idx] = _tilt_angle_rad(state[3:7])
        roll_rate_history[idx] = float(state[10])

    initial_tilt = math.radians(70.0)
    early_peak = float(np.max(tilt_history[:500]))
    tail_peak = float(np.max(tilt_history[-500:]))
    max_roll_rate = float(np.max(np.abs(roll_rate_history)))

    assert float(np.max(tilt_history)) <= 1.05 * initial_tilt
    assert tail_peak < math.radians(5.0)
    assert tail_peak < 0.1 * early_peak
    assert max_roll_rate < 2.0


def test_drag_only_coastdown_has_monotonic_speed_and_energy_decay():
    model = Fossen6DOF(
        mass_kg=70.0,
        inertia_cg_kgm2=np.diag([12.0, 12.0, 10.0]),
        linear_damping=np.diag([8.0, 6.0, 4.0, 0.0, 0.0, 0.0]),
        quadratic_damping=np.diag([2.0, 1.5, 1.0, 0.0, 0.0, 0.0]),
    )
    state = np.zeros(13, dtype=float)
    state[3] = 1.0
    state[7:10] = np.array([2.5, -1.2, 0.6], dtype=float)

    dt = 0.01
    steps = 2000
    tau = np.zeros(6, dtype=float)
    speed_history = np.empty(steps, dtype=float)
    kinetic_energy = np.empty(steps, dtype=float)

    for idx in range(steps):
        nu = state[7:]
        speed_history[idx] = float(np.linalg.norm(nu[:3]))
        kinetic_energy[idx] = 0.5 * float(nu.T @ (model.m @ nu))
        state = model.step(state, tau, dt, method="rk4")

    assert float(np.max(np.diff(speed_history))) <= 1e-12
    assert float(np.max(np.diff(kinetic_energy))) <= 1e-12
    assert kinetic_energy[-1] < 0.2 * kinetic_energy[0]


def test_tau_env_is_additive_with_commanded_generalized_force():
    mass = 70.0
    model = Fossen6DOF(
        mass_kg=mass,
        inertia_cg_kgm2=np.diag([12.0, 12.0, 10.0]),
        linear_damping=np.diag([5.0, 4.0, 3.0, 2.0, 2.0, 1.0]),
        quadratic_damping=np.diag([1.0, 1.0, 1.0, 0.2, 0.2, 0.1]),
        r_g_m=[0.0, 0.0, 0.0],
        r_b_m=[0.0, 0.0, -0.1],
        weight_n=mass * 9.81,
        buoyancy_n=mass * 9.81,
    )
    nu = np.array([1.2, -0.4, 0.2, 0.3, -0.2, 0.5], dtype=float)
    tau = np.array([3.0, -1.0, 0.5, 0.2, -0.1, 0.4], dtype=float)
    tau_env = np.array([-0.6, 1.1, 0.0, 0.4, 0.3, -0.2], dtype=float)
    quaternion = _quaternion_from_rpy(0.2, -0.1, 0.3)

    nu_dot_with_disturbance = model.dynamics(
        nu,
        tau,
        quaternion_wxyz=quaternion,
        tau_env=tau_env,
    )
    nu_dot_with_equivalent_tau = model.dynamics(
        nu,
        tau + tau_env,
        quaternion_wxyz=quaternion,
    )

    np.testing.assert_allclose(
        nu_dot_with_disturbance,
        nu_dot_with_equivalent_tau,
        atol=1e-12,
    )


def test_surge_disturbance_then_release_gives_coastdown():
    # Current model has no explicit wind; tau_env acts as a body-frame
    # generalized disturbance force and this test treats it as a surge gust.
    model = Fossen6DOF(
        mass_kg=70.0,
        inertia_cg_kgm2=np.diag([12.0, 12.0, 10.0]),
        linear_damping=np.diag([7.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        quadratic_damping=np.diag([1.5, 0.0, 0.0, 0.0, 0.0, 0.0]),
    )
    state = np.zeros(13, dtype=float)
    state[3] = 1.0

    dt = 0.01
    steps = 1200
    disturbance_steps = 200
    tau = np.zeros(6, dtype=float)
    surge_disturbance = np.array([25.0, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)
    surge_speed = np.empty(steps, dtype=float)

    for idx in range(steps):
        tau_env = surge_disturbance if idx < disturbance_steps else np.zeros(6, dtype=float)
        state = model.step(state, tau, dt, method="rk4", tau_env=tau_env)
        surge_speed[idx] = float(state[7])

    post_release_speed = surge_speed[disturbance_steps:]
    assert surge_speed[disturbance_steps - 1] > surge_speed[0]
    assert float(np.max(np.diff(post_release_speed))) <= 1e-12
    assert post_release_speed[-1] < post_release_speed[0]
