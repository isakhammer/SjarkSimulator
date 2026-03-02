import math
import tempfile

import numpy as np

from sj_controller.simple_mpc import MpcController, build_reference_trajectory
from sj_utils.bspline import BSplinePath, samples_from_density


def _default_params(codegen_dir: str) -> dict:
    return {
        "mpc_dt": 0.2,
        "horizon_steps": 8,
        "ref_speed": 0.6,
        "ref_speed_min": 0.6,
        "ref_speed_max_lat_acc": 0.0,
        "base_thrust": 10.0,
        "thrust_min": -40.0,
        "thrust_max": 40.0,
        "delta_min": -0.6,
        "delta_max": 0.6,
        "samples_per_meter": 4.0,
        "max_proj_jump": 2.0,
        "acados_codegen_dir": codegen_dir,
        "acados_source_dir": "/opt/acados",
        "m": 70.0,
        "Iz": 10.0,
        "Xu": 5.0,
        "Xuu": 1.0,
        "Yv": 40.0,
        "Yr": 5.0,
        "Nv": 5.0,
        "Nr": 40.0,
        "l": 0.5,
        "weight_x": 25.0,
        "weight_y": 25.0,
        "weight_psi": 6.0,
        "weight_u": 1.0,
        "weight_v": 2.0,
        "weight_r": 1.0,
        "weight_thrust": 0.1,
        "weight_delta": 0.1,
        "weight_x_terminal": 40.0,
        "weight_y_terminal": 40.0,
        "weight_psi_terminal": 8.0,
        "weight_u_terminal": 2.0,
        "weight_v_terminal": 3.0,
        "weight_r_terminal": 2.0,
    }


def _simulate_step(x, u_cmd, dt, params):
    psi = float(x[2])
    surge = float(x[3])
    sway = float(x[4])
    yaw_rate = float(x[5])
    thrust = float(u_cmd[0])
    delta = float(u_cmd[1])

    m = float(params["m"])
    iz = float(params["Iz"])
    xu = float(params["Xu"])
    xuu = float(params["Xuu"])
    yv = float(params["Yv"])
    yr = float(params["Yr"])
    nv = float(params["Nv"])
    nr = float(params["Nr"])
    rotor_arm = float(params["l"])

    force_x = thrust * math.cos(delta)
    force_y = thrust * math.sin(delta)
    moment_n = -rotor_arm * force_y

    dx = surge * math.cos(psi) - sway * math.sin(psi)
    dy = surge * math.sin(psi) + sway * math.cos(psi)
    dpsi = yaw_rate
    du = (force_x - xu * surge - xuu * abs(surge) * surge + m * sway * yaw_rate) / m
    dv = (force_y - yv * sway - yr * yaw_rate - m * surge * yaw_rate) / m
    dr = (moment_n - nv * sway - nr * yaw_rate) / iz

    x_next = np.asarray(x, dtype=float).copy()
    x_next[0] += dt * dx
    x_next[1] += dt * dy
    x_next[2] += dt * dpsi
    x_next[3] += dt * du
    x_next[4] += dt * dv
    x_next[5] += dt * dr
    return x_next


def _straight_path():
    control = [(0.0, 0.0), (5.0, 0.0), (10.0, 0.0), (15.0, 0.0)]
    samples = samples_from_density(control, 4.0, closed=False)
    return BSplinePath(control, 0.0, samples, closed=False)


def _curved_path():
    control = [
        (0.0, 0.0),
        (4.0, 1.0),
        (7.0, 4.0),
        (9.0, 8.0),
        (8.0, 12.0),
        (5.0, 15.0),
        (1.0, 17.0),
        (-3.0, 16.0),
    ]
    samples = samples_from_density(control, 6.0, closed=False)
    return BSplinePath(control, 0.0, samples, closed=False)


def test_phase_fundamental_reference_is_continuous_and_physical():
    path = _curved_path()
    ref_speed = 0.7
    base_thrust = 12.0
    refs = build_reference_trajectory(
        path=path,
        proj_t=0.0,
        current_yaw=3.10,
        ref_speed=ref_speed,
        ref_speed_min=ref_speed,
        ref_speed_max_lat_acc=0.0,
        horizon_steps=14,
        dt=0.2,
        base_thrust=base_thrust,
    )

    assert len(refs) == 14
    assert all(math.isfinite(ref.x) and math.isfinite(ref.y) for ref in refs)
    assert all(math.isfinite(ref.psi) and math.isfinite(ref.r) for ref in refs)
    assert all(abs(ref.u - ref_speed) < 1e-12 for ref in refs)
    assert all(ref.v == 0.0 for ref in refs)
    assert all(ref.thrust == base_thrust for ref in refs)
    assert all(ref.delta == 0.0 for ref in refs)

    yaw_steps = [abs(refs[i + 1].psi - refs[i].psi) for i in range(len(refs) - 1)]
    assert max(yaw_steps) < math.pi / 2.0

    yaw_rates = [ref.r for ref in refs if abs(ref.r) > 1e-3]
    assert yaw_rates, "Expected non-zero yaw-rate references on curved path."
    dominant_sign = max(
        sum(1 for value in yaw_rates if value > 0.0),
        sum(1 for value in yaw_rates if value < 0.0),
    )
    assert dominant_sign / len(yaw_rates) > 0.7


def test_phase_critical_mpc_generates_bounded_forward_command_on_straight_path():
    path = _straight_path()
    with tempfile.TemporaryDirectory(prefix="sj_mpc_codegen_phase_critical_") as codegen:
        params = _default_params(codegen)
        mpc = MpcController(params)

        refs = build_reference_trajectory(
            path=path,
            proj_t=0.0,
            current_yaw=0.0,
            ref_speed=params["ref_speed"],
            ref_speed_min=params["ref_speed_min"],
            ref_speed_max_lat_acc=params["ref_speed_max_lat_acc"],
            horizon_steps=mpc.horizon_steps,
            dt=mpc.dt,
            base_thrust=params["base_thrust"],
        )
        x0 = np.array([0.0, 0.0, 0.0, params["ref_speed"], 0.0, 0.0], dtype=float)
        u_cmd, solve_ms, cost, status, _ = mpc.solve(x0, refs)

    assert status == 0
    assert solve_ms >= 0.0
    assert math.isfinite(cost)
    assert math.isfinite(u_cmd[0]) and math.isfinite(u_cmd[1])
    assert u_cmd[0] > 0.0
    assert params["thrust_min"] <= u_cmd[0] <= params["thrust_max"]
    assert params["delta_min"] <= u_cmd[1] <= params["delta_max"]


def test_phase_advanced_curved_tracking_uses_steering_and_reduces_error():
    path = _curved_path()
    with tempfile.TemporaryDirectory(prefix="sj_mpc_codegen_phase_advanced_") as codegen:
        params = _default_params(codegen)
        params["horizon_steps"] = 10
        params["ref_speed"] = 0.7
        params["base_thrust"] = 12.0
        mpc = MpcController(params)

        x_state = np.array([-0.5, -1.0, 0.3, 0.2, 0.0, 0.0], dtype=float)
        errors = []
        deltas = []
        for _ in range(10):
            proj = path.project(float(x_state[0]), float(x_state[1]))
            proj_t = 0.0 if proj is None else float(proj.t)
            refs = build_reference_trajectory(
                path=path,
                proj_t=proj_t,
                current_yaw=float(x_state[2]),
                ref_speed=params["ref_speed"],
                ref_speed_min=params["ref_speed_min"],
                ref_speed_max_lat_acc=params["ref_speed_max_lat_acc"],
                horizon_steps=mpc.horizon_steps,
                dt=mpc.dt,
                base_thrust=params["base_thrust"],
            )
            u_cmd, _, _, status, _ = mpc.solve(x_state, refs)
            assert status == 0
            errors.append(math.hypot(x_state[0] - refs[0].x, x_state[1] - refs[0].y))
            deltas.append(float(u_cmd[1]))
            x_state = _simulate_step(x_state, u_cmd, mpc.dt, params)

    assert max(abs(delta) for delta in deltas) > 0.02
    assert min(errors[-3:]) < errors[0]
