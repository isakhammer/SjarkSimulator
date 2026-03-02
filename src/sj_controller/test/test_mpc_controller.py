import math
import tempfile

import numpy as np

from sj_controller.simple_mpc import MpcController, build_reference_trajectory
from sj_utils.bspline import BSplinePath, samples_from_density


def _default_params(codegen_dir: str) -> dict:
    return {
        "mpc_dt": 0.2,
        "horizon_steps": 8,
        "ref_speed": 0.5,
        "ref_speed_min": 0.5,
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


def test_mpc_solve_on_straight_path():
    control = [(0.0, 0.0), (5.0, 0.0), (10.0, 0.0), (15.0, 0.0)]
    samples = samples_from_density(control, 4.0, closed=False)
    path = BSplinePath(control, 0.0, samples, closed=False)

    with tempfile.TemporaryDirectory(prefix="sj_mpc_codegen_") as codegen_dir:
        params = _default_params(codegen_dir)
        mpc = MpcController(params)

        ref_traj = build_reference_trajectory(
            path,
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
        u_cmd, solve_ms, cost, status, iterations = mpc.solve(x0, ref_traj)

        assert u_cmd.shape == (2,)
        assert math.isfinite(u_cmd[0])
        assert math.isfinite(u_cmd[1])
        assert solve_ms >= 0.0
        assert math.isfinite(cost)
        assert status == 0
        assert iterations >= 0
        assert params["thrust_min"] <= u_cmd[0] <= params["thrust_max"]
        assert params["delta_min"] <= u_cmd[1] <= params["delta_max"]


def test_mpc_tracking_trend_on_curved_path():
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
    path = BSplinePath(control, 0.0, samples, closed=False)

    with tempfile.TemporaryDirectory(prefix="sj_mpc_codegen_") as codegen_dir:
        params = _default_params(codegen_dir)
        params["horizon_steps"] = 10
        params["ref_speed"] = 0.7
        params["base_thrust"] = 12.0
        mpc = MpcController(params)

        x_state = np.array([-0.5, -1.0, 0.3, 0.2, 0.0, 0.0], dtype=float)
        tracking_errors = []
        deltas = []

        for _ in range(12):
            proj = path.project(float(x_state[0]), float(x_state[1]))
            proj_t = 0.0 if proj is None else float(proj.t)
            ref_traj = build_reference_trajectory(
                path,
                proj_t=proj_t,
            current_yaw=float(x_state[2]),
            ref_speed=params["ref_speed"],
            ref_speed_min=params["ref_speed_min"],
            ref_speed_max_lat_acc=params["ref_speed_max_lat_acc"],
            horizon_steps=mpc.horizon_steps,
            dt=mpc.dt,
            base_thrust=params["base_thrust"],
            )
            u_cmd, _, _, status, _ = mpc.solve(x_state, ref_traj)
            assert status == 0
            assert params["thrust_min"] <= u_cmd[0] <= params["thrust_max"]
            assert params["delta_min"] <= u_cmd[1] <= params["delta_max"]

            ref0 = ref_traj[0]
            tracking_errors.append(
                math.hypot(float(x_state[0]) - ref0.x, float(x_state[1]) - ref0.y)
            )
            deltas.append(float(u_cmd[1]))
            x_state = _simulate_step(x_state, u_cmd, mpc.dt, params)

        assert min(tracking_errors[-4:]) < tracking_errors[0]
        assert max(abs(delta) for delta in deltas) > 0.02
