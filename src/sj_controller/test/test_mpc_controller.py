import math
import tempfile

import numpy as np

from sj_controller.mpc import MpcController, build_reference_trajectory
from sj_utils.bspline import BSplinePath, samples_from_density


def _default_params(codegen_dir: str) -> dict:
    return {
        "mpc_dt": 0.2,
        "horizon_steps": 8,
        "ref_speed": 0.5,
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
        assert status >= 0
        assert iterations >= 0
