#!/usr/bin/env python3

import argparse
import csv
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from sj_controller.simple_mpc import MpcController, build_reference_trajectory
from sj_sim.fossen import Fossen6DOF
from sj_utils.bspline import BSplinePath, ProjectionTracker, samples_from_density
from sj_utils.ros_params import load_ros_params


def yaw_from_quaternion_wxyz(quaternion_wxyz: np.ndarray) -> float:
    qw, qx, qy, qz = quaternion_wxyz
    return math.atan2(
        2.0 * (qw * qz + qx * qy),
        1.0 - 2.0 * (qy * qy + qz * qz),
    )


def build_circle_path(radius: float, center_x: float, center_y: float, samples_per_meter: float) -> BSplinePath:
    angles = [-0.5 * math.pi, 0.0, 0.5 * math.pi, math.pi, 1.5 * math.pi]
    control = [(center_x + radius * math.cos(a), center_y + radius * math.sin(a)) for a in angles]
    samples = samples_from_density(control, samples_per_meter, closed=True)
    return BSplinePath(control, 0.0, samples, closed=True)


def load_params(config_path: str | None) -> tuple[dict, dict]:
    controller_defaults = {
        "path_topic": "/planner_ns/path",
        "mpc_dt": 0.1,
        "horizon_steps": 20,
        "ref_speed": 1.0,
        "base_thrust": 15.0,
        "thrust_min": -40.0,
        "thrust_max": 40.0,
        "delta_min": -0.6,
        "delta_max": 0.6,
        "samples_per_meter": 4.0,
        "max_proj_jump": 2.0,
        "acados_codegen_dir": "/tmp/sj_mpc_acados",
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
    sim_defaults = {
        "sim_model": "6dof",
        "integrator": "expmap",
        "m": 70.0,
        "Ix": 10.0,
        "Iy": 10.0,
        "Iz": 10.0,
        "Xu": 5.0,
        "Xuu": 1.0,
        "Yv": 40.0,
        "Yr": 5.0,
        "Nv": 5.0,
        "Nr": 40.0,
        "Zw": 0.0,
        "Kp": 0.0,
        "Mq": 0.0,
        "Yvv": 0.0,
        "Zww": 0.0,
        "Kpp": 0.0,
        "Mqq": 0.0,
        "Nrr": 0.0,
        "added_mass_x": 0.0,
        "added_mass_y": 0.0,
        "added_mass_z": 0.0,
        "added_mass_k": 0.0,
        "added_mass_m": 0.0,
        "added_mass_n": 0.0,
        "r_g_x": 0.0,
        "r_g_y": 0.0,
        "r_g_z": 0.0,
        "r_b_x": 0.0,
        "r_b_y": 0.0,
        "r_b_z": 0.0,
        "weight": -1.0,
        "buoyancy": -1.0,
        "l": 0.5,
        "dt": 0.02,
    }
    if config_path:
        controller_params = load_ros_params(config_path, "controller_node", controller_defaults)
        sim_params = load_ros_params(config_path, "sim_node", sim_defaults)
    else:
        controller_params = controller_defaults
        sim_params = sim_defaults
    return controller_params, sim_params


def build_fossen_sim(sim_params: dict) -> Fossen6DOF:
    inertia = np.diag([sim_params["Ix"], sim_params["Iy"], sim_params["Iz"]])
    d_linear = np.zeros((6, 6), dtype=float)
    d_linear[0, 0] = sim_params["Xu"]
    d_linear[1, 1] = sim_params["Yv"]
    d_linear[2, 2] = sim_params["Zw"]
    d_linear[3, 3] = sim_params["Kp"]
    d_linear[4, 4] = sim_params["Mq"]
    d_linear[5, 5] = sim_params["Nr"]
    d_linear[1, 5] = sim_params["Yr"]
    d_linear[5, 1] = sim_params["Nv"]
    d_quad = np.zeros((6, 6), dtype=float)
    d_quad[0, 0] = sim_params["Xuu"]
    d_quad[1, 1] = sim_params["Yvv"]
    d_quad[2, 2] = sim_params["Zww"]
    d_quad[3, 3] = sim_params["Kpp"]
    d_quad[4, 4] = sim_params["Mqq"]
    d_quad[5, 5] = sim_params["Nrr"]
    added_mass = np.diag(
        [
            sim_params["added_mass_x"],
            sim_params["added_mass_y"],
            sim_params["added_mass_z"],
            sim_params["added_mass_k"],
            sim_params["added_mass_m"],
            sim_params["added_mass_n"],
        ]
    )
    r_g = np.array([sim_params["r_g_x"], sim_params["r_g_y"], sim_params["r_g_z"]], dtype=float)
    r_b = np.array([sim_params["r_b_x"], sim_params["r_b_y"], sim_params["r_b_z"]], dtype=float)
    weight = None if sim_params["weight"] < 0.0 else sim_params["weight"]
    buoyancy = None if sim_params["buoyancy"] < 0.0 else sim_params["buoyancy"]

    return Fossen6DOF(
        mass_kg=sim_params["m"],
        inertia_cg_kgm2=inertia,
        added_mass_kg=added_mass,
        linear_damping=d_linear,
        quadratic_damping=d_quad,
        r_g_m=r_g,
        r_b_m=r_b,
        weight_n=weight,
        buoyancy_n=buoyancy,
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="Offline MPC vs Fossen6DOF benchmark loop")
    parser.add_argument("--config", type=str, default="", help="Path to sim_controller_params_6dof.yaml")
    parser.add_argument("--steps", type=int, default=400, help="Number of simulation steps")
    parser.add_argument("--path-radius", type=float, default=6.0, help="Circle radius")
    parser.add_argument("--path-center-x", type=float, default=0.0, help="Circle center x")
    parser.add_argument("--path-center-y", type=float, default=6.0, help="Circle center y")
    parser.add_argument("--log", type=str, default="", help="CSV log path")
    args = parser.parse_args()

    controller_params, sim_params = load_params(args.config or None)

    os.environ.setdefault("ACADOS_SOURCE_DIR", str(controller_params.get("acados_source_dir", "/opt/acados")))
    os.environ.setdefault("LD_LIBRARY_PATH", "/opt/acados/lib")

    mpc = MpcController(controller_params)
    path = build_circle_path(
        args.path_radius,
        args.path_center_x,
        args.path_center_y,
        float(controller_params["samples_per_meter"]),
    )

    sim = build_fossen_sim(sim_params)
    dt = float(sim_params["dt"])
    integrator = str(sim_params.get("integrator", "expmap")).lower()

    state = np.zeros(13, dtype=float)
    state[3] = 1.0

    tracker = ProjectionTracker()
    log_rows = []

    total_solve_ms = 0.0
    steps_run = 0
    start = time.perf_counter()
    for k in range(args.steps):
        x, y = float(state[0]), float(state[1])
        qw, qx, qy, qz = state[3:7]
        yaw = yaw_from_quaternion_wxyz(np.array([qw, qx, qy, qz], dtype=float))
        u, v, r = float(state[7]), float(state[8]), float(state[12])

        proj_t = tracker.project_t(
            path,
            x,
            y,
            max_jump=float(controller_params["max_proj_jump"]),
            psi=yaw,
            u=u,
            v=v,
            dt=dt,
        )
        if proj_t is None:
            break

        ref_traj = build_reference_trajectory(
            path,
            proj_t,
            yaw,
            float(controller_params["ref_speed"]),
            mpc.horizon_steps,
            mpc.dt,
            float(controller_params["base_thrust"]),
        )
        x0 = np.array([x, y, yaw, u, v, r], dtype=float)
        u_cmd, solve_ms, cost, status, iterations = mpc.solve(x0, ref_traj)
        total_solve_ms += solve_ms

        thrust = float(np.clip(u_cmd[0], controller_params["thrust_min"], controller_params["thrust_max"]))
        delta = float(np.clip(u_cmd[1], controller_params["delta_min"], controller_params["delta_max"]))

        force_x = thrust * math.cos(delta)
        force_y = thrust * math.sin(delta)
        moment_n = -float(sim_params["l"]) * force_y
        tau = np.array([force_x, force_y, 0.0, 0.0, 0.0, moment_n], dtype=float)

        state = sim.step(state, tau, dt, method=integrator)
        steps_run += 1

        if args.log:
            log_rows.append(
                {
                    "step": k,
                    "x": x,
                    "y": y,
                    "yaw": yaw,
                    "u": u,
                    "v": v,
                    "r": r,
                    "thrust": thrust,
                    "delta": delta,
                    "solve_ms": solve_ms,
                    "cost": cost,
                    "status": status,
                    "iter": iterations,
                }
            )

    elapsed = time.perf_counter() - start
    avg_solve = total_solve_ms / max(1, steps_run)
    print(f"Finished {steps_run} steps in {elapsed:.2f}s; avg solve {avg_solve:.2f} ms")

    if args.log:
        log_path = Path(args.log)
        log_path.parent.mkdir(parents=True, exist_ok=True)
        with log_path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=log_rows[0].keys())
            writer.writeheader()
            writer.writerows(log_rows)
        print(f"Wrote log to {log_path}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
