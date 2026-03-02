#!/usr/bin/env python3
import argparse
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def _add_repo_python_paths(repo_root: Path) -> None:
    sys.path.insert(0, str(repo_root / "src" / "sj_sim"))


def _default_params() -> dict:
    return {
        "m": 70.0,
        "Iz": 10.0,
        "Xu": 5.0,
        "Xuu": 1.0,
        "Yv": 40.0,
        "Yr": 5.0,
        "Nv": 5.0,
        "Nr": 40.0,
        "l": 0.5,
    }


def _command_at_time(t: float, args: argparse.Namespace) -> tuple[float, float]:
    if args.switch_time is None or t < args.switch_time:
        return args.thrust_1, args.delta_1
    return args.thrust_2, args.delta_2


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Plot 3-DOF boat trajectory for a chosen initial condition."
    )
    parser.add_argument("--duration", type=float, default=30.0, help="Duration [s].")
    parser.add_argument("--dt", type=float, default=0.05, help="Time step [s].")

    parser.add_argument("--x0", type=float, default=0.0, help="Initial x [m].")
    parser.add_argument("--y0", type=float, default=0.0, help="Initial y [m].")
    parser.add_argument("--psi0", type=float, default=0.0, help="Initial yaw [rad].")
    parser.add_argument("--u0", type=float, default=0.0, help="Initial surge [m/s].")
    parser.add_argument("--v0", type=float, default=0.0, help="Initial sway [m/s].")
    parser.add_argument("--r0", type=float, default=0.0, help="Initial yaw-rate [rad/s].")

    parser.add_argument(
        "--thrust-1", type=float, default=20.0, help="Segment 1 thrust [N]."
    )
    parser.add_argument(
        "--delta-1", type=float, default=0.0, help="Segment 1 steering angle [rad]."
    )
    parser.add_argument(
        "--switch-time",
        type=float,
        default=15.0,
        help="Command switch time [s]. Use negative value to disable switching.",
    )
    parser.add_argument(
        "--thrust-2", type=float, default=20.0, help="Segment 2 thrust [N]."
    )
    parser.add_argument(
        "--delta-2", type=float, default=-0.35, help="Segment 2 steering angle [rad]."
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("artifacts/trajectory_plot.png"),
        help="Output PNG path.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    if args.switch_time is not None and args.switch_time < 0.0:
        args.switch_time = None

    repo_root = Path(__file__).resolve().parents[1]
    _add_repo_python_paths(repo_root)
    from sj_sim.Boat3DOF import Boat3DOF

    params = _default_params()
    boat = Boat3DOF(params)
    boat.state = np.array([args.x0, args.y0, args.psi0, args.u0, args.v0, args.r0], dtype=float)

    steps = max(1, int(math.ceil(args.duration / args.dt)))
    ts = np.zeros(steps + 1, dtype=float)
    xs = np.zeros(steps + 1, dtype=float)
    ys = np.zeros(steps + 1, dtype=float)
    psis = np.zeros(steps + 1, dtype=float)
    us = np.zeros(steps + 1, dtype=float)
    rs = np.zeros(steps + 1, dtype=float)

    x, y, psi, u, _, r = boat.state
    xs[0], ys[0], psis[0], us[0], rs[0] = x, y, psi, u, r

    for k in range(1, steps + 1):
        t = k * args.dt
        thrust, delta = _command_at_time(t, args)
        boat.step(thrust, delta, args.dt)

        ts[k] = t
        x, y, psi, u, _, r = boat.state
        xs[k], ys[k], psis[k], us[k], rs[k] = x, y, psi, u, r

    args.output.parent.mkdir(parents=True, exist_ok=True)

    fig, axs = plt.subplots(2, 2, figsize=(11, 8))
    ax_xy = axs[0, 0]
    ax_xy.plot(xs, ys, linewidth=1.8)
    ax_xy.scatter([xs[0]], [ys[0]], label="start", s=35)
    ax_xy.scatter([xs[-1]], [ys[-1]], label="end", s=35)
    ax_xy.set_title("Trajectory (x-y)")
    ax_xy.set_xlabel("x [m]")
    ax_xy.set_ylabel("y [m]")
    ax_xy.axis("equal")
    ax_xy.grid(True, alpha=0.3)
    ax_xy.legend()

    axs[0, 1].plot(ts, us)
    axs[0, 1].set_title("Surge u(t)")
    axs[0, 1].set_xlabel("t [s]")
    axs[0, 1].set_ylabel("u [m/s]")
    axs[0, 1].grid(True, alpha=0.3)

    axs[1, 0].plot(ts, psis)
    axs[1, 0].set_title("Yaw psi(t)")
    axs[1, 0].set_xlabel("t [s]")
    axs[1, 0].set_ylabel("psi [rad]")
    axs[1, 0].grid(True, alpha=0.3)

    axs[1, 1].plot(ts, rs)
    axs[1, 1].set_title("Yaw-rate r(t)")
    axs[1, 1].set_xlabel("t [s]")
    axs[1, 1].set_ylabel("r [rad/s]")
    axs[1, 1].grid(True, alpha=0.3)

    fig.suptitle("Boat3DOF Trajectory from Initial Condition", fontsize=13)
    fig.tight_layout()
    fig.savefig(args.output, dpi=150)
    print(f"Saved trajectory plot to: {args.output}")


if __name__ == "__main__":
    main()
