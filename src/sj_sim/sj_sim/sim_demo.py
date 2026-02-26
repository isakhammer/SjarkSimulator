import numpy as np
import matplotlib.pyplot as plt
from sj_sim.fossen import Fossen6DOF


def main():
    params = {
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
        "l": 0.5,
    }

    d_linear = np.zeros((6, 6), dtype=float)
    d_linear[0, 0] = params["Xu"]
    d_linear[1, 1] = params["Yv"]
    d_linear[1, 5] = params["Yr"]
    d_linear[5, 1] = params["Nv"]
    d_linear[5, 5] = params["Nr"]
    d_quad = np.zeros((6, 6), dtype=float)
    d_quad[0, 0] = params["Xuu"]
    model = Fossen6DOF(
        mass_kg=params["m"],
        inertia_cg_kgm2=np.diag([params["Ix"], params["Iy"], params["Iz"]]),
        linear_damping=d_linear,
        quadratic_damping=d_quad,
    )

    dt = 0.05
    t_end = 60.0
    steps = int(t_end / dt)
    state = np.zeros(13, dtype=float)
    state[3] = 1.0

    cmd_straight = (20.0, 0.0)
    cmd_turn = (20.0, -0.4)

    ts = np.zeros(steps + 1)
    xs = np.zeros(steps + 1)
    ys = np.zeros(steps + 1)
    psis = np.zeros(steps + 1)
    us = np.zeros(steps + 1)
    vs = np.zeros(steps + 1)
    rs = np.zeros(steps + 1)

    for k in range(steps + 1):
        t = k * dt

        if t < 20.0:
            thrust, delta = cmd_straight
        else:
            thrust, delta = cmd_turn

        x_force = thrust * np.cos(delta)
        y_force = thrust * np.sin(delta)
        tau = np.array(
            [x_force, y_force, 0.0, 0.0, 0.0, -params["l"] * y_force],
            dtype=float,
        )
        if k > 0:
            state = model.step(state, tau, dt, method="rk4")

        ts[k] = t
        x, y = state[0], state[1]
        qw, qx, qy, qz = state[3:7]
        u, v, _, _, _, r = state[7:]
        psi = np.arctan2(
            2.0 * (qw * qz + qx * qy),
            1.0 - 2.0 * (qy * qy + qz * qz),
        )
        xs[k] = x
        ys[k] = y
        psis[k] = psi
        us[k] = u
        vs[k] = v
        rs[k] = r

    plt.figure()
    plt.plot(xs, ys)
    plt.xlabel("x [m]")
    plt.ylabel("y [m]")
    plt.title("Boat Trajectory")
    plt.axis("equal")
    plt.grid(True)

    plt.figure()
    plt.plot(ts, us)
    plt.xlabel("time [s]")
    plt.title("Surge Speed u(t)")
    plt.grid(True)

    plt.figure()
    plt.plot(ts, psis)
    plt.xlabel("time [s]")
    plt.ylabel("psi [rad]")
    plt.title("Heading psi(t)")
    plt.grid(True)

    plt.figure()
    plt.plot(ts, rs)
    plt.xlabel("time [s]")
    plt.ylabel("r [rad/s]")
    plt.title("Yaw rate r(t)")
    plt.grid(True)

    plt.show()


if __name__ == "__main__":
    main()
