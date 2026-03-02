import math
import os
import time
import warnings
from dataclasses import dataclass
from typing import List

import casadi as ca
import numpy as np
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver

from sj_utils.bspline import BSplinePath


@dataclass
class MpcReference:
    x: float
    y: float
    psi: float
    u: float
    v: float
    r: float
    thrust: float
    delta: float


def unwrap_angle(reference: float, current: float) -> float:
    delta = reference - current
    delta = (delta + math.pi) % (2.0 * math.pi) - math.pi
    return current + delta


def build_reference_trajectory(
    path: BSplinePath,
    proj_t: float,
    current_yaw: float,
    ref_speed: float,
    ref_speed_min: float,
    ref_speed_max_lat_acc: float,
    horizon_steps: int,
    dt: float,
    base_thrust: float,
) -> List[MpcReference]:
    refs: List[MpcReference] = []
    last_yaw = float(current_yaw)
    speed_nominal = max(0.0, float(ref_speed))
    speed_min = max(0.0, min(float(ref_speed_min), speed_nominal))
    max_lat_acc = max(0.0, float(ref_speed_max_lat_acc))
    s_lookahead = 0.0
    for k in range(horizon_steps):
        t = path.advance_t(proj_t, s_lookahead)
        sample = path.sample_at_t(t)
        ref_x, ref_y = sample.point
        tx, ty = sample.tangent
        nx, ny = sample.normal
        curv_x, curv_y = sample.curvature
        ref_yaw = math.atan2(ty, tx)
        ref_yaw = unwrap_angle(ref_yaw, last_yaw)
        last_yaw = ref_yaw
        kappa = curv_x * nx + curv_y * ny
        speed = speed_nominal
        if max_lat_acc > 0.0:
            kappa_abs = abs(float(kappa))
            if kappa_abs > 1e-6:
                speed_curve = math.sqrt(max_lat_acc / kappa_abs)
                speed = min(speed, max(speed_min, speed_curve))
        ref_r = kappa * speed
        refs.append(
            MpcReference(
                x=float(ref_x),
                y=float(ref_y),
                psi=float(ref_yaw),
                u=float(speed),
                v=0.0,
                r=float(ref_r),
                thrust=float(base_thrust),
                delta=0.0,
            )
        )
        s_lookahead += speed * dt
    return refs


class MpcController:
    def __init__(self, params: dict):
        self.dt = float(params["mpc_dt"])
        self.horizon_steps = int(params["horizon_steps"])
        if self.horizon_steps <= 0:
            raise ValueError("horizon_steps must be > 0")

        self.thrust_min = float(params["thrust_min"])
        self.thrust_max = float(params["thrust_max"])
        self.delta_min = float(params["delta_min"])
        self.delta_max = float(params["delta_max"])

        self.weight_x = float(params["weight_x"])
        self.weight_y = float(params["weight_y"])
        self.weight_psi = float(params["weight_psi"])
        self.weight_u = float(params["weight_u"])
        self.weight_v = float(params["weight_v"])
        self.weight_r = float(params["weight_r"])
        self.weight_thrust = float(params["weight_thrust"])
        self.weight_delta = float(params["weight_delta"])
        self.weight_x_terminal = float(params["weight_x_terminal"])
        self.weight_y_terminal = float(params["weight_y_terminal"])
        self.weight_psi_terminal = float(params["weight_psi_terminal"])
        self.weight_u_terminal = float(params["weight_u_terminal"])
        self.weight_v_terminal = float(params["weight_v_terminal"])
        self.weight_r_terminal = float(params["weight_r_terminal"])

        self.tube_enable = bool(params.get("tube_enable", False))
        self.v_abs_max = float(params.get("v_abs_max", 0.0))
        self.r_abs_max = float(params.get("r_abs_max", 0.0))

        # Linear tube feedback: u = v + K * (x_actual - x_nominal).
        # State ordering is [x, y, psi, u, v, r].
        self.k_fb = np.zeros((2, 6), dtype=float)
        self.k_fb[0, 3] = float(params.get("tube_k_thrust_u", -4.0))
        self.k_fb[0, 4] = float(params.get("tube_k_thrust_v", -1.0))
        self.k_fb[1, 2] = float(params.get("tube_k_delta_psi", -0.35))
        self.k_fb[1, 4] = float(params.get("tube_k_delta_v", -0.05))
        self.k_fb[1, 5] = float(params.get("tube_k_delta_r", -0.08))

        # Conservative error bounds used for input/state tightening.
        self.e_max = np.array(
            [
                float(params.get("tube_e_x_max", 1.5)),
                float(params.get("tube_e_y_max", 1.5)),
                float(params.get("tube_e_psi_max", 0.4)),
                float(params.get("tube_e_u_max", 0.5)),
                float(params.get("tube_e_v_max", 0.3)),
                float(params.get("tube_e_r_max", 0.4)),
            ],
            dtype=float,
        )

        self.model_params = {
            "m": float(params["m"]),
            "Iz": float(params["Iz"]),
            "Xu": float(params["Xu"]),
            "Xuu": float(params["Xuu"]),
            "Yv": float(params["Yv"]),
            "Yr": float(params["Yr"]),
            "Nv": float(params["Nv"]),
            "Nr": float(params["Nr"]),
            "l": float(params["l"]),
            "thruster_lateral_force_gain": float(
                params.get("thruster_lateral_force_gain", 1.0)
            ),
            "thruster_yaw_moment_gain": float(
                params.get("thruster_yaw_moment_gain", 1.0)
            ),
        }
        # Optional cross-coupling lets us match the simulator dynamics closely
        # while keeping a simpler fallback model available for robust tuning.
        self.model_use_coupling = bool(params.get("model_use_coupling", False))

        acados_source = str(params.get("acados_source_dir", "/opt/acados"))
        os.environ.setdefault("ACADOS_SOURCE_DIR", acados_source)

        self.code_export_dir = str(params["acados_codegen_dir"])
        if not self.code_export_dir:
            self.code_export_dir = "/tmp/sj_mpc_acados"
        os.makedirs(self.code_export_dir, exist_ok=True)

        self.solver = self._build_solver()

    def _build_solver(self) -> AcadosOcpSolver:
        model = AcadosModel()
        model.name = "sj_mpc_boat"

        x = ca.SX.sym("x", 6)
        u = ca.SX.sym("u", 2)
        xdot = ca.SX.sym("xdot", 6)

        psi = x[2]
        surge = x[3]
        sway = x[4]
        yaw_rate = x[5]
        thrust = u[0]
        delta = u[1]

        m = self.model_params["m"]
        Iz = self.model_params["Iz"]
        Xu = self.model_params["Xu"]
        Xuu = self.model_params["Xuu"]
        Yv = self.model_params["Yv"]
        Yr = self.model_params["Yr"]
        Nv = self.model_params["Nv"]
        Nr = self.model_params["Nr"]
        rotor_arm = self.model_params["l"]
        lateral_gain = self.model_params["thruster_lateral_force_gain"]
        yaw_gain = self.model_params["thruster_yaw_moment_gain"]

        dx = surge * ca.cos(psi) - sway * ca.sin(psi)
        dy = surge * ca.sin(psi) + sway * ca.cos(psi)
        dpsi = yaw_rate

        force_x = thrust * ca.cos(delta)
        force_y_raw = thrust * ca.sin(delta)
        force_y = lateral_gain * force_y_raw
        moment_n = -rotor_arm * yaw_gain * force_y_raw

        coupling_du = m * sway * yaw_rate if self.model_use_coupling else 0.0
        coupling_dv = -m * surge * yaw_rate if self.model_use_coupling else 0.0
        du = (force_x - Xu * surge - Xuu * ca.fabs(surge) * surge + coupling_du) / m
        dv = (force_y - Yv * sway - Yr * yaw_rate + coupling_dv) / m
        dr = (moment_n - Nv * sway - Nr * yaw_rate) / Iz

        f_expl = ca.vertcat(dx, dy, dpsi, du, dv, dr)

        model.x = x
        model.xdot = xdot
        model.u = u
        model.f_expl_expr = f_expl
        model.f_impl_expr = xdot - f_expl

        ocp = AcadosOcp()
        ocp.model = model
        if hasattr(ocp.solver_options, "N"):
            ocp.solver_options.N = self.horizon_steps
        elif hasattr(ocp.solver_options, "N_horizon"):
            ocp.solver_options.N_horizon = self.horizon_steps
        else:
            raise AttributeError("acados solver options missing N/N_horizon")

        ocp.cost.cost_type = "NONLINEAR_LS"
        ocp.cost.cost_type_e = "NONLINEAR_LS"

        y_expr = ca.vertcat(x, u)
        y_expr_e = x
        ocp.model.cost_y_expr = y_expr
        ocp.model.cost_y_expr_e = y_expr_e

        W = np.diag(
            [
                self.weight_x,
                self.weight_y,
                self.weight_psi,
                self.weight_u,
                self.weight_v,
                self.weight_r,
                self.weight_thrust,
                self.weight_delta,
            ]
        )
        W_e = np.diag(
            [
                self.weight_x_terminal,
                self.weight_y_terminal,
                self.weight_psi_terminal,
                self.weight_u_terminal,
                self.weight_v_terminal,
                self.weight_r_terminal,
            ]
        )
        ocp.cost.W = W
        ocp.cost.W_e = W_e
        ocp.cost.yref = np.zeros(8)
        ocp.cost.yref_e = np.zeros(6)

        margins = np.zeros(2, dtype=float)
        if self.tube_enable:
            margins = np.abs(self.k_fb) @ self.e_max

        tightened_lbu = np.array(
            [self.thrust_min + margins[0], self.delta_min + margins[1]], dtype=float
        )
        tightened_ubu = np.array(
            [self.thrust_max - margins[0], self.delta_max - margins[1]], dtype=float
        )
        if np.any(tightened_lbu >= tightened_ubu):
            raise ValueError(
                "Tube tightening leaves empty input set. Reduce tube gains/error bounds."
            )

        ocp.constraints.lbu = tightened_lbu
        ocp.constraints.ubu = tightened_ubu
        ocp.constraints.idxbu = np.array([0, 1], dtype=int)

        idxbx = []
        lbx = []
        ubx = []
        if self.v_abs_max > 0.0:
            v_margin = self.e_max[4] if self.tube_enable else 0.0
            v_limit = self.v_abs_max - v_margin
            if v_limit <= 0.0:
                raise ValueError("Tube tightening leaves empty sway-velocity bound.")
            idxbx.append(4)
            lbx.append(-v_limit)
            ubx.append(v_limit)
        if self.r_abs_max > 0.0:
            r_margin = self.e_max[5] if self.tube_enable else 0.0
            r_limit = self.r_abs_max - r_margin
            if r_limit <= 0.0:
                raise ValueError("Tube tightening leaves empty yaw-rate bound.")
            idxbx.append(5)
            lbx.append(-r_limit)
            ubx.append(r_limit)
        if idxbx:
            idxbx_np = np.array(idxbx, dtype=int)
            lbx_np = np.array(lbx, dtype=float)
            ubx_np = np.array(ubx, dtype=float)
            ocp.constraints.idxbx = idxbx_np
            ocp.constraints.lbx = lbx_np
            ocp.constraints.ubx = ubx_np
            ocp.constraints.idxbx_e = idxbx_np.copy()
            ocp.constraints.lbx_e = lbx_np.copy()
            ocp.constraints.ubx_e = ubx_np.copy()
        ocp.constraints.x0 = np.zeros(6)

        ocp.solver_options.tf = float(self.horizon_steps) * self.dt
        ocp.solver_options.qp_solver = "PARTIAL_CONDENSING_HPIPM"
        ocp.solver_options.qp_solver_cond_N = min(5, self.horizon_steps)
        ocp.solver_options.hessian_approx = "GAUSS_NEWTON"
        ocp.solver_options.integrator_type = "ERK"
        ocp.solver_options.nlp_solver_type = "SQP_RTI"
        ocp.solver_options.sim_method_num_steps = 2
        ocp.solver_options.sim_method_num_stages = 4
        ocp.solver_options.print_level = 0

        ocp.code_export_directory = self.code_export_dir
        json_file = os.path.join(self.code_export_dir, "acados_ocp.json")
        with warnings.catch_warnings():
            warnings.filterwarnings(
                "ignore",
                message=r"Call to deprecated function \(or staticmethod\) N\..*",
                category=DeprecationWarning,
            )
            return AcadosOcpSolver(ocp, json_file=json_file)

    def apply_tube_feedback(self, u_nominal: np.ndarray, state_error: np.ndarray) -> np.ndarray:
        u_nom = np.asarray(u_nominal, dtype=float).reshape(2,)
        if not self.tube_enable:
            return u_nom

        e = np.asarray(state_error, dtype=float).reshape(6,)
        return u_nom + (self.k_fb @ e)

    def predict_next_state(
        self, x: np.ndarray, u_cmd: np.ndarray, dt: float | None = None
    ) -> np.ndarray:
        dt_use = self.dt if dt is None else float(dt)
        state = np.asarray(x, dtype=float).reshape(6,).copy()
        cmd = np.asarray(u_cmd, dtype=float).reshape(2,)

        psi = float(state[2])
        surge = float(state[3])
        sway = float(state[4])
        yaw_rate = float(state[5])
        thrust = float(cmd[0])
        delta = float(cmd[1])

        m = self.model_params["m"]
        iz = self.model_params["Iz"]
        xu = self.model_params["Xu"]
        xuu = self.model_params["Xuu"]
        yv = self.model_params["Yv"]
        yr = self.model_params["Yr"]
        nv = self.model_params["Nv"]
        nr = self.model_params["Nr"]
        rotor_arm = self.model_params["l"]
        lateral_gain = self.model_params["thruster_lateral_force_gain"]
        yaw_gain = self.model_params["thruster_yaw_moment_gain"]

        force_x = thrust * math.cos(delta)
        force_y_raw = thrust * math.sin(delta)
        force_y = lateral_gain * force_y_raw
        moment_n = -rotor_arm * yaw_gain * force_y_raw

        dx = surge * math.cos(psi) - sway * math.sin(psi)
        dy = surge * math.sin(psi) + sway * math.cos(psi)
        dpsi = yaw_rate
        coupling_du = m * sway * yaw_rate if self.model_use_coupling else 0.0
        coupling_dv = -m * surge * yaw_rate if self.model_use_coupling else 0.0
        du = (force_x - xu * surge - xuu * abs(surge) * surge + coupling_du) / m
        dv = (force_y - yv * sway - yr * yaw_rate + coupling_dv) / m
        dr = (moment_n - nv * sway - nr * yaw_rate) / iz

        state[0] += dt_use * dx
        state[1] += dt_use * dy
        state[2] += dt_use * dpsi
        state[3] += dt_use * du
        state[4] += dt_use * dv
        state[5] += dt_use * dr
        return state

    def solve(
        self, x0: np.ndarray, ref_traj: List[MpcReference]
    ) -> tuple[np.ndarray, float, float, int, int]:
        if len(ref_traj) != self.horizon_steps:
            raise ValueError("Reference trajectory length mismatch")

        self.solver.set(0, "lbx", x0)
        self.solver.set(0, "ubx", x0)

        for k, ref in enumerate(ref_traj):
            yref = np.array(
                [
                    ref.x,
                    ref.y,
                    ref.psi,
                    ref.u,
                    ref.v,
                    ref.r,
                    ref.thrust,
                    ref.delta,
                ],
                dtype=float,
            )
            self.solver.set(k, "yref", yref)

        terminal = ref_traj[-1]
        yref_e = np.array(
            [
                terminal.x,
                terminal.y,
                terminal.psi,
                terminal.u,
                terminal.v,
                terminal.r,
            ],
            dtype=float,
        )
        self.solver.set(self.horizon_steps, "yref", yref_e)

        start = time.perf_counter()
        status = self.solver.solve()
        solve_time_ms = (time.perf_counter() - start) * 1000.0

        try:
            cost = float(self.solver.get_cost())
        except Exception:
            cost = 0.0

        try:
            iterations = int(self.solver.get_stats("sqp_iter"))
        except Exception:
            iterations = 0

        u0 = np.asarray(self.solver.get(0, "u"), dtype=float).reshape(2,)

        return u0, solve_time_ms, cost, int(status), iterations

    def get_predicted_states(self) -> np.ndarray:
        states = np.zeros((self.horizon_steps + 1, 6), dtype=float)
        for k in range(self.horizon_steps + 1):
            xk = np.asarray(self.solver.get(k, "x"), dtype=float).reshape(6,)
            states[k, :] = xk
        return states
