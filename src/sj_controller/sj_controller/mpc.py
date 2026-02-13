import math
import os
import time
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
    horizon_steps: int,
    dt: float,
    base_thrust: float,
) -> List[MpcReference]:
    refs: List[MpcReference] = []
    last_yaw = float(current_yaw)
    speed = float(ref_speed)
    for k in range(horizon_steps):
        t = path.advance_t(proj_t, speed * dt * k)
        sample = path.sample_at_t(t)
        ref_x, ref_y = sample.point
        tx, ty = sample.tangent
        nx, ny = sample.normal
        curv_x, curv_y = sample.curvature
        ref_yaw = math.atan2(ty, tx)
        ref_yaw = unwrap_angle(ref_yaw, last_yaw)
        last_yaw = ref_yaw
        kappa = curv_x * nx + curv_y * ny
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
        }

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

        dx = surge * ca.cos(psi) - sway * ca.sin(psi)
        dy = surge * ca.sin(psi) + sway * ca.cos(psi)
        dpsi = yaw_rate

        force_x = thrust * ca.cos(delta)
        force_y = thrust * ca.sin(delta)
        moment_n = -rotor_arm * force_y

        du = (force_x - Xu * surge - Xuu * ca.fabs(surge) * surge + m * sway * yaw_rate) / m
        dv = (force_y - Yv * sway - Yr * yaw_rate - m * surge * yaw_rate) / m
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

        ocp.constraints.lbu = np.array([self.thrust_min, self.delta_min])
        ocp.constraints.ubu = np.array([self.thrust_max, self.delta_max])
        ocp.constraints.idxbu = np.array([0, 1], dtype=int)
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

        return AcadosOcpSolver(ocp, json_file=json_file)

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
