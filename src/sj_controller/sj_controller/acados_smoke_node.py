#!/usr/bin/env python3

import os
from pathlib import Path

import numpy as np
import casadi as ca

import rclpy
from rclpy.node import Node

from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver


def build_ocp(
    code_export_dir: Path,
    horizon_steps: int,
    tf: float,
    x0: float,
    u_min: float,
    u_max: float,
    weight_x: float,
    weight_u: float,
) -> AcadosOcp:
    model = AcadosModel()
    model.name = "sj_smoke_node"

    x = ca.SX.sym("x")
    u = ca.SX.sym("u")
    xdot = ca.SX.sym("xdot")

    model.x = x
    model.u = u
    model.xdot = xdot
    model.f_expl_expr = u
    model.f_impl_expr = xdot - u

    ocp = AcadosOcp()
    ocp.model = model
    ocp.solver_options.N_horizon = horizon_steps

    ocp.cost.cost_type = "LINEAR_LS"
    ocp.cost.cost_type_e = "LINEAR_LS"

    ocp.cost.W = np.diag([weight_x, weight_u])
    ocp.cost.W_e = np.diag([weight_x])

    ocp.cost.Vx = np.array([[1.0], [0.0]])
    ocp.cost.Vu = np.array([[0.0], [1.0]])
    ocp.cost.Vx_e = np.array([[1.0]])

    ocp.cost.yref = np.array([0.0, 0.0])
    ocp.cost.yref_e = np.array([0.0])

    ocp.constraints.lbu = np.array([u_min])
    ocp.constraints.ubu = np.array([u_max])
    ocp.constraints.idxbu = np.array([0])
    ocp.constraints.x0 = np.array([x0])

    ocp.solver_options.tf = tf
    ocp.solver_options.qp_solver = "PARTIAL_CONDENSING_HPIPM"
    ocp.solver_options.hessian_approx = "GAUSS_NEWTON"
    ocp.solver_options.integrator_type = "ERK"
    ocp.solver_options.nlp_solver_type = "SQP_RTI"

    ocp.code_export_directory = str(code_export_dir)
    return ocp


class AcadosSmokeNode(Node):
    def __init__(self) -> None:
        super().__init__("acados_smoke_node")

        self.declare_parameter("x0", 1.0)
        self.declare_parameter("tf", 1.5)
        self.declare_parameter("horizon_steps", 15)
        self.declare_parameter("u_min", -1.0)
        self.declare_parameter("u_max", 1.0)
        self.declare_parameter("weight_x", 10.0)
        self.declare_parameter("weight_u", 0.1)
        self.declare_parameter("code_export_dir", "/tmp/sj_acados_smoke_node")

        self.exit_code = self.run_smoke_test()

    def run_smoke_test(self) -> int:
        os.environ.setdefault("ACADOS_SOURCE_DIR", "/opt/acados")
        os.environ.setdefault("LD_LIBRARY_PATH", "/opt/acados/lib")

        x0 = float(self.get_parameter("x0").value)
        tf = float(self.get_parameter("tf").value)
        horizon_steps = int(self.get_parameter("horizon_steps").value)
        u_min = float(self.get_parameter("u_min").value)
        u_max = float(self.get_parameter("u_max").value)
        weight_x = float(self.get_parameter("weight_x").value)
        weight_u = float(self.get_parameter("weight_u").value)
        code_export_dir = Path(str(self.get_parameter("code_export_dir").value))
        code_export_dir.mkdir(parents=True, exist_ok=True)

        try:
            ocp = build_ocp(
                code_export_dir=code_export_dir,
                horizon_steps=horizon_steps,
                tf=tf,
                x0=x0,
                u_min=u_min,
                u_max=u_max,
                weight_x=weight_x,
                weight_u=weight_u,
            )
            json_file = code_export_dir / "acados_ocp.json"
            solver = AcadosOcpSolver(ocp, json_file=str(json_file))
        except Exception as exc:  # pragma: no cover - smoke test path
            self.get_logger().error(f"acados setup failed: {exc}")
            return 1

        status = solver.solve()
        if status != 0:
            self.get_logger().error(f"acados solve failed with status {status}")
            return 1

        x_end = solver.get(horizon_steps, "x")
        self.get_logger().info(f"x0={x0:.4f} -> x_end={float(x_end[0]):.4f}")

        if abs(float(x_end[0])) >= abs(x0):
            self.get_logger().warn(
                "Terminal state did not decrease; solver ran but stability check is inconclusive."
            )
            return 2

        self.get_logger().info("acados smoke node passed")
        return 0


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AcadosSmokeNode()
    exit_code = int(getattr(node, "exit_code", 1))
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(exit_code)
