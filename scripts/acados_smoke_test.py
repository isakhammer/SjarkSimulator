#!/usr/bin/env python3
import os
import sys
from pathlib import Path

import numpy as np
import casadi as ca
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver


def build_ocp(code_export_dir: Path, horizon_steps: int = 15, tf: float = 1.5) -> AcadosOcp:
    model = AcadosModel()
    model.name = "sj_smoke"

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

    # Least squares cost: y = [x, u]
    ocp.cost.cost_type = "LINEAR_LS"
    ocp.cost.cost_type_e = "LINEAR_LS"

    ocp.cost.W = np.diag([10.0, 0.1])
    ocp.cost.W_e = np.diag([10.0])

    ocp.cost.Vx = np.array([[1.0], [0.0]])
    ocp.cost.Vu = np.array([[0.0], [1.0]])
    ocp.cost.Vx_e = np.array([[1.0]])

    ocp.cost.yref = np.array([0.0, 0.0])
    ocp.cost.yref_e = np.array([0.0])

    # Input bounds
    ocp.constraints.lbu = np.array([-1.0])
    ocp.constraints.ubu = np.array([1.0])
    ocp.constraints.idxbu = np.array([0])

    ocp.constraints.x0 = np.array([1.0])

    ocp.solver_options.tf = tf
    ocp.solver_options.qp_solver = "PARTIAL_CONDENSING_HPIPM"
    ocp.solver_options.hessian_approx = "GAUSS_NEWTON"
    ocp.solver_options.integrator_type = "ERK"
    ocp.solver_options.nlp_solver_type = "SQP_RTI"

    ocp.code_export_directory = str(code_export_dir)
    return ocp


def run_smoke_test() -> int:
    os.environ.setdefault("ACADOS_SOURCE_DIR", "/opt/acados")
    os.environ.setdefault("LD_LIBRARY_PATH", "/opt/acados/lib")

    code_export_dir = Path("/tmp/sj_acados_smoke")
    code_export_dir.mkdir(parents=True, exist_ok=True)

    ocp = build_ocp(code_export_dir)
    json_file = code_export_dir / "acados_ocp.json"

    solver = AcadosOcpSolver(ocp, json_file=str(json_file))

    x0 = np.array([1.0])

    status = solver.solve()
    if status != 0:
        print(f"acados solve failed with status {status}")
        return 1

    x_end = solver.get(ocp.solver_options.N_horizon, "x")
    print(f"x0={x0[0]:.4f} -> x_end={x_end[0]:.4f}")

    if abs(x_end[0]) >= abs(x0[0]):
        print("Warning: terminal state did not decrease; solver ran but stability check is inconclusive.")
        return 2

    print("acados smoke test passed")
    return 0


if __name__ == "__main__":
    sys.exit(run_smoke_test())
