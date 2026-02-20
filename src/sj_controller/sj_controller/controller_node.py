#!/usr/bin/env python3

import math
import os
from typing import Optional

import numpy as np

import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory

from sj_controller.mpc import MpcController, build_reference_trajectory
from sj_utils.bspline import BSplinePath, ProjectionTracker, samples_from_density
from sj_utils.ros_params import load_ros_params
from sj_msg.msg import BoatState, BsplinePath, ControllerState, RotorCommand


def wrap_to_pi(angle: float) -> float:
    return (float(angle) + np.pi) % (2.0 * np.pi) - np.pi


def clamp_rotor_command(
    u_cmd: np.ndarray,
    status: int,
    thrust_min: float,
    thrust_max: float,
    delta_min: float,
    delta_max: float,
) -> tuple[float, float]:
    if int(status) != 0 or not np.all(np.isfinite(u_cmd)):
        return 0.0, 0.0

    thrust = float(max(thrust_min, min(thrust_max, u_cmd[0])))
    delta = float(max(delta_min, min(delta_max, u_cmd[1])))
    return thrust, delta


class ControllerNode(Node):
    def __init__(self):
        super().__init__("mpc_controller")

        default_config = os.path.join(
            get_package_share_directory("sj_launch"),
            "config",
            "sim_controller_params.yaml",
        )
        self.declare_parameter("config_path", default_config)
        config_path = self.get_parameter("config_path").value

        defaults = {
            "path_topic": "/planner_ns/path",
            "mpc_dt": 0.1,
            "horizon_steps": 20,
            "ref_speed": 1.0,
            # Distance ahead of projection for first MPC reference point.
            # If < 0, use one-step lookahead: ref_speed * mpc_dt.
            "reference_lookahead_m": -1.0,
            "base_thrust": 15.0,
            "thrust_min": -40.0,
            "thrust_max": 40.0,
            "delta_min": -0.6,
            "delta_max": 0.6,
            "samples_per_meter": 4.0,
            "max_proj_jump": 2.0,
            # If tracker projection is clearly stale on closed loops, snap to
            # global nearest-point projection.
            "closed_path_reanchor_dist_m": 3.0,
            "closed_path_reanchor_margin_m": 0.75,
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
            "model_use_coupling": False,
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
            "tube_enable": False,
            "tube_k_thrust_u": -4.0,
            "tube_k_thrust_v": -1.0,
            "tube_k_delta_psi": -0.35,
            "tube_k_delta_v": -0.05,
            "tube_k_delta_r": -0.08,
            "tube_e_x_max": 1.5,
            "tube_e_y_max": 1.5,
            "tube_e_psi_max": 0.4,
            "tube_e_u_max": 0.5,
            "tube_e_v_max": 0.3,
            "tube_e_r_max": 0.4,
            "v_abs_max": 1.2,
            "r_abs_max": 1.2,
            "tube_nominal_reset_xy": 5.0,
            "tube_nominal_reset_psi": 1.2,
        }
        defaults = load_ros_params(
            config_path, "controller_node", defaults, logger=self.get_logger()
        )
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        params = {p.name: p.value for p in self.get_parameters(defaults.keys())}
        self.mpc = MpcController(params)
        self.ref_speed = float(params["ref_speed"])
        self.reference_lookahead_m = float(params["reference_lookahead_m"])
        self.base_thrust = float(params["base_thrust"])
        self.max_proj_jump = float(params["max_proj_jump"])
        self.closed_path_reanchor_dist_m = float(params["closed_path_reanchor_dist_m"])
        self.closed_path_reanchor_margin_m = float(params["closed_path_reanchor_margin_m"])
        self.samples_per_meter = float(params["samples_per_meter"])
        self.thrust_min = float(params["thrust_min"])
        self.thrust_max = float(params["thrust_max"])
        self.delta_min = float(params["delta_min"])
        self.delta_max = float(params["delta_max"])
        self.tube_nominal_reset_xy = float(params["tube_nominal_reset_xy"])
        self.tube_nominal_reset_psi = float(params["tube_nominal_reset_psi"])

        self.thrust_pub = self.create_publisher(RotorCommand, "/cmd_rotor", 10)
        self.state_sub = self.create_subscription(
            BoatState, "/boat_state", self.state_callback, 10
        )
        path_topic = str(self.get_parameter("path_topic").value)
        self.path_sub = self.create_subscription(
            BsplinePath, path_topic, self.path_callback, 10
        )
        self.state_pub = self.create_publisher(
            ControllerState, "controller_state", 10
        )

        self.timer = self.create_timer(0.02, self.control_loop)

        self.state = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.spline: Optional[BSplinePath] = None
        self.projection_tracker = ProjectionTracker()
        self._path_signature = None
        self._last_time = None
        self._last_solver_status = 0
        self.nominal_state: Optional[np.ndarray] = None
        self.get_logger().info("Boat MPC controller started")

    def state_callback(self, msg: BoatState) -> None:
        self.state = [
            float(msg.x),
            float(msg.y),
            float(msg.yaw),
            float(msg.u),
            float(msg.v),
            float(msg.r),
        ]

    def path_callback(self, msg: BsplinePath) -> None:
        n = len(msg.ctrl_x)
        if n < 4 or n != len(msg.ctrl_y):
            self.get_logger().warn("Received invalid spline path")
            self.spline = None
            self.projection_tracker.reset()
            self._path_signature = None
            return

        new_points = [(msg.ctrl_x[i], msg.ctrl_y[i]) for i in range(n)]
        signature = (
            tuple(new_points),
            bool(msg.closed),
            float(msg.start_u),
            float(self.samples_per_meter),
        )
        if self._path_signature == signature:
            return
        self._path_signature = signature

        samples = samples_from_density(
            new_points,
            self.samples_per_meter,
            closed=bool(msg.closed),
        )
        self.spline = BSplinePath(
            new_points, msg.start_u, samples, closed=bool(msg.closed)
        )
        self.projection_tracker.reset()
        self.nominal_state = None

    def _publish_zero(self):
        msg = RotorCommand()
        msg.thrust = 0.0
        msg.delta = 0.0
        self.thrust_pub.publish(msg)

    def control_loop(self) -> None:
        if self.spline is None or self.spline.empty():
            self._publish_zero()
            self.nominal_state = None
            return

        actual = np.array(self.state, dtype=float)
        x, y, psi, surge, sway, yaw_rate = actual
        tube_active = bool(getattr(self.mpc, "tube_enable", False))
        if not tube_active:
            nominal = actual.copy()
            state_error = np.zeros(6, dtype=float)
            self.nominal_state = nominal.copy()
        else:
            if self.nominal_state is None:
                self.nominal_state = actual.copy()

            nominal = np.asarray(self.nominal_state, dtype=float).reshape(6,)
            state_error = actual - nominal
            state_error[2] = wrap_to_pi(state_error[2])
            if (
                math.hypot(state_error[0], state_error[1]) > self.tube_nominal_reset_xy
                or abs(state_error[2]) > self.tube_nominal_reset_psi
            ):
                nominal = actual.copy()
                state_error = np.zeros(6, dtype=float)
                self.nominal_state = nominal.copy()

        now = self.get_clock().now()
        dt = None
        if self._last_time is not None:
            dt = (now - self._last_time).nanoseconds * 1e-9
        self._last_time = now

        nominal_x = float(nominal[0])
        nominal_y = float(nominal[1])
        proj_t = self.projection_tracker.project_t(
            self.spline,
            nominal_x,
            nominal_y,
            max_jump=self.max_proj_jump,
            psi=float(nominal[2]),
            u=float(nominal[3]),
            v=float(nominal[4]),
            dt=dt,
        )
        if self.spline.closed:
            global_proj = self.spline.project(nominal_x, nominal_y)
            if global_proj is not None:
                if proj_t is None:
                    proj_t = float(global_proj.t)
                    self.projection_tracker.last_t = proj_t
                else:
                    tracked_sample = self.spline.sample_at_t(float(proj_t))
                    tracked_dist = math.hypot(
                        nominal_x - float(tracked_sample.point[0]),
                        nominal_y - float(tracked_sample.point[1]),
                    )
                    global_dist = math.hypot(
                        nominal_x - float(global_proj.point[0]),
                        nominal_y - float(global_proj.point[1]),
                    )
                    stale_tracker = (
                        tracked_dist > self.closed_path_reanchor_dist_m
                        and global_dist + self.closed_path_reanchor_margin_m
                        < tracked_dist
                    )
                    if stale_tracker:
                        proj_t = float(global_proj.t)
                        self.projection_tracker.last_t = proj_t
        if proj_t is None:
            self._publish_zero()
            return

        lookahead_m = self.reference_lookahead_m
        if lookahead_m < 0.0:
            lookahead_m = self.ref_speed * self.mpc.dt
        ref_start_t = self.spline.advance_t(proj_t, max(0.0, lookahead_m))

        ref_traj = build_reference_trajectory(
            self.spline,
            ref_start_t,
            float(nominal[2]),
            self.ref_speed,
            self.mpc.horizon_steps,
            self.mpc.dt,
            self.base_thrust,
        )
        if not ref_traj:
            self._publish_zero()
            return

        u_nominal, solve_time_ms, cost, status, iterations = self.mpc.solve(
            nominal, ref_traj
        )
        u_cmd = self.mpc.apply_tube_feedback(u_nominal, state_error)

        thrust, delta = clamp_rotor_command(
            u_cmd,
            status,
            self.thrust_min,
            self.thrust_max,
            self.delta_min,
            self.delta_max,
        )
        if int(status) != 0 and self._last_solver_status == 0:
            self.get_logger().warn(
                f"MPC solve failed (status={int(status)}), publishing zero command"
            )
        self._last_solver_status = int(status)

        if int(status) == 0 and np.all(np.isfinite(u_nominal)):
            if tube_active:
                nominal_next = self.mpc.predict_next_state(
                    nominal, u_nominal, dt=self.mpc.dt
                )
                nominal_next[2] = wrap_to_pi(nominal_next[2])
                self.nominal_state = nominal_next
            else:
                self.nominal_state = actual.copy()
        else:
            self.nominal_state = actual.copy()

        cmd_msg = RotorCommand()
        cmd_msg.thrust = thrust
        cmd_msg.delta = delta
        self.thrust_pub.publish(cmd_msg)

        ref = ref_traj[0]
        ref_x = float(ref.x)
        ref_y = float(ref.y)
        ref_psi = float(ref.psi)
        ref_u = float(ref.u)
        ref_v = float(ref.v)
        ref_r = float(ref.r)

        # Publish Frenet/reference diagnostics from the actual boat projection
        # so visualization TF stays aligned with the observed state.
        proj_actual = self.spline.project(x, y)
        if proj_actual is not None:
            ref_pub_t = self.spline.advance_t(
                float(proj_actual.t), max(0.0, lookahead_m)
            )
            sample = self.spline.sample_at_t(ref_pub_t)
            tx, ty = sample.tangent
            nx, ny = sample.normal
            cx, cy = sample.curvature
            ref_x, ref_y = float(sample.point[0]), float(sample.point[1])
            ref_psi = float(np.arctan2(ty, tx))
            ref_u = float(self.ref_speed)
            ref_v = 0.0
            ref_r = float((cx * nx + cy * ny) * self.ref_speed)

        state_msg = ControllerState()
        state_msg.ref_x = ref_x
        state_msg.ref_y = ref_y
        state_msg.ref_yaw = ref_psi
        state_msg.ref_u = ref_u
        state_msg.ref_v = ref_v
        state_msg.ref_r = ref_r
        state_msg.cmd_thrust = float(thrust)
        state_msg.cmd_delta = float(delta)
        state_msg.solve_time_ms = float(solve_time_ms)
        state_msg.cost = float(cost)
        state_msg.status = int(status)
        state_msg.iter = int(iterations)
        self.state_pub.publish(state_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
