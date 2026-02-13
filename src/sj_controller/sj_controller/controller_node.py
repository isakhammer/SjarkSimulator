#!/usr/bin/env python3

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
        defaults = load_ros_params(
            config_path, "controller_node", defaults, logger=self.get_logger()
        )
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        params = {p.name: p.value for p in self.get_parameters(defaults.keys())}
        self.mpc = MpcController(params)
        self.ref_speed = float(params["ref_speed"])
        self.base_thrust = float(params["base_thrust"])
        self.max_proj_jump = float(params["max_proj_jump"])
        self.samples_per_meter = float(params["samples_per_meter"])
        self.thrust_min = float(params["thrust_min"])
        self.thrust_max = float(params["thrust_max"])
        self.delta_min = float(params["delta_min"])
        self.delta_max = float(params["delta_max"])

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

    def _publish_zero(self):
        msg = RotorCommand()
        msg.thrust = 0.0
        msg.delta = 0.0
        self.thrust_pub.publish(msg)

    def control_loop(self) -> None:
        if self.spline is None or self.spline.empty():
            self._publish_zero()
            return

        x, y, psi, surge, sway, yaw_rate = self.state
        now = self.get_clock().now()
        dt = None
        if self._last_time is not None:
            dt = (now - self._last_time).nanoseconds * 1e-9
        self._last_time = now

        proj_t = self.projection_tracker.project_t(
            self.spline,
            x,
            y,
            max_jump=self.max_proj_jump,
            psi=psi,
            u=surge,
            v=sway,
            dt=dt,
        )
        if proj_t is None:
            self._publish_zero()
            return

        ref_traj = build_reference_trajectory(
            self.spline,
            proj_t,
            psi,
            self.ref_speed,
            self.mpc.horizon_steps,
            self.mpc.dt,
            self.base_thrust,
        )
        if not ref_traj:
            self._publish_zero()
            return

        x0 = np.array([x, y, psi, surge, sway, yaw_rate], dtype=float)
        u_cmd, solve_time_ms, cost, status, iterations = self.mpc.solve(
            x0, ref_traj
        )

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

        cmd_msg = RotorCommand()
        cmd_msg.thrust = thrust
        cmd_msg.delta = delta
        self.thrust_pub.publish(cmd_msg)

        ref = ref_traj[0]
        state_msg = ControllerState()
        state_msg.ref_x = float(ref.x)
        state_msg.ref_y = float(ref.y)
        state_msg.ref_yaw = float(ref.psi)
        state_msg.ref_u = float(ref.u)
        state_msg.ref_v = float(ref.v)
        state_msg.ref_r = float(ref.r)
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
