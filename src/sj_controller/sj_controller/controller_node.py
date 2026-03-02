#!/usr/bin/env python3

import math
import os
import time
from typing import Optional

import numpy as np

import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker

from sj_controller.simple_mpc import MpcController, build_reference_trajectory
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
            "sim_controller_params_6dof.yaml",
        )
        self.declare_parameter("config_path", default_config)
        config_path = self.get_parameter("config_path").value

        defaults = {
            "path_topic": "/planner_ns/path",
            "mpc_dt": 0.1,
            "control_loop_dt": 0.05,
            "horizon_steps": 20,
            "ref_speed": 1.0,
            # Curvature-aware speed shaping for reference generation.
            "ref_speed_min": 0.2,
            "ref_speed_max_lat_acc": 0.08,
            # Distance ahead of projection for first MPC reference point.
            # If < 0, use one-step lookahead: ref_speed * mpc_dt.
            "reference_lookahead_m": -1.0,
            # Adaptive speed scheduling:
            # - run closer to ref_speed when heading/track errors are small
            # - blend down toward ref_speed_min while correcting.
            "adaptive_ref_speed_enable": True,
            "adaptive_ref_speed_cte_full_m": 1.5,
            "adaptive_ref_speed_yaw_full_deg": 35.0,
            # Correction/cruise hysteresis state machine:
            # enter correction on larger CTE, only exit once clearly recovered.
            "correction_mode_enable": True,
            "correction_mode_cte_enter_m": 0.9,
            "correction_mode_cte_exit_m": 0.45,
            "correction_mode_speed_cap": 0.55,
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
            "closed_path_use_global_projection": True,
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
            "thruster_lateral_force_gain": 1.0,
            "thruster_yaw_moment_gain": 1.0,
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
            # Runtime observability: warn when compute time risks missing deadlines.
            "runtime_warn_solve_time_ms": 20.0,
            "runtime_warn_loop_time_ms": 20.0,
            "runtime_warn_interval_sec": 2.0,
            "map_frame": "map",
            "mpc_pred_sphere_scale_m": 0.07,
            "mpc_pred_sphere_z_m": 0.03,
            # Optional actuator-command slew limiting for smoother closed-loop
            # behavior with finite-bandwidth propulsion/steering dynamics.
            "max_cmd_thrust_rate": 0.0,
            "max_cmd_delta_rate": 0.0,
            # Optional sideslip recovery guard:
            # when |beta|=atan2(v,u) grows too large, soften steering and
            # maintain positive thrust so course-over-ground can realign.
            "sideslip_recovery_enable": True,
            "sideslip_beta_trigger_deg": 45.0,
            "sideslip_beta_full_deg": 75.0,
            "sideslip_delta_scale_min": 0.35,
            "sideslip_thrust_floor": 8.0,
            # Signed sideslip feedback in steering command:
            # delta <- delta - k_beta * beta, blended by recovery alpha.
            "sideslip_beta_feedback_gain": 0.0,
            "sideslip_beta_feedback_max": 0.6,
            # Forward-progress guard:
            # - optionally disallow reverse thrust in normal path-following
            # - reduce steering aggressiveness at very low surge speed
            "allow_reverse_thrust": False,
            "low_speed_recovery_enable": True,
            "low_speed_u_trigger": 0.2,
            "low_speed_delta_scale_min": 0.35,
            "low_speed_thrust_floor": 6.0,
            # Off-track recovery (LOS-like fallback blended with MPC command)
            # when cross-track error grows too large.
            "cte_recovery_enable": True,
            "cte_recovery_trigger_m": 2.0,
            "cte_recovery_u_trigger": 0.2,
            "cte_recovery_k_cte": 0.35,
            "cte_recovery_k_yaw": 0.8,
            "cte_recovery_thrust_floor": 8.0,
            "cte_recovery_delta_limit": 0.6,
            # Apply strong off-track recovery before errors become extreme.
            "cte_recovery_far_factor": 1.5,
            # Light continuous steering assist so medium CTE does not linger.
            "track_assist_enable": True,
            "track_assist_cte_trigger_m": 0.3,
            "track_assist_cte_full_m": 1.2,
            "track_assist_k_cte": 0.25,
            "track_assist_k_yaw": 0.6,
            "track_assist_delta_limit": 0.35,
        }
        defaults = load_ros_params(
            config_path, "controller_node", defaults, logger=self.get_logger()
        )
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        params = {p.name: p.value for p in self.get_parameters(defaults.keys())}
        self.mpc = MpcController(params)
        self.control_loop_dt = float(params["control_loop_dt"])
        self.ref_speed = float(params["ref_speed"])
        self.ref_speed_min = float(params["ref_speed_min"])
        self.ref_speed_max_lat_acc = float(params["ref_speed_max_lat_acc"])
        self.reference_lookahead_m = float(params["reference_lookahead_m"])
        self.adaptive_ref_speed_enable = bool(params["adaptive_ref_speed_enable"])
        self.adaptive_ref_speed_cte_full_m = float(
            params["adaptive_ref_speed_cte_full_m"]
        )
        self.adaptive_ref_speed_yaw_full_rad = math.radians(
            float(params["adaptive_ref_speed_yaw_full_deg"])
        )
        self.correction_mode_enable = bool(params["correction_mode_enable"])
        self.correction_mode_cte_enter_m = float(params["correction_mode_cte_enter_m"])
        self.correction_mode_cte_exit_m = float(params["correction_mode_cte_exit_m"])
        self.correction_mode_speed_cap = float(params["correction_mode_speed_cap"])
        self.base_thrust = float(params["base_thrust"])
        self.max_proj_jump = float(params["max_proj_jump"])
        self.closed_path_reanchor_dist_m = float(params["closed_path_reanchor_dist_m"])
        self.closed_path_reanchor_margin_m = float(params["closed_path_reanchor_margin_m"])
        self.closed_path_use_global_projection = bool(
            params["closed_path_use_global_projection"]
        )
        self.samples_per_meter = float(params["samples_per_meter"])
        self.thrust_min = float(params["thrust_min"])
        self.thrust_max = float(params["thrust_max"])
        self.delta_min = float(params["delta_min"])
        self.delta_max = float(params["delta_max"])
        self.tube_nominal_reset_xy = float(params["tube_nominal_reset_xy"])
        self.tube_nominal_reset_psi = float(params["tube_nominal_reset_psi"])
        self.runtime_warn_solve_time_ms = float(params["runtime_warn_solve_time_ms"])
        self.runtime_warn_loop_time_ms = float(params["runtime_warn_loop_time_ms"])
        self.runtime_warn_interval_sec = float(params["runtime_warn_interval_sec"])
        self.map_frame = str(params["map_frame"])
        self.mpc_pred_sphere_scale_m = float(params["mpc_pred_sphere_scale_m"])
        self.mpc_pred_sphere_z_m = float(params["mpc_pred_sphere_z_m"])
        self.max_cmd_thrust_rate = float(params["max_cmd_thrust_rate"])
        self.max_cmd_delta_rate = float(params["max_cmd_delta_rate"])
        self.sideslip_recovery_enable = bool(params["sideslip_recovery_enable"])
        self.sideslip_beta_trigger_rad = math.radians(
            float(params["sideslip_beta_trigger_deg"])
        )
        self.sideslip_beta_full_rad = math.radians(
            float(params["sideslip_beta_full_deg"])
        )
        self.sideslip_delta_scale_min = float(params["sideslip_delta_scale_min"])
        self.sideslip_thrust_floor = float(params["sideslip_thrust_floor"])
        self.sideslip_beta_feedback_gain = float(
            params["sideslip_beta_feedback_gain"]
        )
        self.sideslip_beta_feedback_max = float(params["sideslip_beta_feedback_max"])
        self.allow_reverse_thrust = bool(params["allow_reverse_thrust"])
        self.low_speed_recovery_enable = bool(params["low_speed_recovery_enable"])
        self.low_speed_u_trigger = float(params["low_speed_u_trigger"])
        self.low_speed_delta_scale_min = float(params["low_speed_delta_scale_min"])
        self.low_speed_thrust_floor = float(params["low_speed_thrust_floor"])
        self.cte_recovery_enable = bool(params["cte_recovery_enable"])
        self.cte_recovery_trigger_m = float(params["cte_recovery_trigger_m"])
        self.cte_recovery_u_trigger = float(params["cte_recovery_u_trigger"])
        self.cte_recovery_k_cte = float(params["cte_recovery_k_cte"])
        self.cte_recovery_k_yaw = float(params["cte_recovery_k_yaw"])
        self.cte_recovery_thrust_floor = float(params["cte_recovery_thrust_floor"])
        self.cte_recovery_delta_limit = float(params["cte_recovery_delta_limit"])
        self.cte_recovery_far_factor = float(params["cte_recovery_far_factor"])
        self.track_assist_enable = bool(params["track_assist_enable"])
        self.track_assist_cte_trigger_m = float(params["track_assist_cte_trigger_m"])
        self.track_assist_cte_full_m = float(params["track_assist_cte_full_m"])
        self.track_assist_k_cte = float(params["track_assist_k_cte"])
        self.track_assist_k_yaw = float(params["track_assist_k_yaw"])
        self.track_assist_delta_limit = float(params["track_assist_delta_limit"])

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
        self.mpc_path_pub = self.create_publisher(Path, "mpc_pred_path", 10)
        self.mpc_marker_pub = self.create_publisher(Marker, "mpc_pred_markers", 10)

        self.timer = self.create_timer(max(1e-3, self.control_loop_dt), self.control_loop)

        self.state = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.spline: Optional[BSplinePath] = None
        self.projection_tracker = ProjectionTracker()
        self._path_signature = None
        self._last_time = None
        self._last_solver_status = 0
        self._last_runtime_warn_wall: Optional[float] = None
        self._last_cmd_thrust = 0.0
        self._last_cmd_delta = 0.0
        self._in_correction_mode = False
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
        self._clear_mpc_predicted_markers()

    def _warn_runtime(self, message: str) -> None:
        now_wall = time.perf_counter()
        if self._last_runtime_warn_wall is not None:
            elapsed = now_wall - self._last_runtime_warn_wall
            if elapsed < max(0.0, self.runtime_warn_interval_sec):
                return
        self._last_runtime_warn_wall = now_wall
        self.get_logger().warn(message)

    def _publish_mpc_predicted_path(self, predicted_states: np.ndarray) -> None:
        if predicted_states.size == 0:
            return
        if predicted_states.ndim != 2 or predicted_states.shape[1] < 3:
            return

        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = self.map_frame

        for state in predicted_states:
            x = float(state[0])
            y = float(state[1])
            yaw = float(state[2])
            if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
                continue

            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = float(math.cos(0.5 * yaw))
            pose.pose.orientation.z = float(math.sin(0.5 * yaw))
            path_msg.poses.append(pose)

        if path_msg.poses:
            self.mpc_path_pub.publish(path_msg)

    def _publish_mpc_predicted_markers(self, predicted_states: np.ndarray) -> None:
        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = self.map_frame
        marker.ns = "mpc_pred_spheres"
        marker.id = 0
        marker.type = Marker.SPHERE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = float(self.mpc_pred_sphere_scale_m)
        marker.scale.y = float(self.mpc_pred_sphere_scale_m)
        marker.scale.z = float(self.mpc_pred_sphere_scale_m)
        marker.color.r = 1.0
        marker.color.g = 0.72
        marker.color.b = 0.05
        marker.color.a = 0.95

        for state in predicted_states:
            x = float(state[0])
            y = float(state[1])
            if not (math.isfinite(x) and math.isfinite(y)):
                continue
            point = Point()
            point.x = x
            point.y = y
            point.z = float(self.mpc_pred_sphere_z_m)
            marker.points.append(point)

        if marker.points:
            self.mpc_marker_pub.publish(marker)
        else:
            self._clear_mpc_predicted_markers()

    def _clear_mpc_predicted_markers(self) -> None:
        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = self.map_frame
        marker.ns = "mpc_pred_spheres"
        marker.id = 0
        marker.action = Marker.DELETE
        self.mpc_marker_pub.publish(marker)

    @staticmethod
    def _rate_limit(value: float, previous: float, max_rate: float, dt: float) -> float:
        if max_rate <= 0.0 or dt <= 0.0:
            return value
        max_step = max_rate * dt
        delta = value - previous
        delta = max(-max_step, min(max_step, delta))
        return previous + delta

    def _apply_sideslip_recovery(
        self,
        thrust: float,
        delta: float,
        surge: float,
        sway: float,
    ) -> tuple[float, float]:
        if not self.sideslip_recovery_enable:
            return thrust, delta
        beta_trigger = max(0.0, float(self.sideslip_beta_trigger_rad))
        beta_full = max(beta_trigger + 1e-6, float(self.sideslip_beta_full_rad))
        beta_signed = math.atan2(float(sway), max(1e-3, abs(float(surge))))
        beta = abs(beta_signed)
        if beta <= beta_trigger:
            return thrust, delta

        # Blend from no-op at trigger to full recovery at beta_full.
        alpha = (beta - beta_trigger) / (beta_full - beta_trigger)
        alpha = max(0.0, min(1.0, alpha))

        min_scale = max(0.0, min(1.0, float(self.sideslip_delta_scale_min)))
        scale = 1.0 - alpha * (1.0 - min_scale)
        delta = float(delta * scale)
        beta_feedback = alpha * float(self.sideslip_beta_feedback_gain) * beta_signed
        beta_feedback_max = max(0.0, float(self.sideslip_beta_feedback_max))
        beta_feedback = max(-beta_feedback_max, min(beta_feedback_max, beta_feedback))
        delta = float(delta - beta_feedback)

        # Keep a small forward drive component in high-slip regimes.
        floor = max(0.0, float(self.sideslip_thrust_floor))
        thrust_floor = alpha * floor
        thrust = float(max(thrust, thrust_floor))
        return thrust, delta

    def _apply_low_speed_recovery(
        self,
        thrust: float,
        delta: float,
        surge: float,
    ) -> tuple[float, float]:
        if not self.low_speed_recovery_enable:
            return thrust, delta

        u_trigger = max(1e-3, float(self.low_speed_u_trigger))
        u_abs = abs(float(surge))
        if u_abs >= u_trigger:
            return thrust, delta

        alpha = (u_trigger - u_abs) / u_trigger
        alpha = max(0.0, min(1.0, alpha))

        min_scale = max(0.0, min(1.0, float(self.low_speed_delta_scale_min)))
        scale = 1.0 - alpha * (1.0 - min_scale)
        delta = float(delta * scale)

        thrust_floor = alpha * max(0.0, float(self.low_speed_thrust_floor))
        thrust = float(max(thrust, thrust_floor))
        return thrust, delta

    def _apply_cte_recovery(
        self,
        thrust: float,
        delta: float,
        *,
        cte: float,
        ref_psi: float,
        psi: float,
        surge: float,
    ) -> tuple[float, float]:
        if not self.cte_recovery_enable:
            return thrust, delta

        cte_trigger = max(1e-3, float(self.cte_recovery_trigger_m))
        cte_abs = abs(float(cte))
        if cte_abs < cte_trigger:
            return thrust, delta

        # Activate aggressively when very off-track or moving too slowly.
        low_speed = abs(float(surge)) < max(0.0, float(self.cte_recovery_u_trigger))
        far_factor = max(1.0, float(self.cte_recovery_far_factor))
        if (not low_speed) and cte_abs < far_factor * cte_trigger:
            return thrust, delta

        alpha = min(1.0, max(0.0, (cte_abs - cte_trigger) / cte_trigger))
        if low_speed:
            alpha = max(alpha, 0.6)

        # Classical LOS-like heading: steer tangent with cross-track correction.
        desired_psi = wrap_to_pi(
            float(ref_psi) - math.atan(float(self.cte_recovery_k_cte) * float(cte))
        )
        yaw_err = wrap_to_pi(desired_psi - float(psi))

        # Positive yaw error should command left turn; rotor steering sign is opposite.
        delta_rec = -float(self.cte_recovery_k_yaw) * yaw_err
        delta_lim = max(0.0, float(self.cte_recovery_delta_limit))
        delta_rec = max(-delta_lim, min(delta_lim, delta_rec))

        delta = float((1.0 - alpha) * float(delta) + alpha * float(delta_rec))
        # Only enforce a thrust floor when surge is actually low; otherwise,
        # avoid adding extra acceleration during correction phases.
        if low_speed:
            thrust_alpha = max(alpha, 0.8)
            thrust_floor = thrust_alpha * max(
                0.0, float(self.cte_recovery_thrust_floor)
            )
            thrust = float(max(float(thrust), thrust_floor))
        return thrust, delta

    def _apply_track_assist(
        self,
        delta: float,
        *,
        cte: float,
        ref_psi: float,
        psi: float,
    ) -> float:
        if not self.track_assist_enable:
            return float(delta)

        cte_abs = abs(float(cte))
        cte_trigger = max(1e-3, float(self.track_assist_cte_trigger_m))
        cte_full = max(cte_trigger + 1e-3, float(self.track_assist_cte_full_m))
        if cte_abs <= cte_trigger:
            return float(delta)

        alpha = (cte_abs - cte_trigger) / (cte_full - cte_trigger)
        alpha = max(0.0, min(1.0, alpha))
        desired_psi = wrap_to_pi(
            float(ref_psi) - math.atan(float(self.track_assist_k_cte) * float(cte))
        )
        yaw_err = wrap_to_pi(desired_psi - float(psi))
        delta_assist = -float(self.track_assist_k_yaw) * yaw_err
        delta_lim = max(0.0, float(self.track_assist_delta_limit))
        delta_assist = max(-delta_lim, min(delta_lim, delta_assist))
        return float((1.0 - alpha) * float(delta) + alpha * float(delta_assist))

    def _curvature_limited_speed(self, speed_nominal: float, curvature: float) -> float:
        speed_nominal = max(0.0, float(speed_nominal))
        speed_min = max(0.0, min(float(self.ref_speed_min), speed_nominal))
        speed = speed_nominal
        max_lat_acc = max(0.0, float(self.ref_speed_max_lat_acc))
        kappa_abs = abs(float(curvature))
        if max_lat_acc > 0.0 and kappa_abs > 1e-6:
            speed_curve = math.sqrt(max_lat_acc / kappa_abs)
            speed = min(speed, max(speed_min, speed_curve))
        return float(speed)

    def _compute_effective_ref_speed(
        self,
        *,
        nominal_ref_speed: float,
        cte: float,
        yaw_error: float,
    ) -> float:
        speed_hi = max(0.0, float(nominal_ref_speed))
        speed_lo = max(0.0, min(float(self.ref_speed_min), speed_hi))
        if not self.adaptive_ref_speed_enable:
            return speed_hi

        cte_full = max(1e-3, float(self.adaptive_ref_speed_cte_full_m))
        yaw_full = max(1e-3, float(self.adaptive_ref_speed_yaw_full_rad))

        cte_scale = 1.0 - min(1.0, abs(float(cte)) / cte_full)
        yaw_scale = 1.0 - min(1.0, abs(float(yaw_error)) / yaw_full)
        stability = max(0.0, min(1.0, cte_scale * yaw_scale))
        return float(speed_lo + (speed_hi - speed_lo) * stability)

    def _update_correction_mode(self, cte: float) -> bool:
        if not self.correction_mode_enable:
            self._in_correction_mode = False
            return False
        enter_thr = max(1e-3, float(self.correction_mode_cte_enter_m))
        exit_thr = max(0.0, min(float(self.correction_mode_cte_exit_m), enter_thr - 1e-3))
        cte_abs = abs(float(cte))
        if self._in_correction_mode:
            if cte_abs < exit_thr:
                self._in_correction_mode = False
        else:
            if cte_abs > enter_thr:
                self._in_correction_mode = True
        return self._in_correction_mode

    def control_loop(self) -> None:
        loop_start = time.perf_counter()
        if self.spline is None or self.spline.empty():
            self._publish_zero()
            self.nominal_state = None
            return

        actual = np.array(self.state, dtype=float)
        x, y, psi, surge, sway, yaw_rate = actual
        proj_actual = self.spline.project(x, y)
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
                if self.closed_path_use_global_projection:
                    proj_t = float(global_proj.t)
                    self.projection_tracker.last_t = proj_t
                elif proj_t is None:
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

        effective_ref_speed = float(self.ref_speed)
        if proj_actual is not None:
            track_sample = self.spline.sample_at_t(float(proj_actual.t))
            track_yaw = float(np.arctan2(track_sample.tangent[1], track_sample.tangent[0]))
            yaw_err = wrap_to_pi(track_yaw - float(psi))
            in_correction = self._update_correction_mode(float(proj_actual.cte))
            effective_ref_speed = self._compute_effective_ref_speed(
                nominal_ref_speed=float(self.ref_speed),
                cte=float(proj_actual.cte),
                yaw_error=float(yaw_err),
            )
            if in_correction:
                cap = max(
                    float(self.ref_speed_min),
                    min(float(self.ref_speed), float(self.correction_mode_speed_cap)),
                )
                effective_ref_speed = min(effective_ref_speed, cap)
        else:
            self._in_correction_mode = False

        lookahead_m = self.reference_lookahead_m
        if lookahead_m < 0.0:
            lookahead_m = effective_ref_speed * self.mpc.dt
        ref_start_t = self.spline.advance_t(proj_t, max(0.0, lookahead_m))

        ref_traj = build_reference_trajectory(
            self.spline,
            ref_start_t,
            float(nominal[2]),
            effective_ref_speed,
            self.ref_speed_min,
            self.ref_speed_max_lat_acc,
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
        if int(status) == 0:
            predicted_states = self.mpc.get_predicted_states()
            self._publish_mpc_predicted_path(predicted_states)
            self._publish_mpc_predicted_markers(predicted_states)
        else:
            self._clear_mpc_predicted_markers()
        u_cmd = self.mpc.apply_tube_feedback(u_nominal, state_error)

        thrust, delta = clamp_rotor_command(
            u_cmd,
            status,
            self.thrust_min,
            self.thrust_max,
            self.delta_min,
            self.delta_max,
        )
        dt_cmd = dt if (dt is not None and dt > 0.0) else 0.02
        if int(status) == 0:
            thrust = self._rate_limit(
                thrust,
                self._last_cmd_thrust,
                self.max_cmd_thrust_rate,
                dt_cmd,
            )
            delta = self._rate_limit(
                delta,
                self._last_cmd_delta,
                self.max_cmd_delta_rate,
                dt_cmd,
            )
            thrust = float(max(self.thrust_min, min(self.thrust_max, thrust)))
            delta = float(max(self.delta_min, min(self.delta_max, delta)))
            thrust, delta = self._apply_sideslip_recovery(
                thrust,
                delta,
                surge=float(surge),
                sway=float(sway),
            )
            thrust, delta = self._apply_low_speed_recovery(
                thrust,
                delta,
                surge=float(surge),
            )
            if proj_actual is not None:
                ref_pub_t_recover = self.spline.advance_t(
                    float(proj_actual.t), max(0.0, lookahead_m)
                )
                recover_sample = self.spline.sample_at_t(ref_pub_t_recover)
                recover_ref_psi = float(
                    np.arctan2(recover_sample.tangent[1], recover_sample.tangent[0])
                )
                delta = self._apply_track_assist(
                    delta,
                    cte=float(proj_actual.cte),
                    ref_psi=recover_ref_psi,
                    psi=float(psi),
                )
                thrust, delta = self._apply_cte_recovery(
                    thrust,
                    delta,
                    cte=float(proj_actual.cte),
                    ref_psi=recover_ref_psi,
                    psi=float(psi),
                    surge=float(surge),
                )
            if (not self.allow_reverse_thrust) and self.ref_speed > 0.0:
                thrust = float(max(0.0, thrust))
            # Enforce final slew limits after all recovery/floor logic so
            # recovery cannot inject abrupt thrust/delta jumps.
            thrust = self._rate_limit(
                thrust,
                self._last_cmd_thrust,
                self.max_cmd_thrust_rate,
                dt_cmd,
            )
            delta = self._rate_limit(
                delta,
                self._last_cmd_delta,
                self.max_cmd_delta_rate,
                dt_cmd,
            )
            thrust = float(max(self.thrust_min, min(self.thrust_max, thrust)))
            delta = float(max(self.delta_min, min(self.delta_max, delta)))
        else:
            self._last_cmd_thrust = 0.0
            self._last_cmd_delta = 0.0
        if int(status) != 0 and self._last_solver_status == 0:
            self.get_logger().warn(
                f"MPC solve failed (status={int(status)}), publishing zero command"
            )
        self._last_solver_status = int(status)
        if (
            self.runtime_warn_solve_time_ms > 0.0
            and solve_time_ms > self.runtime_warn_solve_time_ms
        ):
            self._warn_runtime(
                f"MPC solve time high: {solve_time_ms:.1f} ms "
                f"(threshold {self.runtime_warn_solve_time_ms:.1f} ms)"
            )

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
        self._last_cmd_thrust = float(thrust)
        self._last_cmd_delta = float(delta)

        ref = ref_traj[0]
        ref_x = float(ref.x)
        ref_y = float(ref.y)
        ref_psi = float(ref.psi)
        ref_u = float(ref.u)
        ref_v = float(ref.v)
        ref_r = float(ref.r)

        # Publish Frenet/reference diagnostics from the actual boat projection
        # so visualization TF stays aligned with the observed state.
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
            kappa = float(cx * nx + cy * ny)
            ref_u = self._curvature_limited_speed(effective_ref_speed, kappa)
            ref_v = 0.0
            ref_r = float(kappa * ref_u)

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
        loop_ms = (time.perf_counter() - loop_start) * 1000.0
        if (
            self.runtime_warn_loop_time_ms > 0.0
            and loop_ms > self.runtime_warn_loop_time_ms
        ):
            self._warn_runtime(
                f"Control loop time high: {loop_ms:.1f} ms "
                f"(threshold {self.runtime_warn_loop_time_ms:.1f} ms)"
            )


def main(args=None):
    rclpy.init(args=args)
    node = ControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
