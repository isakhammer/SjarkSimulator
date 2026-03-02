import math
import os

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
import numpy as np
from ament_index_python.packages import get_package_share_directory

from sj_sim.fossen import (
    Fossen6DOF,
    coriolis_from_mass_matrix,
    restoring_forces_body,
    rotation_matrix_from_quaternion_wxyz,
)
from sj_msg.msg import BoatState, RotorCommand
from sj_utils.ros_params import load_ros_params


class BoatSimNode(Node):
    def __init__(self):
        super().__init__("boat_sim")

        # Parameters
        default_config = os.path.join(
            get_package_share_directory("sj_launch"),
            "config",
            "sim_controller_params_6dof.yaml",
        )
        self.declare_parameter("config_path", default_config)
        config_path = (
            self.get_parameter("config_path")
            .get_parameter_value()
            .string_value
        )

        defaults = {
            "m": 70.0,
            "Iz": 10.0,
            "Ix": 10.0,
            "Iy": 10.0,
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
            # Vertical lever arm from body origin/CG to thruster force
            # application point (+z up). Nonzero values create natural roll/pitch
            # moments from lateral/longitudinal thrust via r x F.
            "thruster_z_offset_m": 0.0,
            # Optional gains to decouple rotor-induced lateral translation
            # from yaw authority. Keeping yaw gain at 1.0 with lower lateral
            # gain reduces excessive sideslip while preserving turn authority.
            "thruster_lateral_force_gain": 1.0,
            "thruster_yaw_moment_gain": 1.0,
            "dt": 0.05,
            "max_thrust": 40.0,
            "max_delta": 1.57079632679,
            "max_delta_rate": 0.0,
            "integrator": "rk4",
            # Optional simplified planar 3DOF dynamics mode inside 6DOF state
            # representation. This disables full rigid-body/added-mass coupling
            # and advances only x, y, yaw, u, v, r.
            "simplified_planar_dynamics": False,
            "planar_model_use_coupling": False,
        }
        defaults = load_ros_params(
            config_path, "sim_node", defaults, logger=self.get_logger()
        )
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        param_names = (
            "m",
            "Ix",
            "Iy",
            "Iz",
            "Xu",
            "Xuu",
            "Yv",
            "Yr",
            "Nv",
            "Nr",
            "Zw",
            "Kp",
            "Mq",
            "Yvv",
            "Zww",
            "Kpp",
            "Mqq",
            "Nrr",
            "added_mass_x",
            "added_mass_y",
            "added_mass_z",
            "added_mass_k",
            "added_mass_m",
            "added_mass_n",
            "r_g_x",
            "r_g_y",
            "r_g_z",
            "r_b_x",
            "r_b_y",
            "r_b_z",
            "weight",
            "buoyancy",
            "l",
            "thruster_z_offset_m",
            "thruster_lateral_force_gain",
            "thruster_yaw_moment_gain",
        )
        params = {name: float(self.get_parameter(name).value) for name in param_names}
        self.params = params

        configured_model = "6dof"
        if self.has_parameter("sim_model"):
            configured_model = str(self.get_parameter("sim_model").value).lower()
        if configured_model != "6dof":
            self.get_logger().warn(
                f"Unsupported sim_model='{configured_model}'. Forcing 6dof runtime."
            )
        self.sim_model = "6dof"
        self.integrator = str(self.get_parameter("integrator").value).lower()
        self.simplified_planar_dynamics = bool(
            self.get_parameter("simplified_planar_dynamics").value
        )
        self.planar_model_use_coupling = bool(
            self.get_parameter("planar_model_use_coupling").value
        )

        inertia = np.diag([params["Ix"], params["Iy"], params["Iz"]])
        d_linear = np.zeros((6, 6), dtype=float)
        d_linear[0, 0] = params["Xu"]
        d_linear[1, 1] = params["Yv"]
        d_linear[2, 2] = params["Zw"]
        d_linear[3, 3] = params["Kp"]
        d_linear[4, 4] = params["Mq"]
        d_linear[5, 5] = params["Nr"]
        d_linear[1, 5] = params["Yr"]
        d_linear[5, 1] = params["Nv"]
        d_quad = np.zeros((6, 6), dtype=float)
        d_quad[0, 0] = params["Xuu"]
        d_quad[1, 1] = params["Yvv"]
        d_quad[2, 2] = params["Zww"]
        d_quad[3, 3] = params["Kpp"]
        d_quad[4, 4] = params["Mqq"]
        d_quad[5, 5] = params["Nrr"]
        added_mass = np.diag(
            [
                params["added_mass_x"],
                params["added_mass_y"],
                params["added_mass_z"],
                params["added_mass_k"],
                params["added_mass_m"],
                params["added_mass_n"],
            ]
        )
        r_g = np.array([params["r_g_x"], params["r_g_y"], params["r_g_z"]], dtype=float)
        r_b = np.array([params["r_b_x"], params["r_b_y"], params["r_b_z"]], dtype=float)
        weight = None if params["weight"] < 0.0 else params["weight"]
        buoyancy = None if params["buoyancy"] < 0.0 else params["buoyancy"]

        self.sim = Fossen6DOF(
            mass_kg=params["m"],
            inertia_cg_kgm2=inertia,
            added_mass_kg=added_mass,
            linear_damping=d_linear,
            quadratic_damping=d_quad,
            r_g_m=r_g,
            r_b_m=r_b,
            weight_n=weight,
            buoyancy_n=buoyancy,
        )
        self.state_full = np.zeros(13, dtype=float)
        self.state_full[3] = 1.0

        # Rotor inputs (thrust magnitude + steering angle)
        self.thrust_cmd = 0.0
        self.delta_cmd = 0.0
        self.thrust = 0.0
        self.delta = 0.0

        # Subscribers
        self.sub_cmd = self.create_subscription(
            RotorCommand,
            "/cmd_rotor",
            self.cmd_callback,
            10
        )

        # Publishers
        self.pub_state = self.create_publisher(BoatState, "/boat_state", 10)
        self.pub_state_full = self.create_publisher(
            Float32MultiArray, "/boat_state_full", 10
        )
        self.pub_odom = self.create_publisher(Odometry, "/odom", 10)

        # TF broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)

        # Time step
        self.dt = float(self.get_parameter("dt").value)
        timer_period = self.dt if self.dt > 0.0 else 0.02
        self.timer = self.create_timer(timer_period, self.update)

        self.get_logger().info(
            f"Boat simulator started (model={self.sim_model}, integrator={self.integrator})."
        )

    @staticmethod
    def yaw_from_quaternion_wxyz(quaternion_wxyz):
        qw, qx, qy, qz = quaternion_wxyz
        return math.atan2(
            2.0 * (qw * qz + qx * qy),
            1.0 - 2.0 * (qy * qy + qz * qz),
        )

    @staticmethod
    def rpy_from_quaternion_wxyz(quaternion_wxyz):
        qw, qx, qy, qz = quaternion_wxyz
        roll = math.atan2(
            2.0 * (qw * qx + qy * qz),
            1.0 - 2.0 * (qx * qx + qy * qy),
        )
        pitch = math.asin(
            max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
        )
        yaw = math.atan2(
            2.0 * (qw * qz + qx * qy),
            1.0 - 2.0 * (qy * qy + qz * qz),
        )
        return roll, pitch, yaw

    @staticmethod
    def wrap_to_pi(angle: float) -> float:
        return (angle + math.pi) % (2.0 * math.pi) - math.pi

    def cmd_callback(self, msg):
        self.thrust_cmd = float(msg.thrust)
        self.delta_cmd = float(msg.delta)

    @staticmethod
    def quaternion_wxyz_from_yaw(yaw: float) -> np.ndarray:
        half = 0.5 * float(yaw)
        return np.array([math.cos(half), 0.0, 0.0, math.sin(half)], dtype=float)

    def _step_simplified_planar(self, tau: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        x, y, z = self.state_full[:3]
        qw, qx, qy, qz = self.state_full[3:7]
        u, v, w, p, q, r = self.state_full[7:]
        yaw = self.yaw_from_quaternion_wxyz([qw, qx, qy, qz])

        m = float(self.params["m"])
        iz = float(self.params["Iz"])
        xu = float(self.params["Xu"])
        xuu = float(self.params["Xuu"])
        yv = float(self.params["Yv"])
        yr = float(self.params["Yr"])
        nv = float(self.params["Nv"])
        nr = float(self.params["Nr"])

        force_x = float(tau[0])
        force_y = float(tau[1])
        moment_n = float(tau[5])

        coupling_du = m * v * r if self.planar_model_use_coupling else 0.0
        coupling_dv = -m * u * r if self.planar_model_use_coupling else 0.0

        du = (force_x - xu * u - xuu * abs(u) * u + coupling_du) / m
        dv = (force_y - yv * v - yr * r + coupling_dv) / m
        dr = (moment_n - nv * v - nr * r) / iz

        dx = u * math.cos(yaw) - v * math.sin(yaw)
        dy = u * math.sin(yaw) + v * math.cos(yaw)
        dyaw = r

        dt = float(self.dt)
        x_next = x + dt * dx
        y_next = y + dt * dy
        yaw_next = self.wrap_to_pi(yaw + dt * dyaw)
        u_next = u + dt * du
        v_next = v + dt * dv
        r_next = r + dt * dr

        quat_next = self.quaternion_wxyz_from_yaw(yaw_next)
        state_next = np.array(
            [
                x_next,
                y_next,
                0.0 if abs(z) < 1e-9 else float(z),
                quat_next[0],
                quat_next[1],
                quat_next[2],
                quat_next[3],
                u_next,
                v_next,
                0.0,
                0.0,
                0.0,
                r_next,
            ],
            dtype=float,
        )
        nu_dot = np.array([du, dv, 0.0, 0.0, 0.0, dr], dtype=float)
        return state_next, nu_dot

    def update(self):
        max_thrust = float(self.get_parameter("max_thrust").value)
        max_delta = float(self.get_parameter("max_delta").value)
        max_delta_rate = float(self.get_parameter("max_delta_rate").value)

        thrust_cmd = max(-max_thrust, min(max_thrust, self.thrust_cmd))
        delta_cmd = max(-max_delta, min(max_delta, self.delta_cmd))
        if max_delta_rate > 0.0 and self.dt > 0.0:
            max_step = max_delta_rate * self.dt
            delta_err = delta_cmd - self.delta
            delta_step = max(-max_step, min(max_step, delta_err))
            self.delta = self.delta + delta_step
        else:
            self.delta = delta_cmd
        self.thrust = thrust_cmd

        # Run physics
        x_force = self.thrust * math.cos(self.delta)
        y_force_raw = self.thrust * math.sin(self.delta)
        y_force = float(self.params["thruster_lateral_force_gain"]) * y_force_raw
        yaw_force = float(self.params["thruster_yaw_moment_gain"]) * y_force_raw
        z_thr = float(self.params["thruster_z_offset_m"])
        roll_moment = -z_thr * y_force
        pitch_moment = z_thr * x_force
        tau = np.array(
            [
                x_force,
                y_force,
                0.0,
                roll_moment,
                pitch_moment,
                -self.params["l"] * yaw_force,
            ],
            dtype=float,
        )
        if self.simplified_planar_dynamics:
            self.state_full, nu_dot = self._step_simplified_planar(tau)
        else:
            self.state_full = self.sim.step(
                self.state_full, tau, self.dt, method=self.integrator
            )
            nu_dot = None
        x, y, z = self.state_full[:3]
        qw, qx, qy, qz = self.state_full[3:7]
        u, v, w, p, q, r = self.state_full[7:]

        # Publish /boat_state_full (full 6DOF-friendly state)
        # Layout: [x, y, z, qw, qx, qy, qz, u, v, w, p, q, r]
        state_full_msg = Float32MultiArray()
        state_full_msg.data = [
            x,
            y,
            z,
            qw,
            qx,
            qy,
            qz,
            u,
            v,
            w,
            p,
            q,
            r,
        ]
        self.pub_state_full.publish(state_full_msg)

        now = self.get_clock().now().to_msg()

        # Publish /boat_state (named fields)
        state_debug = BoatState()
        state_debug.header.stamp = now
        state_debug.header.frame_id = "map"
        state_debug.model = self.sim_model
        state_debug.is_6dof = self.sim_model == "6dof"
        state_debug.dt = float(self.dt)
        state_debug.thrust_cmd = float(self.thrust_cmd)
        state_debug.delta_cmd = float(self.delta_cmd)
        state_debug.thrust = float(self.thrust)
        state_debug.delta = float(self.delta)

        state_debug.r_g_x = float(self.sim.r_g[0])
        state_debug.r_g_y = float(self.sim.r_g[1])
        state_debug.r_g_z = float(self.sim.r_g[2])
        state_debug.r_b_x = float(self.sim.r_b[0])
        state_debug.r_b_y = float(self.sim.r_b[1])
        state_debug.r_b_z = float(self.sim.r_b[2])
        state_debug.weight_n = float(self.sim.weight)
        state_debug.buoyancy_n = float(self.sim.buoyancy)

        state_debug.x = float(x)
        state_debug.y = float(y)
        state_debug.z = float(z)
        state_debug.qw = float(qw)
        state_debug.qx = float(qx)
        state_debug.qy = float(qy)
        state_debug.qz = float(qz)
        roll, pitch, yaw = self.rpy_from_quaternion_wxyz([qw, qx, qy, qz])
        state_debug.roll = float(roll)
        state_debug.pitch = float(pitch)
        state_debug.yaw = float(self.wrap_to_pi(yaw))

        state_debug.u = float(u)
        state_debug.v = float(v)
        state_debug.w = float(w)
        state_debug.p = float(p)
        state_debug.q = float(q)
        state_debug.r = float(r)

        r_bw = rotation_matrix_from_quaternion_wxyz([qw, qx, qy, qz])
        v_world = r_bw @ np.array([u, v, w], dtype=float)
        state_debug.x_dot = float(v_world[0])
        state_debug.y_dot = float(v_world[1])
        state_debug.z_dot = float(v_world[2])

        nu = np.array([u, v, w, p, q, r], dtype=float)
        if self.simplified_planar_dynamics:
            c_rb_nu = np.zeros(6, dtype=float)
            c_a_nu_r = np.zeros(6, dtype=float)
            d_vec = np.array(
                [
                    self.params["Xu"] * u + self.params["Xuu"] * abs(u) * u,
                    self.params["Yv"] * v + self.params["Yr"] * r,
                    0.0,
                    0.0,
                    0.0,
                    self.params["Nv"] * v + self.params["Nr"] * r,
                ],
                dtype=float,
            )
            g_vec = np.zeros(6, dtype=float)
            if nu_dot is None:
                nu_dot = np.zeros(6, dtype=float)
        else:
            nu_r = nu
            c_rb = coriolis_from_mass_matrix(self.sim.m_rb, nu)
            c_a = coriolis_from_mass_matrix(self.sim.m_a, nu_r)
            c_rb_nu = c_rb @ nu
            c_a_nu_r = c_a @ nu_r
            d_vec = self.sim.damping(nu_r)
            g_vec = restoring_forces_body(
                r_bw,
                self.sim.weight,
                self.sim.buoyancy,
                self.sim.r_g,
                self.sim.r_b,
            )
            rhs = tau - c_rb_nu - c_a_nu_r - d_vec - g_vec
            nu_dot = np.linalg.solve(self.sim.m, rhs)

        state_debug.u_dot = float(nu_dot[0])
        state_debug.v_dot = float(nu_dot[1])
        state_debug.w_dot = float(nu_dot[2])
        state_debug.p_dot = float(nu_dot[3])
        state_debug.q_dot = float(nu_dot[4])
        state_debug.r_dot = float(nu_dot[5])

        state_debug.tau_x = float(tau[0])
        state_debug.tau_y = float(tau[1])
        state_debug.tau_z = float(tau[2])
        state_debug.tau_k = float(tau[3])
        state_debug.tau_m = float(tau[4])
        state_debug.tau_n = float(tau[5])

        state_debug.coriolis_rb_x = float(c_rb_nu[0])
        state_debug.coriolis_rb_y = float(c_rb_nu[1])
        state_debug.coriolis_rb_z = float(c_rb_nu[2])
        state_debug.coriolis_rb_k = float(c_rb_nu[3])
        state_debug.coriolis_rb_m = float(c_rb_nu[4])
        state_debug.coriolis_rb_n = float(c_rb_nu[5])

        state_debug.coriolis_a_x = float(c_a_nu_r[0])
        state_debug.coriolis_a_y = float(c_a_nu_r[1])
        state_debug.coriolis_a_z = float(c_a_nu_r[2])
        state_debug.coriolis_a_k = float(c_a_nu_r[3])
        state_debug.coriolis_a_m = float(c_a_nu_r[4])
        state_debug.coriolis_a_n = float(c_a_nu_r[5])

        state_debug.damping_x = float(d_vec[0])
        state_debug.damping_y = float(d_vec[1])
        state_debug.damping_z = float(d_vec[2])
        state_debug.damping_k = float(d_vec[3])
        state_debug.damping_m = float(d_vec[4])
        state_debug.damping_n = float(d_vec[5])

        state_debug.restoring_x = float(g_vec[0])
        state_debug.restoring_y = float(g_vec[1])
        state_debug.restoring_z = float(g_vec[2])
        state_debug.restoring_k = float(g_vec[3])
        state_debug.restoring_m = float(g_vec[4])
        state_debug.restoring_n = float(g_vec[5])

        self.pub_state.publish(state_debug)

        # Publish Odometry
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = "map"
        odom.child_frame_id = "base_link"

        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = z

        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = u
        odom.twist.twist.linear.y = v
        odom.twist.twist.linear.z = w
        odom.twist.twist.angular.x = p
        odom.twist.twist.angular.y = q
        odom.twist.twist.angular.z = r

        self.pub_odom.publish(odom)

        # TF is published by the viz node to keep visualization conventions separate.


def main(args=None):
    rclpy.init(args=args)
    node = BoatSimNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
