import math
import os
import time
import unittest

import launch
import launch_testing
import launch_ros.actions
import pytest
import rclpy
from nav_msgs.msg import Odometry
from sj_msg.msg import BoatState, RotorCommand
from tf2_msgs.msg import TFMessage

YAW_RESPONSE_DURATION_SEC = float(os.environ.get("SJ_YAW_RESPONSE_SEC", "6.0"))
YAW_RESPONSE_R_MIN = float(os.environ.get("SJ_YAW_RESPONSE_R_MIN", "0.02"))
LATERAL_RESPONSE_DURATION_SEC = float(os.environ.get("SJ_LATERAL_RESPONSE_SEC", "8.0"))
LATERAL_RESPONSE_R_MIN = float(os.environ.get("SJ_LATERAL_RESPONSE_R_MIN", "0.08"))
LATERAL_YAW_ADVANTAGE_MIN = float(os.environ.get("SJ_LATERAL_YAW_ADVANTAGE_MIN", "0.06"))
STRICT_LATERAL_SURGE_ABS_MAX = float(os.environ.get("SJ_STRICT_LATERAL_SURGE_ABS_MAX", "-1.0"))
SPIN_TEST_DURATION_SEC = float(os.environ.get("SJ_SPIN_TEST_SEC", "8.0"))
SPIN_TEST_MIN_YAW_CHANGE_RAD = float(os.environ.get("SJ_SPIN_TEST_MIN_YAW_RAD", "0.4"))
STRICT_SPIN_360_ENABLED = os.environ.get("SJ_STRICT_SPIN_360", "0").strip().lower() in (
    "1",
    "true",
    "yes",
)
STRICT_SPIN_360_DURATION_SEC = float(os.environ.get("SJ_STRICT_SPIN_360_SEC", "20.0"))
STRICT_SPIN_360_MIN_YAW_CHANGE_RAD = float(
    os.environ.get("SJ_STRICT_SPIN_360_MIN_YAW_RAD", f"{2.0 * math.pi:.6f}")
)


def _effective_sign(value, eps):
    if value > eps:
        return 1
    if value < -eps:
        return -1
    return 0


def _wait_for_message(node, topic, msg_type, timeout_sec, predicate=None):
    received = {"msg": None}

    def callback(msg):
        received["msg"] = msg

    subscription = node.create_subscription(msg_type, topic, callback, 10)
    end_time = time.monotonic() + timeout_sec
    try:
        while time.monotonic() < end_time and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            msg = received["msg"]
            if msg is not None and (predicate is None or predicate(msg)):
                return msg
    finally:
        node.destroy_subscription(subscription)
    return None


def _quat_norm(orientation):
    return math.sqrt(
        orientation.w * orientation.w
        + orientation.x * orientation.x
        + orientation.y * orientation.y
        + orientation.z * orientation.z
    )


def _has_base_link_tf(msg):
    for transform in msg.transforms:
        if transform.child_frame_id == "base_link":
            return True
    return False


def _drive_sim_for(node, thrust, delta, duration_sec):
    received = {"msg": None}

    def callback(msg):
        received["msg"] = msg

    subscription = node.create_subscription(BoatState, "/boat_state", callback, 10)
    publisher = node.create_publisher(RotorCommand, "/cmd_rotor", 10)
    cmd = RotorCommand()
    cmd.thrust = float(thrust)
    cmd.delta = float(delta)
    end_time = time.monotonic() + duration_sec
    try:
        while time.monotonic() < end_time and rclpy.ok():
            publisher.publish(cmd)
            rclpy.spin_once(node, timeout_sec=0.05)
        return received["msg"]
    finally:
        node.destroy_subscription(subscription)
        node.destroy_publisher(publisher)


def _settle_sim(node, duration_sec=2.0):
    _drive_sim_for(node, thrust=0.0, delta=0.0, duration_sec=duration_sec)


def _drive_sim_with_trace_for(node, thrust, delta, duration_sec):
    received = {"msg": None}
    trace = []

    def callback(msg):
        received["msg"] = msg
        trace.append(
            (
                float(msg.yaw),
                float(msg.u),
                float(msg.r),
                float(msg.delta),
                float(msg.thrust),
            )
        )

    subscription = node.create_subscription(BoatState, "/boat_state", callback, 10)
    publisher = node.create_publisher(RotorCommand, "/cmd_rotor", 10)
    cmd = RotorCommand()
    cmd.thrust = float(thrust)
    cmd.delta = float(delta)
    end_time = time.monotonic() + duration_sec
    try:
        while time.monotonic() < end_time and rclpy.ok():
            publisher.publish(cmd)
            rclpy.spin_once(node, timeout_sec=0.05)
        return received["msg"], trace
    finally:
        node.destroy_subscription(subscription)
        node.destroy_publisher(publisher)


def _unwrap_yaw_delta(trace):
    if len(trace) < 2:
        return 0.0
    total = 0.0
    prev = float(trace[0][0])
    for sample in trace[1:]:
        current = float(sample[0])
        dyaw = current - prev
        while dyaw > math.pi:
            dyaw -= 2.0 * math.pi
        while dyaw < -math.pi:
            dyaw += 2.0 * math.pi
        total += dyaw
        prev = current
    return total


@pytest.mark.launch_test
def generate_test_description():
    config_path = os.path.abspath(
        os.path.join(
            os.path.dirname(__file__),
            "..",
            "config",
            "sim_controller_params_6dof.yaml",
        )
    )

    sim_node = launch_ros.actions.Node(
        package="sj_sim",
        executable="sim_node",
        name="sim_node",
        namespace="sim_ns",
        parameters=[
            {"config_path": config_path},
            {"max_delta": float(math.pi / 2.0)},
        ],
    )

    return (
        launch.LaunchDescription(
            [
                sim_node,
                launch_testing.actions.ReadyToTest(),
            ]
        ),
        {},
    )


class TestSim6DofLaunch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("sim_6dof_launch_test_listener")

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_simulator_publishes_state(self):
        msg = _wait_for_message(
            self.node, "/boat_state", BoatState, timeout_sec=5.0
        )
        self.assertIsNotNone(msg, "No simulator state received")
        self.assertTrue(
            all(
                math.isfinite(value)
                for value in (msg.x, msg.y, msg.yaw, msg.u, msg.v, msg.r)
            ),
            "Simulator state contains non-finite values",
        )

    def test_odometry_has_unit_quaternion(self):
        msg = _wait_for_message(
            self.node, "/odom", Odometry, timeout_sec=5.0
        )
        self.assertIsNotNone(msg, "No odometry received")
        norm = _quat_norm(msg.pose.pose.orientation)
        self.assertTrue(math.isfinite(norm), "Odometry quaternion norm is NaN")
        self.assertAlmostEqual(norm, 1.0, delta=1e-3)

    def test_odometry_twist_is_finite(self):
        msg = _wait_for_message(
            self.node, "/odom", Odometry, timeout_sec=5.0
        )
        self.assertIsNotNone(msg, "No odometry received")
        values = (
            msg.twist.twist.linear.x,
            msg.twist.twist.linear.y,
            msg.twist.twist.linear.z,
            msg.twist.twist.angular.x,
            msg.twist.twist.angular.y,
            msg.twist.twist.angular.z,
        )
        self.assertTrue(
            all(math.isfinite(value) for value in values),
            "Odometry twist contains non-finite values",
        )

    def test_robot_state_publisher_tf(self):
        msg = _wait_for_message(
            self.node, "/tf", TFMessage, timeout_sec=5.0, predicate=_has_base_link_tf
        )
        if msg is None:
            self.skipTest(
                "TF is published by viz_node; sim_node-only launch does not provide /tf."
            )
        self.assertIsNotNone(msg, "No TF with base_link received")

    def test_simulator_yaw_response_sign(self):
        msg = _wait_for_message(
            self.node, "/boat_state", BoatState, timeout_sec=5.0
        )
        self.assertIsNotNone(msg, "No simulator state received before command")

        left_cmd = _drive_sim_for(
            self.node, thrust=20.0, delta=-0.3, duration_sec=YAW_RESPONSE_DURATION_SEC
        )
        self.assertIsNotNone(left_cmd, "No simulator state received during left command")
        self.assertGreater(left_cmd.u, 0.05, "Surge speed did not increase under thrust")
        self.assertGreater(
            abs(left_cmd.r),
            YAW_RESPONSE_R_MIN,
            "Yaw rate did not respond to left command",
        )
        self.assertLess(
            left_cmd.r * float(left_cmd.delta),
            0.0,
            "Yaw rate sign should oppose steering angle",
        )

        right_cmd = _drive_sim_for(
            self.node, thrust=20.0, delta=0.3, duration_sec=YAW_RESPONSE_DURATION_SEC
        )
        self.assertIsNotNone(right_cmd, "No simulator state received during right command")
        self.assertGreater(right_cmd.u, 0.05, "Surge speed did not increase under thrust")
        self.assertGreater(
            abs(right_cmd.r),
            YAW_RESPONSE_R_MIN,
            "Yaw rate did not respond to right command",
        )
        self.assertLess(
            right_cmd.r * float(right_cmd.delta),
            0.0,
            "Yaw rate sign should oppose steering angle",
        )
        self.assertGreater(
            abs(left_cmd.r - right_cmd.r),
            YAW_RESPONSE_R_MIN,
            "Yaw rate did not change when steering direction flipped",
        )

    def test_simulator_lateral_thrust_yaw_sign_forward_and_reverse(self):
        scenarios = [
            (30.0, float(math.pi / 2.0)),
            (30.0, -float(math.pi / 2.0)),
            (-30.0, float(math.pi / 2.0)),
            (-30.0, -float(math.pi / 2.0)),
        ]
        for thrust_cmd, delta_cmd in scenarios:
            _settle_sim(self.node, duration_sec=2.0)
            final_msg = _drive_sim_for(
                self.node,
                thrust=thrust_cmd,
                delta=delta_cmd,
                duration_sec=LATERAL_RESPONSE_DURATION_SEC,
            )
            self.assertIsNotNone(final_msg, "No simulator state received during lateral test")

            expected_sign = _effective_sign(
                -float(final_msg.thrust) * math.sin(float(final_msg.delta)),
                1e-4,
            )
            self.assertNotEqual(
                expected_sign,
                0,
                "Lateral yaw moment became numerically zero in lateral test",
            )
            self.assertGreater(
                abs(float(final_msg.r)),
                LATERAL_RESPONSE_R_MIN,
                "Yaw rate too small under lateral-thrust test",
            )
            self.assertGreater(
                expected_sign * float(final_msg.r),
                0.0,
                "Yaw-rate sign does not match thrust-aware moment sign",
            )

    def test_simulator_lateral_thrust_has_stronger_yaw_than_straight(self):
        _settle_sim(self.node, duration_sec=2.0)
        straight_msg = _drive_sim_for(
            self.node,
            thrust=40.0,
            delta=0.0,
            duration_sec=LATERAL_RESPONSE_DURATION_SEC,
        )
        self.assertIsNotNone(straight_msg, "No simulator state received for straight case")

        _settle_sim(self.node, duration_sec=2.0)
        lateral_msg, lateral_trace = _drive_sim_with_trace_for(
            self.node,
            thrust=40.0,
            delta=float(math.pi / 2.0),
            duration_sec=SPIN_TEST_DURATION_SEC,
        )
        self.assertIsNotNone(lateral_msg, "No simulator state received for lateral case")
        self.assertGreater(len(lateral_trace), 20, "Insufficient samples for lateral trace")

        yaw_change = abs(_unwrap_yaw_delta(lateral_trace))
        self.assertGreater(
            yaw_change,
            SPIN_TEST_MIN_YAW_CHANGE_RAD,
            "Lateral command did not accumulate enough yaw rotation",
        )
        self.assertGreater(
            abs(float(lateral_msg.r)) - abs(float(straight_msg.r)),
            LATERAL_YAW_ADVANTAGE_MIN,
            "Lateral steering did not produce clearly stronger yaw response than straight thrust",
        )
        self.assertGreater(
            abs(float(lateral_msg.r)),
            YAW_RESPONSE_R_MIN,
            "Lateral case produced too little yaw-rate activity",
        )
        if STRICT_LATERAL_SURGE_ABS_MAX >= 0.0:
            self.assertLess(
                abs(float(lateral_msg.u)),
                STRICT_LATERAL_SURGE_ABS_MAX,
                "With delta=pi/2, longitudinal speed should stay near zero while rotating",
            )

    def test_simulator_optional_strict_spin_360(self):
        if not STRICT_SPIN_360_ENABLED:
            self.skipTest("Set SJ_STRICT_SPIN_360=1 to enforce full 360 spin check")

        _settle_sim(self.node, duration_sec=2.0)
        _, trace = _drive_sim_with_trace_for(
            self.node,
            thrust=40.0,
            delta=float(math.pi / 2.0),
            duration_sec=STRICT_SPIN_360_DURATION_SEC,
        )
        self.assertGreater(len(trace), 20, "Insufficient samples for strict spin analysis")
        yaw_change = abs(_unwrap_yaw_delta(trace))
        self.assertGreater(
            yaw_change,
            STRICT_SPIN_360_MIN_YAW_CHANGE_RAD,
            "Strict spin-360 check did not accumulate full-turn yaw rotation",
        )
