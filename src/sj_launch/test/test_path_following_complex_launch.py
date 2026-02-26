import math
import os
import time
import unittest

import launch
import launch_testing
import launch_ros.actions
import pytest
import rclpy
from sj_msg.msg import BoatState, ControllerState

COMPLEX_TEST_SEC = float(os.environ.get("SJ_COMPLEX_TEST_SEC", "10.0"))
COMPLEX_SETTLE_SEC = float(os.environ.get("SJ_COMPLEX_SETTLE_SEC", "2.0"))
COMPLEX_CONTROLLER_READY_TIMEOUT_SEC = float(
    os.environ.get("SJ_COMPLEX_READY_TIMEOUT_SEC", "30.0")
)
COMPLEX_MAX_MEAN_CTE = float(os.environ.get("SJ_COMPLEX_MAX_MEAN_CTE", "4.0"))
COMPLEX_MAX_MAX_CTE = float(os.environ.get("SJ_COMPLEX_MAX_MAX_CTE", "10.0"))
COMPLEX_MAX_MEAN_HEADING_ERR = float(
    os.environ.get("SJ_COMPLEX_MAX_MEAN_HEADING_ERR", "1.6")
)
COMPLEX_MAX_MAX_HEADING_ERR = float(
    os.environ.get("SJ_COMPLEX_MAX_MAX_HEADING_ERR", "3.2")
)
COMPLEX_MIN_MEAN_SPEED = float(os.environ.get("SJ_COMPLEX_MIN_MEAN_SPEED", "0.08"))
COMPLEX_MIN_STATUS_OK_RATIO = float(
    os.environ.get("SJ_COMPLEX_MIN_STATUS_OK_RATIO", "0.9")
)


def _wrap_to_pi(angle: float) -> float:
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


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


def _collect_complex_metrics(node, duration_sec, settle_sec):
    last = {"boat": None, "ctrl": None}

    def boat_cb(msg):
        last["boat"] = msg

    def ctrl_cb(msg):
        last["ctrl"] = msg

    sub_boat = node.create_subscription(BoatState, "/boat_state", boat_cb, 10)
    sub_ctrl = node.create_subscription(
        ControllerState, "/controller_ns/controller_state", ctrl_cb, 10
    )
    end_time = time.monotonic() + duration_sec
    sample_start = time.monotonic() + max(0.0, settle_sec)

    cte = []
    heading_err = []
    speeds = []
    statuses = []
    try:
        while time.monotonic() < end_time and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic() < sample_start:
                continue
            boat = last["boat"]
            ctrl = last["ctrl"]
            if boat is None or ctrl is None:
                continue
            cte.append(
                math.hypot(
                    float(boat.x) - float(ctrl.ref_x),
                    float(boat.y) - float(ctrl.ref_y),
                )
            )
            heading_err.append(abs(_wrap_to_pi(float(boat.yaw) - float(ctrl.ref_yaw))))
            speeds.append(float(boat.u))
            statuses.append(int(ctrl.status))
    finally:
        node.destroy_subscription(sub_boat)
        node.destroy_subscription(sub_ctrl)

    if not cte:
        return None
    status_ok_ratio = sum(1 for s in statuses if s == 0) / max(1, len(statuses))
    return {
        "samples": len(cte),
        "cte_mean": sum(cte) / len(cte),
        "cte_max": max(cte),
        "heading_err_mean": sum(heading_err) / len(heading_err),
        "heading_err_max": max(heading_err),
        "speed_mean": sum(speeds) / len(speeds),
        "status_ok_ratio": status_ok_ratio,
    }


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

    planner_node = launch_ros.actions.Node(
        package="sj_planner",
        executable="planner_node",
        name="planner_node",
        namespace="planner_ns",
        parameters=[{"path_type": "COMPLEX"}],
    )
    controller_node = launch_ros.actions.Node(
        package="sj_controller",
        executable="controller_node",
        name="controller_node",
        namespace="controller_ns",
        parameters=[{"config_path": config_path}],
    )
    sim_node = launch_ros.actions.Node(
        package="sj_sim",
        executable="sim_node",
        name="sim_node",
        namespace="sim_ns",
        parameters=[{"config_path": config_path}],
    )

    return (
        launch.LaunchDescription(
            [
                planner_node,
                controller_node,
                sim_node,
                launch_testing.actions.ReadyToTest(),
            ]
        ),
        {},
    )


class TestPathFollowingComplexLaunch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("path_following_complex_test_listener")

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_complex_path_tracking_metrics(self):
        controller_ready = _wait_for_message(
            self.node,
            "/controller_ns/controller_state",
            ControllerState,
            timeout_sec=COMPLEX_CONTROLLER_READY_TIMEOUT_SEC,
            predicate=lambda msg: int(msg.status) == 0,
        )
        self.assertIsNotNone(controller_ready, "Controller did not reach ready state")

        metrics = _collect_complex_metrics(
            self.node,
            duration_sec=COMPLEX_TEST_SEC,
            settle_sec=COMPLEX_SETTLE_SEC,
        )
        self.assertIsNotNone(metrics, "No stabilized samples collected for COMPLEX path")
        self.assertGreater(metrics["samples"], 25, "Insufficient samples for COMPLEX metrics")
        self.assertLess(
            metrics["cte_mean"],
            COMPLEX_MAX_MEAN_CTE,
            "Mean cross-track error too high on COMPLEX path",
        )
        self.assertLess(
            metrics["cte_max"],
            COMPLEX_MAX_MAX_CTE,
            "Max cross-track error too high on COMPLEX path",
        )
        self.assertLess(
            metrics["heading_err_mean"],
            COMPLEX_MAX_MEAN_HEADING_ERR,
            "Mean heading error too high on COMPLEX path",
        )
        self.assertLess(
            metrics["heading_err_max"],
            COMPLEX_MAX_MAX_HEADING_ERR,
            "Max heading error too high on COMPLEX path",
        )
        self.assertGreater(
            metrics["speed_mean"],
            COMPLEX_MIN_MEAN_SPEED,
            "Forward speed too low on COMPLEX path",
        )
        self.assertGreater(
            metrics["status_ok_ratio"],
            COMPLEX_MIN_STATUS_OK_RATIO,
            "Solver success ratio too low on COMPLEX path",
        )
