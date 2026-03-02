import json
import math
import os
import time
import unittest
from pathlib import Path as FilePath

import launch
import launch_testing
import launch_ros.actions
import pytest
import rclpy
from nav_msgs.msg import Path
from sj_msg.msg import BoatState, ControllerState, RotorCommand
from visualization_msgs.msg import Marker

STARTUP_BUDGET_SEC = float(os.environ.get("SJ_STARTUP_BUDGET_SEC", "1.0"))
STARTUP_JITTER_MARGIN_SEC = float(
    os.environ.get("SJ_STARTUP_JITTER_MARGIN_SEC", "0.05")
)
STARTUP_BENCHMARK_FILE = os.environ.get(
    "SJ_STARTUP_BENCHMARK_FILE",
    "/root/code/artifacts/startup_benchmark_6dof.json",
)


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


def _count_messages(node, topic, msg_type, timeout_sec, min_count=2, predicate=None):
    counter = {"count": 0}

    def callback(msg):
        if predicate is None or predicate(msg):
            counter["count"] += 1

    subscription = node.create_subscription(msg_type, topic, callback, 10)
    end_time = time.monotonic() + timeout_sec
    try:
        while (
            time.monotonic() < end_time
            and rclpy.ok()
            and counter["count"] < min_count
        ):
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_subscription(subscription)
    return counter["count"]


def _controller_ready(msg):
    return int(msg.status) == 0 and math.isfinite(float(msg.solve_time_ms))


def _path_has_valid_poses(msg):
    if len(msg.poses) < 2:
        return False
    for pose_stamped in msg.poses:
        pose = pose_stamped.pose
        if not (
            math.isfinite(float(pose.position.x))
            and math.isfinite(float(pose.position.y))
            and math.isfinite(float(pose.position.z))
        ):
            return False
    return True


def _marker_has_valid_points(msg):
    if int(msg.action) != int(Marker.ADD):
        return False
    if int(msg.type) != int(Marker.SPHERE_LIST):
        return False
    if str(msg.ns) != "mpc_pred_spheres":
        return False
    if len(msg.points) < 2:
        return False
    for point in msg.points:
        if not (
            math.isfinite(float(point.x))
            and math.isfinite(float(point.y))
            and math.isfinite(float(point.z))
        ):
            return False
    return True


def _has_nontrivial_rotor_command(msg):
    return abs(float(msg.thrust)) > 0.05 or abs(float(msg.delta)) > 0.02


def _moved_in_xy(initial_msg, current_msg, min_dist_m=0.02):
    dx = float(current_msg.x) - float(initial_msg.x)
    dy = float(current_msg.y) - float(initial_msg.y)
    return math.hypot(dx, dy) > float(min_dist_m)


def _write_startup_benchmark(
    ready_elapsed_sec,
    cmd_elapsed_sec,
    forward_elapsed_sec,
    cmd_from_ready_elapsed_sec,
    forward_from_ready_elapsed_sec,
    budget_sec,
):
    output_path = FilePath(STARTUP_BENCHMARK_FILE)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "budget_sec": float(budget_sec),
        "ready_elapsed_sec": float(ready_elapsed_sec),
        "cmd_elapsed_sec": float(cmd_elapsed_sec),
        "forward_elapsed_sec": float(forward_elapsed_sec),
        "cmd_from_ready_elapsed_sec": float(cmd_from_ready_elapsed_sec),
        "forward_from_ready_elapsed_sec": float(forward_from_ready_elapsed_sec),
    }
    output_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")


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
        parameters=[{"config_path": config_path}, {"path_type": "STRAIGHT"}],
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


class TestMpcVisualizationTopics6Dof(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("mpc_visualization_topics_6dof_test_listener")

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_00_startup_latency_under_budget(self):
        start = time.monotonic()
        ready = _wait_for_message(
            self.node,
            "/controller_ns/controller_state",
            ControllerState,
            timeout_sec=45.0,
            predicate=_controller_ready,
        )
        self.assertIsNotNone(ready, "Controller did not reach solver-ready state")
        ready_elapsed = time.monotonic() - start
        motion_start = time.monotonic()

        cmd = _wait_for_message(
            self.node,
            "/cmd_rotor",
            RotorCommand,
            timeout_sec=15.0,
            predicate=_has_nontrivial_rotor_command,
        )
        self.assertIsNotNone(cmd, "No non-trivial /cmd_rotor message observed")
        cmd_elapsed = time.monotonic() - start
        cmd_from_ready_elapsed = time.monotonic() - motion_start

        baseline_state = _wait_for_message(
            self.node,
            "/boat_state",
            BoatState,
            timeout_sec=3.0,
        )
        self.assertIsNotNone(baseline_state, "No baseline boat state available")

        forward = _wait_for_message(
            self.node,
            "/boat_state",
            BoatState,
            timeout_sec=15.0,
            predicate=lambda msg: _moved_in_xy(baseline_state, msg),
        )
        self.assertIsNotNone(
            forward,
            "Boat did not show forward progress in XY after controller-ready",
        )
        forward_elapsed = time.monotonic() - start
        forward_from_ready_elapsed = time.monotonic() - motion_start

        _write_startup_benchmark(
            ready_elapsed_sec=ready_elapsed,
            cmd_elapsed_sec=cmd_elapsed,
            forward_elapsed_sec=forward_elapsed,
            cmd_from_ready_elapsed_sec=cmd_from_ready_elapsed,
            forward_from_ready_elapsed_sec=forward_from_ready_elapsed,
            budget_sec=STARTUP_BUDGET_SEC,
        )
        effective_budget = STARTUP_BUDGET_SEC + STARTUP_JITTER_MARGIN_SEC

        self.assertLessEqual(
            cmd_from_ready_elapsed,
            effective_budget,
            (
                "First non-trivial command after controller-ready exceeded budget: "
                f"{cmd_from_ready_elapsed:.3f}s > {effective_budget:.3f}s "
                f"(budget={STARTUP_BUDGET_SEC:.3f}s, jitter={STARTUP_JITTER_MARGIN_SEC:.3f}s)"
            ),
        )
        self.assertLessEqual(
            forward_from_ready_elapsed,
            effective_budget,
            (
                "Boat forward-motion startup after controller-ready exceeded budget: "
                f"{forward_from_ready_elapsed:.3f}s > {effective_budget:.3f}s "
                f"(budget={STARTUP_BUDGET_SEC:.3f}s, jitter={STARTUP_JITTER_MARGIN_SEC:.3f}s)"
            ),
        )

    def test_controller_reaches_solver_ready_state(self):
        ready = _wait_for_message(
            self.node,
            "/controller_ns/controller_state",
            ControllerState,
            timeout_sec=45.0,
            predicate=_controller_ready,
        )
        self.assertIsNotNone(ready, "Controller did not reach solver-ready state")

    def test_optimized_path_topic_publishes(self):
        msg = _wait_for_message(
            self.node,
            "/controller_ns/mpc_pred_path",
            Path,
            timeout_sec=30.0,
            predicate=_path_has_valid_poses,
        )
        self.assertIsNotNone(
            msg, "No valid optimized MPC path received on /controller_ns/mpc_pred_path"
        )

    def test_optimized_marker_topic_publishes(self):
        msg = _wait_for_message(
            self.node,
            "/controller_ns/mpc_pred_markers",
            Marker,
            timeout_sec=30.0,
            predicate=_marker_has_valid_points,
        )
        self.assertIsNotNone(
            msg,
            "No valid optimized MPC marker received on /controller_ns/mpc_pred_markers",
        )
        self.assertGreater(msg.scale.x, 0.0, "Marker sphere scale must be positive")

    def test_optimized_topics_update_multiple_times(self):
        path_count = _count_messages(
            self.node,
            "/controller_ns/mpc_pred_path",
            Path,
            timeout_sec=12.0,
            min_count=2,
            predicate=_path_has_valid_poses,
        )
        self.assertGreaterEqual(path_count, 2, "Optimized path topic did not update")

        marker_count = _count_messages(
            self.node,
            "/controller_ns/mpc_pred_markers",
            Marker,
            timeout_sec=12.0,
            min_count=2,
            predicate=_marker_has_valid_points,
        )
        self.assertGreaterEqual(
            marker_count, 2, "Optimized marker topic did not update"
        )
