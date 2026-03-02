import csv
import math
import os
import signal
import subprocess
import time
import unittest
from pathlib import Path

import launch
import launch_testing
import launch_ros.actions
import numpy as np
import pytest
import rclpy
from sj_msg.msg import BoatState, BsplinePath, ControllerState, RotorCommand

STRAIGHT_R_MAX = float(os.environ.get("SJ_STRAIGHT_R_MAX", "0.55"))
STRAIGHT_PUBLISH_SEC = float(os.environ.get("SJ_STRAIGHT_PUBLISH_SEC", "2.0"))
CIRCLE_TEST_SEC = float(os.environ.get("SJ_CIRCLE_TEST_SEC", "10.0"))
CIRCLE_SETTLE_SEC = float(os.environ.get("SJ_CIRCLE_SETTLE_SEC", "5.0"))
CIRCLE_R_MIN = float(os.environ.get("SJ_CIRCLE_R_MIN", "0.01"))
CIRCLE_DELTA_MIN = float(os.environ.get("SJ_CIRCLE_DELTA_MIN", "0.01"))
CIRCLE_LAP_RADIUS = float(os.environ.get("SJ_CIRCLE_LAP_RADIUS", "3.5"))
CIRCLE_LAP_TEST_SEC = float(os.environ.get("SJ_CIRCLE_LAP_TEST_SEC", "32.0"))
CIRCLE_LAP_SETTLE_SEC = float(os.environ.get("SJ_CIRCLE_LAP_SETTLE_SEC", "3.0"))
CIRCLE_LAP_MIN_PROGRESS_RAD = float(
    os.environ.get("SJ_CIRCLE_LAP_MIN_PROGRESS_RAD", "6.0")
)
CIRCLE_LAP_MIN_DIRECTION_RATIO = float(
    os.environ.get("SJ_CIRCLE_LAP_MIN_DIRECTION_RATIO", "0.55")
)
CIRCLE_LAP_MAX_CLOSURE_M = float(os.environ.get("SJ_CIRCLE_LAP_MAX_CLOSURE_M", "2.5"))
CIRCLE_LAP_MAX_MEAN_RADIAL_ERR = float(
    os.environ.get("SJ_CIRCLE_LAP_MAX_MEAN_RADIAL_ERR", "1.8")
)
LONG_HORIZON_RADIUS = float(os.environ.get("SJ_LONG_HORIZON_RADIUS", "6.0"))
LONG_HORIZON_TEST_SEC = float(os.environ.get("SJ_LONG_HORIZON_TEST_SEC", "24.0"))
LONG_HORIZON_SETTLE_SEC = float(os.environ.get("SJ_LONG_HORIZON_SETTLE_SEC", "18.0"))
LONG_HORIZON_MIN_SPEED = float(os.environ.get("SJ_LONG_HORIZON_MIN_SPEED", "0.06"))
LONG_HORIZON_MIN_SAMPLES = int(os.environ.get("SJ_LONG_HORIZON_MIN_SAMPLES", "150"))
LONG_HORIZON_MIN_SIGN_SAMPLES = int(
    os.environ.get("SJ_LONG_HORIZON_MIN_SIGN_SAMPLES", "110")
)
LONG_HORIZON_R_SIGN_EPS = float(os.environ.get("SJ_LONG_HORIZON_R_SIGN_EPS", "0.015"))
LONG_HORIZON_DELTA_SIGN_EPS = float(
    os.environ.get("SJ_LONG_HORIZON_DELTA_SIGN_EPS", "0.015")
)
LONG_HORIZON_MAX_YAW_FLIP_RATE = float(
    os.environ.get("SJ_LONG_HORIZON_MAX_YAW_FLIP_RATE", "0.18")
)
LONG_HORIZON_MAX_STEER_FLIP_RATE = float(
    os.environ.get("SJ_LONG_HORIZON_MAX_STEER_FLIP_RATE", "0.18")
)
LONG_HORIZON_MIN_YAW_SIGN_CONSISTENCY = float(
    os.environ.get("SJ_LONG_HORIZON_MIN_YAW_SIGN_CONSISTENCY", "0.65")
)
LONG_HORIZON_MIN_STEER_SIGN_CONSISTENCY = float(
    os.environ.get("SJ_LONG_HORIZON_MIN_STEER_SIGN_CONSISTENCY", "0.82")
)
LONG_HORIZON_MAX_YAW_VARIANCE = float(
    os.environ.get("SJ_LONG_HORIZON_MAX_YAW_VARIANCE", "0.08")
)
LONG_HORIZON_MAX_STEER_VARIANCE = float(
    os.environ.get("SJ_LONG_HORIZON_MAX_STEER_VARIANCE", "0.10")
)
LONG_HORIZON_MAX_YAW_INCREMENT_ENERGY = float(
    os.environ.get("SJ_LONG_HORIZON_MAX_YAW_INCREMENT_ENERGY", "0.0015")
)
LONG_HORIZON_MAX_STEER_INCREMENT_ENERGY = float(
    os.environ.get("SJ_LONG_HORIZON_MAX_STEER_INCREMENT_ENERGY", "0.0015")
)
ENABLE_FULL_CIRCLE_TEST = os.environ.get("SJ_ENABLE_FULL_CIRCLE_TEST", "0").strip().lower() in (
    "1",
    "true",
    "yes",
)
ENABLE_LONG_HORIZON_TEST = os.environ.get("SJ_ENABLE_LONG_HORIZON_TEST", "1").strip().lower() in (
    "1",
    "true",
    "yes",
)
LOG_ENABLED = os.environ.get("SJ_TEST_LOG", "1").strip().lower() not in (
    "0",
    "false",
    "no",
)
DEFAULT_LOG_DIR = os.path.join(os.getcwd(), "build", "sj_launch", "test_logs")
LOG_DIR = os.environ.get("SJ_TEST_LOG_DIR", DEFAULT_LOG_DIR)
BAG_ENABLED = os.environ.get("SJ_TEST_BAG", "0").strip().lower() in (
    "1",
    "true",
    "yes",
)
DEFAULT_BAG_DIR = os.path.join(os.getcwd(), "build", "sj_launch", "test_bags")
BAG_DIR = os.environ.get("SJ_TEST_BAG_DIR", DEFAULT_BAG_DIR)
DEFAULT_BAG_TOPICS = (
    "/boat_state",
    "/cmd_rotor",
    "/controller_ns/controller_state",
    "/test_path",
    "/controller_ns/mpc_pred_path",
    "/controller_ns/mpc_pred_markers",
)
BAG_TOPICS = tuple(
    topic
    for topic in os.environ.get(
        "SJ_TEST_BAG_TOPICS", " ".join(DEFAULT_BAG_TOPICS)
    ).split()
    if topic
)
BAG_STARTUP_SEC = float(os.environ.get("SJ_TEST_BAG_STARTUP_SEC", "1.0"))


def _log_path_for(name: str) -> str:
    if not LOG_ENABLED:
        return ""
    Path(LOG_DIR).mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    return os.path.join(LOG_DIR, f"{name}_{stamp}.csv")


def _bag_path_for(name: str) -> str:
    if not BAG_ENABLED:
        return ""
    Path(BAG_DIR).mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    return os.path.join(BAG_DIR, f"{name}_{stamp}")


def _start_rosbag_record(name: str):
    if not BAG_ENABLED or not BAG_TOPICS:
        return None, ""
    bag_path = _bag_path_for(name)
    cmd = ["ros2", "bag", "record", "-o", bag_path, *BAG_TOPICS]
    try:
        proc = subprocess.Popen(  # noqa: S603
            cmd,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )
    except OSError as exc:
        print(f"[SJ_TEST_BAG] failed to start rosbag record: {exc}")
        return None, ""
    if BAG_STARTUP_SEC > 0.0:
        time.sleep(BAG_STARTUP_SEC)
    return proc, bag_path


def _stop_rosbag_record(proc) -> None:
    if proc is None:
        return
    if proc.poll() is not None:
        return
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=10.0)
        return
    except subprocess.TimeoutExpired:
        proc.terminate()
    try:
        proc.wait(timeout=3.0)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=1.0)


def _write_rows(path: str, rows: list[dict]) -> None:
    if not path or not rows:
        return
    fieldnames = list(rows[0].keys())
    with open(path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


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


def _publish_path_for(node, msg, duration_sec):
    publisher = node.create_publisher(BsplinePath, "/test_path", 10)
    end_time = time.monotonic() + duration_sec
    try:
        while time.monotonic() < end_time and rclpy.ok():
            publisher.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_publisher(publisher)


def _wait_for_forward_speed_with_path(
    node,
    path_msg,
    timeout_sec,
    *,
    publish_period_sec=0.1,
):
    received = {"msg": None, "ctrl": None, "cmd": None}

    def callback(msg):
        received["msg"] = msg

    def ctrl_cb(msg):
        received["ctrl"] = msg

    def cmd_cb(msg):
        received["cmd"] = msg

    subscription = node.create_subscription(BoatState, "/boat_state", callback, 10)
    sub_ctrl = node.create_subscription(
        ControllerState, "/controller_ns/controller_state", ctrl_cb, 10
    )
    sub_cmd = node.create_subscription(RotorCommand, "/cmd_rotor", cmd_cb, 10)
    publisher = node.create_publisher(BsplinePath, "/test_path", 10)
    end_time = time.monotonic() + timeout_sec
    next_publish = 0.0
    start = time.monotonic()
    log_rows: list[dict] = []
    log_path = _log_path_for("path_following_6dof_straight")
    try:
        while time.monotonic() < end_time and rclpy.ok():
            now = time.monotonic()
            if now >= next_publish:
                publisher.publish(path_msg)
                next_publish = now + max(0.01, publish_period_sec)
            rclpy.spin_once(node, timeout_sec=0.05)
            msg = received["msg"]
            if msg is not None and LOG_ENABLED:
                ctrl = received["ctrl"]
                cmd = received["cmd"]
                log_rows.append(
                    {
                        "t_sec": round(now - start, 6),
                        "x": msg.x,
                        "y": msg.y,
                        "yaw": msg.yaw,
                        "u": msg.u,
                        "v": msg.v,
                        "r": msg.r,
                        "delta": msg.delta,
                        "thrust": msg.thrust,
                        "ref_x": getattr(ctrl, "ref_x", float("nan"))
                        if ctrl is not None
                        else float("nan"),
                        "ref_y": getattr(ctrl, "ref_y", float("nan"))
                        if ctrl is not None
                        else float("nan"),
                        "ref_yaw": getattr(ctrl, "ref_yaw", float("nan"))
                        if ctrl is not None
                        else float("nan"),
                        "ref_u": getattr(ctrl, "ref_u", float("nan"))
                        if ctrl is not None
                        else float("nan"),
                        "ref_r": getattr(ctrl, "ref_r", float("nan"))
                        if ctrl is not None
                        else float("nan"),
                        "status": getattr(ctrl, "status", float("nan"))
                        if ctrl is not None
                        else float("nan"),
                        "cmd_thrust": getattr(cmd, "thrust", float("nan"))
                        if cmd is not None
                        else float("nan"),
                        "cmd_delta": getattr(cmd, "delta", float("nan"))
                        if cmd is not None
                        else float("nan"),
                    }
                )
            if msg is not None and _has_forward_speed(msg):
                _write_rows(log_path, log_rows)
                return msg
    finally:
        _write_rows(log_path, log_rows)
        node.destroy_subscription(subscription)
        node.destroy_subscription(sub_ctrl)
        node.destroy_subscription(sub_cmd)
        node.destroy_publisher(publisher)
    return None


def _straight_path():
    msg = BsplinePath()
    msg.ctrl_x = [0.0, 5.0, 10.0, 15.0]
    msg.ctrl_y = [0.0, 0.0, 0.0, 0.0]
    msg.ctrl_z = [0.0, 0.0, 0.0, 0.0]
    msg.degree = 3
    msg.closed = False
    msg.start_u = 0.0
    return msg


def _circular_path(radius=6.0, center_x=0.0, center_y=None):
    if center_y is None:
        center_y = radius
    angles = [-0.5 * math.pi, 0.0, 0.5 * math.pi, math.pi, 1.5 * math.pi]
    msg = BsplinePath()
    msg.ctrl_x = [center_x + radius * math.cos(a) for a in angles]
    msg.ctrl_y = [center_y + radius * math.sin(a) for a in angles]
    msg.ctrl_z = [0.0 for _ in angles]
    msg.degree = 3
    msg.closed = True
    msg.start_u = 0.0
    return msg


def _has_forward_speed(msg):
    return msg.u > 0.001


def _path_yaw_sign(path, proj_x, proj_y):
    proj = path.project(proj_x, proj_y)
    if proj is None or path.length <= 0.0:
        return 0
    step = max(0.05, 0.01 * path.length)
    t0 = proj.t
    t1 = path.advance_t(t0, step)
    s0 = path.sample_at_t(t0)
    s1 = path.sample_at_t(t1)
    yaw0 = math.atan2(s0.tangent[1], s0.tangent[0])
    yaw1 = math.atan2(s1.tangent[1], s1.tangent[0])
    dyaw = (yaw1 - yaw0 + math.pi) % (2.0 * math.pi) - math.pi
    if abs(dyaw) < 1e-6:
        return 0
    return 1 if dyaw > 0.0 else -1


def _effective_sign(value, eps):
    if value > eps:
        return 1
    if value < -eps:
        return -1
    return 0


def _flip_rate(signs):
    if len(signs) < 2:
        return float("inf")
    flips = sum(1 for left, right in zip(signs, signs[1:]) if left != right)
    return flips / float(len(signs) - 1)


def _dominant_sign_ratio(signs):
    if not signs:
        return 0.0
    positive = sum(1 for sign in signs if sign > 0)
    negative = len(signs) - positive
    return max(positive, negative) / float(len(signs))


def _collect_rotation_stats(
    node,
    duration_sec,
    *,
    path_msg=None,
    publish_period_sec=0.1,
    settle_sec=0.0,
    r_min=0.001,
    delta_min=0.0,
):
    last_state = {"boat": None, "ctrl": None}

    def boat_cb(msg):
        last_state["boat"] = msg

    def ctrl_cb(msg):
        last_state["ctrl"] = msg

    sub_boat = node.create_subscription(BoatState, "/boat_state", boat_cb, 10)
    sub_ctrl = node.create_subscription(
        ControllerState, "/controller_ns/controller_state", ctrl_cb, 10
    )
    publisher = None
    next_publish = 0.0
    if path_msg is not None:
        publisher = node.create_publisher(BsplinePath, "/test_path", 10)

    start = time.monotonic()
    end_time = start + duration_sec
    sample_start = start + max(0.0, settle_sec)
    total = 0
    positive = 0
    negative = 0
    delta_positive = 0
    delta_negative = 0
    steering_matches = 0
    steering_match_samples = 0
    try:
        while time.monotonic() < end_time and rclpy.ok():
            now = time.monotonic()
            if publisher is not None and now >= next_publish:
                publisher.publish(path_msg)
                next_publish = now + max(0.01, publish_period_sec)
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic() < sample_start:
                continue
            boat = last_state["boat"]
            ctrl = last_state["ctrl"]
            if boat is None or ctrl is None:
                continue
            if abs(boat.r) < r_min or abs(boat.delta) < delta_min:
                continue
            total += 1
            if boat.r > 0.0:
                positive += 1
            else:
                negative += 1
            if boat.delta > 0.0:
                delta_positive += 1
            else:
                delta_negative += 1
            turn_proxy = -float(boat.thrust) * math.sin(float(boat.delta))
            if abs(turn_proxy) > 0.05:
                steering_match_samples += 1
                if float(boat.r) * turn_proxy > 0.0:
                    steering_matches += 1
    finally:
        node.destroy_subscription(sub_boat)
        node.destroy_subscription(sub_ctrl)
        if publisher is not None:
            node.destroy_publisher(publisher)

    return {
        "total": total,
        "positive": positive,
        "negative": negative,
        "delta_positive": delta_positive,
        "delta_negative": delta_negative,
        "steering_matches": steering_matches,
        "steering_match_samples": steering_match_samples,
    }


def _collect_non_oscillation_metrics(
    node,
    *,
    path_msg,
    duration_sec,
    settle_sec=0.0,
    publish_period_sec=0.1,
    min_speed=0.05,
    r_sign_eps=0.01,
    delta_sign_eps=0.01,
):
    last_state = {"boat": None, "ctrl": None}

    def boat_cb(msg):
        last_state["boat"] = msg

    def ctrl_cb(msg):
        last_state["ctrl"] = msg

    sub_boat = node.create_subscription(BoatState, "/boat_state", boat_cb, 10)
    sub_ctrl = node.create_subscription(
        ControllerState, "/controller_ns/controller_state", ctrl_cb, 10
    )
    publisher = node.create_publisher(BsplinePath, "/test_path", 10)

    start = time.monotonic()
    end_time = start + duration_sec
    sample_start = start + max(0.0, settle_sec)
    next_publish = 0.0
    yaw_values = []
    steer_values = []
    steer_mag_values = []
    yaw_signs = []
    steer_signs = []
    turn_signs = []
    turn_yaw_pairs = 0
    turn_yaw_agree = 0
    statuses = []
    log_rows: list[dict] = []
    log_path = _log_path_for("path_following_6dof_non_oscillation")
    try:
        while time.monotonic() < end_time and rclpy.ok():
            now = time.monotonic()
            if now >= next_publish:
                publisher.publish(path_msg)
                next_publish = now + max(0.01, publish_period_sec)

            rclpy.spin_once(node, timeout_sec=0.05)
            if now < sample_start:
                continue

            boat = last_state["boat"]
            ctrl = last_state["ctrl"]
            if boat is None:
                continue
            if abs(float(boat.u)) < min_speed:
                continue

            yaw_value = float(boat.r)
            steer_value = float(boat.delta)
            thrust_value = float(boat.thrust)
            yaw_values.append(yaw_value)
            steer_values.append(steer_value)
            steer_mag_values.append(abs(steer_value))

            yaw_sign = _effective_sign(yaw_value, r_sign_eps)
            if yaw_sign != 0:
                yaw_signs.append(yaw_sign)
            steer_sign = _effective_sign(steer_value, delta_sign_eps)
            if steer_sign != 0:
                steer_signs.append(steer_sign)
            # Steering-induced yaw moment proxy in planar dynamics: -T*sin(delta).
            turn_sign = _effective_sign(
                -thrust_value * math.sin(steer_value),
                delta_sign_eps,
            )
            if turn_sign != 0:
                turn_signs.append(turn_sign)
            if yaw_sign != 0 and turn_sign != 0:
                turn_yaw_pairs += 1
                if yaw_sign == turn_sign:
                    turn_yaw_agree += 1

            if ctrl is not None:
                statuses.append(int(ctrl.status))

            if LOG_ENABLED:
                log_rows.append(
                    {
                        "t_sec": round(now - start, 6),
                        "x": boat.x,
                        "y": boat.y,
                        "yaw": boat.yaw,
                        "u": boat.u,
                        "v": boat.v,
                        "r": boat.r,
                        "delta": boat.delta,
                        "thrust": boat.thrust,
                        "ref_x": getattr(ctrl, "ref_x", float("nan"))
                        if ctrl is not None
                        else float("nan"),
                        "ref_y": getattr(ctrl, "ref_y", float("nan"))
                        if ctrl is not None
                        else float("nan"),
                        "ref_yaw": getattr(ctrl, "ref_yaw", float("nan"))
                        if ctrl is not None
                        else float("nan"),
                        "ref_r": getattr(ctrl, "ref_r", float("nan"))
                        if ctrl is not None
                        else float("nan"),
                        "status": getattr(ctrl, "status", float("nan"))
                        if ctrl is not None
                        else float("nan"),
                    }
                )
    finally:
        _write_rows(log_path, log_rows)
        node.destroy_subscription(sub_boat)
        node.destroy_subscription(sub_ctrl)
        node.destroy_publisher(publisher)

    if not yaw_values:
        return None

    yaw_arr = np.asarray(yaw_values, dtype=float)
    steer_arr = np.asarray(steer_values, dtype=float)
    steer_mag_arr = np.asarray(steer_mag_values, dtype=float)
    yaw_increment_energy = (
        float(np.mean(np.square(np.diff(yaw_arr)))) if yaw_arr.size > 1 else float("inf")
    )
    steer_increment_energy = (
        float(np.mean(np.square(np.diff(steer_arr))))
        if steer_arr.size > 1
        else float("inf")
    )
    steer_mag_increment_energy = (
        float(np.mean(np.square(np.diff(steer_mag_arr))))
        if steer_mag_arr.size > 1
        else float("inf")
    )

    return {
        "samples": int(yaw_arr.size),
        "yaw_sign_samples": len(yaw_signs),
        "steer_sign_samples": len(steer_signs),
        "turn_sign_samples": len(turn_signs),
        "yaw_flip_rate": _flip_rate(yaw_signs),
        "steer_flip_rate": _flip_rate(steer_signs),
        "turn_flip_rate": _flip_rate(turn_signs),
        "yaw_sign_consistency": _dominant_sign_ratio(yaw_signs),
        "steer_sign_consistency": _dominant_sign_ratio(steer_signs),
        "turn_sign_consistency": _dominant_sign_ratio(turn_signs),
        "turn_yaw_agreement_ratio": (
            turn_yaw_agree / float(turn_yaw_pairs)
            if turn_yaw_pairs > 0
            else float("nan")
        ),
        "turn_yaw_pair_samples": int(turn_yaw_pairs),
        "yaw_variance": float(np.var(yaw_arr)),
        "steer_variance": float(np.var(steer_arr)),
        "steer_mag_variance": float(np.var(steer_mag_arr)),
        "yaw_increment_energy": yaw_increment_energy,
        "steer_increment_energy": steer_increment_energy,
        "steer_mag_increment_energy": steer_mag_increment_energy,
        "status_ok_ratio": (
            sum(1 for status in statuses if status == 0) / float(len(statuses))
            if statuses
            else float("nan")
        ),
    }


def _collect_circle_lap_metrics(
    node,
    circle_msg,
    *,
    center_x,
    center_y,
    radius,
    duration_sec,
    settle_sec=0.0,
    publish_period_sec=0.1,
    min_speed=0.05,
    target_progress_rad=None,
    max_mean_radial_err=None,
    early_stop_min_sec=12.0,
    early_stop_progress_frac=0.35,
    early_stop_radial_err_factor=1.8,
):
    last_state = {"boat": None}

    def boat_cb(msg):
        last_state["boat"] = msg

    sub_boat = node.create_subscription(BoatState, "/boat_state", boat_cb, 10)
    publisher = node.create_publisher(BsplinePath, "/test_path", 10)

    start = time.monotonic()
    end_time = start + duration_sec
    sample_start = start + max(0.0, settle_sec)
    next_publish = 0.0
    samples = []
    abort_reason = ""
    try:
        while time.monotonic() < end_time and rclpy.ok():
            now = time.monotonic()
            if now >= next_publish:
                publisher.publish(circle_msg)
                next_publish = now + max(0.01, publish_period_sec)
            rclpy.spin_once(node, timeout_sec=0.05)
            if now < sample_start:
                continue
            boat = last_state["boat"]
            if boat is None:
                continue
            if abs(float(boat.u)) < min_speed:
                continue
            samples.append((now - start, float(boat.x), float(boat.y)))

            # Fail fast when full-lap completion is clearly impossible.
            elapsed = now - sample_start
            if elapsed < max(0.0, early_stop_min_sec):
                continue
            if len(samples) < 20:
                continue
            if target_progress_rad is None or max_mean_radial_err is None:
                continue

            xs = np.asarray([row[1] for row in samples], dtype=float)
            ys = np.asarray([row[2] for row in samples], dtype=float)
            angles = np.unwrap(np.arctan2(ys - center_y, xs - center_x))
            progress_now = float(abs(angles[-1] - angles[0]))
            expected_now = float(
                target_progress_rad * min(1.0, max(0.0, elapsed) / max(1e-6, duration_sec))
            )
            if progress_now < early_stop_progress_frac * expected_now:
                abort_reason = (
                    f"too slow for full lap (progress={progress_now:.2f} rad after "
                    f"{elapsed:.1f}s, expected~{expected_now:.2f} rad)"
                )
                break

            radii_now = np.hypot(xs - center_x, ys - center_y)
            mean_radial_err_now = float(np.mean(np.abs(radii_now - radius)))
            if mean_radial_err_now > max_mean_radial_err * early_stop_radial_err_factor:
                threshold = max_mean_radial_err * early_stop_radial_err_factor
                abort_reason = (
                    f"off-track from circle (mean radial error={mean_radial_err_now:.2f} m "
                    f"exceeds early-stop threshold {threshold:.2f} m)"
                )
                break
    finally:
        node.destroy_subscription(sub_boat)
        node.destroy_publisher(publisher)

    if len(samples) < 2:
        return {
            "samples": len(samples),
            "progress_rad": 0.0,
            "direction_ratio": 0.0,
            "lap_closure_m": float("inf"),
            "lap_time_sec": float("inf"),
            "mean_radial_err": float("inf"),
            "p95_radial_err": float("inf"),
            "abort_reason": abort_reason,
        }

    ts = np.asarray([row[0] for row in samples], dtype=float)
    xs = np.asarray([row[1] for row in samples], dtype=float)
    ys = np.asarray([row[2] for row in samples], dtype=float)

    angles = np.unwrap(np.arctan2(ys - center_y, xs - center_x))
    d_angles = np.diff(angles)
    net_angle = float(angles[-1] - angles[0])
    progress_rad = abs(net_angle)

    radii = np.hypot(xs - center_x, ys - center_y)
    radial_err = np.abs(radii - radius)

    if abs(net_angle) < 1e-9 or d_angles.size == 0:
        direction_ratio = 0.0
    else:
        sign = 1.0 if net_angle > 0.0 else -1.0
        direction_ratio = float(np.mean((sign * d_angles) > 0.0))

    target_angle = angles[0] + (2.0 * math.pi if net_angle >= 0.0 else -2.0 * math.pi)
    lap_index = None
    for i, angle in enumerate(angles):
        if net_angle >= 0.0:
            if angle >= target_angle:
                lap_index = i
                break
        else:
            if angle <= target_angle:
                lap_index = i
                break

    if lap_index is None:
        lap_closure_m = float("inf")
        lap_time_sec = float("inf")
    else:
        lap_closure_m = float(math.hypot(xs[lap_index] - xs[0], ys[lap_index] - ys[0]))
        lap_time_sec = float(ts[lap_index] - ts[0])

    return {
        "samples": int(len(samples)),
        "progress_rad": float(progress_rad),
        "direction_ratio": float(direction_ratio),
        "lap_closure_m": lap_closure_m,
        "lap_time_sec": lap_time_sec,
        "mean_radial_err": float(np.mean(radial_err)),
        "p95_radial_err": float(np.percentile(radial_err, 95)),
        "abort_reason": abort_reason,
    }


def _wait_for_tracking_turn(
    node,
    timeout_sec=8.0,
    r_min=0.02,
    delta_min=0.02,
):
    last_state = {"boat": None, "ctrl": None, "cmd": None}

    def boat_cb(msg):
        last_state["boat"] = msg

    def ctrl_cb(msg):
        last_state["ctrl"] = msg

    def cmd_cb(msg):
        last_state["cmd"] = msg

    sub_boat = node.create_subscription(BoatState, "/boat_state", boat_cb, 10)
    sub_ctrl = node.create_subscription(
        ControllerState, "/controller_ns/controller_state", ctrl_cb, 10
    )
    sub_cmd = node.create_subscription(RotorCommand, "/cmd_rotor", cmd_cb, 10)
    end_time = time.monotonic() + timeout_sec
    try:
        while time.monotonic() < end_time and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            boat = last_state["boat"]
            ctrl = last_state["ctrl"]
            cmd = last_state["cmd"]
            if boat is None or ctrl is None or cmd is None:
                continue
            if abs(boat.r) <= r_min:
                continue
            if abs(boat.delta) <= delta_min:
                continue
            return boat, ctrl
    finally:
        node.destroy_subscription(sub_boat)
        node.destroy_subscription(sub_ctrl)
        node.destroy_subscription(sub_cmd)
    return None, None


def _collect_min_abs_r(node, duration_sec):
    received = {"min_abs_r": None, "ctrl": None, "cmd": None}
    start = time.monotonic()
    log_rows: list[dict] = []
    log_path = _log_path_for("path_following_6dof_straight_settle")

    def boat_cb(msg):
        value = abs(float(msg.r))
        current = received["min_abs_r"]
        received["min_abs_r"] = value if current is None else min(current, value)
        if LOG_ENABLED:
            now = time.monotonic()
            ctrl = received["ctrl"]
            cmd = received["cmd"]
            log_rows.append(
                {
                    "t_sec": round(now - start, 6),
                    "x": msg.x,
                    "y": msg.y,
                    "yaw": msg.yaw,
                    "r": msg.r,
                    "delta": msg.delta,
                    "thrust": msg.thrust,
                    "u": msg.u,
                    "v": msg.v,
                    "ref_x": getattr(ctrl, "ref_x", float("nan"))
                    if ctrl is not None
                    else float("nan"),
                    "ref_y": getattr(ctrl, "ref_y", float("nan"))
                    if ctrl is not None
                    else float("nan"),
                    "ref_yaw": getattr(ctrl, "ref_yaw", float("nan"))
                    if ctrl is not None
                    else float("nan"),
                    "ref_u": getattr(ctrl, "ref_u", float("nan"))
                    if ctrl is not None
                    else float("nan"),
                    "ref_r": getattr(ctrl, "ref_r", float("nan"))
                    if ctrl is not None
                    else float("nan"),
                    "status": getattr(ctrl, "status", float("nan"))
                    if ctrl is not None
                    else float("nan"),
                    "cmd_thrust": getattr(cmd, "thrust", float("nan"))
                    if cmd is not None
                    else float("nan"),
                    "cmd_delta": getattr(cmd, "delta", float("nan"))
                    if cmd is not None
                    else float("nan"),
                }
            )

    def ctrl_cb(msg):
        received["ctrl"] = msg

    def cmd_cb(msg):
        received["cmd"] = msg

    subscription = node.create_subscription(BoatState, "/boat_state", boat_cb, 10)
    sub_ctrl = node.create_subscription(
        ControllerState, "/controller_ns/controller_state", ctrl_cb, 10
    )
    sub_cmd = node.create_subscription(RotorCommand, "/cmd_rotor", cmd_cb, 10)
    end_time = time.monotonic() + duration_sec
    try:
        while time.monotonic() < end_time and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        _write_rows(log_path, log_rows)
        node.destroy_subscription(subscription)
        node.destroy_subscription(sub_ctrl)
        node.destroy_subscription(sub_cmd)
    return received["min_abs_r"]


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

    controller_node = launch_ros.actions.Node(
        package="sj_controller",
        executable="controller_node",
        name="controller_node",
        namespace="controller_ns",
        parameters=[
            {"config_path": config_path},
            {"path_topic": "/test_path"},
        ],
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
                controller_node,
                sim_node,
                launch_testing.actions.ReadyToTest(),
            ]
        ),
        {},
    )


class TestPathFollowing6DofLaunch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("path_following_6dof_test_listener")

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_01_path_following_response(self):
        straight_state = _wait_for_forward_speed_with_path(
            self.node,
            _straight_path(),
            timeout_sec=20.0,
            publish_period_sec=min(STRAIGHT_PUBLISH_SEC, 0.1),
        )
        self.assertIsNotNone(straight_state, "No forward motion on straight path")
        min_abs_r = _collect_min_abs_r(self.node, duration_sec=2.0)
        self.assertIsNotNone(min_abs_r, "No yaw samples collected on straight path")
        self.assertLess(
            min_abs_r,
            STRAIGHT_R_MAX,
            "Yaw rate too large on straight path after settling",
        )

    def test_02_circular_path_rotation_stability(self):
        circle_msg = _circular_path()
        # Keep publishing long enough for controller startup + subscription handoff.
        publish_sec = max(15.0, CIRCLE_SETTLE_SEC + 1.0)
        bag_proc, _ = _start_rosbag_record("path_following_6dof_rotation")
        try:
            _publish_path_for(self.node, circle_msg, duration_sec=publish_sec)
            stats = _collect_rotation_stats(
                self.node,
                CIRCLE_TEST_SEC,
                path_msg=circle_msg,
                settle_sec=CIRCLE_SETTLE_SEC,
                r_min=CIRCLE_R_MIN,
                delta_min=CIRCLE_DELTA_MIN,
            )
        finally:
            _stop_rosbag_record(bag_proc)
        self.assertGreater(
            stats["total"],
            10,
            "Not enough stabilized samples collected on circular path",
        )
        dominant = max(stats["positive"], stats["negative"]) / max(1, stats["total"])
        self.assertGreater(
            dominant,
            0.6,
            "Yaw rate sign is not consistently oriented on circular path",
        )
        delta_dominant = max(stats["delta_positive"], stats["delta_negative"]) / max(
            1, stats["total"]
        )
        self.assertGreater(
            delta_dominant,
            0.6,
            "Steering angle sign is not consistently oriented on circular path",
        )
        self.assertGreater(
            stats["steering_match_samples"],
            10,
            "Not enough thrust-aware steering/yaw samples on circular path",
        )
        self.assertGreater(
            stats["steering_matches"] / max(1, stats["steering_match_samples"]),
            0.6,
            "Yaw rate sign does not consistently match thrust-aware steering moment",
        )

    def test_03_circular_path_completes_full_lap(self):
        if not ENABLE_FULL_CIRCLE_TEST:
            self.skipTest("Set SJ_ENABLE_FULL_CIRCLE_TEST=1 to run full-circle lap test")
        radius = CIRCLE_LAP_RADIUS
        center_x = 0.0
        center_y = radius
        circle_msg = _circular_path(radius=radius, center_x=center_x, center_y=center_y)

        metrics = _collect_circle_lap_metrics(
            self.node,
            circle_msg,
            center_x=center_x,
            center_y=center_y,
            radius=radius,
            duration_sec=CIRCLE_LAP_TEST_SEC,
            settle_sec=CIRCLE_LAP_SETTLE_SEC,
            target_progress_rad=CIRCLE_LAP_MIN_PROGRESS_RAD,
            max_mean_radial_err=CIRCLE_LAP_MAX_MEAN_RADIAL_ERR,
        )
        if metrics["abort_reason"]:
            self.fail(f"Early stop: {metrics['abort_reason']}")
        self.assertGreater(metrics["samples"], 30, "Insufficient samples for lap metrics")
        self.assertGreater(
            metrics["progress_rad"],
            CIRCLE_LAP_MIN_PROGRESS_RAD,
            "Did not accumulate near-full-circle angular progress",
        )
        self.assertGreater(
            metrics["direction_ratio"],
            CIRCLE_LAP_MIN_DIRECTION_RATIO,
            "Direction around circle is inconsistent",
        )
        self.assertLess(
            metrics["lap_closure_m"],
            CIRCLE_LAP_MAX_CLOSURE_M,
            "Did not return near the lap start point",
        )
        self.assertLess(
            metrics["mean_radial_err"],
            CIRCLE_LAP_MAX_MEAN_RADIAL_ERR,
            "Mean radial error on circle is too large",
        )

    def test_04_long_horizon_non_oscillation_stats(self):
        if not ENABLE_LONG_HORIZON_TEST:
            self.skipTest("Set SJ_ENABLE_LONG_HORIZON_TEST=1 to run long-horizon MPC check")

        radius = LONG_HORIZON_RADIUS
        circle_msg = _circular_path(radius=radius, center_x=0.0, center_y=radius)
        bag_proc, _ = _start_rosbag_record("path_following_6dof_long_horizon")
        try:
            metrics = _collect_non_oscillation_metrics(
                self.node,
                path_msg=circle_msg,
                duration_sec=LONG_HORIZON_TEST_SEC,
                settle_sec=LONG_HORIZON_SETTLE_SEC,
                min_speed=LONG_HORIZON_MIN_SPEED,
                r_sign_eps=LONG_HORIZON_R_SIGN_EPS,
                delta_sign_eps=LONG_HORIZON_DELTA_SIGN_EPS,
            )
        finally:
            _stop_rosbag_record(bag_proc)
        self.assertIsNotNone(
            metrics,
            "No stabilized samples collected for long-horizon non-oscillation test",
        )
        self.assertGreaterEqual(
            metrics["samples"],
            LONG_HORIZON_MIN_SAMPLES,
            (
                f"Insufficient steady-state samples: {metrics['samples']} < "
                f"{LONG_HORIZON_MIN_SAMPLES}"
            ),
        )
        self.assertGreaterEqual(
            metrics["yaw_sign_samples"],
            LONG_HORIZON_MIN_SIGN_SAMPLES,
            (
                f"Insufficient yaw-rate sign samples: {metrics['yaw_sign_samples']} < "
                f"{LONG_HORIZON_MIN_SIGN_SAMPLES}"
            ),
        )
        self.assertGreaterEqual(
            metrics["steer_sign_samples"],
            LONG_HORIZON_MIN_SIGN_SAMPLES,
            (
                f"Insufficient steering sign samples: {metrics['steer_sign_samples']} < "
                f"{LONG_HORIZON_MIN_SIGN_SAMPLES}"
            ),
        )
        self.assertLessEqual(
            metrics["yaw_flip_rate"],
            LONG_HORIZON_MAX_YAW_FLIP_RATE,
            (
                f"Yaw-rate sign flip rate too high: {metrics['yaw_flip_rate']:.3f} > "
                f"{LONG_HORIZON_MAX_YAW_FLIP_RATE:.3f}"
            ),
        )
        self.assertLessEqual(
            metrics["steer_flip_rate"],
            LONG_HORIZON_MAX_STEER_FLIP_RATE,
            (
                f"Steering sign flip rate too high: {metrics['steer_flip_rate']:.3f} > "
                f"{LONG_HORIZON_MAX_STEER_FLIP_RATE:.3f}"
            ),
        )
        self.assertGreaterEqual(
            metrics["yaw_sign_consistency"],
            LONG_HORIZON_MIN_YAW_SIGN_CONSISTENCY,
            (
                f"Yaw-rate sign consistency too low: {metrics['yaw_sign_consistency']:.3f} < "
                f"{LONG_HORIZON_MIN_YAW_SIGN_CONSISTENCY:.3f}"
            ),
        )
        self.assertGreaterEqual(
            metrics["turn_yaw_pair_samples"],
            LONG_HORIZON_MIN_SIGN_SAMPLES,
            (
                f"Insufficient thrust-aware steering/yaw samples: "
                f"{metrics['turn_yaw_pair_samples']} < {LONG_HORIZON_MIN_SIGN_SAMPLES}"
            ),
        )
        self.assertGreaterEqual(
            metrics["turn_yaw_agreement_ratio"],
            LONG_HORIZON_MIN_STEER_SIGN_CONSISTENCY,
            (
                f"Thrust-aware steering/yaw sign agreement too low: "
                f"{metrics['turn_yaw_agreement_ratio']:.3f} < "
                f"{LONG_HORIZON_MIN_STEER_SIGN_CONSISTENCY:.3f}"
            ),
        )
        self.assertLessEqual(
            metrics["yaw_variance"],
            LONG_HORIZON_MAX_YAW_VARIANCE,
            (
                f"Yaw-rate variance too high: {metrics['yaw_variance']:.5f} > "
                f"{LONG_HORIZON_MAX_YAW_VARIANCE:.5f}"
            ),
        )
        self.assertLessEqual(
            metrics["steer_mag_variance"],
            LONG_HORIZON_MAX_STEER_VARIANCE,
            (
                f"Steering-magnitude variance too high: {metrics['steer_mag_variance']:.5f} > "
                f"{LONG_HORIZON_MAX_STEER_VARIANCE:.5f}"
            ),
        )
        self.assertLessEqual(
            metrics["yaw_increment_energy"],
            LONG_HORIZON_MAX_YAW_INCREMENT_ENERGY,
            (
                f"Yaw-rate oscillation energy too high: "
                f"{metrics['yaw_increment_energy']:.6f} > "
                f"{LONG_HORIZON_MAX_YAW_INCREMENT_ENERGY:.6f}"
            ),
        )
        self.assertLessEqual(
            metrics["steer_mag_increment_energy"],
            LONG_HORIZON_MAX_STEER_INCREMENT_ENERGY,
            (
                f"Steering-magnitude oscillation energy too high: "
                f"{metrics['steer_mag_increment_energy']:.6f} > "
                f"{LONG_HORIZON_MAX_STEER_INCREMENT_ENERGY:.6f}"
            ),
        )
