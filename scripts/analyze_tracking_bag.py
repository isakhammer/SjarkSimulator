#!/usr/bin/env python3
"""Analyze tracking drift from a ROS2 bag."""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from dataclasses import dataclass
from typing import Any

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from sj_msg.msg import BoatState, ControllerState, RotorCommand


BOAT_TOPIC = "/boat_state"
CTRL_TOPIC = "/controller_ns/controller_state"
CMD_TOPIC = "/cmd_rotor"


@dataclass(frozen=True)
class BoatSample:
    t_sec: float
    x: float
    y: float
    thrust: float


@dataclass(frozen=True)
class ControllerSample:
    t_sec: float
    ref_x: float
    ref_y: float
    cmd_thrust: float
    status: int


@dataclass(frozen=True)
class RotorSample:
    t_sec: float
    thrust: float


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Analyze tracking drift and command/application mismatch from a ROS2 bag."
    )
    parser.add_argument("bag_path", help="Path to ROS2 bag directory.")
    parser.add_argument(
        "--storage-id",
        default="sqlite3",
        help="Bag storage plugin id (default: sqlite3).",
    )
    parser.add_argument(
        "--post-window-sec",
        type=float,
        default=15.0,
        help="Time offset for post-window cross-track metrics (default: 15.0).",
    )
    parser.add_argument(
        "--max-cte-mean",
        type=float,
        default=2.0,
        help="Fail if overall mean CTE exceeds this (default: 2.0 m).",
    )
    parser.add_argument(
        "--max-cte-max",
        type=float,
        default=7.5,
        help="Fail if overall max CTE exceeds this (default: 7.5 m).",
    )
    parser.add_argument(
        "--max-cte-mean-post",
        type=float,
        default=1.5,
        help="Fail if post-window mean CTE exceeds this (default: 1.5 m).",
    )
    parser.add_argument(
        "--max-cte-max-post",
        type=float,
        default=5.0,
        help="Fail if post-window max CTE exceeds this (default: 5.0 m).",
    )
    parser.add_argument(
        "--min-solver-ok-ratio",
        type=float,
        default=0.95,
        help="Fail if solver status==0 ratio drops below this (default: 0.95).",
    )
    parser.add_argument(
        "--max-thrust-mismatch-mean",
        type=float,
        default=8.0,
        help="Fail if mean |cmd_thrust - boat.thrust| exceeds this (default: 8.0 N).",
    )
    parser.add_argument(
        "--max-thrust-mismatch-max",
        type=float,
        default=20.0,
        help="Fail if max |cmd_thrust - boat.thrust| exceeds this (default: 20.0 N).",
    )
    parser.add_argument(
        "--report-json",
        default="",
        help="Optional path to write a JSON report.",
    )
    parser.add_argument(
        "--fail-on-missing-post-window",
        action="store_true",
        help="Treat missing post-window samples as failure.",
    )
    parser.add_argument(
        "--assert",
        dest="assert_mode",
        action="store_true",
        help="Return nonzero on threshold failure.",
    )
    return parser.parse_args()


def _topic_types(reader: SequentialReader) -> dict[str, str]:
    return {entry.name: entry.type for entry in reader.get_all_topics_and_types()}


def _scalar_stats(values: list[float]) -> dict[str, Any]:
    if not values:
        return {"count": 0, "mean": None, "max": None, "rms": None}
    count = len(values)
    sq_sum = sum(v * v for v in values)
    return {
        "count": count,
        "mean": float(sum(values) / count),
        "max": float(max(values)),
        "rms": float(math.sqrt(sq_sum / count)),
    }


def _load_samples(
    bag_path: str, storage_id: str
) -> tuple[list[BoatSample], list[ControllerSample], list[RotorSample], bool]:
    if not os.path.isdir(bag_path):
        raise ValueError(f"Bag path does not exist or is not a directory: {bag_path}")

    reader = SequentialReader()
    storage_options = StorageOptions(uri=bag_path, storage_id=storage_id)
    converter_options = ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr",
    )
    reader.open(storage_options, converter_options)

    types = _topic_types(reader)
    missing_required = [topic for topic in (BOAT_TOPIC, CTRL_TOPIC) if topic not in types]
    if missing_required:
        raise ValueError(
            f"Bag missing required topic(s): {', '.join(missing_required)}"
        )
    cmd_available = CMD_TOPIC in types

    topic_to_type: dict[str, Any] = {
        BOAT_TOPIC: BoatState,
        CTRL_TOPIC: ControllerState,
    }
    if cmd_available:
        topic_to_type[CMD_TOPIC] = RotorCommand

    boats: list[BoatSample] = []
    ctrls: list[ControllerSample] = []
    cmds: list[RotorSample] = []

    while reader.has_next():
        topic, data, stamp_ns = reader.read_next()
        msg_type = topic_to_type.get(topic)
        if msg_type is None:
            continue

        stamp_sec = float(stamp_ns) * 1e-9
        msg = deserialize_message(data, msg_type)
        if topic == BOAT_TOPIC:
            boats.append(
                BoatSample(
                    t_sec=stamp_sec,
                    x=float(msg.x),
                    y=float(msg.y),
                    thrust=float(msg.thrust),
                )
            )
        elif topic == CTRL_TOPIC:
            ctrls.append(
                ControllerSample(
                    t_sec=stamp_sec,
                    ref_x=float(msg.ref_x),
                    ref_y=float(msg.ref_y),
                    cmd_thrust=float(msg.cmd_thrust),
                    status=int(msg.status),
                )
            )
        elif topic == CMD_TOPIC:
            cmds.append(RotorSample(t_sec=stamp_sec, thrust=float(msg.thrust)))

    if not boats:
        raise ValueError(f"No messages found on required topic {BOAT_TOPIC}")
    if not ctrls:
        raise ValueError(f"No messages found on required topic {CTRL_TOPIC}")

    boats.sort(key=lambda s: s.t_sec)
    ctrls.sort(key=lambda s: s.t_sec)
    cmds.sort(key=lambda s: s.t_sec)
    return boats, ctrls, cmds, cmd_available


def _compute_report(
    boats: list[BoatSample],
    ctrls: list[ControllerSample],
    cmds: list[RotorSample],
    cmd_available: bool,
    post_window_sec: float,
) -> dict[str, Any]:
    aligned_errors: list[float] = []
    post_errors: list[float] = []
    thrust_mismatch: list[float] = []
    align_dt_sec: list[float] = []

    t0 = min(boats[0].t_sec, ctrls[0].t_sec)
    ctrl_idx = 0
    for boat in boats:
        while ctrl_idx + 1 < len(ctrls) and ctrls[ctrl_idx + 1].t_sec <= boat.t_sec:
            ctrl_idx += 1
        ctrl = ctrls[ctrl_idx]
        if ctrl.t_sec > boat.t_sec:
            continue

        cte = math.hypot(boat.x - ctrl.ref_x, boat.y - ctrl.ref_y)
        aligned_errors.append(cte)
        thrust_mismatch.append(abs(ctrl.cmd_thrust - boat.thrust))
        align_dt = abs(boat.t_sec - ctrl.t_sec)
        align_dt_sec.append(align_dt)

        if (boat.t_sec - t0) >= post_window_sec:
            post_errors.append(cte)

    solver_ok_count = sum(1 for sample in ctrls if sample.status == 0)
    solver_ok_ratio = float(solver_ok_count / len(ctrls))

    cmd_diag: dict[str, Any] = {"available": cmd_available}
    if cmd_available and cmds:
        cmd_vs_boat: list[float] = []
        cmd_vs_ctrl_cmd: list[float] = []
        cmd_idx_for_boat = 0
        for boat in boats:
            while (
                cmd_idx_for_boat + 1 < len(cmds)
                and cmds[cmd_idx_for_boat + 1].t_sec <= boat.t_sec
            ):
                cmd_idx_for_boat += 1
            cmd_sample = cmds[cmd_idx_for_boat]
            if cmd_sample.t_sec > boat.t_sec:
                continue
            cmd_vs_boat.append(abs(cmd_sample.thrust - boat.thrust))

        cmd_idx_for_ctrl = 0
        for ctrl in ctrls:
            while (
                cmd_idx_for_ctrl + 1 < len(cmds)
                and cmds[cmd_idx_for_ctrl + 1].t_sec <= ctrl.t_sec
            ):
                cmd_idx_for_ctrl += 1
            cmd_sample = cmds[cmd_idx_for_ctrl]
            if cmd_sample.t_sec > ctrl.t_sec:
                continue
            cmd_vs_ctrl_cmd.append(abs(cmd_sample.thrust - ctrl.cmd_thrust))

        cmd_diag.update(
            {
                "samples": len(cmds),
                "cmd_vs_boat_thrust_abs": _scalar_stats(cmd_vs_boat),
                "cmd_vs_controller_cmd_abs": _scalar_stats(cmd_vs_ctrl_cmd),
            }
        )
    elif cmd_available:
        cmd_diag.update({"samples": 0, "warning": "Topic exists but has no messages."})
    else:
        cmd_diag["warning"] = "Optional diagnostics topic not present."

    return {
        "sample_count": len(aligned_errors),
        "topic_sample_counts": {
            BOAT_TOPIC: len(boats),
            CTRL_TOPIC: len(ctrls),
            CMD_TOPIC: len(cmds),
        },
        "cte_abs": _scalar_stats(aligned_errors),
        "cte_abs_post_window": _scalar_stats(post_errors),
        "solver_status_ok_ratio": solver_ok_ratio,
        "thrust_mismatch_abs_cmd_vs_boat": _scalar_stats(thrust_mismatch),
        "boat_to_controller_align_dt_sec": _scalar_stats(align_dt_sec),
        "cmd_rotor_diagnostics": cmd_diag,
    }


def _evaluate_thresholds(metrics: dict[str, Any], args: argparse.Namespace) -> list[str]:
    failures: list[str] = []

    cte_mean = metrics["cte_abs"]["mean"]
    cte_max = metrics["cte_abs"]["max"]
    cte_post_mean = metrics["cte_abs_post_window"]["mean"]
    cte_post_max = metrics["cte_abs_post_window"]["max"]
    solver_ok_ratio = metrics["solver_status_ok_ratio"]
    mismatch_mean = metrics["thrust_mismatch_abs_cmd_vs_boat"]["mean"]
    mismatch_max = metrics["thrust_mismatch_abs_cmd_vs_boat"]["max"]

    if cte_mean is None or cte_max is None:
        failures.append("No aligned cross-track samples available.")
    else:
        if cte_mean > args.max_cte_mean:
            failures.append(
                f"cte_mean={cte_mean:.3f} > max_cte_mean={args.max_cte_mean:.3f}"
            )
        if cte_max > args.max_cte_max:
            failures.append(f"cte_max={cte_max:.3f} > max_cte_max={args.max_cte_max:.3f}")

    if cte_post_mean is None or cte_post_max is None:
        if args.fail_on_missing_post_window:
            failures.append(
                f"No post-window CTE samples available after {args.post_window_sec:.3f}s."
            )
    else:
        if cte_post_mean > args.max_cte_mean_post:
            failures.append(
                "cte_post_mean="
                f"{cte_post_mean:.3f} > max_cte_mean_post={args.max_cte_mean_post:.3f}"
            )
        if cte_post_max > args.max_cte_max_post:
            failures.append(
                f"cte_post_max={cte_post_max:.3f} > max_cte_max_post={args.max_cte_max_post:.3f}"
            )

    if solver_ok_ratio < args.min_solver_ok_ratio:
        failures.append(
            "solver_ok_ratio="
            f"{solver_ok_ratio:.3f} < min_solver_ok_ratio={args.min_solver_ok_ratio:.3f}"
        )

    if mismatch_mean is None or mismatch_max is None:
        failures.append("No thrust mismatch samples available.")
    else:
        if mismatch_mean > args.max_thrust_mismatch_mean:
            failures.append(
                "thrust_mismatch_mean="
                f"{mismatch_mean:.3f} > max_thrust_mismatch_mean={args.max_thrust_mismatch_mean:.3f}"
            )
        if mismatch_max > args.max_thrust_mismatch_max:
            failures.append(
                "thrust_mismatch_max="
                f"{mismatch_max:.3f} > max_thrust_mismatch_max={args.max_thrust_mismatch_max:.3f}"
            )

    return failures


def _print_summary(report: dict[str, Any], post_window_sec: float, failures: list[str]) -> None:
    metrics = report["metrics"]
    cte = metrics["cte_abs"]
    cte_post = metrics["cte_abs_post_window"]
    mismatch = metrics["thrust_mismatch_abs_cmd_vs_boat"]
    cmd_diag = metrics["cmd_rotor_diagnostics"]

    print("Tracking Bag Analysis")
    print(f"Bag: {report['bag_path']}")
    print(f"Sample count (aligned boat->controller): {metrics['sample_count']}")
    print(
        "Topic sample counts: "
        f"{BOAT_TOPIC}={metrics['topic_sample_counts'][BOAT_TOPIC]}, "
        f"{CTRL_TOPIC}={metrics['topic_sample_counts'][CTRL_TOPIC]}, "
        f"{CMD_TOPIC}={metrics['topic_sample_counts'][CMD_TOPIC]}"
    )
    print(f"Cross-track error mean/max [m]: {cte['mean']:.4f} / {cte['max']:.4f}")
    if cte_post["count"] > 0:
        print(
            f"Post-{post_window_sec:.1f}s cross-track mean/max [m]: "
            f"{cte_post['mean']:.4f} / {cte_post['max']:.4f}"
        )
    else:
        print(f"Post-{post_window_sec:.1f}s cross-track mean/max [m]: n/a (no samples)")
    print(f"Solver status==0 ratio: {metrics['solver_status_ok_ratio']:.4f}")
    print(
        "Cmd-vs-applied thrust |cmd_thrust-boat.thrust| mean/max [N]: "
        f"{mismatch['mean']:.4f} / {mismatch['max']:.4f}"
    )

    if cmd_diag["available"]:
        if cmd_diag.get("samples", 0) > 0:
            vs_boat = cmd_diag["cmd_vs_boat_thrust_abs"]
            vs_ctrl = cmd_diag["cmd_vs_controller_cmd_abs"]
            print(
                "Optional /cmd_rotor diagnostics (|cmd_rotor.thrust - boat.thrust| mean/max [N]): "
                f"{vs_boat['mean']:.4f} / {vs_boat['max']:.4f}"
            )
            print(
                "Optional /cmd_rotor diagnostics (|cmd_rotor.thrust - controller.cmd_thrust| mean/max [N]): "
                f"{vs_ctrl['mean']:.4f} / {vs_ctrl['max']:.4f}"
            )
        else:
            print("Optional /cmd_rotor diagnostics: topic present but no messages.")
    else:
        print("Optional /cmd_rotor diagnostics: topic not present.")

    if failures:
        print("Threshold check: FAIL")
        for failure in failures:
            print(f"  - {failure}")
    else:
        print("Threshold check: PASS")


def main() -> int:
    args = _parse_args()
    try:
        boats, ctrls, cmds, cmd_available = _load_samples(args.bag_path, args.storage_id)
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2

    metrics = _compute_report(
        boats=boats,
        ctrls=ctrls,
        cmds=cmds,
        cmd_available=cmd_available,
        post_window_sec=float(args.post_window_sec),
    )
    failures = _evaluate_thresholds(metrics, args)

    report = {
        "bag_path": os.path.abspath(args.bag_path),
        "thresholds": {
            "max_cte_mean": args.max_cte_mean,
            "max_cte_max": args.max_cte_max,
            "max_cte_mean_post": args.max_cte_mean_post,
            "max_cte_max_post": args.max_cte_max_post,
            "post_window_sec": args.post_window_sec,
            "fail_on_missing_post_window": bool(args.fail_on_missing_post_window),
            "min_solver_ok_ratio": args.min_solver_ok_ratio,
            "max_thrust_mismatch_mean": args.max_thrust_mismatch_mean,
            "max_thrust_mismatch_max": args.max_thrust_mismatch_max,
        },
        "metrics": metrics,
        "assert_mode": bool(args.assert_mode),
        "passed": len(failures) == 0,
        "failures": failures,
    }

    _print_summary(report, post_window_sec=float(args.post_window_sec), failures=failures)

    if args.report_json:
        report_dir = os.path.dirname(os.path.abspath(args.report_json))
        if report_dir:
            os.makedirs(report_dir, exist_ok=True)
        with open(args.report_json, "w", encoding="utf-8") as handle:
            json.dump(report, handle, indent=2, sort_keys=True)
        print(f"JSON report written: {args.report_json}")

    if args.assert_mode and failures:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
