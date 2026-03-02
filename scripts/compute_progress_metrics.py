#!/usr/bin/env python3
"""Compute surge-speed progression metrics from a tracking report JSON."""

from __future__ import annotations

import argparse
import json

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from sj_msg.msg import BoatState, ControllerState


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("report_json", help="Path to tracking report json")
    parser.add_argument(
        "--post-sec",
        type=float,
        default=15.0,
        help="Window start for post metrics (default: 15s)",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    report = json.load(open(args.report_json, "r", encoding="utf-8"))
    bag = str(report["bag_path"])

    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=bag, storage_id="sqlite3"),
        ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr",
        ),
    )

    boats: list[tuple[float, float]] = []
    ctrls: list[tuple[float, float]] = []
    while reader.has_next():
        topic, data, stamp_ns = reader.read_next()
        t = float(stamp_ns) * 1e-9
        if topic == "/boat_state":
            msg = deserialize_message(data, BoatState)
            boats.append((t, float(msg.u)))
        elif topic == "/controller_ns/controller_state":
            msg = deserialize_message(data, ControllerState)
            ctrls.append((t, float(msg.ref_u)))

    boats.sort(key=lambda row: row[0])
    ctrls.sort(key=lambda row: row[0])
    if not boats or not ctrls:
        print("u_mean=nan u_post_mean=nan ref_u_mean=nan ref_u_post_mean=nan ratio_post=nan")
        return 0

    t0 = min(boats[0][0], ctrls[0][0])
    ctrl_idx = 0
    u_vals: list[float] = []
    u_post_vals: list[float] = []
    ref_vals: list[float] = []
    ref_post_vals: list[float] = []

    for t, u in boats:
        while ctrl_idx + 1 < len(ctrls) and ctrls[ctrl_idx + 1][0] <= t:
            ctrl_idx += 1
        ctrl_t, ref_u = ctrls[ctrl_idx]
        if ctrl_t > t:
            continue
        u_vals.append(u)
        ref_vals.append(ref_u)
        if (t - t0) >= args.post_sec:
            u_post_vals.append(u)
            ref_post_vals.append(ref_u)

    def mean(values: list[float]) -> float:
        return sum(values) / len(values) if values else float("nan")

    u_mean = mean(u_vals)
    u_post = mean(u_post_vals)
    ref_mean = mean(ref_vals)
    ref_post = mean(ref_post_vals)
    ratio_post = u_post / ref_post if ref_post_vals and ref_post != 0.0 else float("nan")

    print(
        " ".join(
            [
                f"u_mean={u_mean:.4f}",
                f"u_post_mean={u_post:.4f}",
                f"ref_u_mean={ref_mean:.4f}",
                f"ref_u_post_mean={ref_post:.4f}",
                f"ratio_post={ratio_post:.4f}",
            ]
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
