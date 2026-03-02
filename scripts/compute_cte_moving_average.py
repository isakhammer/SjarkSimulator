#!/usr/bin/env python3
"""Compute moving-average CTE metrics from a ROS2 bag."""

from __future__ import annotations

import argparse
import math
from collections import deque

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from sj_msg.msg import BoatState, ControllerState


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("bag_path", help="Path to rosbag directory")
    parser.add_argument(
        "--window-sec",
        type=float,
        default=5.0,
        help="Moving-average window in seconds (default: 5.0)",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=args.bag_path, storage_id="sqlite3"),
        ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr",
        ),
    )

    boats: list[tuple[float, float, float]] = []
    ctrls: list[tuple[float, float, float]] = []

    while reader.has_next():
        topic, data, stamp_ns = reader.read_next()
        t = float(stamp_ns) * 1e-9
        if topic == "/boat_state":
            msg = deserialize_message(data, BoatState)
            boats.append((t, float(msg.x), float(msg.y)))
        elif topic == "/controller_ns/controller_state":
            msg = deserialize_message(data, ControllerState)
            ctrls.append((t, float(msg.ref_x), float(msg.ref_y)))

    boats.sort(key=lambda row: row[0])
    ctrls.sort(key=lambda row: row[0])
    if not boats or not ctrls:
        print("ma_mean=nan ma_p95=nan ma_max=nan sample_count=0")
        return 0

    ctrl_idx = 0
    cte_series: list[tuple[float, float]] = []
    for t, x, y in boats:
        while ctrl_idx + 1 < len(ctrls) and ctrls[ctrl_idx + 1][0] <= t:
            ctrl_idx += 1
        ctrl_t, ref_x, ref_y = ctrls[ctrl_idx]
        if ctrl_t > t:
            continue
        cte = math.hypot(x - ref_x, y - ref_y)
        cte_series.append((t, cte))

    if not cte_series:
        print("ma_mean=nan ma_p95=nan ma_max=nan sample_count=0")
        return 0

    window = max(1e-3, float(args.window_sec))
    q: deque[tuple[float, float]] = deque()
    running_sum = 0.0
    ma_values: list[float] = []
    for t, cte in cte_series:
        q.append((t, cte))
        running_sum += cte
        while q and (t - q[0][0]) > window:
            _, old = q.popleft()
            running_sum -= old
        ma_values.append(running_sum / len(q))

    ma_sorted = sorted(ma_values)
    p95_idx = int(0.95 * (len(ma_sorted) - 1))
    ma_mean = sum(ma_values) / len(ma_values)
    ma_p95 = ma_sorted[p95_idx]
    ma_max = ma_sorted[-1]
    print(
        " ".join(
            [
                f"ma_mean={ma_mean:.4f}",
                f"ma_p95={ma_p95:.4f}",
                f"ma_max={ma_max:.4f}",
                f"sample_count={len(ma_values)}",
            ]
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
