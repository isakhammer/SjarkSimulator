#!/usr/bin/env python3
"""Compute early-vs-late tracking degradation metrics from a ROS2 bag."""

from __future__ import annotations

import argparse
import json
import math
from collections import deque

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from sj_msg.msg import BoatState, ControllerState


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("bag_path", help="Path to rosbag directory")
    parser.add_argument(
        "--ma-window-sec",
        type=float,
        default=5.0,
        help="Moving-average window for CTE in seconds (default: 5.0)",
    )
    parser.add_argument(
        "--early-start-sec",
        type=float,
        default=5.0,
        help="Early-window start in seconds from run start (default: 5.0)",
    )
    parser.add_argument(
        "--early-end-sec",
        type=float,
        default=15.0,
        help="Early-window end in seconds from run start (default: 15.0)",
    )
    parser.add_argument(
        "--late-sec",
        type=float,
        default=10.0,
        help="Late-window duration from end of run in seconds (default: 10.0)",
    )
    parser.add_argument(
        "--cte-target",
        type=float,
        default=1.0,
        help="Target threshold for moving-average CTE (default: 1.0)",
    )
    parser.add_argument(
        "--report-json",
        default="",
        help="Optional output path for a JSON report",
    )
    return parser.parse_args()


def mean(values: list[float]) -> float:
    return sum(values) / len(values) if values else float("nan")


def ratio(n: float, d: float) -> float:
    if not math.isfinite(n) or not math.isfinite(d) or abs(d) < 1e-9:
        return float("nan")
    return n / d


def build_rows(bag_path: str) -> list[dict[str, float]]:
    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=bag_path, storage_id="sqlite3"),
        ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr",
        ),
    )

    boats: list[tuple[float, float, float, float]] = []
    ctrls: list[tuple[float, float, float, float]] = []
    while reader.has_next():
        topic, data, stamp_ns = reader.read_next()
        t = float(stamp_ns) * 1e-9
        if topic == "/boat_state":
            msg = deserialize_message(data, BoatState)
            boats.append((t, float(msg.x), float(msg.y), float(msg.u)))
        elif topic == "/controller_ns/controller_state":
            msg = deserialize_message(data, ControllerState)
            ctrls.append((t, float(msg.ref_x), float(msg.ref_y), float(msg.ref_u)))

    boats.sort(key=lambda row: row[0])
    ctrls.sort(key=lambda row: row[0])
    if not boats or not ctrls:
        return []

    ctrl_idx = 0
    rows: list[dict[str, float]] = []
    t0 = boats[0][0]
    for t, x, y, u in boats:
        while ctrl_idx + 1 < len(ctrls) and ctrls[ctrl_idx + 1][0] <= t:
            ctrl_idx += 1
        ctrl_t, ref_x, ref_y, ref_u = ctrls[ctrl_idx]
        if ctrl_t > t:
            continue
        cte = math.hypot(x - ref_x, y - ref_y)
        rows.append(
            {
                "t": t,
                "tr": t - t0,
                "cte": cte,
                "u": u,
                "ref_u": ref_u,
            }
        )
    return rows


def with_moving_average(rows: list[dict[str, float]], window_sec: float) -> None:
    q: deque[tuple[float, float]] = deque()
    running = 0.0
    window = max(1e-3, float(window_sec))
    for row in rows:
        t = row["t"]
        cte = row["cte"]
        q.append((t, cte))
        running += cte
        while q and (t - q[0][0]) > window:
            _, old = q.popleft()
            running -= old
        row["ma_cte"] = running / len(q)


def summarize(args: argparse.Namespace, rows: list[dict[str, float]]) -> dict[str, float]:
    if not rows:
        return {
            "sample_count": 0,
        }

    with_moving_average(rows, args.ma_window_sec)
    tr_max = rows[-1]["tr"]
    late_start = max(0.0, tr_max - max(0.0, args.late_sec))

    early = [
        r
        for r in rows
        if args.early_start_sec <= r["tr"] <= args.early_end_sec
    ]
    late = [r for r in rows if r["tr"] >= late_start]

    ma_all = [r["ma_cte"] for r in rows]
    ma_early = [r["ma_cte"] for r in early]
    ma_late = [r["ma_cte"] for r in late]

    out: dict[str, float] = {
        "sample_count": float(len(rows)),
        "duration_sec": tr_max,
        "late_start_sec": late_start,
        "ma_window_sec": float(args.ma_window_sec),
        "cte_target": float(args.cte_target),
        "ma_mean_global": mean(ma_all),
        "ma_mean_early": mean(ma_early),
        "ma_mean_late": mean(ma_late),
        "ma_late_minus_early": mean(ma_late) - mean(ma_early),
        "ma_late_over_early": ratio(mean(ma_late), mean(ma_early)),
        "ma_under_target_ratio_global": sum(v <= args.cte_target for v in ma_all)
        / len(ma_all),
        "ma_under_target_ratio_late": (
            sum(v <= args.cte_target for v in ma_late) / len(ma_late)
            if ma_late
            else float("nan")
        ),
        "u_mean_early": mean([r["u"] for r in early]),
        "u_mean_late": mean([r["u"] for r in late]),
        "ref_u_mean_early": mean([r["ref_u"] for r in early]),
        "ref_u_mean_late": mean([r["ref_u"] for r in late]),
    }
    out["u_ref_ratio_early"] = ratio(out["u_mean_early"], out["ref_u_mean_early"])
    out["u_ref_ratio_late"] = ratio(out["u_mean_late"], out["ref_u_mean_late"])
    out["u_ref_ratio_late_minus_early"] = (
        out["u_ref_ratio_late"] - out["u_ref_ratio_early"]
        if math.isfinite(out["u_ref_ratio_late"])
        and math.isfinite(out["u_ref_ratio_early"])
        else float("nan")
    )
    return out


def main() -> int:
    args = parse_args()
    rows = build_rows(args.bag_path)
    result = summarize(args, rows)

    if args.report_json:
        with open(args.report_json, "w", encoding="utf-8") as fp:
            json.dump(result, fp, indent=2, sort_keys=True)

    ordered_keys = [
        "sample_count",
        "duration_sec",
        "late_start_sec",
        "ma_mean_global",
        "ma_mean_early",
        "ma_mean_late",
        "ma_late_minus_early",
        "ma_late_over_early",
        "ma_under_target_ratio_global",
        "ma_under_target_ratio_late",
        "u_mean_early",
        "u_mean_late",
        "ref_u_mean_early",
        "ref_u_mean_late",
        "u_ref_ratio_early",
        "u_ref_ratio_late",
        "u_ref_ratio_late_minus_early",
    ]
    parts: list[str] = []
    for key in ordered_keys:
        val = result.get(key, float("nan"))
        if isinstance(val, float):
            if math.isnan(val):
                parts.append(f"{key}=nan")
            else:
                parts.append(f"{key}={val:.4f}")
        else:
            parts.append(f"{key}={val}")
    print(" ".join(parts))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
