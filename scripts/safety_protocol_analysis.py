#!/usr/bin/env python3
"""
Baseline-vs-candidate safety analysis for controller+sim runtime protocols.

This script compares:
1) Baseline protocol: one 30s left circle.
2) Candidate protocol: 10s right turn + 10s straight + 10s left turn.

It evaluates detection power against known regression cases and reports:
- solver/command safety metrics
- path-following quality metrics
- turn-direction and steering/yaw consistency
- recovery settle-time after aggressive steering
- run-to-run variability and flaky failure rates
"""

from __future__ import annotations

import argparse
import copy
import json
import math
import os
import random
import shutil
import statistics
import sys
import tempfile
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable, Dict, List

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from sj_controller.simple_mpc import MpcController, build_reference_trajectory
from sj_sim.Boat3DOF import Boat3DOF
from sj_utils.bspline import BSplinePath, ProjectionTracker, samples_from_density
from sj_utils.ros_params import load_ros_params


def wrap_to_pi(angle: float) -> float:
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def clamp_command(
    u_cmd: np.ndarray,
    status: int,
    thrust_min: float,
    thrust_max: float,
    delta_min: float,
    delta_max: float,
) -> tuple[float, float]:
    if int(status) != 0 or not np.all(np.isfinite(u_cmd)):
        return 0.0, 0.0
    thrust = float(max(thrust_min, min(thrust_max, float(u_cmd[0]))))
    delta = float(max(delta_min, min(delta_max, float(u_cmd[1]))))
    return thrust, delta


def build_circle_path(radius: float, clockwise: bool) -> BSplinePath:
    center_x = 0.0
    center_y = radius
    angles = [-0.5 * math.pi, 0.0, 0.5 * math.pi, math.pi, 1.5 * math.pi]
    control = [
        (center_x + radius * math.cos(a), center_y + radius * math.sin(a))
        for a in angles
    ]
    if clockwise:
        control = list(reversed(control))
    samples = samples_from_density(control, samples_per_meter=5.0, closed=True)
    return BSplinePath(control, start_u=0.0, samples=samples, closed=True)


def build_straight_path(length_m: float = 30.0) -> BSplinePath:
    half = 0.5 * length_m
    control = [(-half, 0.0), (-half / 3.0, 0.0), (half / 3.0, 0.0), (half, 0.0)]
    samples = samples_from_density(control, samples_per_meter=4.0, closed=False)
    return BSplinePath(control, start_u=0.0, samples=samples, closed=False)


@dataclass(frozen=True)
class Segment:
    name: str
    duration_sec: float
    path: BSplinePath
    expected_turn_sign: int  # +1 left, -1 right, 0 straight
    aggressive: bool = False
    evaluate_settle: bool = False


@dataclass(frozen=True)
class Protocol:
    name: str
    segments: List[Segment]

    @property
    def duration_sec(self) -> float:
        return float(sum(s.duration_sec for s in self.segments))


@dataclass(frozen=True)
class RegressionCase:
    name: str
    description: str
    controller_patch: Callable[[dict], None]
    sim_patch: Callable[[dict], None]
    forced_status_period: int = 0
    actuator_scale: float = 1.0


@dataclass
class RunMetrics:
    protocol: str
    regression: str
    seed: int
    steps: int
    solver_nonzero_status_rate: float
    finite_ratio: float
    command_saturation_ratio: float
    cte_mean: float
    cte_max: float
    heading_error_mean: float
    heading_error_max: float
    forward_speed_floor_violation_ratio: float
    yaw_rate_sign_consistency: float
    steering_yaw_consistency: float
    settle_time_after_aggressive_sec: float
    violations: List[str]


def default_thresholds() -> dict:
    return {
        "solver_nonzero_status_rate_max": 0.01,
        "finite_ratio_min": 1.0,
        "command_saturation_ratio_max": 0.45,
        "cte_mean_max": 2.2,
        "cte_max_max": 7.0,
        "heading_error_mean_max": 0.9,
        "heading_error_max_max": 2.6,
        "forward_speed_floor_violation_ratio_max": 0.25,
        "yaw_rate_sign_consistency_min": 0.60,
        "steering_yaw_consistency_min": 0.60,
        "settle_time_after_aggressive_sec_max": 6.0,
    }


def load_base_params(config_path: str) -> tuple[dict, dict]:
    controller_defaults = {
        "path_topic": "/planner_ns/path",
        "mpc_dt": 0.1,
        "horizon_steps": 20,
        "ref_speed": 0.8,
        "reference_lookahead_m": -1.0,
        "base_thrust": 15.0,
        "thrust_min": -30.0,
        "thrust_max": 30.0,
        "delta_min": -1.0471975512,
        "delta_max": 1.0471975512,
        "samples_per_meter": 4.0,
        "max_proj_jump": 0.8,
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
        "model_use_coupling": False,
        "weight_x": 20.0,
        "weight_y": 20.0,
        "weight_psi": 5.0,
        "weight_u": 1.0,
        "weight_v": 2.0,
        "weight_r": 1.0,
        "weight_thrust": 0.1,
        "weight_delta": 0.1,
        "weight_x_terminal": 30.0,
        "weight_y_terminal": 30.0,
        "weight_psi_terminal": 6.0,
        "weight_u_terminal": 1.5,
        "weight_v_terminal": 2.5,
        "weight_r_terminal": 1.5,
    }
    sim_defaults = {
        "m": 70.0,
        "Iz": 10.0,
        "Xu": 5.0,
        "Xuu": 1.0,
        "Yv": 40.0,
        "Yr": 5.0,
        "Nv": 5.0,
        "Nr": 40.0,
        "l": 0.5,
        "dt": 0.02,
        "max_thrust": 40.0,
        "max_delta": 1.0471975512,
        "max_delta_rate": 0.0,
    }
    controller = load_ros_params(config_path, "controller_node", controller_defaults)
    sim = load_ros_params(config_path, "sim_node", sim_defaults)
    return controller, sim


def build_protocols() -> tuple[Protocol, Protocol]:
    left_circle = build_circle_path(radius=6.0, clockwise=False)
    right_circle_aggressive = build_circle_path(radius=4.0, clockwise=True)
    straight = build_straight_path(length_m=35.0)
    baseline = Protocol(
        name="baseline_30s_left_circle",
        segments=[
            Segment(
                name="left_circle_long",
                duration_sec=30.0,
                path=left_circle,
                expected_turn_sign=1,
            ),
        ],
    )
    candidate = Protocol(
        name="candidate_right_straight_left_3x10s",
        segments=[
            Segment(
                name="right_turn_aggressive",
                duration_sec=10.0,
                path=right_circle_aggressive,
                expected_turn_sign=-1,
                aggressive=True,
            ),
            Segment(
                name="straight_recovery",
                duration_sec=10.0,
                path=straight,
                expected_turn_sign=0,
                evaluate_settle=True,
            ),
            Segment(
                name="left_turn",
                duration_sec=10.0,
                path=build_circle_path(radius=6.0, clockwise=False),
                expected_turn_sign=1,
            ),
        ],
    )
    return baseline, candidate


def build_regression_cases() -> List[RegressionCase]:
    return [
        RegressionCase(
            name="nominal",
            description="Nominal tuned behavior (no injected regression).",
            controller_patch=lambda _: None,
            sim_patch=lambda _: None,
        ),
        RegressionCase(
            name="yaw_sign_flip",
            description="Sign inversion in rotor-arm yaw moment mapping.",
            controller_patch=lambda _: None,
            sim_patch=lambda p: p.update({"l": -abs(float(p["l"]))}),
        ),
        RegressionCase(
            name="reduced_steering_authority",
            description="Controller command bounds narrowed for delta.",
            controller_patch=lambda p: p.update({"delta_min": -0.18, "delta_max": 0.18}),
            sim_patch=lambda _: None,
        ),
        RegressionCase(
            name="drag_spike",
            description="Hydrodynamic drag increases and forward motion degrades.",
            controller_patch=lambda _: None,
            sim_patch=lambda p: p.update(
                {"Xu": 3.5 * float(p["Xu"]), "Xuu": 3.0 * float(p["Xuu"])}
            ),
        ),
        RegressionCase(
            name="intermittent_solver_failure",
            description="Periodic nonzero MPC status injection.",
            controller_patch=lambda _: None,
            sim_patch=lambda _: None,
            forced_status_period=7,
        ),
    ]


def segment_for_elapsed(protocol: Protocol, elapsed_sec: float) -> tuple[int, Segment]:
    accum = 0.0
    for idx, seg in enumerate(protocol.segments):
        accum += seg.duration_sec
        if elapsed_sec < accum:
            return idx, seg
    return len(protocol.segments) - 1, protocol.segments[-1]


def evaluate_run(metrics: RunMetrics, thresholds: dict) -> List[str]:
    violations = []
    if metrics.solver_nonzero_status_rate > thresholds["solver_nonzero_status_rate_max"]:
        violations.append("solver_nonzero_status_rate")
    if metrics.finite_ratio < thresholds["finite_ratio_min"]:
        violations.append("finite_ratio")
    if metrics.command_saturation_ratio > thresholds["command_saturation_ratio_max"]:
        violations.append("command_saturation_ratio")
    if metrics.cte_mean > thresholds["cte_mean_max"]:
        violations.append("cte_mean")
    if metrics.cte_max > thresholds["cte_max_max"]:
        violations.append("cte_max")
    if metrics.heading_error_mean > thresholds["heading_error_mean_max"]:
        violations.append("heading_error_mean")
    if metrics.heading_error_max > thresholds["heading_error_max_max"]:
        violations.append("heading_error_max")
    if (
        metrics.forward_speed_floor_violation_ratio
        > thresholds["forward_speed_floor_violation_ratio_max"]
    ):
        violations.append("forward_speed_floor_violation_ratio")
    if metrics.yaw_rate_sign_consistency < thresholds["yaw_rate_sign_consistency_min"]:
        violations.append("yaw_rate_sign_consistency")
    if metrics.steering_yaw_consistency < thresholds["steering_yaw_consistency_min"]:
        violations.append("steering_yaw_consistency")
    if not math.isnan(metrics.settle_time_after_aggressive_sec):
        if (
            metrics.settle_time_after_aggressive_sec
            > thresholds["settle_time_after_aggressive_sec_max"]
        ):
            violations.append("settle_time_after_aggressive_sec")
    return violations


def run_protocol_once(
    mpc: MpcController,
    controller_params: dict,
    sim_params: dict,
    protocol: Protocol,
    regression: RegressionCase,
    seed: int,
    thresholds: dict,
) -> RunMetrics:
    rng = random.Random(seed)
    dt = float(controller_params["mpc_dt"])
    ref_speed = float(controller_params["ref_speed"])
    base_thrust = float(controller_params["base_thrust"])
    thrust_min = float(controller_params["thrust_min"])
    thrust_max = float(controller_params["thrust_max"])
    delta_min = float(controller_params["delta_min"])
    delta_max = float(controller_params["delta_max"])
    max_proj_jump = float(controller_params["max_proj_jump"])

    boat = Boat3DOF(sim_params)
    boat.state = np.array(
        [
            rng.uniform(-0.3, 0.3),
            rng.uniform(-0.3, 0.3),
            rng.uniform(-0.15, 0.15),
            max(0.0, rng.uniform(0.0, 0.08)),
            0.0,
            0.0,
        ],
        dtype=float,
    )

    tracker = ProjectionTracker()
    current_segment_idx = -1
    settle_start_time = None
    settle_found = False
    settle_consecutive = 0
    settle_time_sec = float("nan")

    total_steps = max(1, int(round(protocol.duration_sec / dt)))
    finite_count = 0
    status_nonzero = 0
    saturation_count = 0
    cte_values = []
    heading_error_values = []
    speed_floor_violations = 0
    turn_total = 0
    turn_consistent = 0
    steering_total = 0
    steering_consistent = 0

    for k in range(total_steps):
        elapsed = k * dt
        seg_idx, seg = segment_for_elapsed(protocol, elapsed)
        if seg_idx != current_segment_idx:
            tracker.reset()
            current_segment_idx = seg_idx
            if seg.evaluate_settle:
                settle_start_time = elapsed
                settle_found = False
                settle_consecutive = 0

        state = np.asarray(boat.state, dtype=float)
        x, y, psi, surge, sway, yaw_rate = [float(v) for v in state]
        proj_t = tracker.project_t(
            seg.path,
            x,
            y,
            max_jump=max_proj_jump,
            psi=psi,
            u=surge,
            v=sway,
            dt=dt,
        )
        if proj_t is None:
            proj_t = 0.0

        refs = build_reference_trajectory(
            seg.path,
            float(proj_t),
            psi,
            ref_speed,
            mpc.horizon_steps,
            mpc.dt,
            base_thrust,
        )
        u_nominal, _, _, status, _ = mpc.solve(state, refs)
        if regression.forced_status_period > 0 and (k % regression.forced_status_period == 0):
            status = 1
        if int(status) != 0:
            status_nonzero += 1

        thrust, delta = clamp_command(
            u_nominal, status, thrust_min, thrust_max, delta_min, delta_max
        )
        thrust *= float(regression.actuator_scale)
        delta *= float(regression.actuator_scale)
        thrust = max(thrust_min, min(thrust_max, thrust))
        delta = max(delta_min, min(delta_max, delta))

        sat_eps = 1e-3
        if (
            abs(thrust - thrust_min) <= sat_eps
            or abs(thrust - thrust_max) <= sat_eps
            or abs(delta - delta_min) <= sat_eps
            or abs(delta - delta_max) <= sat_eps
        ):
            saturation_count += 1

        next_state = boat.step(thrust, delta, dt)
        finite_now = np.all(np.isfinite(next_state)) and math.isfinite(thrust) and math.isfinite(delta)
        if finite_now:
            finite_count += 1

        proj_now = seg.path.project(float(next_state[0]), float(next_state[1]), hint_t=proj_t)
        if proj_now is not None:
            cte_values.append(abs(float(proj_now.cte)))
            ref_yaw = math.atan2(float(proj_now.tangent[1]), float(proj_now.tangent[0]))
            heading_error_values.append(abs(wrap_to_pi(float(next_state[2]) - ref_yaw)))

        if float(next_state[3]) < 0.05:
            speed_floor_violations += 1

        if seg.expected_turn_sign != 0 and abs(float(next_state[5])) > 0.01:
            turn_total += 1
            if math.copysign(1.0, float(next_state[5])) == float(seg.expected_turn_sign):
                turn_consistent += 1
        if abs(float(next_state[5])) > 0.01 and abs(delta) > 0.01:
            steering_total += 1
            if float(next_state[5]) * float(delta) < 0.0:
                steering_consistent += 1

        if seg.evaluate_settle and settle_start_time is not None and not settle_found:
            if abs(float(next_state[5])) <= 0.03 and abs(delta) <= 0.03:
                settle_consecutive += 1
            else:
                settle_consecutive = 0
            if settle_consecutive >= max(1, int(round(0.5 / dt))):
                settle_found = True
                settle_time_sec = float(elapsed - settle_start_time)

    def _mean(values: List[float]) -> float:
        return float(statistics.fmean(values)) if values else float("inf")

    metrics = RunMetrics(
        protocol=protocol.name,
        regression=regression.name,
        seed=seed,
        steps=total_steps,
        solver_nonzero_status_rate=float(status_nonzero / total_steps),
        finite_ratio=float(finite_count / total_steps),
        command_saturation_ratio=float(saturation_count / total_steps),
        cte_mean=_mean(cte_values),
        cte_max=float(max(cte_values) if cte_values else float("inf")),
        heading_error_mean=_mean(heading_error_values),
        heading_error_max=float(max(heading_error_values) if heading_error_values else float("inf")),
        forward_speed_floor_violation_ratio=float(speed_floor_violations / total_steps),
        yaw_rate_sign_consistency=float(turn_consistent / max(1, turn_total)),
        steering_yaw_consistency=float(steering_consistent / max(1, steering_total)),
        settle_time_after_aggressive_sec=settle_time_sec,
        violations=[],
    )
    metrics.violations = evaluate_run(metrics, thresholds)
    return metrics


def summarize_protocol_runs(run_metrics: List[RunMetrics], regressions: List[RegressionCase]) -> dict:
    by_reg = {}
    for reg in regressions:
        reg_runs = [r for r in run_metrics if r.regression == reg.name]
        fail_rate = (
            float(sum(1 for r in reg_runs if r.violations) / len(reg_runs))
            if reg_runs
            else 0.0
        )
        by_reg[reg.name] = {
            "description": reg.description,
            "runs": len(reg_runs),
            "fail_rate": fail_rate,
            "avg_cte_mean": float(
                statistics.fmean(r.cte_mean for r in reg_runs) if reg_runs else float("nan")
            ),
            "avg_heading_mean": float(
                statistics.fmean(r.heading_error_mean for r in reg_runs)
                if reg_runs
                else float("nan")
            ),
            "avg_solver_nonzero_rate": float(
                statistics.fmean(r.solver_nonzero_status_rate for r in reg_runs)
                if reg_runs
                else float("nan")
            ),
        }
    return by_reg


def passes_threshold(row: dict, detect_threshold: float = 0.5) -> bool:
    return float(row.get("fail_rate", 0.0)) >= float(detect_threshold)


def generate_markdown_report(
    output_md: Path,
    result: dict,
) -> None:
    baseline = result["protocols"]["baseline_30s_left_circle"]
    candidate = result["protocols"]["candidate_right_straight_left_3x10s"]
    acceptance = result["acceptance"]

    lines = []
    lines.append("# Safety Protocol Comparison Summary")
    lines.append("")
    lines.append(
        f"Generated: {result['generated_at_utc']}  "
        f"(runs: seeds={result['seed_count']}, regressions={result['regression_count']})"
    )
    lines.append("")
    lines.append("## Protocol Cost / Stability")
    lines.append("")
    lines.append("| Protocol | Runtime (s) | Nominal fail rate | Nominal CTE mean | Nominal heading mean |")
    lines.append("|---|---:|---:|---:|---:|")
    lines.append(
        "| baseline_30s_left_circle "
        f"| {baseline['runtime_sec']:.2f} "
        f"| {baseline['summary']['nominal']['fail_rate']:.2f} "
        f"| {baseline['summary']['nominal']['avg_cte_mean']:.3f} "
        f"| {baseline['summary']['nominal']['avg_heading_mean']:.3f} |"
    )
    lines.append(
        "| candidate_right_straight_left_3x10s "
        f"| {candidate['runtime_sec']:.2f} "
        f"| {candidate['summary']['nominal']['fail_rate']:.2f} "
        f"| {candidate['summary']['nominal']['avg_cte_mean']:.3f} "
        f"| {candidate['summary']['nominal']['avg_heading_mean']:.3f} |"
    )
    lines.append("")
    lines.append("## Detection Power (Fail-rate by Regression)")
    lines.append("")
    lines.append("| Regression | Baseline fail rate | Candidate fail rate |")
    lines.append("|---|---:|---:|")
    for reg_name, row in baseline["summary"].items():
        if reg_name == "nominal":
            continue
        cand_row = candidate["summary"][reg_name]
        lines.append(
            f"| {reg_name} | {row['fail_rate']:.2f} | {cand_row['fail_rate']:.2f} |"
        )
    lines.append("")
    lines.append("## Acceptance Checks")
    lines.append("")
    for key in [
        "candidate_runtime_within_target",
        "candidate_catch_rate_vs_baseline",
        "candidate_flaky_not_worse",
        "candidate_nominal_within_thresholds",
        "overall_pass",
    ]:
        state = "PASS" if acceptance[key]["pass"] else "FAIL"
        lines.append(f"- `{key}`: **{state}** ({acceptance[key]['detail']})")
    lines.append("")
    lines.append("## Recommendation")
    if acceptance["overall_pass"]["pass"]:
        lines.append(
            "- Candidate protocol meets acceptance checks and can be used as the "
            "fast runtime protocol."
        )
    else:
        lines.append(
            "- Candidate protocol does not yet satisfy all acceptance checks; "
            "keep baseline as required gate and iterate on thresholds/tuning."
        )
    output_md.parent.mkdir(parents=True, exist_ok=True)
    output_md.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description="Safety analysis: baseline vs candidate protocol.")
    parser.add_argument(
        "--config",
        type=str,
        default=str(REPO_ROOT / "src/sj_launch/config/sim_controller_params.yaml"),
        help="Controller/sim config yaml path.",
    )
    parser.add_argument(
        "--seeds",
        type=str,
        default="0,1,2",
        help="Comma-separated integer seeds.",
    )
    parser.add_argument(
        "--output-json",
        type=str,
        default=str(REPO_ROOT / "artifacts/safety_protocol_analysis.json"),
        help="Output JSON path.",
    )
    parser.add_argument(
        "--output-md",
        type=str,
        default=str(REPO_ROOT / "artifacts/safety_protocol_summary.md"),
        help="Output markdown summary path.",
    )
    parser.add_argument(
        "--runtime-target-sec",
        type=float,
        default=90.0,
        help="Wall-clock runtime target for candidate protocol suite.",
    )
    parser.add_argument(
        "--catch-threshold",
        type=float,
        default=0.95,
        help="Required candidate catch-rate relative to baseline.",
    )
    parser.add_argument(
        "--assert",
        action="store_true",
        dest="assert_mode",
        help="Exit nonzero if acceptance checks fail.",
    )
    args = parser.parse_args()

    seeds = [int(s.strip()) for s in args.seeds.split(",") if s.strip()]
    if not seeds:
        raise ValueError("At least one seed is required.")

    config_path = os.path.abspath(args.config)
    base_controller, base_sim = load_base_params(config_path)
    base_controller["horizon_steps"] = int(min(12, int(base_controller["horizon_steps"])))
    base_controller["mpc_dt"] = float(max(0.12, float(base_controller["mpc_dt"])))

    thresholds = default_thresholds()
    baseline_protocol, candidate_protocol = build_protocols()
    regressions = build_regression_cases()

    suite_result = {
        "generated_at_utc": datetime.now(timezone.utc).isoformat(),
        "config": config_path,
        "seed_count": len(seeds),
        "regression_count": len(regressions),
        "thresholds": thresholds,
        "protocols": {},
    }

    with tempfile.TemporaryDirectory(prefix="sj_safety_analysis_codegen_") as codegen_root:
        for protocol in [baseline_protocol, candidate_protocol]:
            protocol_start = time.perf_counter()
            run_rows = []
            for regression in regressions:
                controller_params = copy.deepcopy(base_controller)
                sim_params = copy.deepcopy(base_sim)
                regression.controller_patch(controller_params)
                regression.sim_patch(sim_params)

                case_codegen_dir = os.path.join(
                    codegen_root, f"{protocol.name}_{regression.name}"
                )
                if os.path.isdir(case_codegen_dir):
                    shutil.rmtree(case_codegen_dir, ignore_errors=True)
                os.makedirs(case_codegen_dir, exist_ok=True)
                controller_params["acados_codegen_dir"] = case_codegen_dir

                mpc = MpcController(controller_params)
                for seed in seeds:
                    metrics = run_protocol_once(
                        mpc=mpc,
                        controller_params=controller_params,
                        sim_params=sim_params,
                        protocol=protocol,
                        regression=regression,
                        seed=seed,
                        thresholds=thresholds,
                    )
                    run_rows.append(metrics)

            runtime_sec = time.perf_counter() - protocol_start
            summary = summarize_protocol_runs(run_rows, regressions)
            suite_result["protocols"][protocol.name] = {
                "runtime_sec": runtime_sec,
                "summary": summary,
                "runs": [
                    {
                        "protocol": r.protocol,
                        "regression": r.regression,
                        "seed": r.seed,
                        "steps": r.steps,
                        "solver_nonzero_status_rate": r.solver_nonzero_status_rate,
                        "finite_ratio": r.finite_ratio,
                        "command_saturation_ratio": r.command_saturation_ratio,
                        "cte_mean": r.cte_mean,
                        "cte_max": r.cte_max,
                        "heading_error_mean": r.heading_error_mean,
                        "heading_error_max": r.heading_error_max,
                        "forward_speed_floor_violation_ratio": r.forward_speed_floor_violation_ratio,
                        "yaw_rate_sign_consistency": r.yaw_rate_sign_consistency,
                        "steering_yaw_consistency": r.steering_yaw_consistency,
                        "settle_time_after_aggressive_sec": r.settle_time_after_aggressive_sec,
                        "violations": r.violations,
                    }
                    for r in run_rows
                ],
            }

    baseline = suite_result["protocols"][baseline_protocol.name]
    candidate = suite_result["protocols"][candidate_protocol.name]
    baseline_detected = {
        name
        for name, row in baseline["summary"].items()
        if name != "nominal" and passes_threshold(row)
    }
    candidate_detected = {
        name
        for name, row in candidate["summary"].items()
        if name != "nominal" and passes_threshold(row)
    }
    if baseline_detected:
        catch_ratio = len(baseline_detected & candidate_detected) / len(baseline_detected)
    else:
        catch_ratio = 1.0

    baseline_nominal_fail = float(baseline["summary"]["nominal"]["fail_rate"])
    candidate_nominal_fail = float(candidate["summary"]["nominal"]["fail_rate"])
    candidate_nominal_row = candidate["summary"]["nominal"]
    nominal_metrics_within = (
        candidate_nominal_row["avg_solver_nonzero_rate"] <= thresholds["solver_nonzero_status_rate_max"]
        and candidate_nominal_row["avg_cte_mean"] <= thresholds["cte_mean_max"]
        and candidate_nominal_row["avg_heading_mean"] <= thresholds["heading_error_mean_max"]
    )
    flake_delta = candidate_nominal_fail - baseline_nominal_fail

    acceptance = {
        "candidate_runtime_within_target": {
            "pass": candidate["runtime_sec"] <= float(args.runtime_target_sec),
            "detail": (
                f"candidate_runtime={candidate['runtime_sec']:.2f}s "
                f"target<={float(args.runtime_target_sec):.2f}s"
            ),
        },
        "candidate_catch_rate_vs_baseline": {
            "pass": catch_ratio >= float(args.catch_threshold),
            "detail": (
                f"catch_ratio={catch_ratio:.3f} "
                f"required>={float(args.catch_threshold):.3f} "
                f"(baseline_detected={sorted(baseline_detected)}, "
                f"candidate_detected={sorted(candidate_detected)})"
            ),
        },
        "candidate_flaky_not_worse": {
            "pass": flake_delta <= 0.05,
            "detail": (
                f"nominal_fail_delta={flake_delta:.3f} "
                f"(baseline={baseline_nominal_fail:.3f}, candidate={candidate_nominal_fail:.3f})"
            ),
        },
        "candidate_nominal_within_thresholds": {
            "pass": nominal_metrics_within,
            "detail": (
                f"solver_nonzero={candidate_nominal_row['avg_solver_nonzero_rate']:.3f}, "
                f"cte_mean={candidate_nominal_row['avg_cte_mean']:.3f}, "
                f"heading_mean={candidate_nominal_row['avg_heading_mean']:.3f}"
            ),
        },
    }
    acceptance["overall_pass"] = {
        "pass": all(v["pass"] for v in acceptance.values()),
        "detail": "all acceptance checks must pass",
    }
    suite_result["acceptance"] = acceptance

    output_json = Path(args.output_json)
    output_json.parent.mkdir(parents=True, exist_ok=True)
    output_json.write_text(json.dumps(suite_result, indent=2), encoding="utf-8")
    output_md = Path(args.output_md)
    generate_markdown_report(output_md, suite_result)

    print(f"Wrote analysis JSON: {output_json}")
    print(f"Wrote summary markdown: {output_md}")
    for key, row in acceptance.items():
        status = "PASS" if row["pass"] else "FAIL"
        print(f"[{status}] {key}: {row['detail']}")

    if args.assert_mode and not acceptance["overall_pass"]["pass"]:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
