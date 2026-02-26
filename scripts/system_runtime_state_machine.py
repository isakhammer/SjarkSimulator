#!/usr/bin/env python3
"""
Runtime state machine monitor for Sjark ROS pipelines.

Tracks readiness, message timing, controller solve statistics, system/process resource
usage, and degradation diagnostics. Produces a JSON report and terminal summary.
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
import time
from collections import Counter, deque
from dataclasses import dataclass, field
from datetime import datetime, timezone
from enum import Enum
from pathlib import Path
from typing import Deque, Dict, List, Optional


REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_REPORT_DIR = REPO_ROOT / "artifacts"


def _utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat()


def _safe_mean(values: List[float]) -> Optional[float]:
    if not values:
        return None
    return float(statistics.fmean(values))


def _safe_std(values: List[float]) -> Optional[float]:
    if len(values) < 2:
        return 0.0 if values else None
    return float(statistics.pstdev(values))


def _safe_p95(values: List[float]) -> Optional[float]:
    if not values:
        return None
    if len(values) == 1:
        return float(values[0])
    quantiles = statistics.quantiles(values, n=100, method="inclusive")
    return float(quantiles[94])


def _sanitize_topic(topic: str) -> str:
    return topic.strip("/").replace("/", "_")


class MonitorState(str, Enum):
    STARTUP = "STARTUP"
    WAITING_TOPICS = "WAITING_TOPICS"
    ACTIVE = "ACTIVE"
    DEGRADED = "DEGRADED"
    FAILED = "FAILED"
    COMPLETE = "COMPLETE"


@dataclass(frozen=True)
class TopicConfig:
    name: str
    min_rate_hz: float
    max_jitter_ratio: float
    starvation_sec: float


@dataclass(frozen=True)
class MonitorConfig:
    startup_grace_sec: float = 2.0
    startup_timeout_sec: float = 20.0
    degraded_fail_sec: float = 15.0
    recovery_hold_sec: float = 2.0
    issue_cooldown_sec: float = 3.0
    solve_time_warn_ms: float = 20.0
    solve_time_fail_ms: float = 60.0
    nonzero_status_warn_ratio: float = 0.05
    nonzero_status_fail_ratio: float = 0.20
    cpu_warn_pct: float = 85.0
    cpu_fail_pct: float = 95.0
    mem_warn_pct: float = 85.0
    mem_fail_pct: float = 95.0
    process_cpu_warn_pct: float = 75.0
    process_cpu_fail_pct: float = 95.0
    process_mem_warn_pct: float = 20.0
    process_mem_fail_pct: float = 35.0
    topics: List[TopicConfig] = field(default_factory=list)


@dataclass(frozen=True)
class DiagnosticIssue:
    code: str
    severity: str
    detail: str
    hint: str

    def to_dict(self) -> dict:
        return {
            "code": self.code,
            "severity": self.severity,
            "detail": self.detail,
            "hint": self.hint,
        }


@dataclass
class TopicStats:
    name: str
    count: int = 0
    first_seen_sec: Optional[float] = None
    last_seen_sec: Optional[float] = None
    intervals_sec: Deque[float] = field(default_factory=lambda: deque(maxlen=4096))
    latency_ms: Deque[float] = field(default_factory=lambda: deque(maxlen=4096))

    def observe(self, now_sec: float, latency_ms: Optional[float] = None) -> None:
        if self.first_seen_sec is None:
            self.first_seen_sec = now_sec
        if self.last_seen_sec is not None:
            dt = now_sec - self.last_seen_sec
            if dt > 0.0:
                self.intervals_sec.append(float(dt))
        self.last_seen_sec = now_sec
        self.count += 1
        if latency_ms is not None and math.isfinite(latency_ms) and latency_ms >= 0.0:
            self.latency_ms.append(float(latency_ms))

    def summary(self, now_sec: float, start_sec: float) -> dict:
        intervals = list(self.intervals_sec)
        rate_hz = None
        jitter_sec = None
        jitter_ratio = None
        if intervals:
            mean_interval = _safe_mean(intervals)
            jitter_sec = _safe_std(intervals)
            if mean_interval is not None and mean_interval > 1e-9:
                rate_hz = 1.0 / mean_interval
                if jitter_sec is not None:
                    jitter_ratio = jitter_sec / mean_interval

        latencies = list(self.latency_ms)
        return {
            "count": self.count,
            "first_seen_offset_sec": None
            if self.first_seen_sec is None
            else float(self.first_seen_sec - start_sec),
            "last_seen_offset_sec": None
            if self.last_seen_sec is None
            else float(self.last_seen_sec - start_sec),
            "age_since_last_sec": None
            if self.last_seen_sec is None
            else float(max(0.0, now_sec - self.last_seen_sec)),
            "publish_rate_hz": rate_hz,
            "jitter_sec": jitter_sec,
            "jitter_ratio": jitter_ratio,
            "interval_count": len(intervals),
            "latency_ms": {
                "count": len(latencies),
                "mean": _safe_mean(latencies),
                "p95": _safe_p95(latencies),
                "max": max(latencies) if latencies else None,
            },
        }


@dataclass
class ControllerSolveStats:
    solve_time_ms: Deque[float] = field(default_factory=lambda: deque(maxlen=4096))
    statuses: Counter = field(default_factory=Counter)
    iterations: Deque[float] = field(default_factory=lambda: deque(maxlen=4096))

    def observe(self, solve_ms: float, status: int, iterations: int) -> None:
        if math.isfinite(solve_ms):
            self.solve_time_ms.append(float(solve_ms))
        self.statuses[int(status)] += 1
        self.iterations.append(float(iterations))

    def summary(self) -> dict:
        solve = list(self.solve_time_ms)
        iters = list(self.iterations)
        total = int(sum(self.statuses.values()))
        nonzero = int(total - self.statuses.get(0, 0))
        nonzero_ratio = (float(nonzero) / total) if total > 0 else None
        return {
            "samples": total,
            "status_counts": {str(k): int(v) for k, v in sorted(self.statuses.items())},
            "nonzero_status_ratio": nonzero_ratio,
            "solve_time_ms": {
                "count": len(solve),
                "mean": _safe_mean(solve),
                "p95": _safe_p95(solve),
                "max": max(solve) if solve else None,
                "min": min(solve) if solve else None,
            },
            "iterations": {
                "count": len(iters),
                "mean": _safe_mean(iters),
                "p95": _safe_p95(iters),
                "max": max(iters) if iters else None,
            },
        }


@dataclass
class ProcessUsageSample:
    pid: int
    name: str
    cmdline: str
    cpu_percent: float
    memory_percent: float
    rss_bytes: int

    def to_dict(self) -> dict:
        return {
            "pid": int(self.pid),
            "name": self.name,
            "cmdline": self.cmdline,
            "cpu_percent": float(self.cpu_percent),
            "memory_percent": float(self.memory_percent),
            "rss_bytes": int(self.rss_bytes),
        }


@dataclass
class ResourceSample:
    timestamp_sec: float
    system_cpu_percent: Optional[float]
    system_memory_percent: Optional[float]
    processes: List[ProcessUsageSample] = field(default_factory=list)


class ProcessSampler:
    def __init__(self, process_patterns: Optional[List[str]] = None, refresh_sec: float = 5.0):
        self._patterns = [
            p.lower() for p in (process_patterns or [
                "planner_node",
                "controller_node",
                "mpc_controller",
                "sim_node",
                "boat_sim",
                "viz_node",
            ])
        ]
        self._refresh_sec = max(1.0, float(refresh_sec))
        self._last_discovery_sec = 0.0
        self._tracked: Dict[int, object] = {}
        self._psutil = None
        try:
            import psutil  # type: ignore

            self._psutil = psutil
            self._psutil.cpu_percent(interval=None)
        except Exception:
            self._psutil = None

    @property
    def available(self) -> bool:
        return self._psutil is not None

    def _matches(self, name: str, cmdline: str) -> bool:
        text = f"{name} {cmdline}".lower()
        return any(pattern in text for pattern in self._patterns)

    def _discover(self, now_sec: float) -> None:
        if self._psutil is None:
            return
        if now_sec - self._last_discovery_sec < self._refresh_sec and self._tracked:
            return

        tracked: Dict[int, object] = {}
        for proc in self._psutil.process_iter(["pid", "name", "cmdline"]):
            try:
                info = proc.info
                pid = int(info.get("pid", -1))
                if pid <= 0:
                    continue
                name = str(info.get("name") or "")
                cmdline_list = info.get("cmdline") or []
                cmdline = " ".join(str(x) for x in cmdline_list)
                if not self._matches(name, cmdline):
                    continue
                proc.cpu_percent(interval=None)
                tracked[pid] = proc
            except Exception:
                continue
        self._tracked = tracked
        self._last_discovery_sec = now_sec

    def sample(self, now_sec: float) -> ResourceSample:
        if self._psutil is None:
            return ResourceSample(
                timestamp_sec=now_sec,
                system_cpu_percent=None,
                system_memory_percent=None,
                processes=[],
            )

        self._discover(now_sec)

        system_cpu = None
        system_mem = None
        try:
            system_cpu = float(self._psutil.cpu_percent(interval=None))
        except Exception:
            pass

        try:
            vm = self._psutil.virtual_memory()
            system_mem = float(vm.percent)
        except Exception:
            pass

        processes: List[ProcessUsageSample] = []
        stale_pids: List[int] = []
        for pid, proc in self._tracked.items():
            try:
                name = str(proc.name())
                cmdline = " ".join(proc.cmdline())
                cpu_percent = float(proc.cpu_percent(interval=None))
                mem_percent = float(proc.memory_percent())
                rss = int(proc.memory_info().rss)
                processes.append(
                    ProcessUsageSample(
                        pid=pid,
                        name=name,
                        cmdline=cmdline,
                        cpu_percent=cpu_percent,
                        memory_percent=mem_percent,
                        rss_bytes=rss,
                    )
                )
            except Exception:
                stale_pids.append(pid)
        for pid in stale_pids:
            self._tracked.pop(pid, None)

        return ResourceSample(
            timestamp_sec=now_sec,
            system_cpu_percent=system_cpu,
            system_memory_percent=system_mem,
            processes=processes,
        )


class RuntimeStateMachine:
    def __init__(self, config: MonitorConfig, start_time_sec: Optional[float] = None):
        if not config.topics:
            raise ValueError("MonitorConfig.topics must contain at least one topic")

        self.config = config
        self.start_time_sec = time.monotonic() if start_time_sec is None else float(start_time_sec)
        self.state = MonitorState.STARTUP
        self.state_reason = "monitor initialized"
        self.state_history: List[dict] = [
            {
                "state": self.state.value,
                "at_sec": 0.0,
                "reason": self.state_reason,
            }
        ]

        self._topic_config = {cfg.name: cfg for cfg in config.topics}
        self._topic_stats = {name: TopicStats(name=name) for name in self._topic_config}

        self.controller = ControllerSolveStats()
        self.resources: List[ResourceSample] = []

        self.degradation_events: List[dict] = []
        self.latest_issues: List[DiagnosticIssue] = []
        self.failure_reason: Optional[str] = None

        self._degraded_since_sec: Optional[float] = None
        self._healthy_since_sec: Optional[float] = None
        self._last_issue_log_sec: Optional[float] = None

    @property
    def required_topics(self) -> List[str]:
        return list(self._topic_config.keys())

    def observe_topic(self, topic: str, now_sec: float, latency_ms: Optional[float] = None) -> None:
        stats = self._topic_stats.get(topic)
        if stats is None:
            return
        stats.observe(now_sec=float(now_sec), latency_ms=latency_ms)

    def observe_controller_state(
        self,
        solve_time_ms: float,
        status: int,
        iterations: int,
        now_sec: Optional[float] = None,
    ) -> None:
        self.controller.observe(solve_ms=float(solve_time_ms), status=int(status), iterations=int(iterations))
        if now_sec is not None:
            self.observe_topic("/controller_ns/controller_state", now_sec=float(now_sec))

    def observe_resource_sample(self, sample: ResourceSample) -> None:
        self.resources.append(sample)

    def _transition(self, next_state: MonitorState, now_sec: float, reason: str) -> None:
        if self.state == next_state:
            return
        self.state = next_state
        self.state_reason = reason
        self.state_history.append(
            {
                "state": next_state.value,
                "at_sec": float(now_sec - self.start_time_sec),
                "reason": reason,
            }
        )

    def _set_failed(self, now_sec: float, reason: str) -> None:
        self.failure_reason = reason
        self._transition(MonitorState.FAILED, now_sec=now_sec, reason=reason)

    def _all_topics_seen(self) -> bool:
        return all(ts.count > 0 for ts in self._topic_stats.values())

    def _missing_topics(self) -> List[str]:
        return [name for name, ts in self._topic_stats.items() if ts.count == 0]

    def _latest_resource(self) -> Optional[ResourceSample]:
        if not self.resources:
            return None
        return self.resources[-1]

    def _evaluate_issues(self, now_sec: float) -> List[DiagnosticIssue]:
        issues: List[DiagnosticIssue] = []

        for topic, cfg in self._topic_config.items():
            stats = self._topic_stats[topic]
            summary = stats.summary(now_sec=now_sec, start_sec=self.start_time_sec)
            age_since_last = summary["age_since_last_sec"]
            rate_hz = summary["publish_rate_hz"]
            jitter_ratio = summary["jitter_ratio"]

            if age_since_last is not None and age_since_last > cfg.starvation_sec:
                severity = "critical" if age_since_last > (cfg.starvation_sec * 2.0) else "warning"
                issues.append(
                    DiagnosticIssue(
                        code=f"topic_starvation_{_sanitize_topic(topic)}",
                        severity=severity,
                        detail=(
                            f"Topic {topic} age since last message {age_since_last:.2f}s "
                            f"exceeds starvation threshold {cfg.starvation_sec:.2f}s"
                        ),
                        hint=(
                            f"Topic starvation on {topic}: check publisher liveliness, QoS, and upstream node health"
                        ),
                    )
                )

            if rate_hz is not None and stats.count >= 4 and rate_hz < cfg.min_rate_hz:
                severity = "critical" if rate_hz < max(0.01, cfg.min_rate_hz * 0.5) else "warning"
                issues.append(
                    DiagnosticIssue(
                        code=f"topic_low_rate_{_sanitize_topic(topic)}",
                        severity=severity,
                        detail=(
                            f"Topic {topic} publish rate {rate_hz:.2f}Hz below expected minimum "
                            f"{cfg.min_rate_hz:.2f}Hz"
                        ),
                        hint=(
                            f"Low rate on {topic}: inspect timers, CPU load, and callback blocking in publisher path"
                        ),
                    )
                )

            if jitter_ratio is not None and stats.count >= 8 and jitter_ratio > cfg.max_jitter_ratio:
                severity = "critical" if jitter_ratio > cfg.max_jitter_ratio * 2.0 else "warning"
                issues.append(
                    DiagnosticIssue(
                        code=f"topic_high_jitter_{_sanitize_topic(topic)}",
                        severity=severity,
                        detail=(
                            f"Topic {topic} jitter ratio {jitter_ratio:.2f} exceeds "
                            f"threshold {cfg.max_jitter_ratio:.2f}"
                        ),
                        hint=(
                            f"High jitter on {topic}: look for scheduler contention, clock instability, or bursty publishers"
                        ),
                    )
                )

        controller = self.controller.summary()
        solve_stats = controller["solve_time_ms"]
        p95_solve = solve_stats["p95"]
        if p95_solve is not None and solve_stats["count"] >= 5:
            if p95_solve > self.config.solve_time_warn_ms:
                severity = "critical" if p95_solve > self.config.solve_time_fail_ms else "warning"
                issues.append(
                    DiagnosticIssue(
                        code="controller_solver_delay",
                        severity=severity,
                        detail=(
                            f"Controller solve-time p95={p95_solve:.2f}ms exceeds warn "
                            f"{self.config.solve_time_warn_ms:.2f}ms"
                        ),
                        hint=(
                            "Controller solver delay: reduce horizon/model complexity or profile acados/callback load"
                        ),
                    )
                )

        nonzero_ratio = controller["nonzero_status_ratio"]
        if nonzero_ratio is not None and controller["samples"] >= 5:
            if nonzero_ratio > self.config.nonzero_status_warn_ratio:
                severity = (
                    "critical"
                    if nonzero_ratio > self.config.nonzero_status_fail_ratio
                    else "warning"
                )
                issues.append(
                    DiagnosticIssue(
                        code="controller_nonzero_status",
                        severity=severity,
                        detail=(
                            f"Controller nonzero status ratio {nonzero_ratio:.3f} exceeds warn "
                            f"{self.config.nonzero_status_warn_ratio:.3f}"
                        ),
                        hint=(
                            "Controller status failures: inspect infeasible references, constraints, and estimator consistency"
                        ),
                    )
                )

        latest_resource = self._latest_resource()
        if latest_resource is not None:
            cpu = latest_resource.system_cpu_percent
            mem = latest_resource.system_memory_percent
            if cpu is not None and cpu > self.config.cpu_warn_pct:
                severity = "critical" if cpu > self.config.cpu_fail_pct else "warning"
                issues.append(
                    DiagnosticIssue(
                        code="system_cpu_pressure",
                        severity=severity,
                        detail=(
                            f"System CPU {cpu:.1f}% exceeds warn threshold "
                            f"{self.config.cpu_warn_pct:.1f}%"
                        ),
                        hint="CPU pressure: profile heavy nodes, reduce rates, or isolate high-load processes",
                    )
                )

            if mem is not None and mem > self.config.mem_warn_pct:
                severity = "critical" if mem > self.config.mem_fail_pct else "warning"
                issues.append(
                    DiagnosticIssue(
                        code="system_memory_pressure",
                        severity=severity,
                        detail=(
                            f"System memory {mem:.1f}% exceeds warn threshold "
                            f"{self.config.mem_warn_pct:.1f}%"
                        ),
                        hint="Memory pressure: inspect leaks, trim message history, or limit retained buffers",
                    )
                )

            for proc in latest_resource.processes:
                if proc.cpu_percent > self.config.process_cpu_warn_pct:
                    severity = (
                        "critical"
                        if proc.cpu_percent > self.config.process_cpu_fail_pct
                        else "warning"
                    )
                    issues.append(
                        DiagnosticIssue(
                            code=f"process_cpu_hotspot_{proc.pid}",
                            severity=severity,
                            detail=(
                                f"Process hotspot pid={proc.pid} ({proc.name}) CPU "
                                f"{proc.cpu_percent:.1f}%"
                            ),
                            hint=(
                                f"Process-specific CPU hotspot ({proc.name}, pid={proc.pid}): profile callbacks and solver loops"
                            ),
                        )
                    )

                if proc.memory_percent > self.config.process_mem_warn_pct:
                    severity = (
                        "critical"
                        if proc.memory_percent > self.config.process_mem_fail_pct
                        else "warning"
                    )
                    issues.append(
                        DiagnosticIssue(
                            code=f"process_memory_hotspot_{proc.pid}",
                            severity=severity,
                            detail=(
                                f"Process hotspot pid={proc.pid} ({proc.name}) memory "
                                f"{proc.memory_percent:.1f}%"
                            ),
                            hint=(
                                f"Process-specific memory hotspot ({proc.name}, pid={proc.pid}): inspect allocations and retained state"
                            ),
                        )
                    )

        dedup: Dict[str, DiagnosticIssue] = {}
        for issue in issues:
            dedup[issue.code] = issue
        return list(dedup.values())

    def tick(self, now_sec: float) -> None:
        now_sec = float(now_sec)
        if self.state in (MonitorState.FAILED, MonitorState.COMPLETE):
            return

        elapsed = now_sec - self.start_time_sec

        if self.state == MonitorState.STARTUP:
            if elapsed >= self.config.startup_grace_sec:
                if self._all_topics_seen():
                    self._transition(
                        MonitorState.ACTIVE,
                        now_sec=now_sec,
                        reason="all required topics observed during startup",
                    )
                else:
                    self._transition(
                        MonitorState.WAITING_TOPICS,
                        now_sec=now_sec,
                        reason="startup grace elapsed; waiting for required topics",
                    )
            return

        if self.state == MonitorState.WAITING_TOPICS:
            missing = self._missing_topics()
            if not missing:
                self._transition(
                    MonitorState.ACTIVE,
                    now_sec=now_sec,
                    reason="all required topics observed",
                )
                return

            if elapsed >= self.config.startup_timeout_sec:
                self._set_failed(
                    now_sec=now_sec,
                    reason=(
                        "startup timeout waiting for required topics: " + ", ".join(missing)
                    ),
                )
            return

        issues = self._evaluate_issues(now_sec=now_sec)
        self.latest_issues = issues

        has_critical = any(issue.severity == "critical" for issue in issues)
        has_any = bool(issues)

        if has_any:
            if self._last_issue_log_sec is None or (
                now_sec - self._last_issue_log_sec >= self.config.issue_cooldown_sec
            ):
                self.degradation_events.append(
                    {
                        "at_sec": float(now_sec - self.start_time_sec),
                        "state": self.state.value,
                        "issues": [issue.to_dict() for issue in issues],
                    }
                )
                self._last_issue_log_sec = now_sec

            self._healthy_since_sec = None
            if self.state == MonitorState.ACTIVE:
                self._degraded_since_sec = now_sec
                self._transition(
                    MonitorState.DEGRADED,
                    now_sec=now_sec,
                    reason="degradation detected",
                )
                return

            if self.state == MonitorState.DEGRADED:
                if has_critical:
                    if (
                        self._degraded_since_sec is not None
                        and (now_sec - self._degraded_since_sec) >= self.config.degraded_fail_sec
                    ):
                        issue_codes = ", ".join(sorted(issue.code for issue in issues))
                        self._set_failed(
                            now_sec=now_sec,
                            reason=f"persistent critical degradation: {issue_codes}",
                        )
                return

        self.latest_issues = []

        if self.state == MonitorState.DEGRADED:
            if self._healthy_since_sec is None:
                self._healthy_since_sec = now_sec
                return
            if (now_sec - self._healthy_since_sec) >= self.config.recovery_hold_sec:
                self._degraded_since_sec = None
                self._transition(
                    MonitorState.ACTIVE,
                    now_sec=now_sec,
                    reason="degradation cleared",
                )

    def mark_complete(self, now_sec: float, reason: str = "monitor duration reached") -> None:
        if self.state == MonitorState.FAILED:
            return
        self._transition(MonitorState.COMPLETE, now_sec=float(now_sec), reason=reason)

    def _build_resource_summary(self) -> dict:
        cpu_values = [
            s.system_cpu_percent
            for s in self.resources
            if s.system_cpu_percent is not None and math.isfinite(s.system_cpu_percent)
        ]
        mem_values = [
            s.system_memory_percent
            for s in self.resources
            if s.system_memory_percent is not None and math.isfinite(s.system_memory_percent)
        ]

        per_process: Dict[int, dict] = {}
        for sample in self.resources:
            for proc in sample.processes:
                entry = per_process.setdefault(
                    proc.pid,
                    {
                        "pid": proc.pid,
                        "name": proc.name,
                        "cmdline": proc.cmdline,
                        "cpu_percent": [],
                        "memory_percent": [],
                        "rss_bytes": [],
                    },
                )
                entry["cpu_percent"].append(float(proc.cpu_percent))
                entry["memory_percent"].append(float(proc.memory_percent))
                entry["rss_bytes"].append(int(proc.rss_bytes))

        process_summaries: List[dict] = []
        for pid in sorted(per_process):
            entry = per_process[pid]
            cpu = entry["cpu_percent"]
            mem = entry["memory_percent"]
            rss = entry["rss_bytes"]
            process_summaries.append(
                {
                    "pid": pid,
                    "name": entry["name"],
                    "cmdline": entry["cmdline"],
                    "samples": len(cpu),
                    "cpu_percent": {
                        "mean": _safe_mean(cpu),
                        "p95": _safe_p95(cpu),
                        "max": max(cpu) if cpu else None,
                    },
                    "memory_percent": {
                        "mean": _safe_mean(mem),
                        "p95": _safe_p95(mem),
                        "max": max(mem) if mem else None,
                    },
                    "rss_bytes": {
                        "mean": _safe_mean(rss),
                        "max": max(rss) if rss else None,
                    },
                }
            )

        return {
            "sample_count": len(self.resources),
            "system_cpu_percent": {
                "mean": _safe_mean(cpu_values),
                "p95": _safe_p95(cpu_values),
                "max": max(cpu_values) if cpu_values else None,
            },
            "system_memory_percent": {
                "mean": _safe_mean(mem_values),
                "p95": _safe_p95(mem_values),
                "max": max(mem_values) if mem_values else None,
            },
            "processes": process_summaries,
        }

    def build_report(self, now_sec: float) -> dict:
        now_sec = float(now_sec)
        topic_summaries = {
            topic: stats.summary(now_sec=now_sec, start_sec=self.start_time_sec)
            for topic, stats in self._topic_stats.items()
        }

        hint_set = {issue.hint for issue in self.latest_issues}
        for event in self.degradation_events:
            for issue in event["issues"]:
                hint = issue.get("hint")
                if hint:
                    hint_set.add(str(hint))

        return {
            "generated_at_utc": _utc_now_iso(),
            "start_time_monotonic_sec": self.start_time_sec,
            "elapsed_sec": float(max(0.0, now_sec - self.start_time_sec)),
            "state": {
                "final": self.state.value,
                "reason": self.state_reason,
                "history": self.state_history,
                "failure_reason": self.failure_reason,
            },
            "required_topics": self.required_topics,
            "topics": topic_summaries,
            "controller": self.controller.summary(),
            "resources": self._build_resource_summary(),
            "diagnostics": {
                "latest_issues": [issue.to_dict() for issue in self.latest_issues],
                "events": self.degradation_events,
                "root_cause_hints": sorted(hint_set),
            },
        }


class RuntimeMonitorNode:
    def __init__(self, machine: RuntimeStateMachine):
        # Lazy ROS imports keep unit tests pure-python.
        import rclpy
        from rclpy.node import Node

        from sj_msg.msg import BoatState, BsplinePath, ControllerState, RotorCommand

        class _NodeImpl(Node):
            def __init__(self, runtime_machine: RuntimeStateMachine):
                super().__init__("runtime_state_machine_monitor")
                self.machine = runtime_machine
                self.create_subscription(BsplinePath, "/planner_ns/path", self._path_cb, 10)
                self.create_subscription(BoatState, "/boat_state", self._boat_cb, 10)
                self.create_subscription(RotorCommand, "/cmd_rotor", self._cmd_cb, 10)
                self.create_subscription(
                    ControllerState,
                    "/controller_ns/controller_state",
                    self._controller_cb,
                    10,
                )

            def _now(self) -> float:
                return float(time.monotonic())

            def _msg_latency_ms(self, msg) -> Optional[float]:
                if not hasattr(msg, "header"):
                    return None
                header = getattr(msg, "header")
                if not hasattr(header, "stamp"):
                    return None
                stamp = getattr(header, "stamp")
                sec = int(getattr(stamp, "sec", 0))
                nanosec = int(getattr(stamp, "nanosec", 0))
                msg_ts = float(sec + nanosec * 1e-9)
                if msg_ts <= 0.0:
                    return None
                now_ros = float(self.get_clock().now().nanoseconds * 1e-9)
                latency_ms = (now_ros - msg_ts) * 1000.0
                if not math.isfinite(latency_ms) or latency_ms < 0.0:
                    return None
                return float(latency_ms)

            def _path_cb(self, _msg: BsplinePath) -> None:
                self.machine.observe_topic("/planner_ns/path", now_sec=self._now())

            def _boat_cb(self, msg: BoatState) -> None:
                self.machine.observe_topic(
                    "/boat_state",
                    now_sec=self._now(),
                    latency_ms=self._msg_latency_ms(msg),
                )

            def _cmd_cb(self, _msg: RotorCommand) -> None:
                self.machine.observe_topic("/cmd_rotor", now_sec=self._now())

            def _controller_cb(self, msg: ControllerState) -> None:
                now_sec = self._now()
                self.machine.observe_topic(
                    "/controller_ns/controller_state",
                    now_sec=now_sec,
                )
                self.machine.observe_controller_state(
                    solve_time_ms=float(msg.solve_time_ms),
                    status=int(msg.status),
                    iterations=int(msg.iter),
                )

        self._rclpy = rclpy
        self.node = _NodeImpl(machine)


def build_default_topic_config() -> List[TopicConfig]:
    return [
        TopicConfig(
            name="/planner_ns/path",
            min_rate_hz=0.02,
            max_jitter_ratio=2.0,
            starvation_sec=30.0,
        ),
        TopicConfig(
            name="/boat_state",
            min_rate_hz=5.0,
            max_jitter_ratio=0.80,
            starvation_sec=1.0,
        ),
        TopicConfig(
            name="/cmd_rotor",
            min_rate_hz=5.0,
            max_jitter_ratio=0.80,
            starvation_sec=1.0,
        ),
        TopicConfig(
            name="/controller_ns/controller_state",
            min_rate_hz=5.0,
            max_jitter_ratio=0.80,
            starvation_sec=1.0,
        ),
    ]


def _build_summary(report: dict) -> str:
    lines: List[str] = []
    lines.append("Runtime State Machine Monitor Summary")
    lines.append(f"  Final state: {report['state']['final']}")
    lines.append(f"  Reason: {report['state']['reason']}")
    lines.append(f"  Elapsed: {report['elapsed_sec']:.2f} s")

    lines.append("\nTopic readiness and timing:")
    for topic in report["required_topics"]:
        ts = report["topics"][topic]
        rate = ts["publish_rate_hz"]
        jitter = ts["jitter_ratio"]
        first = ts["first_seen_offset_sec"]
        last_age = ts["age_since_last_sec"]
        lines.append(
            "  "
            + f"{topic}: count={ts['count']}, first_seen={None if first is None else round(first, 3)}s, "
            + f"rate={None if rate is None else round(rate, 3)}Hz, "
            + f"jitter_ratio={None if jitter is None else round(jitter, 3)}, "
            + f"age_since_last={None if last_age is None else round(last_age, 3)}s"
        )

    controller = report["controller"]
    solve = controller["solve_time_ms"]
    lines.append("\nController stats:")
    lines.append(
        "  "
        + f"samples={controller['samples']}, nonzero_status_ratio={controller['nonzero_status_ratio']}, "
        + f"solve_ms(mean={solve['mean']}, p95={solve['p95']}, max={solve['max']})"
    )

    resources = report["resources"]
    lines.append("\nResources:")
    lines.append(
        "  "
        + f"system_cpu(max={resources['system_cpu_percent']['max']}), "
        + f"system_mem(max={resources['system_memory_percent']['max']}), "
        + f"tracked_processes={len(resources['processes'])}"
    )

    hints = report["diagnostics"]["root_cause_hints"]
    lines.append("\nRoot-cause hints:")
    if hints:
        for hint in hints:
            lines.append(f"  - {hint}")
    else:
        lines.append("  - No degradation hints triggered")

    return "\n".join(lines)


def _default_report_path() -> Path:
    timestamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
    return DEFAULT_REPORT_DIR / f"runtime_state_machine_report_{timestamp}.json"


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Runtime state machine monitor for readiness, timing, and resource diagnostics"
    )
    parser.add_argument("--duration-sec", type=float, default=30.0)
    parser.add_argument("--spin-timeout-sec", type=float, default=0.1)
    parser.add_argument("--resource-sample-sec", type=float, default=1.0)
    parser.add_argument("--startup-grace-sec", type=float, default=2.0)
    parser.add_argument("--startup-timeout-sec", type=float, default=20.0)
    parser.add_argument("--degraded-fail-sec", type=float, default=15.0)
    parser.add_argument("--recovery-hold-sec", type=float, default=2.0)
    parser.add_argument("--solve-warn-ms", type=float, default=20.0)
    parser.add_argument("--solve-fail-ms", type=float, default=60.0)
    parser.add_argument("--cpu-warn-pct", type=float, default=85.0)
    parser.add_argument("--cpu-fail-pct", type=float, default=95.0)
    parser.add_argument("--mem-warn-pct", type=float, default=85.0)
    parser.add_argument("--mem-fail-pct", type=float, default=95.0)
    parser.add_argument("--process-cpu-warn-pct", type=float, default=75.0)
    parser.add_argument("--process-cpu-fail-pct", type=float, default=95.0)
    parser.add_argument("--process-mem-warn-pct", type=float, default=20.0)
    parser.add_argument("--process-mem-fail-pct", type=float, default=35.0)
    parser.add_argument(
        "--report-json",
        type=str,
        default="",
        help="Output report path. Defaults to artifacts/runtime_state_machine_report_<utc>.json",
    )
    parser.add_argument(
        "--summary-txt",
        type=str,
        default="",
        help="Optional summary text output path",
    )
    parser.add_argument(
        "--process-pattern",
        action="append",
        default=[],
        help="Additional process-name/cmdline pattern for per-process resource tracking",
    )
    return parser.parse_args(argv)


def run_monitor(args: argparse.Namespace) -> int:
    try:
        import rclpy
    except Exception as exc:
        print(f"Failed to import rclpy: {exc}", file=sys.stderr)
        return 2

    topic_cfg = build_default_topic_config()
    config = MonitorConfig(
        startup_grace_sec=max(0.0, float(args.startup_grace_sec)),
        startup_timeout_sec=max(0.1, float(args.startup_timeout_sec)),
        degraded_fail_sec=max(0.1, float(args.degraded_fail_sec)),
        recovery_hold_sec=max(0.0, float(args.recovery_hold_sec)),
        solve_time_warn_ms=max(0.0, float(args.solve_warn_ms)),
        solve_time_fail_ms=max(0.0, float(args.solve_fail_ms)),
        cpu_warn_pct=max(0.0, float(args.cpu_warn_pct)),
        cpu_fail_pct=max(0.0, float(args.cpu_fail_pct)),
        mem_warn_pct=max(0.0, float(args.mem_warn_pct)),
        mem_fail_pct=max(0.0, float(args.mem_fail_pct)),
        process_cpu_warn_pct=max(0.0, float(args.process_cpu_warn_pct)),
        process_cpu_fail_pct=max(0.0, float(args.process_cpu_fail_pct)),
        process_mem_warn_pct=max(0.0, float(args.process_mem_warn_pct)),
        process_mem_fail_pct=max(0.0, float(args.process_mem_fail_pct)),
        topics=topic_cfg,
    )

    machine = RuntimeStateMachine(config=config)
    sampler = ProcessSampler(process_patterns=(args.process_pattern or None))

    duration_sec = max(0.1, float(args.duration_sec))
    resource_sample_sec = max(0.1, float(args.resource_sample_sec))
    spin_timeout_sec = max(0.01, float(args.spin_timeout_sec))

    rclpy.init(args=[])
    monitor_node = RuntimeMonitorNode(machine)
    node = monitor_node.node

    start_sec = machine.start_time_sec
    next_resource_sec = start_sec
    deadline_sec = start_sec + duration_sec

    exit_code = 0
    try:
        while rclpy.ok():
            now_sec = time.monotonic()
            if now_sec >= next_resource_sec:
                machine.observe_resource_sample(sampler.sample(now_sec=now_sec))
                next_resource_sec += resource_sample_sec

            remaining = deadline_sec - now_sec
            if remaining <= 0.0:
                break

            rclpy.spin_once(node, timeout_sec=min(spin_timeout_sec, remaining))
            machine.tick(now_sec=time.monotonic())

            if machine.state == MonitorState.FAILED:
                exit_code = 1
                break

        end_sec = time.monotonic()
        machine.tick(now_sec=end_sec)
        if machine.state != MonitorState.FAILED:
            machine.mark_complete(now_sec=end_sec)

        report = machine.build_report(now_sec=end_sec)
        report_path = Path(args.report_json).expanduser() if args.report_json else _default_report_path()
        report_path.parent.mkdir(parents=True, exist_ok=True)
        report_path.write_text(json.dumps(report, indent=2), encoding="utf-8")

        summary = _build_summary(report)
        print(summary)
        print(f"\nJSON report written to: {report_path}")

        if args.summary_txt:
            summary_path = Path(args.summary_txt).expanduser()
            summary_path.parent.mkdir(parents=True, exist_ok=True)
            summary_path.write_text(summary + "\n", encoding="utf-8")
            print(f"Summary written to: {summary_path}")

    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass

    return exit_code


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    return run_monitor(args)


if __name__ == "__main__":
    raise SystemExit(main())
