from __future__ import annotations

import importlib.util
import sys
from pathlib import Path


def _load_monitor_module():
    repo_root = Path(__file__).resolve().parents[3]
    module_path = repo_root / "scripts" / "system_runtime_state_machine.py"
    spec = importlib.util.spec_from_file_location("system_runtime_state_machine", module_path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


monitor = _load_monitor_module()


def _topic_cfg(starvation_sec: float = 1.0):
    return [
        monitor.TopicConfig(
            name="/planner_ns/path",
            min_rate_hz=0.0,
            max_jitter_ratio=10.0,
            starvation_sec=starvation_sec,
        ),
        monitor.TopicConfig(
            name="/boat_state",
            min_rate_hz=0.0,
            max_jitter_ratio=10.0,
            starvation_sec=starvation_sec,
        ),
        monitor.TopicConfig(
            name="/cmd_rotor",
            min_rate_hz=0.0,
            max_jitter_ratio=10.0,
            starvation_sec=starvation_sec,
        ),
        monitor.TopicConfig(
            name="/controller_ns/controller_state",
            min_rate_hz=0.0,
            max_jitter_ratio=10.0,
            starvation_sec=starvation_sec,
        ),
    ]


def test_state_transitions_startup_to_active_to_complete():
    cfg = monitor.MonitorConfig(
        startup_grace_sec=1.0,
        startup_timeout_sec=5.0,
        degraded_fail_sec=2.0,
        recovery_hold_sec=0.2,
        topics=_topic_cfg(starvation_sec=5.0),
    )
    sm = monitor.RuntimeStateMachine(cfg, start_time_sec=0.0)

    sm.tick(now_sec=0.5)
    assert sm.state == monitor.MonitorState.STARTUP

    sm.tick(now_sec=1.1)
    assert sm.state == monitor.MonitorState.WAITING_TOPICS

    for idx, topic in enumerate(sm.required_topics):
        sm.observe_topic(topic, now_sec=1.2 + idx * 0.01)

    sm.tick(now_sec=1.3)
    assert sm.state == monitor.MonitorState.ACTIVE

    sm.mark_complete(now_sec=3.0)
    assert sm.state == monitor.MonitorState.COMPLETE

    states = [entry["state"] for entry in sm.state_history]
    assert states == [
        "STARTUP",
        "WAITING_TOPICS",
        "ACTIVE",
        "COMPLETE",
    ]


def test_startup_timeout_fails_when_required_topics_missing():
    cfg = monitor.MonitorConfig(
        startup_grace_sec=0.5,
        startup_timeout_sec=1.5,
        degraded_fail_sec=1.0,
        recovery_hold_sec=0.2,
        topics=_topic_cfg(starvation_sec=5.0),
    )
    sm = monitor.RuntimeStateMachine(cfg, start_time_sec=0.0)

    sm.observe_topic("/boat_state", now_sec=0.3)
    sm.tick(now_sec=0.6)
    assert sm.state == monitor.MonitorState.WAITING_TOPICS

    sm.tick(now_sec=1.6)
    assert sm.state == monitor.MonitorState.FAILED
    assert "startup timeout waiting for required topics" in (sm.failure_reason or "")
    assert "/planner_ns/path" in (sm.failure_reason or "")


def test_topic_starvation_causes_degraded_then_recovers():
    cfg = monitor.MonitorConfig(
        startup_grace_sec=0.1,
        startup_timeout_sec=2.0,
        degraded_fail_sec=2.0,
        recovery_hold_sec=0.2,
        topics=_topic_cfg(starvation_sec=0.5),
    )
    sm = monitor.RuntimeStateMachine(cfg, start_time_sec=0.0)

    sm.tick(now_sec=0.1)
    assert sm.state == monitor.MonitorState.WAITING_TOPICS

    for topic in sm.required_topics:
        sm.observe_topic(topic, now_sec=0.11)

    sm.tick(now_sec=0.12)
    assert sm.state == monitor.MonitorState.ACTIVE

    sm.observe_topic("/planner_ns/path", now_sec=0.30)
    sm.observe_topic("/boat_state", now_sec=0.30)
    sm.observe_topic("/controller_ns/controller_state", now_sec=0.30)

    sm.tick(now_sec=0.85)
    assert sm.state == monitor.MonitorState.DEGRADED
    issue_codes = {issue.code for issue in sm.latest_issues}
    assert "topic_starvation_cmd_rotor" in issue_codes

    for topic in sm.required_topics:
        sm.observe_topic(topic, now_sec=0.90)

    sm.tick(now_sec=1.00)
    assert sm.state == monitor.MonitorState.DEGRADED
    assert sm.latest_issues == []

    sm.tick(now_sec=1.21)
    assert sm.state == monitor.MonitorState.ACTIVE


def test_solver_and_resource_pressure_degrades_and_then_fails():
    cfg = monitor.MonitorConfig(
        startup_grace_sec=0.1,
        startup_timeout_sec=2.0,
        degraded_fail_sec=0.5,
        recovery_hold_sec=0.2,
        solve_time_warn_ms=20.0,
        solve_time_fail_ms=40.0,
        cpu_warn_pct=80.0,
        cpu_fail_pct=90.0,
        mem_warn_pct=80.0,
        mem_fail_pct=90.0,
        process_cpu_warn_pct=70.0,
        process_cpu_fail_pct=90.0,
        process_mem_warn_pct=10.0,
        process_mem_fail_pct=20.0,
        topics=_topic_cfg(starvation_sec=10.0),
    )
    sm = monitor.RuntimeStateMachine(cfg, start_time_sec=0.0)

    sm.tick(now_sec=0.1)
    for topic in sm.required_topics:
        sm.observe_topic(topic, now_sec=0.12)
    sm.tick(now_sec=0.2)
    assert sm.state == monitor.MonitorState.ACTIVE

    for _ in range(8):
        sm.observe_controller_state(solve_time_ms=75.0, status=1, iterations=20)

    sample = monitor.ResourceSample(
        timestamp_sec=0.3,
        system_cpu_percent=96.0,
        system_memory_percent=94.0,
        processes=[
            monitor.ProcessUsageSample(
                pid=4242,
                name="controller_node",
                cmdline="ros2 run sj_controller controller_node",
                cpu_percent=97.0,
                memory_percent=25.0,
                rss_bytes=1_000_000,
            )
        ],
    )
    sm.observe_resource_sample(sample)

    for topic in sm.required_topics:
        sm.observe_topic(topic, now_sec=0.25)

    sm.tick(now_sec=0.3)
    assert sm.state == monitor.MonitorState.DEGRADED

    issue_codes = {issue.code for issue in sm.latest_issues}
    assert "controller_solver_delay" in issue_codes
    assert "controller_nonzero_status" in issue_codes
    assert "system_cpu_pressure" in issue_codes
    assert "system_memory_pressure" in issue_codes
    assert "process_cpu_hotspot_4242" in issue_codes
    assert "process_memory_hotspot_4242" in issue_codes

    sm.tick(now_sec=0.9)
    assert sm.state == monitor.MonitorState.FAILED
    assert "persistent critical degradation" in (sm.failure_reason or "")
