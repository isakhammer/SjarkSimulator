# Scripts

## `system_runtime_state_machine.py`
Runtime monitor for ROS readiness, message flow timing, solver delays, and resource pressure.

### What it monitors
- State machine: `STARTUP -> WAITING_TOPICS -> ACTIVE -> DEGRADED -> FAILED/COMPLETE`
- Required topics:
  - `/planner_ns/path`
  - `/boat_state`
  - `/cmd_rotor`
  - `/controller_ns/controller_state`
- Topic metrics: first seen, rate, jitter, starvation age
- Controller metrics from `ControllerState`: solve-time stats, nonzero-status ratio
- Resources:
  - system CPU/memory
  - per-process CPU/memory for matching node processes (if discoverable via `psutil`)

### Run
```bash
python3 scripts/system_runtime_state_machine.py --duration-sec 45
```

### Useful flags
- `--report-json artifacts/runtime_monitor.json`
- `--summary-txt artifacts/runtime_monitor_summary.txt`
- `--resource-sample-sec 0.5`
- `--solve-warn-ms 20 --solve-fail-ms 60`
- `--cpu-warn-pct 85 --cpu-fail-pct 95`
- `--mem-warn-pct 85 --mem-fail-pct 95`
- `--process-pattern planner_node` (repeatable)

### Output
- Writes a structured JSON report to `artifacts/` by default.
- Prints a compact human-readable summary to stdout.
