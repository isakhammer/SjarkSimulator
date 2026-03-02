# Scripts

## `analyze_tracking_bag.py`
Analyze tracking drift from a ROS2 bag using:
- `/boat_state`
- `/controller_ns/controller_state`
- `/cmd_rotor` (optional diagnostics)

### Run
```bash
# Source workspace so sj_msg interfaces are importable.
source /root/code/install/setup.bash
python3 scripts/analyze_tracking_bag.py /path/to/bag
```

### Useful flags
- Write JSON report:
```bash
python3 scripts/analyze_tracking_bag.py /path/to/bag \
  --report-json artifacts/tracking_report.json
```
- Enforce thresholds and fail CI on regression:
```bash
python3 scripts/analyze_tracking_bag.py /path/to/bag --assert
```
- Enforce post-window sample presence explicitly:
```bash
python3 scripts/analyze_tracking_bag.py /path/to/bag --assert \
  --post-window-sec 15 \
  --fail-on-missing-post-window
```
- Override thresholds:
```bash
python3 scripts/analyze_tracking_bag.py /path/to/bag --assert \
  --max-cte-mean 1.8 \
  --max-cte-max 6.0 \
  --max-cte-mean-post 1.2 \
  --max-cte-max-post 4.0 \
  --min-solver-ok-ratio 0.98 \
  --max-thrust-mismatch-mean 6.0 \
  --max-thrust-mismatch-max 15.0
```

## `run_lsc6_post_analysis.sh`
Run `lsc6`, then post-analyze the newest generated bag.
The script uses a workspace lock to prevent concurrent runs.

### Run
```bash
scripts/run_lsc6_post_analysis.sh
```

### Useful flags
- Pass args to `lsc6` after `--`:
```bash
scripts/run_lsc6_post_analysis.sh -- --PATH=CIRCLE duration=30
```
- Assert analysis thresholds:
```bash
scripts/run_lsc6_post_analysis.sh --assert
```
- Custom report path:
```bash
scripts/run_lsc6_post_analysis.sh --report-json artifacts/circle_report.json -- --PATH=CIRCLE
```

Shortcut:
```bash
scripts/run_analysis.sh
```

## `compute_runtime_degradation.py`
Quantify long-run degradation by comparing early vs late tracking and progression
from a rosbag.

### Run
```bash
source /root/code/install/setup.bash
python3 scripts/compute_runtime_degradation.py /path/to/bag
```

### Useful flags
- Custom windows:
```bash
python3 scripts/compute_runtime_degradation.py /path/to/bag \
  --ma-window-sec 5 \
  --early-start-sec 5 --early-end-sec 15 \
  --late-sec 10
```
- Custom CTE target and JSON output:
```bash
python3 scripts/compute_runtime_degradation.py /path/to/bag \
  --cte-target 1.0 \
  --report-json artifacts/runtime_degradation.json
```

This script reports:
- global and windowed moving-average CTE,
- late-vs-early CTE drift (`ma_late_minus_early`, `ma_late_over_early`),
- early/late surge-vs-reference ratios (`u_ref_ratio_*`) to catch
  runtime slowdown/stall behavior.

## `safety_protocol_analysis.py`
Compare baseline and candidate runtime safety test protocols by simulating
controller+plant behavior and injecting regression cases.

### Run
```bash
python3 scripts/safety_protocol_analysis.py \
  --config src/sj_launch/config/sim_controller_params_6dof.yaml
```

### Output
- Prints a protocol comparison summary to stdout.
- Writes JSON reports under `artifacts/` (override with script flags).

## `plot_trajectory.py`
Quick offline trajectory probe for `Boat3DOF` under piecewise command inputs.

### Run
```bash
python3 scripts/plot_trajectory.py \
  --duration 30 \
  --thrust-1 20 --delta-1 0.0 \
  --switch-time 15 \
  --thrust-2 20 --delta-2 -0.35 \
  --output artifacts/trajectory_plot.png
```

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
