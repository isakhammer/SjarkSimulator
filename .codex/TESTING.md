# Testing

## Conventions and frames
The codebase follows ENU/FLU conventions throughout:

- World frame: +x east, +y north, +z up (ENU).
- Body frame: +x forward, +y left, +z up (FLU).
- Yaw: positive counterclockwise (left turn).
- B-spline Frenet frame uses the left normal `(-ty, tx)` so `cte > 0` means the
  vessel is to port/left of the path tangent.
- Path yaw from a tangent uses `psi_path = atan2(t_y, t_x)`.

When changing sign conventions or frame mappings, update the simulator,
controller, utilities, and tests together.

## Regression tests for sign conventions
These tests guard against "turns the wrong way" regressions:

- `src/sj_utils/tests/test_bspline.py`:
  validates the B-spline Frenet frame and that `cte` matches the left-normal
  convention on a circular path.
- `src/sj_utils/tests/test_enu_projection.py`:
  checks that ProjectionTracker kinematic prediction uses ENU conventions.
- `src/sj_controller/test/test_los_enu.py`:
  validates LOS heading math and ENU yaw conversions.
- `src/sj_sim/test/test_enu_conventions.py`:
  validates ENU kinematics for 3DOF and quaternion yaw rotations.
- `src/sj_launch/test/test_path_following_3dof_launch.py`:
  launches the 3DOF sim + controller and asserts that the yaw-rate sign matches
  the local path direction inferred from the spline tangent.
- `src/sj_launch/test/test_path_following_6dof_launch.py`:
  same as above for the 6DOF sim.

These tests are intended to catch mismatches between path geometry and the
controller/simulator under ENU/FLU conventions.

## Path-tracking acceptance argument (lsc6)
For `lsc6` challenge-path runs, tracking quality should be evaluated with
average cross-track error (CTE) as a primary argument:

- Target: `cte_mean ~= 1.0 m`.
- Practical interpretation: if average CTE is materially above `1.0 m`, the
  vessel is considered off-track/unstable for this scenario.
- Suggested hard fail threshold for automated checks: `cte_mean > 1.5 m`.

When reporting regressions, include run duration and both `cte_mean` and
`cte_post_mean` so short transient improvements do not hide long-horizon drift.

### Benchmark profile (recommended)
Use this as a repeatable benchmark profile for `lsc6`:

- Primary KPI: `cte_mean <= 1.0 m` (target quality).
- Secondary guard: `cte_post_mean <= 1.5 m` (long-horizon stability).
- Required safety: `solver_status_ok_ratio >= 0.95`.

If primary KPI fails but secondary/safety pass, treat as degraded quality (not
catastrophic). If secondary or safety fails, treat as unstable/regression.

### Duration robustness (recommended analytical check)
Longer runs can degrade even when short runs look good. Add this explicit
runtime-degradation check to long-horizon evidence:

- Use `scripts/compute_runtime_degradation.py` on each rosbag.
- Compare early window (`5-15s`) vs late window (`last 10s`) moving-average CTE.
- Compare early vs late `u/ref_u` ratio to detect slowdown/stall drift.

Suggested acceptance guardrails:

- `ma_mean_global <= 1.0 m`.
- `ma_under_target_ratio_late >= 0.8` for target `cte_target=1.0`.
- `ma_late_minus_early <= 0.3 m` (bounded degradation).
- `u_ref_ratio_late` should stay within a practical band of the chosen benchmark
  speed tracking (for example `0.85-1.25` unless scenario-specific limits are
  documented).

If late-window metrics fail while early-window metrics pass, classify as
duration-instability rather than a transient tracking issue.

## Running tests
Use the Docker harness to build and test everything:

```bash
./test_docker.sh
```

This runs the LaTeX build and all package tests (including the launch tests).

## ROS runtime queueing requirement
Queueing discipline is essential when running ROS applications in this project:

- Do not start overlapping `lsc`/`lsc6` runs against the same workspace.
- Serialize rosbag-producing runs (one recorder session at a time).
- Treat concurrent launch stacks as invalid for benchmark results unless they
  are explicitly isolated by namespace/resources.
- This applies even across different Docker containers: shared ROS discovery
  and IP/network transport can cross-couple runs and corrupt timing/metrics.

If queueing is violated, timing/callback backlog can distort controller and
tracking metrics, and the run should be treated as non-comparable.

### Parallel ROS testing on one machine (proposed)
To run multiple ROS test stacks in parallel on the same machine (including
different Docker containers), each stack should be isolated at middleware and
resource level:

- Assign a unique `ROS_DOMAIN_ID` per stack.
- Keep container network namespaces isolated (avoid shared host networking for
  concurrent runs).
- Use per-stack unique output paths (`rosbag`, logs, artifacts).
- Pin CPU/memory budgets per container to reduce timing interference.
- Keep namespace separation in launch files (`/sim_ns_*`, `/controller_ns_*`,
  `/planner_ns_*`) so topics do not collide.

Recommended acceptance rule for parallel runs:

- Only compare metrics from runs that document their isolation tuple:
  `(container_id, ROS_DOMAIN_ID, namespace_prefix, bag_dir, CPU pin set)`.

Without these isolation controls, parallel execution should be treated as
debug-only, not benchmark-quality evidence.
