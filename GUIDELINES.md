# 6DOF + MPC Execution Guidelines

These guidelines define how to execute the strategy in this repository with repeatable evidence and low regression risk.

## 1. Scope and Ownership
- Primary system: `sj_sim` + `sj_controller` + `sj_launch` + `sj_planner` + `sj_viz`.
- Primary config: `src/sj_launch/config/sim_controller_params_6dof.yaml`.
- Primary launch entrypoint: `src/sj_launch/launch/sim_controller_6dof_launch.py`.
- Primary artifacts folder: `artifacts/`.

## 2. Working Mode (Always)
1. Build from repo root with overlay semantics:
```bash
colcon build --symlink-install
source install/setup.bash
```
2. Prefer containerized runs when acados/ROS dependencies are involved.
3. Keep generated output out of commits (`build/`, `install/`, `log/`) unless explicitly needed for analysis evidence.

## 3. Required Validation by Change Type

## 3.1 If you modify `src/sj_sim/**`
Required:
```bash
bash scripts/test_phased_fast.sh
colcon test --packages-select sj_sim --event-handlers console_direct+
colcon test --packages-select sj_launch --pytest-args -k "sim_6dof_launch or path_following_6dof_launch" --event-handlers console_direct+
```
Evidence to record:
- integrator behavior and stability notes (`src/sj_sim/tools/benchmark_integrators.py` if relevant)
- yaw-sign and ENU convention checks remain green

## 3.2 If you modify `src/sj_controller/**`
Required:
```bash
bash scripts/test_phased_fast.sh
colcon test --packages-select sj_controller --event-handlers console_direct+
colcon test --packages-select sj_launch --pytest-args -k "pipeline_launch or path_following_6dof_launch or path_following_complex_launch or mpc_visualization_topics_6dof_launch" --event-handlers console_direct+
```
Evidence to record:
- solver status ratio
- `solve_time_ms` distribution
- command saturation ratio and fallback behavior

## 3.3 If you modify `src/sj_planner/**` or path projection logic in `src/sj_utils/**`
Required:
```bash
colcon test --packages-select sj_utils sj_planner --event-handlers console_direct+
colcon test --packages-select sj_launch --pytest-args -k "pipeline_launch or path_following_6dof_launch or path_following_complex_launch" --event-handlers console_direct+
```
Evidence to record:
- projection continuity (`ProjectionTracker`) under closed/open paths
- CTE and heading-error impact on COMPLEX path test

## 3.4 If you modify launch/viz (`src/sj_launch/**`, `src/sj_viz/**`)
Required:
```bash
colcon test --packages-select sj_launch sj_viz --event-handlers console_direct+
colcon test --packages-select sj_launch --pytest-args -k "pipeline_launch or sim_6dof_launch or mpc_visualization_topics_6dof_launch" --event-handlers console_direct+
```
Evidence to record:
- required topics publish and update multiple times
- TF and marker/topic validity preserved

## 4. Data and Identification Protocol

## 4.1 Required logged signals
Minimum fields per run (from `/boat_state`, `/controller_state`, `/cmd_rotor`):
- pose/attitude: `x,y,z,qw,qx,qy,qz,roll,pitch,yaw`
- velocities: `u,v,w,p,q,r`
- accelerations: `u_dot,v_dot,w_dot,p_dot,q_dot,r_dot`
- force decomposition: `tau_*`, `damping_*`, `coriolis_rb_*`, `coriolis_a_*`, `restoring_*`
- control diagnostics: `status, solve_time_ms, cost, cmd_thrust, cmd_delta`

## 4.2 Maneuver set for parameter ID
Use at least:
1. straight thrust ramp (surge fit)
2. coast-down (drag fit)
3. constant-delta left/right circles (yaw/sway coupling)
4. steering reversals (rate and sign behavior)

Store outputs in:
- `artifacts/id/<YYYYMMDD>/raw/*.csv`
- `artifacts/id/<YYYYMMDD>/report.md`

## 4.3 Acceptance for ID update
- Held-out normalized RMSE <= 15% for targeted channels.
- Updated parameter file committed with traceable artifact reference.

## 5. Runtime Metrics and Gates

Track these in every integrated benchmark batch:
- `status_ok_ratio`: target `>= 0.98`
- `solve_time_ms` p95: target `<= 20 ms`
- `controller_loop_time_ms` p95: target `<= 20 ms`
- `command_bound_violation_count`: target `0`
- startup post-ready command and motion (`test_mpc_visualization_topics_6dof_launch.py`): `<= 1.0 s`

Recommended startup artifact path:
- `artifacts/startup_benchmark_6dof.json`

## 6. Experiment Workflow
1. Baseline first (no code changes): run fast + launch gates.
2. Single-variable changes only (one model/control dimension at a time).
3. Run offline stress loops (`scripts/mpc_fossen_benchmark.py`) before full launch tests.
4. Run failure-protocol analysis (`scripts/safety_protocol_analysis.py`) before merge/release freezes.
5. Save all benchmark outputs under `artifacts/` with date and config hash.

## 7. Risk Controls (Must Keep)
- Keep `clamp_rotor_command(...)` zero fallback semantics intact on nonzero solver status or non-finite command.
- Keep actuator hard limits synchronized between config and controller checks.
- Preserve ENU/FLU frame conventions; any conversion toggle change requires corresponding tests.
- Do not couple visualization nodes back into control or simulation paths.

## 8. Definition of Done for Major Changes
A change is done only if all are true:
1. Required tests for touched packages pass.
2. No regression in mandatory launch metrics.
3. New behavior has artifact evidence in `artifacts/`.
4. Parameter/config changes are traceable to a report or benchmark.
5. Residual risks and follow-ups are documented in the PR/commit message.

## 9. Release Candidate Checklist
Run in order:
```bash
bash scripts/test_phased_fast.sh
colcon test --packages-select sj_sim sj_controller sj_launch sj_planner sj_viz --event-handlers console_direct+
colcon test-result --verbose
```
Optional hardening gates:
```bash
SJ_ENABLE_FULL_CIRCLE_TEST=1 colcon test --packages-select sj_launch --pytest-args -k path_following_6dof_launch --event-handlers console_direct+
```

Promote to release-candidate only when all mandatory gates are green and artifacts are updated.
