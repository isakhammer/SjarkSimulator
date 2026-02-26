# 6DOF Simulator + MPC Strategy (Repo-Specific)

## 1. Current System Reality

### 1.1 Stack map (as implemented now)
- `src/sj_sim/sj_sim/fossen.py`: 6DOF rigid-body + added-mass + damping + restoring model with quaternion kinematics and selectable integrators (`euler`, `rk4`, `expmap`).
- `src/sj_sim/sj_sim/sim_node.py`: runtime plant node. Subscribes `/cmd_rotor`, applies thrust/delta saturation and steering-rate limits, publishes:
  - `/boat_state` (`sj_msg/BoatState`) with full force/moment decomposition.
  - `/boat_state_full` (`Float32MultiArray`) with `[x,y,z,qw,qx,qy,qz,u,v,w,p,q,r]`.
  - `/odom` (`nav_msgs/Odometry`).
- `src/sj_controller/sj_controller/simple_mpc.py`: acados MPC on a 6-state planar model (`[x,y,psi,u,v,r]`) with SQP-RTI, input constraints, optional tube tightening.
- `src/sj_controller/sj_controller/controller_node.py`: consumes `/boat_state` and path (`BsplinePath`), tracks spline projection with lookahead, publishes:
  - `/cmd_rotor` (`RotorCommand`)
  - `/controller_ns/controller_state` (`ControllerState`)
  - `/controller_ns/mpc_pred_path`, `/controller_ns/mpc_pred_markers`
  - Safety fallback is active: solver failure or non-finite command => zero command.
- `src/sj_planner/sj_planner/planner_node.py`: publishes closed/open B-spline tracks (`CHALLENGE`, `CIRCLE`, `STRAIGHT`, `SQUIRCLE`, `COMPLEX`, `SQUARE_SINUS`).
- `src/sj_viz/sj_viz/viz_node.py`, `tf_node.py`: visualization-only consumers; publish trace, planner path marker, MPC ref marker, debug force/moment markers, and map->base TF.
- `src/sj_launch/launch/sim_controller_6dof_launch.py`: integrated stack launch (planner + controller + sim + viz + optional RViz/PlotJuggler); sim delayed by 3 seconds.

### 1.2 Testing signal currently available
- Fast phased gate: `scripts/test_phased_fast.sh`
  - `src/sj_controller/test/test_controller_command_safety.py`
  - `src/sj_controller/test/test_mpc_phases.py`
  - `src/sj_sim/test/test_fossen_phases.py`
- Controller unit/phase coverage:
  - `src/sj_controller/test/test_mpc_controller.py`
  - `src/sj_controller/test/test_acados_smoke_node_launch.py`
- Simulation physics coverage:
  - `src/sj_sim/test/test_fossen_math.py`, `test_fossen_model.py`, `test_fossen_integrators.py`, `test_rotor_model.py`, `test_enu_conventions.py`
- Launch/integration coverage:
  - `src/sj_launch/test/test_pipeline_launch.py`
  - `src/sj_launch/test/test_sim_6dof_launch.py`
  - `src/sj_launch/test/test_path_following_6dof_launch.py`
  - `src/sj_launch/test/test_path_following_complex_launch.py`
  - `src/sj_launch/test/test_mpc_visualization_topics_6dof_launch.py`
- Bench/analysis scripts:
  - `scripts/mpc_fossen_benchmark.py`
  - `scripts/safety_protocol_analysis.py`
  - `src/sj_sim/tools/benchmark_integrators.py`

### 1.3 Strong signals and clear gaps
Strong signals:
- Core 6DOF math invariants are tested (skew symmetry, power-preserving Coriolis, quaternion and integrator behavior).
- End-to-end launch tests already enforce motion, path-following quality, solver status, and non-oscillation metrics.
- Safety fallback path is tested and active.

Gaps blocking realism/robustness:
- MPC prediction model is still simplified relative to runtime 6DOF physics; model mismatch is structural, not only parametric.
- Physical parameters in `src/sj_launch/config/sim_controller_params_6dof.yaml` are mostly nominal defaults (added mass/restoring offsets near zero).
- Planner and viz mostly have lint checks; minimal behavior/performance gates.
- Startup artifact (`artifacts/startup_benchmark_6dof.json`) shows controller-ready to motion is good, but end-to-end startup remains high due to solver init/launch sequencing.
- No standardized identification dataset and no formal parameter provenance record.

## 2. Program Objective
Deliver a robust 6DOF simulator + MPC stack where:
- Model realism is supported by identifiable parameters and repeatable evidence.
- MPC remains stable under path complexity and injected perturbations.
- Safety behavior is deterministic under solver failures and degraded conditions.
- Validation is executable from repo scripts/tests with explicit pass thresholds.

## 3. Measurable Targets (Program-Level)

### 3.1 Plant realism targets
- Quaternion norm error from unity: `<= 1e-3` during long runs.
- No unbounded energy growth in damped zero-input tests.
- Fitted hydrodynamic/damping/restoring parameters produce:
  - surge/yaw maneuver fit error (normalized RMSE) `<= 15%` on held-out scenarios.
  - correct yaw sign and symmetry under `delta` sign swap.

### 3.2 Control robustness targets
- Controller status OK ratio on integrated path tests: `>= 0.98`.
- `/cmd_rotor` always finite and within configured bounds.
- Long-horizon oscillation metrics meet or beat current `test_path_following_6dof_launch.py` limits.

### 3.3 System targets
- Post-ready startup gate (already enforced): command + forward motion `<= 1.0 s`.
- End-to-end startup target (new): launch start to first forward motion `<= 5.0 s` on warmed image.
- Integrated path metrics:
  - COMPLEX path mean CTE `<= 4.0 m`, max CTE `<= 10.0 m`.
  - Mean heading error `<= 1.6 rad`, max heading error `<= 3.2 rad`.

## 4. Execution Plan (Do This In Order)

## Phase 0 - Baseline Freeze and Instrumentation (first)
Goal: establish an immutable baseline before model/control changes.

Actions:
1. Run and store baseline outputs:
```bash
bash scripts/test_phased_fast.sh
colcon test --packages-select sj_sim sj_controller sj_launch --event-handlers console_direct+
colcon test-result --verbose
```
2. Re-run startup benchmark test and archive:
```bash
colcon test --packages-select sj_launch --pytest-args -k mpc_visualization_topics_6dof_launch --event-handlers console_direct+
```
3. Snapshot current metrics and config:
- `artifacts/startup_benchmark_6dof.json`
- `src/sj_launch/config/sim_controller_params_6dof.yaml`

Gate:
- All currently non-optional tests pass.
- Baseline artifacts archived in `artifacts/baseline_<date>/`.

## Phase 1 - Data and Parameter Identification
Goal: replace guessed plant parameters with traceable estimates.

Actions:
1. Define maneuver set (sim-only and integrated):
- straight thrust ramps
- left/right constant-delta turns
- coast-down (zero thrust)
- zig-zag steering reversals
2. Log required signals from `/boat_state` and `/controller_state`:
- state: `x,y,z,q*,u,v,w,p,q,r`
- derivatives: `u_dot..r_dot`
- force decomposition: `tau_*`, `damping_*`, `coriolis_*`, `restoring_*`
- controller: `status, solve_time_ms, cmd_*`
3. Use `scripts/mpc_fossen_benchmark.py` for repeatable offline loops and write CSV per run.
4. Record identified parameters and confidence bounds into a versioned report under `artifacts/id/<date>/`.

Gate:
- Parameter report exists with maneuver coverage and fit metrics.
- `sim_controller_params_6dof.yaml` updates include provenance comments or linked report.

## Phase 2 - 6DOF Model Realism Hardening
Goal: upgrade plant fidelity without losing numerical robustness.

Actions:
1. Update `Fossen6DOF` terms using identified params:
- added mass (`added_mass_*`)
- linear/quadratic damping (`Xu...Nrr`)
- restoring offsets (`r_g_*`, `r_b_*`, `weight`, `buoyancy`)
2. Add missing physics only with tests first (current/wind/wave terms should be feature-flagged).
3. Keep `expmap` as default integrator unless benchmark proves an alternative.
4. Extend test coverage in `src/sj_sim/test/` for new force terms and failure modes.

Gate:
- Existing sim tests pass + new physics tests pass.
- `src/sj_sim/tools/benchmark_integrators.py` shows no regression in orthonormality/stability for chosen default.

## Phase 3 - MPC Model Alignment and Robustification
Goal: reduce model mismatch and raise closed-loop robustness.

Actions:
1. Align prediction model in `simple_mpc.py` with 6DOF-derived reduced-order dynamics (not just decoupled planar surrogate).
2. Make coupling usage explicit and tested (parameter currently present in config but not a strong runtime discriminator).
3. Tune weights/bounds/lookahead jointly with updated plant; keep safety fallback unchanged.
4. Enforce runtime budgets via existing warning knobs:
- `runtime_warn_solve_time_ms`
- `runtime_warn_loop_time_ms`
5. Add/extend tests in `src/sj_controller/test/` for:
- bounded behavior under mismatch
- recovery after transient solver failure

Gate:
- `test_mpc_controller.py`, `test_mpc_phases.py`, `test_controller_command_safety.py` pass.
- Solver success ratio >= 98% in integrated runs.
- No command bound violations.

## Phase 4 - Planner/Launch/Viz Integration Robustness
Goal: make whole-stack behavior predictable across scenarios.

Actions:
1. Keep planner path generation deterministic and projection-friendly; validate all path types from `planner_node.py`.
2. Validate launch sequencing in `sim_controller_6dof_launch.py` for startup latency and dependency readiness.
3. Keep viz/tf strictly listener-only; ensure no control coupling.
4. Preserve and tighten launch tests:
- `test_pipeline_launch.py`
- `test_sim_6dof_launch.py`
- `test_path_following_6dof_launch.py`
- `test_path_following_complex_launch.py`
- `test_mpc_visualization_topics_6dof_launch.py`

Gate:
- All launch tests pass in default mode.
- Optional full-lap gate (`SJ_ENABLE_FULL_CIRCLE_TEST=1`) passes before release freeze.

## Phase 5 - Stress, Fault Injection, and Protocol Validation
Goal: prove robustness under expected failures.

Actions:
1. Run `scripts/safety_protocol_analysis.py` with nominal and injected regressions.
2. Execute parameter perturbation sweeps (+/- variation on damping/mass/latency).
3. Include injected solver nonzero-status periods and verify safe-zero command fallback behavior.
4. Track flaky rate over repeated runs (minimum 20 repeats for critical scenarios).

Gate:
- Candidate protocol detects all injected regressions with acceptable false-positive rate.
- Flaky failure rate < 5% over repeated launch tests.

## Phase 6 - Release Gate and Freeze
Goal: freeze a reproducible, high-confidence stack.

Actions:
1. Run full gate matrix (fast + unit + integration + stress).
2. Freeze:
- `src/sj_launch/config/sim_controller_params_6dof.yaml`
- benchmark artifacts in `artifacts/`
- strategy/guidelines updates
3. Record known limits and deferred items.

Gate:
- All mandatory gates pass.
- Signed summary with metrics, artifacts, and residual risks.

## 5. Validation Matrix (Minimum Required)

Fast gate (every change):
```bash
bash scripts/test_phased_fast.sh
```

MPC + sim core:
```bash
colcon test --packages-select sj_controller sj_sim --event-handlers console_direct+
```

Launch behavior:
```bash
colcon test --packages-select sj_launch --pytest-args -k "pipeline_launch or sim_6dof_launch or path_following_6dof_launch or path_following_complex_launch or mpc_visualization_topics_6dof_launch" --event-handlers console_direct+
```

Optional long/full gates:
```bash
SJ_ENABLE_FULL_CIRCLE_TEST=1 colcon test --packages-select sj_launch --pytest-args -k path_following_6dof_launch --event-handlers console_direct+
```

## 6. Immediate Next Actions (what to do first)
1. Complete Phase 0 baseline capture and archive outputs under `artifacts/baseline_<date>/`.
2. Implement Phase 1 maneuver logging protocol and run first ID dataset batch.
3. Update `sim_controller_params_6dof.yaml` from ID results before touching MPC weights.
4. Start Phase 3 only after Phase 2 gate is green.

## 7. Main Risks and Mitigations
- Risk: MPC solver instability with higher-fidelity model.
  - Mitigation: staged model alignment, keep fallback zero-command path mandatory.
- Risk: overfitting tuning to one path type.
  - Mitigation: enforce multi-path suite (`STRAIGHT`, `CIRCLE`, `COMPLEX`, `CHALLENGE`).
- Risk: startup latency regression from solver/codegen path.
  - Mitigation: retain startup benchmark artifact gate and track trend per commit.
- Risk: frame/sign regressions (ENU/FLU/NED conversions).
  - Mitigation: keep `test_enu_conventions.py`, yaw-sign tests, and TF checks in required set.
