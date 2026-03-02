# 6DOF Simulator + MPC Strategy (Repo-Specific)

## Current Priority Plan (2026-03)

This is the active execution order for upcoming work.

### 0) Git Commit A Lot (small, reviewable commits)

Goal:
- Preserve momentum while reducing risk by keeping changes easy to review and rollback.

Rules:
- Use small commits with one responsibility each.
- Keep commit messages scoped (`feat(controller): ...`, `chore(gitignore): ...`).
- Run quick verification after every 1-2 commits.

Recommended commit sequence:
1. `chore(gitignore): ignore local artifacts and temp scripts`
2. `feat(analysis): add rosbag KPI/degradation analysis scripts`
3. `docs(testing): add KPI and queueing/isolation guidance`
4. `feat(controller): adaptive speed + assist/recovery smoothing`
5. `feat(controller): correction/cruise hysteresis mode`
6. `feat(sim/launch): simplified planar options + launch config plumbing`
7. `test: update controller/launch tests for ref-speed and behavior hooks`

Commit acceptance:
- `python -m py_compile` for touched python modules.
- Relevant package tests or launch smoke pass for touched areas.
- No unrelated generated files staged.

### 1) Hard Paths for Robustness

Goal:
- Validate robustness on difficult geometry and long horizons, not only nominal paths.

Path suite (must stay fixed for comparability):
- `CHALLENGE_HARD_TIGHT_S`
- `CHALLENGE_HARD_U_TURN`
- `CHALLENGE_HARD_CHICANE`
- `CHALLENGE_HARD_LOOP_REENTRY`
- `CHALLENGE_HARD_MIXED_CURVATURE`

Run matrix:
- Durations: `20s`, `40s`, `60s`, `80s`
- Repeats per case: `3`

Required metrics:
- `cte_mean`
- `cte_post_mean`
- `ma_mean` (moving-average CTE)
- `ma_late_minus_early`
- `ma_under_target_ratio_late`
- `solver_status_ok_ratio`
- `u_ref_ratio_late`

Pass gates:
- Primary: `cte_mean <= 1.0 m` (target quality)
- Stability: `cte_post_mean <= 1.5 m`
- Degradation: `ma_late_minus_early <= 0.3 m`
- Late quality: `ma_under_target_ratio_late >= 0.8`
- Safety: `solver_status_ok_ratio >= 0.95`

Deliverables:
- `artifacts/hard_path_benchmark/<date>/scoreboard.csv`
- `artifacts/hard_path_benchmark/<date>/summary.md`
- Regression/failure shortlist with root-cause hypotheses.

### 2) Distill Controller Fundamentals (No Behavior/Logic Change)

Goal:
- Refactor controller internals into cleaner modules while preserving behavior.

Non-negotiable constraint:
- Distillation is structure-only. No intentional algorithmic changes.

Distillation targets:
- Reference generation and speed scheduling.
- Mode manager (`CRUISE`/`CORRECTION`, hysteresis transitions).
- Assist/recovery shaping (track assist, sideslip, low-speed/cte recovery).
- Command conditioning (bounds + slew + publish diagnostics).

Safety method:
1. Freeze golden baselines from step 1.
2. Introduce equivalence harness (same inputs -> compare outputs).
3. Split into modules in small commits.
4. Validate equivalence and KPI score after each split.

Equivalence gates:
- Control output diffs stay within configured tolerance envelope.
- No KPI regression on hard-path suite.
- No new solver-status regressions.

Definition of done for step 2:
- Controller code is modular and easier to reason about.
- Hard-path robustness metrics remain statistically unchanged or better.
- All acceptance gates from step 1 still pass.

### Status Snapshot (2026-03-02)

Current state after iterative tuning:
- Short/medium horizon tracking is significantly improved in many runs.
- Long-horizon (`duration=60`) behavior is still variable run-to-run; some runs
  pass cleanly while others show late-window degradation.
- Solver reliability is not the dominant failure mode in observed regressions;
  issue is primarily control-mode/timing behavior under challenging segments.

Latest directional findings:
- Added smoothing and mode logic (assist/recovery + hysteresis) improved
  average behavior and reduced some violent corrections.
- Reproducibility remains the blocker to calling the controller "super robust".

Immediate execution focus:
1. Finish step `0` (small commit series with clean staged scope).
2. Execute step `1` hard-path matrix and statistical robustness scoreboard.
3. Start step `2` distillation only after robustness gates are consistently met.

## 1. Current System Reality

### 1.1 Stack map (as implemented now)
- `src/sj_sim/sj_sim/fossen.py`: 6DOF rigid-body + added-mass + damping + restoring model with quaternion kinematics and selectable integrators (`euler`, `rk4`, `expmap`).
- `src/sj_sim/sj_sim/sim_node.py`: runtime plant node. Subscribes `/cmd_rotor`, applies thrust/delta saturation and steering-rate limits, publishes `/boat_state`, `/boat_state_full`, `/odom`.
- `src/sj_controller/sj_controller/simple_mpc.py`: acados MPC on 6-state planar model (`[x,y,psi,u,v,r]`) with SQP-RTI, constraints, optional tube tightening.
- `src/sj_controller/sj_controller/controller_node.py`: consumes `/boat_state` and `BsplinePath`, publishes `/cmd_rotor`, `/controller_ns/controller_state`, `/controller_ns/mpc_pred_path`, `/controller_ns/mpc_pred_markers`. Safety fallback is zero command on solve failure/non-finite output.
- `src/sj_planner/sj_planner/planner_node.py`: deterministic path generation (`CHALLENGE`, `CIRCLE`, `STRAIGHT`, `SQUIRCLE`, `COMPLEX`, `SQUARE_SINUS`).
- `src/sj_viz/sj_viz/viz_node.py`, `tf_node.py`: listener-only visualization and TF bridge.
- `src/sj_launch/launch/sim_controller_6dof_launch.py`: integrated stack launch with optional RViz/PlotJuggler.

### 1.2 Existing validation signal
- Fast gate: `scripts/test_phased_fast.sh`.
- Sim tests: `src/sj_sim/test/test_fossen_*.py`, `test_rotor_model.py`, `test_enu_conventions.py`.
- Controller tests: `src/sj_controller/test/test_mpc_controller.py`, `test_mpc_phases.py`, `test_controller_command_safety.py`, `test_acados_smoke_node_launch.py`.
- Launch tests: `src/sj_launch/test/test_pipeline_launch.py`, `test_sim_6dof_launch.py`, `test_path_following_6dof_launch.py`, `test_path_following_complex_launch.py`, `test_mpc_visualization_topics_6dof_launch.py`.
- Analysis scripts: `scripts/mpc_fossen_benchmark.py`, `scripts/safety_protocol_analysis.py`, `src/sj_sim/tools/benchmark_integrators.py`.

### 1.3 Gaps blocking best-possible realism and robustness
- MPC prediction model is still structurally simpler than runtime 6DOF plant.
- 6DOF/controller parameters are now heavily tuned, but long-horizon robustness
  is still not reproducible enough across repeated hard runs.
- No mandatory statistical regression cadence over repeated E2E runs.
- No formal multi-agent handoff contract for parallel roadmap execution.

## 2. Program Objective
Deliver a reproducible 6DOF + MPC stack where model realism is identified from data, control is robust under perturbation, and acceptance is based on deterministic and statistical evidence from this repository's test/benchmark tooling.

## 3. Program Targets
- Quaternion norm error from unity in long runs: `<= 1e-3`.
- Held-out ID fit error for targeted channels (surge/yaw/heave where modeled): normalized RMSE `<= 15%`.
- Solver status OK ratio on integrated path tests: `>= 0.98`.
- Command bound violations: `0`.
- Post-ready startup budget (existing gate): `<= 1.0 s` from ready->first nontrivial command and ready->forward motion.
- End-to-end startup target (new): launch start->forward motion `<= 5.0 s` on warmed image.
- Complex path targets remain bounded by existing defaults in `test_path_following_complex_launch.py`.

## 4. Multi-Agent Execution Model

### 4.1 Roles and ownership boundaries
- `Agent A - Plant Realism`.
  - Owns: `src/sj_sim/**`, sim params in `src/sj_launch/config/sim_controller_params_6dof.yaml`.
  - Must not edit: controller decision logic in `src/sj_controller/**` except interface compatibility.
- `Agent B - MPC/Control`.
  - Owns: `src/sj_controller/**`.
  - Must not change plant physics equations in `src/sj_sim/sj_sim/fossen.py`.
- `Agent C - Planner/Projection`.
  - Owns: `src/sj_planner/**`, projection logic in `src/sj_utils/sj_utils/bspline.py` and corresponding tests.
- `Agent D - Launch/Viz/Runtime Integration`.
  - Owns: `src/sj_launch/**`, `src/sj_viz/**`.
  - Keeps viz listener-only.
- `Agent E - Verification/Statistics`.
  - Owns: statistical baselines, `artifacts/weekly_regression/**`, benchmark/report templates, repeat-run automation scripts.

### 4.2 Parallelization strategy
- Parallel lane 1: `Agent A` builds ID-backed plant updates while `Agent B` builds MPC alignment branch against frozen baseline params.
- Parallel lane 2: `Agent C` improves projection/path robustness while `Agent D` hardens launch observability and startup sequencing.
- Integration cadence: merge lanes into an integration branch only at phase boundaries (Physics Phase + MPC + Launch + Stress gates below).

### 4.3 Merge/review protocol
- Branching:
  - `agent-a/sim-*`, `agent-b/mpc-*`, `agent-c/planner-*`, `agent-d/launch-*`, `agent-e/stats-*`.
- Every merge request must include:
  - changed-file list and ownership check
  - exact commands run
  - raw outputs path in `artifacts/`
  - pass/fail against pre-registered thresholds
- Review sequence:
  1. owner-agent self-check
  2. cross-agent reviewer for interface impact
  3. `Agent E` statistical check for claims involving performance/robustness

### 4.4 Artifact handoff contract (required)
Every agent handoff must include a folder:
- `artifacts/handoffs/<YYYYMMDD>/<agent>/<topic>/`

Required files:
- `manifest.json`: commit SHA, owner, touched paths, dependency agent, command list.
- `hypothesis.md`: pre-registered hypothesis and thresholds.
- `results/`: raw logs (`csv/json`) and `colcon test-result --verbose` output.
- `summary.md`: key metrics, regressions, unresolved risks.

### 4.5 Quality gates per agent
- `Agent A`: all `sj_sim` tests green, no ENU/sign regression, integrator benchmark unchanged or improved.
- `Agent B`: all `sj_controller` tests green, safety fallback tests pass, no bound violations.
- `Agent C`: all `sj_utils` projection tests pass, no degradation in launch path-following tests.
- `Agent D`: launch tests green; topic publication and TF behavior unchanged except intended updates.
- `Agent E`: weekly statistical report generated with CIs/effect sizes and anti-p-hacking checklist complete.

## 5. Execution Plan (Phase Gates)

## Phase 0 - Baseline Freeze
- Run and archive:
```bash
bash scripts/test_phased_fast.sh
colcon test --packages-select sj_sim sj_controller sj_launch --event-handlers console_direct+
colcon test-result --verbose
colcon test --packages-select sj_launch --pytest-args -k mpc_visualization_topics_6dof_launch --event-handlers console_direct+
```
- Archive:
  - `artifacts/startup_benchmark_6dof.json`
  - full test logs under `artifacts/baseline_<YYYYMMDD>/`

Gate:
- all mandatory tests pass.

## Phase 1 - Data and Identification
- Execute maneuver suite and log `/boat_state`, `/controller_state`, `/cmd_rotor` fields.
- Use `scripts/mpc_fossen_benchmark.py` and launch tests for repeatable dataset generation.
- Produce ID report with confidence bounds at `artifacts/id/<YYYYMMDD>/report.md`.

Gate:
- parameter update proposal includes evidence, confidence intervals, and hold-out error.

## Phase 2 - 6DOF Realism Hardening
- Apply identified damping/added-mass/restoring terms.
- Add/adjust sim tests before enabling new dynamics terms.

Gate:
- `sj_sim` suite green, no stability regression in integrator benchmark.

## Phase 3 - Dedicated Physics Realism Validation Workstream
Owner lane:
- `Agent A` (primary) + `Agent E` (statistical verification), with `Agent D` for launch-level disturbance plumbing.

### 3.1 Physics test matrix (execution-ready)
Test families and sweep grid:

1. Buoyancy/restoring free-oscillation tests (all translational/rotational axes):
- axes: `x`, `y`, `z`, `roll(phi)`, `pitch(theta)`, and coupled `z+roll`, `z+pitch`.
- initial displacement amplitudes:
  - `z`: `0.05`, `0.15`, `0.30` m
  - `roll/pitch`: `5`, `15`, `30`, `45` deg
- initial rate amplitudes:
  - `w`: `0.0`, `0.1`, `0.3` m/s
  - `p/q`: `0.0`, `5`, `15` deg/s
- forcing frequencies for sinusoidal buoyancy perturbation tests: `0.05`, `0.1`, `0.2`, `0.5` Hz
- note: `x/y` are expected to be non-restoring in nominal waterplane model; validate non-divergent drift and absence of artificial oscillation growth.

2. Drag/coast-down tests:
- initial surge speeds `u0`: `0.5`, `1.0`, `2.0`, `3.0` m/s
- optional sway/yaw initial conditions: `v0 in {0.0, 0.2}`, `r0 in {0.0, 0.1}`
- thrust fixed at `0` after initialization
- evaluate linear/quadratic drag realism and energy decay

3. Wind disturbance tests:
- wind direction cases (ENU): headwind `(180 deg)`, tailwind `(0 deg)`, crosswind-left `(90 deg)`, crosswind-right `(-90 deg)`.
- wind speed amplitudes: `2`, `5`, `10`, `15` m/s
- wind profiles: step, ramp (10 s), sinusoidal gust (`0.1` and `0.3` Hz)
- coupled case: wind + circular path tracking from `test_path_following_6dof_launch.py`

4. Extreme roll-forcing/righting tests:
- external roll moment steps `tau_k`: sized to target peak roll at `30`, `45`, `60` deg
- pulse durations: `0.2`, `0.5`, `1.0` s
- evaluate:
  - whether roll stays bounded
  - whether restoring moment `restoring_k` opposes roll sign
  - whether righting behavior remains realistic (no sign inversion)

### 3.2 Metrics and thresholds
Per run compute:
- damping ratio (`zeta`) from log-decrement:
  - target `0.02 <= zeta <= 1.2` for stable buoyancy/roll modes
- natural frequency (`wn`) drift across amplitude sweep:
  - `|wn(amplitude_i) - wn(small-signal)| / wn(small-signal) <= 0.20`
- overshoot:
  - free-decay buoyancy/roll overshoot `<= 60%`
- settling time to 2% band:
  - `z` and `roll` settle within `<= 30 s` for nominal parameter set
- specific energy decay (`nu^T M nu / 2`) in zero-input damped tests:
  - non-increasing running trend (allow <=2% numerical ripple window)
- non-divergence criteria:
  - no NaN/Inf, quaternion norm error `<= 1e-3`, `|roll| < 85 deg`
- lateral realism check for `x/y` buoyancy tests:
  - no self-excited oscillation growth (`RMS(x,y)` growth factor `<= 1.1` over equal windows with zero external forcing)
- righting-moment realism:
  - for `|roll| <= 60 deg`, `roll * restoring_k <= 0` for `>= 95%` of sampled points
  - odd-symmetry check: `|K(+phi)+K(-phi)| / max(|K(+phi)|,1e-6) <= 0.25` at `phi={10,20,30} deg`

### 3.3 Implementation in this codebase
Update/add:
- `src/sj_sim/sj_sim/fossen.py`:
  - expose helper(s) for controlled external disturbance wrench injection (wind and roll forcing terms).
- `src/sj_sim/sj_sim/sim_node.py`:
  - add configurable disturbance parameters (wind enable/profile, external moment pulses) loaded via `sim_controller_params_6dof.yaml`.
- `src/sj_launch/config/sim_controller_params_6dof.yaml`:
  - add a `physics_test` parameter block (disabled by default in normal launch).
- `src/sj_sim/tools/`:
  - add `physics_regime_runner.py` to execute sweep matrix and output CSV/JSON summaries.
- `src/sj_sim/test/`:
  - add `test_buoyancy_regime.py`
  - add `test_drag_regime.py`
  - add `test_roll_righting_regime.py`
  - add `test_wind_disturbance_model.py`
- `src/sj_launch/test/`:
  - add `test_wind_disturbance_6dof_launch.py` for end-to-end disturbance behavior with controller active.

### 3.4 Acceptance gate for physics workstream
Mandatory gate command set:
```bash
colcon test --packages-select sj_sim --pytest-args -k "buoyancy_regime or drag_regime or roll_righting_regime or wind_disturbance_model" --event-handlers console_direct+
colcon test --packages-select sj_launch --pytest-args -k "wind_disturbance_6dof_launch or sim_6dof_launch" --event-handlers console_direct+
python3 src/sj_sim/tools/physics_regime_runner.py --config src/sj_launch/config/sim_controller_params_6dof.yaml --output artifacts/physics_regime/latest
```
Gate:
- all thresholds in Section 3.2 pass on baseline and candidate statistical comparison.

### 3.5 Failure triage flow (physics)
1. Divergence/NaN/quaternion failure:
- immediate block on merge
- owner: `Agent A`, reviewer: `Agent E`
- reproduce with minimal scenario from `physics_regime_runner.py`
2. Righting-moment sign failure (`roll * restoring_k > 0`):
- block merge and inspect `r_g/r_b`, `weight/buoyancy`, and restoring-force implementation path.
3. Wind-only failures with base sim stable:
- owner handoff `Agent A -> Agent D` to inspect launch/plumbing and disturbance profile wiring.
4. Statistical regression only (mean shift with CIs crossing threshold):
- rerun full pre-registered matrix once
- if persistent, treat as fail and require parameter/model revision.

## Phase 4 - MPC Alignment and Robustification
- Align reduced-order model with updated plant behavior.
- Retain and verify zero-command fallback path.
- Tune weights/bounds/lookahead against updated plant.

Gate:
- controller suite green, launch control-path tests green, status OK ratio target met.

## Phase 5 - Planner/Launch/Viz Robustness
- Validate all planner path types against projection and launch tests.
- Reduce startup overhead and maintain topic/TF contracts.

Gate:
- launch suite green with existing and startup metrics.

## Phase 6 - Stress and Fault Injection
- Run `scripts/safety_protocol_analysis.py` for nominal + injected regressions.
- Run repeated long-horizon scenarios to quantify flake rate.

Gate:
- regression detection criteria met; flake rate `< 5%`.

## Phase 7 - Release Freeze
- Freeze config + artifact set + strategy/guidelines.
- Produce signed release summary with residual risk list.

## 6. Scientific Test System (Mandatory)

### 6.1 Hypothesis-driven test design
Each substantial change must state:
- `H0` and `H1` before execution.
- primary metric, acceptance threshold, and stopping rule.

Concrete repo example:
- Hypothesis: increasing yaw/cte weights in `sim_controller_params_6dof.yaml` reduces COMPLEX path mean CTE by `>= 0.4 m` without reducing status OK ratio below `0.98`.
- Metric source: `src/sj_launch/test/test_path_following_complex_launch.py` (cte/heading/status metrics).

### 6.2 Determinism and seed control
- Always set deterministic process seeds for repeated experiments:
```bash
export PYTHONHASHSEED=0
export SJ_TEST_SEED=20260226
```
- When a script supports seeds, pin them and store seed lists in artifact manifests.
- If a test has built-in seed (example: `src/sj_utils/tests/test_projection_robustness.py` uses `random.Random(0)`), treat it as deterministic control.

### 6.3 Baseline/control handling
- Control = last green baseline commit and unchanged `sim_controller_params_6dof.yaml`.
- Candidate = one isolated change set.
- No mixed change bundles when reporting performance claims.

### 6.4 Power/sample-size guidance
- For paired repeated-run metrics, start with pilot `n=10` to estimate sigma.
- Minimum production weekly comparison: `n=20` repeated runs per scenario.
- Planning approximation for 80% power, alpha 0.05:
  - `n ~= 16 * (sigma / delta)^2` for target detectable mean shift `delta`.

### 6.5 Confidence intervals and effect sizes
- Report 95% CI for mean deltas (bootstrap with >=1000 resamples).
- Report at least one effect size:
  - paired Cohen's `d`
  - or Cliff's delta for non-Gaussian metrics.

### 6.6 Pre-registered thresholds
Use fixed thresholds before running:
- startup: `STARTUP_BUDGET_SEC` (default 1.0).
- complex tracking limits from `test_path_following_complex_launch.py` (`COMPLEX_MAX_MEAN_CTE`, etc.).
- long-horizon oscillation limits from `test_path_following_6dof_launch.py` (`LONG_HORIZON_*`).

### 6.7 Anti-p-hacking rules
- Do not drop failed runs unless a hard infrastructure failure is documented.
- No threshold edits after seeing candidate results.
- No selective cherry-picking of seeds/runs.
- If rerun is required, rerun full registered run-set.

### 6.8 Reproducibility checklist
Every benchmark report must include:
- commit SHA and dirty/clean state
- Docker image/tag or host environment
- full command lines
- env vars and seed list
- raw logs and parsed summary
- exclusion rationale for any dropped run

## 7. E2E Weekly Statistical Regression Cadence
- Monday:
  - refresh baseline on mainline SHA
  - run mandatory gates and archive control distributions
- Tuesday-Wednesday:
  - agent lanes run candidate experiments with pre-registered hypotheses
  - physics lane executes buoyancy/drag/wind/roll matrix subset (`n>=10` pilot)
- Thursday:
  - integration-branch repeated-run battery (`n>=20`) for key scenarios:
    - `path_following_6dof_launch`
    - `path_following_complex_launch`
    - `mpc_visualization_topics_6dof_launch`
    - `wind_disturbance_6dof_launch` and physics regime summary comparison
- Friday:
  - `Agent E` publishes weekly report under `artifacts/weekly_regression/<YYYY-WW>/`
  - go/no-go meeting based on CI + effect size + gate pass status

Example repeat-run command block:
```bash
for i in $(seq 1 20); do
  export PYTHONHASHSEED=0
  export SJ_TEST_SEED=$i
  export SJ_TEST_LOG=1
  export SJ_TEST_LOG_DIR=$(pwd)/artifacts/weekly_regression/$(date +%G-%V)/run_$i
  colcon test --packages-select sj_launch --pytest-args -k "path_following_6dof_launch or path_following_complex_launch or mpc_visualization_topics_6dof_launch" --event-handlers console_direct+
done
colcon test-result --verbose
python3 src/sj_sim/tools/physics_regime_runner.py --config src/sj_launch/config/sim_controller_params_6dof.yaml --output artifacts/weekly_regression/$(date +%G-%V)/physics
```

## 8. Validation Matrix (Minimum Required)
- Fast gate:
```bash
bash scripts/test_phased_fast.sh
```
- Core stack:
```bash
colcon test --packages-select sj_controller sj_sim --event-handlers console_direct+
```
- Launch behavior:
```bash
colcon test --packages-select sj_launch --pytest-args -k "pipeline_launch or sim_6dof_launch or path_following_6dof_launch or path_following_complex_launch or mpc_visualization_topics_6dof_launch" --event-handlers console_direct+
```
- Optional full-lap gate:
```bash
SJ_ENABLE_FULL_CIRCLE_TEST=1 colcon test --packages-select sj_launch --pytest-args -k path_following_6dof_launch --event-handlers console_direct+
```

## 9. Immediate Next Actions
1. Create handoff folder structure and templates under `artifacts/handoffs/` and `artifacts/weekly_regression/`.
2. Run Phase 0 baseline and publish first weekly control report.
3. Start Phase 1 with `Agent A` and `Agent E` paired on ID data + statistical protocol.
4. Stand up Phase 3 physics test files (`test_buoyancy_regime.py`, `test_drag_regime.py`, `test_roll_righting_regime.py`, `test_wind_disturbance_model.py`) before any major MPC retuning.
5. Allow `Agent B/C/D` parallel work only after Phase 0 contracts are in place.

## 10. Key Risks and Mitigations
- Risk: solver instability after realism upgrades.
  - Mitigation: staged phase gates and mandatory fallback checks.
- Risk: hidden regressions from parallel agent work.
  - Mitigation: ownership boundaries + artifact handoff contract + cross-agent review.
- Risk: false confidence from low-sample wins.
  - Mitigation: weekly repeated-run cadence, CIs/effect sizes, anti-p-hacking rules.
