# 6DOF + MPC Execution Guidelines

This document is the operating runbook for implementing the roadmap in `STRATEGY.md` with multiple agents and scientific-quality evidence.

## 1. Multi-Agent Workflow Protocol

### 1.1 Roles and default ownership
- `Agent A (Sim/Physics)`:
  - primary paths: `src/sj_sim/**`, sim sections in `src/sj_launch/config/sim_controller_params_6dof.yaml`
- `Agent B (MPC/Controller)`:
  - primary paths: `src/sj_controller/**`
- `Agent C (Planner/Projection)`:
  - primary paths: `src/sj_planner/**`, `src/sj_utils/sj_utils/bspline.py`, `src/sj_utils/tests/**`
- `Agent D (Launch/Viz)`:
  - primary paths: `src/sj_launch/**`, `src/sj_viz/**`
- `Agent E (Verification/Stats)`:
  - primary paths: `artifacts/weekly_regression/**`, benchmark scripts, reporting templates

### 1.2 Ownership boundaries
- Agents modify only owned areas unless a declared interface change is approved.
- Cross-boundary edits require a handoff contract update before merge.
- Viz nodes remain listener-only; no control-side logic in `src/sj_viz/**`.

### 1.3 Parallelization strategy
- Run two parallel tracks:
  - track P (plant realism): Agent A + Agent E
  - track C (control/integration): Agent B + Agent C + Agent D
- Merge tracks only on phase gate boundaries and only after shared launch tests pass.

### 1.4 Merge/review protocol
Every merge request must contain:
1. pre-registered hypothesis and thresholds
2. touched files and ownership statement
3. exact commands executed
4. raw artifacts path
5. gate pass/fail summary

Review order:
1. owner-agent review
2. cross-agent interface review
3. Agent E statistical review (for any performance/robustness claim)

### 1.5 Artifact handoff contract
Store each handoff at:
- `artifacts/handoffs/<YYYYMMDD>/<agent>/<topic>/`

Required files:
- `manifest.json` (commit SHA, owner, dependencies, commands)
- `hypothesis.md` (H0/H1, metrics, thresholds, stopping rule)
- `results/` (raw csv/json, test logs)
- `summary.md` (effect size, CI, conclusion, risks)

### 1.6 Quality gate per agent
- Agent A gate:
```bash
bash scripts/test_phased_fast.sh
colcon test --packages-select sj_sim --event-handlers console_direct+
```
- Agent B gate:
```bash
bash scripts/test_phased_fast.sh
colcon test --packages-select sj_controller --event-handlers console_direct+
```
- Agent C gate:
```bash
colcon test --packages-select sj_utils sj_planner --event-handlers console_direct+
```
- Agent D gate:
```bash
colcon test --packages-select sj_launch sj_viz --event-handlers console_direct+
```
- Agent E gate:
  - weekly report complete with CI/effect size/pre-registered threshold verdicts.
  - physics-regime weekly summary included (buoyancy, drag, wind, roll-righting).

## 2. Scientific Testing Protocol

### 2.1 Hypothesis-driven format (mandatory)
Use this template before running tests:
- `H0`:
- `H1`:
- primary metric:
- threshold:
- scenario(s):
- run count (`n`):
- stopping rule:

Concrete example tied to current tests:
- `H1`: increasing `weight_y` and `weight_psi` lowers `cte_mean` by at least `0.4 m` in `test_path_following_complex_launch.py` while `status_ok_ratio >= 0.98`.

### 2.2 Deterministic seeds and controls
Always pin deterministic settings for repeated experiments:
```bash
export PYTHONHASHSEED=0
export SJ_TEST_SEED=20260226
export SJ_TEST_LOG=1
```
Rules:
- keep seed list fixed before execution
- preserve same seed list for baseline and candidate
- if script lacks explicit seed support, record limitation in report

Note:
- `src/sj_utils/tests/test_projection_robustness.py` already uses deterministic random state (`random.Random(0)`).

### 2.3 Baseline/control handling
- Baseline control = last green SHA + frozen `sim_controller_params_6dof.yaml`.
- Candidate = one isolated change set.
- Never compare mixed-change candidates to baseline.

### 2.4 Sample size and power guidance
- Pilot stage: `n=10` repeated runs to estimate variance.
- Weekly regression stage: minimum `n=20` runs per key E2E scenario.
- Approximate planning equation for 80% power, alpha 0.05:
  - `n ~= 16 * (sigma / delta)^2`
  - `sigma`: pilot std-dev of paired differences
  - `delta`: minimum effect worth detecting

### 2.5 Confidence intervals and effect sizes
For every primary metric delta report:
- 95% CI (bootstrap >=1000 resamples)
- paired Cohen's `d` (or Cliff's delta if non-normal/heavy-tail)

### 2.6 Pre-registered thresholds from current suite
Use existing threshold constants as defaults:
- startup: `STARTUP_BUDGET_SEC` in `test_mpc_visualization_topics_6dof_launch.py`
- complex tracking thresholds in `test_path_following_complex_launch.py`
- long-horizon oscillation thresholds in `test_path_following_6dof_launch.py`

### 2.7 Anti-p-hacking requirements
- No post-hoc threshold changes.
- No selective run removal except documented infrastructure failure.
- No optional reruns with cherry-picked seeds.
- If rerun needed, rerun full pre-registered run matrix.

### 2.8 Reproducibility checklist
Each report must include:
1. commit SHA and dirty/clean state
2. machine/container info
3. exact commands
4. environment variables + seed list
5. raw outputs and parsing script
6. excluded run rationale (if any)

## 3. Dedicated Physics-Testing Regime

This section is mandatory for all physics/model changes and must run before controller retuning claims are accepted.

### 3.1 Physics matrix (pre-register before running)
Use the following baseline matrix unless a narrower matrix is explicitly justified in `hypothesis.md`.

Buoyancy/restoring oscillation matrix:
- axes: `x`, `y`, `z`, `roll`, `pitch`, coupled `z+roll`, coupled `z+pitch`
- displacement amplitudes:
  - `z`: `0.05`, `0.15`, `0.30` m
  - `roll/pitch`: `5`, `15`, `30`, `45`, `60` deg
- initial-rate amplitudes:
  - `w`: `0.0`, `0.1`, `0.3` m/s
  - `p/q`: `0`, `5`, `15` deg/s
- forcing frequencies (sinusoidal buoyancy perturbation): `0.05`, `0.1`, `0.2`, `0.5` Hz
- expectation for `x/y`: no artificial buoyancy-driven self-oscillation growth in zero-disturbance runs

Wind disturbance matrix:
- directions (ENU): headwind `180 deg`, tailwind `0 deg`, crosswind-left `90 deg`, crosswind-right `-90 deg`
- speeds: `2`, `5`, `10`, `15` m/s
- profiles: step, 10-second ramp, sinusoidal gust (`0.1`, `0.3` Hz)

Drag/coast-down matrix:
- initial surge speeds: `0.5`, `1.0`, `2.0`, `3.0` m/s
- optional coupled starts: `v0 in {0.0, 0.2}` and `r0 in {0.0, 0.1}`
- thrust set to `0` immediately after initialization

Extreme roll-forcing matrix:
- roll moment pulses targeting peaks at `30`, `45`, `60` deg roll
- pulse durations: `0.2`, `0.5`, `1.0` s
- evaluate boundedness, oscillation decay, and restoring sign realism

### 3.2 Metrics and thresholds
Compute and gate on:
- damping ratio (`zeta`) from free-decay envelopes: `0.02 <= zeta <= 1.2`
- natural frequency drift across amplitudes: `<= 20%` from small-signal reference
- overshoot for buoyancy/roll decay: `<= 60%`
- settling time to 2% band for `z` and `roll`: `<= 30 s`
- specific-energy trend (`0.5 * nu^T M nu`) in zero-input damped tests: non-increasing trend (<=2% ripple tolerance)
- non-divergence:
  - no NaN/Inf
  - quaternion norm error `<= 1e-3`
  - `|roll| < 85 deg`
- lateral realism in `x/y` buoyancy runs:
  - RMS growth factor `<= 1.1` across equal-length windows with no external disturbance
- righting-moment realism:
  - for `|roll| <= 60 deg`, `roll * restoring_k <= 0` in `>=95%` samples
  - symmetry realism: `|K(+phi)+K(-phi)| / max(|K(+phi)|, 1e-6) <= 0.25` for `phi in {10,20,30} deg`

### 3.3 Repository implementation map
Add or update:
- `src/sj_sim/sj_sim/fossen.py`
  - explicit hooks for disturbance wrench components (wind force/moment, external roll forcing).
- `src/sj_sim/sj_sim/sim_node.py`
  - disturbance profile parameters (enable flags, amplitudes, frequencies).
- `src/sj_launch/config/sim_controller_params_6dof.yaml`
  - `physics_test` block for disturbance scenarios (off by default in nominal runs).
- `src/sj_sim/tools/physics_regime_runner.py`
  - matrix runner and metric extraction to CSV/JSON.
- `src/sj_sim/test/test_buoyancy_regime.py`
- `src/sj_sim/test/test_drag_regime.py`
- `src/sj_sim/test/test_roll_righting_regime.py`
- `src/sj_sim/test/test_wind_disturbance_model.py`
- `src/sj_launch/test/test_wind_disturbance_6dof_launch.py`

### 3.4 Physics gate command set
```bash
colcon test --packages-select sj_sim --pytest-args -k "buoyancy_regime or drag_regime or roll_righting_regime or wind_disturbance_model" --event-handlers console_direct+
colcon test --packages-select sj_launch --pytest-args -k "wind_disturbance_6dof_launch or sim_6dof_launch" --event-handlers console_direct+
python3 src/sj_sim/tools/physics_regime_runner.py --config src/sj_launch/config/sim_controller_params_6dof.yaml --output artifacts/physics_regime/latest
```

### 3.5 Physics failure triage flow
1. Divergence, NaN/Inf, quaternion blow-up:
- immediate merge block
- owner: Agent A
- action: reproduce minimal failing scenario with `physics_regime_runner.py`
2. Righting sign failure (`roll * restoring_k > 0`):
- merge block
- inspect restoring-force implementation and `r_g/r_b`, `weight/buoyancy` parameters
3. Wind-only failure with stable no-wind behavior:
- Agent A + Agent D joint triage on disturbance plumbing and launch parameters
4. Statistical-only regression:
- rerun full pre-registered matrix once
- persistent regression is a fail; update model/params and repeat

## 4. Repo-Specific Test Execution Patterns

### 4.1 Fast safety/phase gate
```bash
bash scripts/test_phased_fast.sh
```

### 4.2 Core package tests
```bash
colcon test --packages-select sj_sim sj_controller --event-handlers console_direct+
colcon test-result --verbose
```

### 4.3 Integrated launch behavior tests
```bash
colcon test --packages-select sj_launch --pytest-args -k "pipeline_launch or sim_6dof_launch or path_following_6dof_launch or path_following_complex_launch or mpc_visualization_topics_6dof_launch" --event-handlers console_direct+
colcon test-result --verbose
```

### 4.4 Offline benchmark support
- `scripts/mpc_fossen_benchmark.py` for deterministic offline controller-vs-plant loop logs.
- `scripts/safety_protocol_analysis.py` for regression detection under injected failures.
- `src/sj_sim/tools/benchmark_integrators.py` for integrator quality/perf checks.

## 5. Weekly E2E Statistical Regression Cadence

### 5.1 Monday (control refresh)
- Run baseline gates on mainline commit.
- Publish control distribution report in `artifacts/weekly_regression/<YYYY-WW>/baseline/`.

### 5.2 Tuesday-Wednesday (agent experiments)
- Agents run pre-registered candidate tests and store artifacts under `artifacts/handoffs/`.
- Physics lane executes the buoyancy/drag/wind/roll matrix pilot (`n>=10`).

### 5.3 Thursday (integration repeated-run battery)
Run repeated launch tests (`n>=20`):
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

### 5.4 Friday (decision)
- Agent E publishes:
  - effect sizes
  - 95% CI vs baseline
  - threshold pass/fail
  - reproducibility checklist
  - physics realism verdicts (`zeta`, `wn drift`, roll-righting sign metrics)
- Team makes go/no-go decision for merge/release gate.

## 6. Report Templates

### 6.1 Statistical report template (`report.md`)
Use this section structure:
1. objective and hypothesis (H0/H1)
2. baseline commit, candidate commit
3. registered thresholds
4. run matrix and seeds
5. primary metrics table (`mean`, `delta`, `95% CI`, `effect size`)
6. gate verdicts
7. anti-p-hacking compliance statement
8. residual risks and next actions

### 6.2 Metrics table template
| Metric | Baseline Mean | Candidate Mean | Delta | 95% CI | Effect Size | Threshold | Verdict |
|---|---:|---:|---:|---|---:|---|---|
| `cte_mean` | ... | ... | ... | [...] | ... | `<= 4.0` | PASS/FAIL |
| `status_ok_ratio` | ... | ... | ... | [...] | ... | `>= 0.98` | PASS/FAIL |
| `startup_ready_to_forward_s` | ... | ... | ... | [...] | ... | `<= 1.0` | PASS/FAIL |
| `roll_righting_sign_ok_ratio` | ... | ... | ... | [...] | ... | `>= 0.95` | PASS/FAIL |
| `roll_wn_drift` | ... | ... | ... | [...] | ... | `<= 0.20` | PASS/FAIL |
| `drag_energy_non_decay_violations` | ... | ... | ... | [...] | ... | `= 0` | PASS/FAIL |

## 7. Definition of Done for Roadmap Work
A change is complete only if:
1. ownership and handoff contract are valid
2. required package/launch tests are green
3. evidence includes reproducible statistical report where performance claims are made
4. pre-registered thresholds are evaluated without post-hoc edits
5. artifacts are stored under `artifacts/` with traceable commit linkage
6. physics-testing regime gate passes for any model/parameter/disturbance change
