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

## 3. Repo-Specific Test Execution Patterns

### 3.1 Fast safety/phase gate
```bash
bash scripts/test_phased_fast.sh
```

### 3.2 Core package tests
```bash
colcon test --packages-select sj_sim sj_controller --event-handlers console_direct+
colcon test-result --verbose
```

### 3.3 Integrated launch behavior tests
```bash
colcon test --packages-select sj_launch --pytest-args -k "pipeline_launch or sim_6dof_launch or path_following_6dof_launch or path_following_complex_launch or mpc_visualization_topics_6dof_launch" --event-handlers console_direct+
colcon test-result --verbose
```

### 3.4 Offline benchmark support
- `scripts/mpc_fossen_benchmark.py` for deterministic offline controller-vs-plant loop logs.
- `scripts/safety_protocol_analysis.py` for regression detection under injected failures.
- `src/sj_sim/tools/benchmark_integrators.py` for integrator quality/perf checks.

## 4. Weekly E2E Statistical Regression Cadence

### 4.1 Monday (control refresh)
- Run baseline gates on mainline commit.
- Publish control distribution report in `artifacts/weekly_regression/<YYYY-WW>/baseline/`.

### 4.2 Tuesday-Wednesday (agent experiments)
- Agents run pre-registered candidate tests and store artifacts under `artifacts/handoffs/`.

### 4.3 Thursday (integration repeated-run battery)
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
```

### 4.4 Friday (decision)
- Agent E publishes:
  - effect sizes
  - 95% CI vs baseline
  - threshold pass/fail
  - reproducibility checklist
- Team makes go/no-go decision for merge/release gate.

## 5. Report Templates

### 5.1 Statistical report template (`report.md`)
Use this section structure:
1. objective and hypothesis (H0/H1)
2. baseline commit, candidate commit
3. registered thresholds
4. run matrix and seeds
5. primary metrics table (`mean`, `delta`, `95% CI`, `effect size`)
6. gate verdicts
7. anti-p-hacking compliance statement
8. residual risks and next actions

### 5.2 Metrics table template
| Metric | Baseline Mean | Candidate Mean | Delta | 95% CI | Effect Size | Threshold | Verdict |
|---|---:|---:|---:|---|---:|---|---|
| `cte_mean` | ... | ... | ... | [...] | ... | `<= 4.0` | PASS/FAIL |
| `status_ok_ratio` | ... | ... | ... | [...] | ... | `>= 0.98` | PASS/FAIL |
| `startup_ready_to_forward_s` | ... | ... | ... | [...] | ... | `<= 1.0` | PASS/FAIL |

## 6. Definition of Done for Roadmap Work
A change is complete only if:
1. ownership and handoff contract are valid
2. required package/launch tests are green
3. evidence includes reproducible statistical report where performance claims are made
4. pre-registered thresholds are evaluated without post-hoc edits
5. artifacts are stored under `artifacts/` with traceable commit linkage
