# Backlog (SjarkSimulator)

Priorities and work items for the simulation + control stack.

## Agent TODO Board (Required)

This section is the shared small-TODO board for all agents.

Workflow:
- Before work: set status to `IN_PROGRESS` and add your agent name/initials.
- During work: keep notes short and current.
- After work: set status to `DONE` and append commit SHA(s), or `BLOCKED` with reason.
- Do not delete completed rows; keep history.

| ID | Status | Owner | Small TODO | Notes / Commit |
|---|---|---|---|---|
| T-001 | DONE | Peach | Add long-horizon non-oscillation MPC launch test | `8d73827` |
| T-002 | DONE | Daffodil | Remove 3DOF runtime and tests; keep 6DOF only | `d5becfb`, `b58750f` |
| T-003 | DONE | Sandal | Rewrite strategy/guidelines for 6DOF+MPC roadmap | `d22ba91`, `9725626`, `ab7967a` |
| T-004 | DONE | Azalea | Add physics-regime tests + reasonableness analysis | `6df07c8` |
| T-005 | DONE | Sedum | Add runtime state-machine diagnostics + report tool | `42b134b` |
| T-006 | TODO | Unassigned | Integrate runtime monitor into launch workflow docs and CI smoke step | pending |
| T-007 | TODO | Unassigned | Add optional exaggerated-roll profile config and usage docs | pending |

## Status Refresh (2026-03-02)

Current quality signal:
- 60s tracking can be very good in some runs but still degrades in others.
- Recent examples:
  - Good run: `tracking_report_after_hysteresis_d60.json`
    (`cte_post_mean=0.8377`).
  - Failing runs still occur in nearby configurations
    (`cte_post_mean` observed up to `~2.16` in repeated 60s tests).
- Solver status is generally healthy in these runs (`solver_status_ok_ratio ~ 1.0`);
  instability appears dominated by control-mode/timing behavior, not solver failure.

Execution priority:
1. Commit cleanup in small scoped commits.
2. Hard-path robustness matrix with repeats and statistical gates.
3. Distill controller structure only after robustness is reproducible.

## P1 Deferred: Add remaining full-physics terms (after controller is super robust)

Goal:
- Re-introduce/extend the remaining high-fidelity physics terms only after the
  control stack is robust enough that instability is no longer dominated by
  control-mode switching or tracking logic.

Why deferred:
- Adding more physics complexity before control robustness is proven makes root
  cause isolation harder and increases tuning ambiguity.

Start criteria (must all pass first):
- Hard-path robustness suite passes at required durations/repeats.
- Long-horizon degradation checks pass consistently (no late-run collapse).
- Controller behavior is stable across repeated `lsc6` runs (low variance).

When this starts:
- Enable and validate remaining physics terms incrementally (one family at a
  time: coupling, added-mass/refining damping, restoring effects where relevant).
- Keep regression evidence per increment with bag analytics and launch tests.

## P0 Bug: `lsc6` right-turn intent but left-turn XY trajectory

Goal: fix critical path-following divergence where default 6DOF launch can turn
the boat body in the commanded direction while the actual XY track bends the
opposite way, causing rapid cross-track growth.

Status (2026-03-02)
- [x] Reproduced on default `lsc6` (`--PATH=CHALLENGE`, `duration=20`).
- [x] Captured and analyzed fresh bag: `artifacts/rosbags/sim_controller_20260302_122619`.
- [x] Confirmed this is not a solver-failure issue (`solver_status_ok_ratio=1.0`).
- [x] Implemented mitigations (sign/coupling and recovery/control scheduling updates).
- [ ] Behavior is not yet fully reproducible in long 60s stress runs.
- [ ] Add a dedicated regression test that fails on turn-intent/trajectory mismatch.

Update (2026-03-02 evening)
- In many updated runs the immediate right-turn mismatch is greatly reduced.
- Remaining issue has shifted from consistent sign mismatch to intermittent
  long-horizon control instability (late degradation in some runs).

Observed behavior (user report + bag verification)
- In the first right-turn segment (~5s onward), controller reference and boat yaw
  rotate right, but the XY motion turns left.
- Vehicle is significantly off-track by ~15s.

Evidence (2026-03-02 run)
- `scripts/analyze_tracking_bag.py` failed:
  - `cte_post_mean=3.787 > max_cte_mean_post=1.500`
- Turn-direction consistency probe on the same bag:
  - `ref_vs_yaw_sign_agreement=1.0` (controller turn intent matches boat yaw-rate)
  - `ref_vs_traj_sign_agreement=0.011` (reference turn direction vs actual XY turn almost always opposite)
  - `reverse_like_ratio=0.4099` (high fraction of samples where cmd/yaw agree but XY turn is opposite)
  - `u_negative_ratio=0.0` (not a reverse-motion artifact)
  - `v_abs_mean=0.5231` vs `forward_world_mean=0.2762` (lateral motion dominates)

Repro steps
- `./run_docker_min.sh bash -lc 'cd /root/code && source /root/code/common_scripts.sh && lsc6'`
- Analyze newest bag:
  - `python3 scripts/analyze_tracking_bag.py artifacts/rosbags/<latest_bag> --report-json artifacts/tracking_report_verify_default_lsc6.json`

Investigation tasks
- Verify and document consistent body-axis/sign conventions for sway/steering across:
  - `src/sj_sim/sj_sim/sim_node.py`
  - `src/sj_sim/sj_sim/fossen.py`
  - `src/sj_controller/sj_controller/simple_mpc.py`
- Add bag-analysis metrics for turn-direction agreement:
  - reference yaw-rate sign vs boat yaw-rate sign
  - reference yaw-rate sign vs XY trajectory-heading-rate sign
  - command/yaw agreement while trajectory sign is opposite
- Evaluate and implement fix (model/sign consistency and/or dynamics tuning) and
  validate on default `lsc6` challenge profile.

Acceptance checks
- On default `lsc6` challenge run:
  - `cte_post_mean <= 1.5`
  - reference-vs-trajectory turn-sign agreement remains consistently high
  - no sustained intervals where command/yaw agree but XY turn is opposite

## P0 Bug: `lsc6` long-duration oscillation + drift + late stall

Goal: identify and fix unstable long-horizon behavior observed on default 6DOF
launch when runtime is extended to 40 seconds.

Status (2026-03-02)
- [x] User report captured for `lsc6 duration=40`.
- [x] Added long-horizon analytics tooling (`compute_runtime_degradation.py`).
- [x] Reproduced high run-to-run variance at `duration=60` with repeat runs.
- [ ] Root cause unresolved (likely multi-factor mode/timing interaction).
- [ ] Add dedicated long-duration regression check (>= 40s) into automated gate.

Update (2026-03-02 evening)
- Example 60s runs showed both pass and fail outcomes under nearby configs.
- This confirms reproducibility (variance) is the key blocker, not just average KPI.
- Latest direction: hysteresis and smoother correction logic improved some runs,
  but late-window degradation can still appear.

Observed behavior (user report)
- Boat oscillates heavily.
- Global velocity appears to average toward a near-constant straight-line
  direction while local motion oscillates around that trend.
- On long run (`duration=40`), boat eventually appears to stop progressing,
  possibly due to inability to complete right-turn behavior.

Repro steps
- `./run_docker_min.sh bash -lc 'cd /root/code && source /root/code/common_scripts.sh && lsc6 duration=40'`

Investigation tasks
- Quantify oscillation amplitude/frequency in heading, yaw-rate, and sway.
- Measure straight-line drift tendency vs commanded path curvature over time.
- Determine whether late stop is controller saturation, projection failure, or
  turn-direction deadlock.
- Add metrics to bag analyzer for:
  - oscillation energy over time
  - progress-along-path rate
  - stall detection window

Acceptance checks
- No sustained high-amplitude oscillation in long run (`duration=40`).
- Path progress remains positive through right-turn sections.
- No late-run stall in default challenge path run.

## P0 Bug: Long straight segment without correction, then aggressive centerline dive

Goal:
- Eliminate behavior where the boat can track forward too straight for too long,
  then suddenly accelerates/turns aggressively back toward centerline.

Status (2026-03-02)
- [x] User symptom captured and repeatedly observed in long-horizon tests.
- [x] Added mitigations:
  - continuous track assist (earlier correction),
  - final post-recovery slew-rate limiting,
  - correction/cruise hysteresis mode.
- [ ] Still not fully solved across repeated `duration=60` runs.

Hypothesis:
- Trigger-based mode transitions + timing jitter can defer correction, then
  recovery logic accumulates a stronger response than desired.

Acceptance checks:
- No prolonged straight/off-track interval followed by large correction burst.
- Correction behavior should be continuous and bounded (no abrupt thrust spikes).
- 60s repeat matrix must pass degradation gates consistently.

## P0: Phased reliability test system (<= 1 minute fast gate)

Goal: establish a deterministic, phase-based quality gate that runs in under
one minute while still covering controller/simulator behavior.

Status (2026-02-27)
- [x] `scripts/test_phased_fast.sh` exists and runs the phased controller/sim safety tests.
- [x] Latest available package XMLs (2026-02-26) are passing for `sj_sim` (`tests=45, failures=0, errors=0`) and `sj_controller` safety/MPC tests.
- [ ] Launch coverage is not stable yet (`build/sj_launch/pytest.xml` has `errors=1` on 2026-02-27).

Phases
- Fundamental performance (very low level):
  - Validate Fossen math invariants (Coriolis skew symmetry, energy-preserving form).
  - Validate MPC reference generation properties (finite refs, yaw unwrapping continuity, curvature-driven yaw-rate sign consistency).
- Critical performance (must work to operate):
  - Validate bounded and finite control output on straight path.
  - Validate straight-line forward propulsion with low undesired yaw/sway.
  - Validate command safety fallback and actuator bounds.
- Advanced performance (complex behavior):
  - Validate turning-direction consistency under steerable stern rotor.
  - Validate curved-path steering activity and short-horizon tracking trend.

Implementation tasks
- Maintain deterministic unit/integration-style tests in:
  - `src/sj_controller/test/test_mpc_phases.py`
  - `src/sj_sim/test/test_fossen_phases.py`
- Keep launch tests as extended coverage, but not part of the fast gate.
- Add a dedicated fast runner:
  - `scripts/test_phased_fast.sh`
  - Runtime budget controlled by `SJ_FAST_MAX_SEC` (default `60`).

Acceptance checks
- `scripts/test_phased_fast.sh` passes and stays within the configured runtime budget.
- Failures localize clearly by phase (`fundamental`, `critical`, `advanced`).
- Launch tests remain available for full-system validation without blocking the fast gate.

## P0: Complete safety analysis before test-time reduction

Goal: perform a complete analysis of the controller+sim system so we can safely
reduce runtime while still preserving reliable fault detection.

Status (2026-02-27)
- [x] Analysis tooling exists: `scripts/safety_protocol_analysis.py` and `scripts/analyze_tracking_bag.py`.
- [ ] Latest bag analysis artifact (`artifacts/tracking_report_latest.json`, 2026-02-26) failed thresholds: no post-window CTE samples, thrust mismatch mean/max above limits.
- [ ] Final protocol recommendation and runtime-gate update remain pending.

Decision to validate
- Candidate replacement for a single 30s circular test:
  - 10s aggressive right turn (stress settling/transient behavior)
  - 10s straight segment (recovery + heading stabilization)
  - 10s left turn (sign symmetry and opposite-direction control authority)

Analysis plan
- Build a baseline dataset from current long tests (30s circle left, existing
  launch coverage) across multiple seeds/runs.
- Build a candidate dataset from the 3x10s mixed protocol above.
- Compare detection power:
  - Which known regressions are caught by baseline vs candidate.
  - False-pass risk for each protocol.
- Compare stability:
  - Run-to-run variance in pass/fail metrics.
  - Sensitivity to startup jitter and solver warmup.
- Compare cost:
  - Wall-clock runtime and package-level bottlenecks.

Required metrics (same for baseline and candidate)
- Control/solver safety:
  - solver nonzero-status rate
  - finite command/state ratio
  - command saturation ratio
- Path-following quality:
  - cross-track error mean/max
  - heading error mean/max
  - forward-speed floor violations
- Dynamics consistency:
  - yaw-rate sign consistency in turns
  - steering-to-yaw coupling consistency
  - settle time after aggressive steering

Acceptance checks
- Candidate protocol runtime <= current runtime target.
- Candidate catches >= 95% of regressions caught by baseline.
- Candidate adds no statistically significant increase in flaky failures.
- Safety metrics remain within existing operational thresholds.

Deliverables
- One-page comparison summary (baseline vs candidate).
- Final recommended fast protocol and thresholds.
- Updated automated tests and runtime gate in `test_docker.sh`/fast runner.

## P0: Circle benchmark with fail-fast + full-lap modes

Goal: detect circle-tracking regressions early, and benchmark full-lap quality
without wasting runtime on obviously failing runs.

Status (2026-02-27)
- [x] Fail-fast and opt-in full-lap flow are implemented in `test_path_following_6dof_launch.py` (`SJ_ENABLE_FULL_CIRCLE_TEST`).
- [ ] Latest targeted run (2026-02-26) failed yaw consistency thresholds (`0.5745 < 0.6`, `0.7376 < 0.82`) in `test_path_following_6dof_launch`.
- [ ] Default launch gate is still unstable (`build/sj_launch/pytest.xml` currently reports `errors=1`).

Benchmark modes
- Fast fail-fast gate (required):
  - Stop early when circle run is clearly failing in real time.
  - Emit explicit reason:
    - too slow progress toward full lap
    - off-track radial error
- Full-lap quality benchmark (opt-in):
  - Run until full-lap completion target window.
  - Report lap completion and quality metrics.

Implementation targets
- Extend launch tests:
  - `src/sj_launch/test/test_path_following_3dof_launch.py`
  - `src/sj_launch/test/test_path_following_6dof_launch.py`
- Keep full-lap benchmark opt-in via environment variable:
  - `SJ_ENABLE_FULL_CIRCLE_TEST=1`

Required metrics
- Angular progress around circle (rad).
- Direction consistency ratio.
- Lap closure distance from start (m).
- Mean and p95 radial tracking error (m).
- Early-stop reason categorization (slow progress vs off-track).

Acceptance checks
- Fast mode fails early with clear message when run is obviously bad.
- Full-lap mode can be enabled independently for deeper benchmarking.
- Default CI/headless suite remains stable when full-lap mode is disabled.

## P0: MPC stability and correctness

Goal: make the acados-backed MPC reliable in tests and runtime.

Status (2026-02-27)
- [x] CasADi indexed state/control access is implemented in `src/sj_controller/sj_controller/simple_mpc.py` (`x[i]`, `u[i]`).
- [x] Latest controller XML (`build/sj_controller/test_results/sj_controller/test_mpc_controller.xunit.xml`, 2026-02-26) passes (`tests=2, failures=0, errors=0`).

Completed changes
- [x] Fix CasADi state/control indexing in model construction (now in `simple_mpc.py` after `mpc.py` removal).
- [x] Replace iterable unpacking with indexed symbol access (`x[0]..x[5]`, `u[0]..u[1]`).

Acceptance checks
- `test_mpc_controller` passes in Docker.
- MPC solver is constructed without CasADi iteration exceptions.

## P0: Runtime safe fallback on solver failure

Goal: avoid publishing potentially invalid control when solver status is non-zero.

Status (2026-02-27)
- [x] `controller_node.py` clamps/publishes zero-safe command when solver status is nonzero or command is non-finite.
- [x] `ControllerState.status` remains published for diagnostics.
- [x] Latest safety XML (`build/sj_controller/test_results/sj_controller/test_controller_command_safety.xunit.xml`, 2026-02-26) passes (`tests=3, failures=0, errors=0`).

Completed changes
- [x] Guard command publishing on `status`.
- [x] Publish safe fallback command (zero thrust/delta) when solve fails.
- [x] Keep `ControllerState.status` visible for diagnostics.

Acceptance checks
- On forced solve failure, command topic remains finite and safe.
- Controller recovers cleanly when solver returns to success.

## P1: Remove deprecated acados horizon API usage

Goal: reduce warnings and future compatibility risk.

Status (2026-02-27)
- [ ] Partial: `simple_mpc.py` currently supports both `solver_options.N` and `solver_options.N_horizon` for compatibility.
- [ ] Pending: single-field horizon configuration and warning-free smoke confirmation.

Pending changes
- [ ] Migrate to one horizon API field in current MPC implementation (`simple_mpc.py`).
- [ ] Ensure all horizon-dependent logic uses one consistent field.

Acceptance checks
- No deprecation warning about `AcadosOcpDims.N` during smoke tests.

## P1: Strengthen MPC regression tests

Goal: verify behavior, not only finite outputs.

Status (2026-02-27)
- [x] `test_mpc_controller.py` includes trajectory-quality checks and a curved-path tracking trend test.
- [x] Latest result (`build/sj_controller/test_results/sj_controller/test_mpc_controller.xunit.xml`, 2026-02-26) passes.

Completed changes
- [x] Extend `src/sj_controller/test/test_mpc_controller.py` with trajectory quality assertions.
- [x] Assert bounded controls and short-horizon tracking trend.
- [x] Add a non-trivial curved-path case.

Acceptance checks
- Tests fail on clear regressions in control quality and pass on expected behavior.

## P2: Add repeatable MPC benchmark gate

Goal: track performance drift and numerical stability over time.

- Use `scripts/mpc_fossen_benchmark.py` as a regression benchmark.
- Record baseline solve time/cost metrics and define tolerances.
- Add optional CI job or local script target for benchmark checks.

Acceptance checks
- Benchmark reports are reproducible and flag meaningful performance regressions.

## P0: Improve default planner track (challenge profile)

Goal: use a richer default path that exposes controller weaknesses early.

Status (2026-02-27)
- [x] Launch defaults use `path_type=CHALLENGE` in `sim_controller_launch.py` and `sim_controller_6dof_launch.py`.
- [ ] End-to-end robustness on long circular/yaw-stability launch checks is still pending (latest targeted launch test failed yaw thresholds).

- Make default planner path type a dedicated `CHALLENGE` track.
- Include required behaviors in one closed course:
  - pronounced U-turn
  - long high-speed straight sections
  - unstable S-turn transitions
  - slow curvy turn segments
- Keep existing path types for isolated testing and tuning.
- Add regression metrics for the default track so changes are measurable.

Acceptance checks
- `sim_controller_6dof_launch` defaults to `CHALLENGE`.
- The path is closed, smooth, and publishable as `BsplinePath`.
- End-to-end 6-DOF controller run shows all required behavior categories in one lap.

## P0: MPC model and solver tuning

Goal: identify a robust plant model and acados configuration with best tracking/stability tradeoff.

- Define candidate MPC models:
  - kinematic 3-DOF baseline
  - dynamic 3-DOF (Fossen-style) as primary candidate
  - optional reduced 6-DOF comparison model
- Identify/tune model parameters from sim logs:
  - `m, Iz, Xu, Xuu, Yv, Yr, Nv, Nr, l`
- Tune acados solver options:
  - `nlp_solver_type` (`SQP_RTI` vs `SQP`)
  - `qp_solver` and condensing settings
  - integrator type/stages/steps
  - warm-start strategy and iteration limits
- Tune objective and constraints:
  - state/input/terminal weights
  - thrust/delta bounds and rate limits
- Run benchmark matrix across scenarios:
  - path types: `STRAIGHT`, `CIRCLE`, `SQUIRCLE`, `COMPLEX`
  - multiple reference speeds and disturbance levels
- Select and freeze a default configuration based on metrics.

Experiment template
- Cases:
  - 4 path types x 3 speeds x 2 disturbance levels
- Metrics:
  - mean/max cross-track error
  - mean/max heading error
  - control smoothness (delta/thrust rate and variance)
  - solve time (mean/p95/max)
  - solver nonzero-status rate
- Pass/fail thresholds (initial targets):
  - nonzero-status rate <= 1%
  - p95 solve time <= control period
  - max cross-track error <= scenario-specific bounds
  - heading error and control smoothness within agreed limits

Acceptance checks
- Chosen model + options documented in repo with rationale.
- Results are reproducible from scripted benchmark runs.
- Default configuration passes the defined regression scenarios.

## P0: 3-DOF monohull sim + steerable stern rotor (MVP)

Goal: replace the current sim with a monohull 3-DOF model and a single stern rotor/propulsor that can steer over a 180° sweep (assume -90°..+90° about the hull x-axis).

- Define the 3-DOF state, frames, and sign conventions (ENU/FLU, yaw sign).
- Define actuator interface: thrust magnitude and rotor angle (plus optional rate limits / dynamics).
- Implement the model and actuator in `src/sj_sim/sj_sim`.
- Keep topic compatibility where possible (or provide a compatibility node).
- Add fast unit tests: dynamics sanity, actuator saturation, regression for a known maneuver.

Acceptance checks
- With a constant forward thrust and rotor angle 0°, surge speed increases and yaw stays near 0.
- With non-zero rotor angle, the craft generates yaw in the expected direction.
- Rotor limits and (if present) rate limits are enforced.

## P0: LOS controller updated for steerable rotor

Goal: guidance/control reflects thrust-vectoring (rotor angle) rather than only differential thrust.

- Define controller output(s): either publish `(thrust, rotor_angle)` or map to `/cmd_thrust` in a compatibility layer.
- Update LOS logic to compute desired heading/track and convert to rotor angle + thrust (respect limits).
- Add controller-side saturation/rate limits so the sim and controller agree on what is achievable.

Acceptance checks
- In sim, `vx > 0` within a few seconds and the craft follows the published path (bounded cte).
- Controller publishes valid commands continuously (finite values, within limits).

## P1: Path regression tests (quick, CI-friendly)

Goal: validate the full pipeline across multiple path types.

Status (2026-02-27)
- [x] Launch path options include `CHALLENGE`, `CIRCLE`, `STRAIGHT`, `SQUIRCLE`, and `COMPLEX`.
- [ ] Dedicated short multi-path CI sweep mode is still pending.
- [ ] Current 6DOF launch path-following gate is not yet stable (latest targeted run failed yaw consistency assertions).

- Add planner options for `CIRCLE`, `SQUARE`, `STRAIGHT` (and keep defaults).
- Add a short “path sweep” CI test mode (no viz) that runs each path type for ~5–10 s.
- Record simple metrics: max/mean cross-track error, heading error, forward speed.

Acceptance checks
- Each scenario produces a valid path, sim state, controller command, and observed motion.
- Metrics remain below defined thresholds (tunable per scenario).

## P1: Launch flags for visualization (rviz/plotjuggler)

Goal: make `lsc` usable headless and interactive by toggling visualization nodes.

Status (2026-02-27)
- [x] `rviz` and `plotjuggler` launch args are present in both `sim_controller_launch.py` and `sim_controller_6dof_launch.py` with default `false`.
- [x] `common_scripts.sh` `lsc`/`lsc6` support `--rviz/--plotjuggler` toggles.

Completed changes
- [x] Add launch arguments:
  - `rviz:=true|false`
  - `plotjuggler:=true|false`
- [x] Support both/either/none (headless default remains none).
- [x] Update `common_scripts.sh` helpers to pass flags.

## P2: Upgrade to Thor Fossen 6-DOF model (extension)

Goal: extend the MVP to a 6-DOF Fossen-style marine craft model while reusing the same actuator abstraction.

- Choose the 6-DOF formulation, parameters, and frames; document assumptions.
- Implement and validate against known maneuvers / sanity cases.
- Keep the controller interface stable so LOS works on both 3-DOF and 6-DOF.

Acceptance checks
- LOS + rotor works on both 3-DOF and 6-DOF backends on the regression scenarios.

## Notes / Decisions Needed

- Rotor angle convention: 0° = forward along +x, + = port/left (pick and document).
- Actuator command representation: absolute rotor angle vs relative to hull heading.
- Whether to keep `/cmd_thrust` as the primary command topic long-term or migrate to a dedicated message.
- Add derived/world-frame force and moment fields to `sj_msg/BoatState`.
