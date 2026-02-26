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

## P0: Phased reliability test system (<= 1 minute fast gate)

Goal: establish a deterministic, phase-based quality gate that runs in under
one minute while still covering controller/simulator behavior.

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

- Fix CasADi state/control indexing in model construction in `src/sj_controller/sj_controller/mpc.py`.
- Replace iterable unpacking with indexed symbol access (`x[0]..x[5]`, `u[0]..u[1]`).

Acceptance checks
- `test_mpc_controller` passes in Docker.
- MPC solver is constructed without CasADi iteration exceptions.

## P0: Runtime safe fallback on solver failure

Goal: avoid publishing potentially invalid control when solver status is non-zero.

- In `src/sj_controller/sj_controller/controller_node.py`, guard command publishing on `status`.
- Publish safe fallback command (zero thrust/delta) when solve fails.
- Keep `ControllerState.status` visible for diagnostics.

Acceptance checks
- On forced solve failure, command topic remains finite and safe.
- Controller recovers cleanly when solver returns to success.

## P1: Remove deprecated acados horizon API usage

Goal: reduce warnings and future compatibility risk.

- Migrate from `ocp.dims.N` to `ocp.solver_options.N_horizon` in `src/sj_controller/sj_controller/mpc.py`.
- Ensure all horizon-dependent logic uses one consistent field.

Acceptance checks
- No deprecation warning about `AcadosOcpDims.N` during smoke tests.

## P1: Strengthen MPC regression tests

Goal: verify behavior, not only finite outputs.

- Extend `src/sj_controller/test/test_mpc_controller.py` with trajectory quality assertions.
- Assert bounded controls and short-horizon tracking trend (error decreases).
- Add a non-trivial path case (e.g. curved segment) to catch sign/convention issues.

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

- Add planner options for `CIRCLE`, `SQUARE`, `STRAIGHT` (and keep defaults).
- Add a short “path sweep” CI test mode (no viz) that runs each path type for ~5–10 s.
- Record simple metrics: max/mean cross-track error, heading error, forward speed.

Acceptance checks
- Each scenario produces a valid path, sim state, controller command, and observed motion.
- Metrics remain below defined thresholds (tunable per scenario).

## P1: Launch flags for visualization (rviz/plotjuggler)

Goal: make `lsc` usable headless and interactive by toggling visualization nodes.

- Add launch arguments to `sj_launch/sim_controller_launch.py`:
  - `rviz:=true|false`
  - `plotjuggler:=true|false`
- Support combinations: both, either one, or none (default should be none for CI/headless).
- Update `common_scripts.sh` aliases (or add new ones) to pass flags conveniently.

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
