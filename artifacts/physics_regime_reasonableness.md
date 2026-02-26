# Physics Regime Reasonableness Summary

Date: 2026-02-26

## Scope
Focused checks were added for:
- buoyancy/restoring behavior under roll and pitch displacement,
- bounded large-roll free response,
- drag-only coast-down monotonic decay,
- disturbance behavior through `tau_env` (current model has no explicit wind model).

## Key Metrics
- Restoring accelerations at rest with displaced attitude:
  - roll `+0.25 rad`: `p_dot = -2.831538 rad/s^2`
  - roll `-0.25 rad`: `p_dot = +2.831538 rad/s^2`
  - pitch `+0.20 rad`: `q_dot = -2.273770 rad/s^2`
  - pitch `-0.20 rad`: `q_dot = +2.273770 rad/s^2`
- Large-roll case (initial `70 deg` roll + `1.5 rad/s` roll rate, unforced):
  - peak tilt: `63.555 deg`
  - tail tilt peak (last 5 s): `0.435 deg`
  - max absolute roll rate: `1.387518 rad/s`
- Drag-only coast-down (no forcing):
  - speed: `2.837252 -> 0.294773 m/s`
  - kinetic energy: `281.75 -> 3.041191 J`
  - max single-step increase: `dspeed=-2.598553e-04`, `dE=-5.364247e-03` (both non-positive)
- `tau_env` disturbance checks:
  - additivity error `max|f(tau,tau_env)-f(tau+tau_env,0)| = 0`
  - surge gust release: speed at release `0.641477 m/s`, final `0.217121 m/s`, post-release max `dspeed=-2.273465e-04`

## Interpretation
Within this model, the tested regimes look physically reasonable:
- displaced roll/pitch generate opposite-signed angular acceleration,
- large forced roll response stays bounded and settles,
- drag-only motion dissipates monotonically,
- disturbance forcing via `tau_env` behaves as an additive generalized load and decays after release with damping.

## Remaining Limitations
- `tau_env` is a direct generalized-force input; there is no explicit aerodynamic wind or wave state model.
- The large-angle attitude check uses tilt (`acos(R_zz)`) rather than Euler roll to avoid wrapping artifacts.
- These tests validate selected regimes and signs/decay properties, not parameter identification against sea-trial data.
