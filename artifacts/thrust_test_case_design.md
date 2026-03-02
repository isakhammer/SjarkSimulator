# Thrust/Yaw Smart Test Case Design

Date: 2026-02-27

## Scope
Validate yaw behavior against the thrust-aware proxy:
`turn_proxy = -thrust * sin(delta)`.
For valid samples, expect `sign(r) == sign(turn_proxy)`.

## Test Matrix
| Category | Case ID | Objective | Command pattern (thrust, delta, duration) | Expected sign relation | Pass metrics (thresholds) | Likely failure signatures |
|---|---|---|---|---|---|---|
| forward thrust steering | FT-STEP | Baseline positive-thrust steering sign check with low oscillation | `(+20 N, +0.35 rad, 6 s) -> (+20 N, -0.35 rad, 6 s)` | Segment 1: `r<0`; Segment 2: `r>0` | `turn_yaw_pair_samples >= 120`, agreement ratio `>= 0.90`, `yaw_flip_rate <= 0.12` | Wrong yaw sign in one segment, delayed sign swap, high chatter near switch |
| forward thrust steering | FT-SINE | Check continuous steering reversals under forward thrust | `(+18 N, delta=0.30*sin(0.7 t), 20 s)` | `sign(r)` tracks `sign(-thrust*sin(delta))` except near zero crossings | agreement ratio `>= 0.85`, `yaw_increment_energy <= 0.002`, `status_ok_ratio >= 0.98` | Phase lag grows, unstable yaw oscillation, controller status drops |
| reverse thrust steering | RT-STEP | Confirm sign inversion versus forward at same delta | `(-16 N, +0.35 rad, 6 s) -> (-16 N, -0.35 rad, 6 s)` | Segment 1: `r>0`; Segment 2: `r<0` | `turn_yaw_pair_samples >= 100`, agreement ratio `>= 0.88`, `yaw_flip_rate <= 0.15` | No sign inversion, weak yaw authority in reverse, asymmetric response |
| near-lateral thrust orientation (±pi/2) | LAT-NEAR-90 | Probe behavior near max turning leverage | `(+12 N, +1.45 rad, 5 s) -> (+12 N, -1.45 rad, 5 s)` | Segment 1 strongly negative `r`; Segment 2 strongly positive `r` | agreement ratio `>= 0.80`, median `|r| >= 0.04 rad/s`, no diverging `|r|` trend | Sign collapse near saturation, numeric instability near `|delta|≈pi/2`, clipping-induced bias |
| spin-in-place / low-surge yaw | SPIN-LOW-U | Produce yaw with minimal surge translation | `(+10 N, +1.30 rad, 4 s) -> (+10 N, -1.30 rad, 4 s)` repeated 2x | Segment-wise yaw sign follows proxy; surge stays low | segment agreement `>= 0.80`, median `|u| <= 0.12 m/s`, sign-switch settling `<= 1.5 s` | Vehicle drifts forward instead of spinning, slow yaw reversal, cross-coupled sway runaway |
| saturation/rate-limit stress | SAT-RATE | Stress actuator limits and sign robustness under fast commands | `thrust square wave ±20 N @ 0.5 Hz`, `delta square wave ±0.45 rad @ 0.5 Hz`, `24 s` | `r` sign should follow commanded proxy despite clipping/rate limit | agreement ratio `>= 0.75`, excess yaw flips over commanded flips `<= 0.10`, `|r|` bounded (`p99 <= 1.2 rad/s`) | Limit-cycle chatter, sign aliasing at switches, unbounded yaw bursts |
| disturbance/recovery (if feasible) | DIST-RECOV | Verify disturbance rejection and re-lock to expected yaw sign | Hold `(+18 N, +0.35 rad, 16 s)` and inject mid-run yaw disturbance pulse (e.g. `tau_env[Nz]=+40` for `2 s`) | During steady windows, `sign(r)` matches proxy before and after disturbance | post-disturbance re-lock `<= 3.0 s`, post-window agreement `>= 0.82`, post-window yaw variance `<= 1.2x` baseline | Long recovery tail, persistent wrong-sign yaw, oscillatory recovery |

## Implement Next (Priority)
1. `FT-STEP` (fast baseline, high diagnostic value).
2. `RT-STEP` (catches reverse-sign regressions not covered by forward-only tests).
3. `LAT-NEAR-90` (high leverage region, likely to expose clipping/nonlinear bugs).
4. `SPIN-LOW-U` (validates low-surge yaw coupling and practical maneuverability).
5. `SAT-RATE` (robustness under realistic saturation/rate-limit stress).
