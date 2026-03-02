# Agent Plans

This document is a lightweight planning ledger for work done in this repository. Use it to track goals, execution steps, and decisions for ongoing tasks so contributors can quickly understand what is in flight and why.

## When to Use

- Start a new plan when a task spans multiple files or requires coordination across packages.
- Update the plan after completing a meaningful step or when scope changes.
- Close a plan once the task is merged or abandoned.

## Plan Format

Use the template below for each new plan. Keep steps small and verifiable, and mark status as `pending`, `in_progress`, or `done`.

```
### Plan: <short title>

Owner: <name or handle>
Target: <branch / issue / milestone>
Status: <active | paused | closed>

Goals
- <what success looks like in one or two bullets>

Steps
- [pending] <step 1>
- [pending] <step 2>
- [pending] <step 3>

Notes
- <risks, constraints, or dependencies>

Decisions
- <decision and rationale>
```

## Current Focus

This file is now aligned with the active 6DOF roadmap and robustness work.

### Plan: Commit Wave and Scope Hygiene

Owner: isak
Target: mainline stabilization branch
Status: active

Goals
- Land many small, reviewable commits with clear scope boundaries.
- Keep generated artifacts and scratch files out of git history.

Steps
- [in_progress] Add/maintain `.gitignore` coverage for local experiment outputs.
- [pending] Split current work into minimal commit units (analysis, docs, control, launch/sim, tests).
- [pending] Run quick compile/test checks between commits.
- [pending] Ensure no unrelated files are staged in each commit.

Notes
- Commit sequence and acceptance checks are defined in `STRATEGY.md`.

Decisions
- Prefer small commits over large "batch" commits to simplify review and rollback.

### Plan: Hard-Path Robustness Matrix

Owner: isak
Target: robustness benchmark baseline (6DOF)
Status: active

Goals
- Prove robustness on hard paths and long durations with repeat runs.
- Replace anecdotal "good run" confidence with statistical evidence.

Steps
- [pending] Define fixed hard-path suite (`tight_s`, `u_turn`, `chicane`, `loop_reentry`, `mixed_curvature`).
- [pending] Run matrix: durations `20/40/60/80s`, `3` repeats each.
- [pending] Collect required metrics (`cte_mean`, `cte_post`, `ma_mean`, `ma_late_minus_early`, `ma_under_target_ratio_late`, `solver_status_ok_ratio`, `u_ref_ratio_late`).
- [pending] Publish scoreboard and pass/fail summary under `artifacts/hard_path_benchmark/<date>/`.

Notes
- Queueing/isolation rules from `.codex/TESTING.md` are mandatory for comparable runs.

Decisions
- Robustness acceptance is gate-based and repeat-based, not single-run based.

### Plan: Distill Controller Fundamentals (No Behavior Change)

Owner: isak
Target: controller maintainability without logic drift
Status: pending

Goals
- Refactor controller internals into clear modules while preserving behavior/logic.
- Keep output behavior equivalent within tolerance envelopes.

Steps
- [pending] Freeze golden baselines from robustness suite.
- [pending] Add equivalence harness (same input streams -> compare command/output traces).
- [pending] Refactor into modules: reference scheduling, mode manager, assist/recovery, command conditioning.
- [pending] Validate no KPI regression after each refactor slice.

Notes
- This plan starts only after robustness gates are consistently met.

Decisions
- Structure-only refactor; algorithm changes are out of scope for this phase.

### Plan: Remaining Physics Integration (Deferred)

Owner: isak
Target: high-fidelity physics expansion
Status: paused

Goals
- Add remaining physics terms incrementally once controller robustness is proven.

Steps
- [pending] Gate on robustness matrix pass and low variance in long-horizon runs.
- [pending] Re-enable/extend physics term families one at a time.
- [pending] Validate each increment with regression analytics and launch tests.

Notes
- Deferred by policy until control instability is no longer the dominant factor.

Decisions
- "Control super robust first, then more physics" is mandatory sequencing.

### Bug Ledger (Active)

- `BUG-A`: Turn-intent vs trajectory mismatch (historically severe; now reduced, still monitor under stress).
- `BUG-B`: Long-horizon oscillation/drift/stall variance in `duration=60` repeats.
- `BUG-C`: Straight-linger then aggressive centerline correction bursts.

Source of truth:
- Detailed bug status, evidence, and acceptance checks live in `.codex/BACKLOG.md`.

## Backlog

- Implement a steerable stern rotor command message/topic (angle + thrust) and keep `/cmd_thrust` as a compatibility layer if needed.
- Add controller-side saturation and rate limits for rotor angle and thrust.
- Add path regression scenarios (circle/square/straight) with basic metrics: average cte, heading error, and steady forward speed.
- Add a "path sweep" test mode that runs multiple path types in CI (short duration, no viz) and reports pass/fail.
- Set up a `colcon test`-compatible unit testing workflow; current `pytest` flow does not integrate with `colcon build`.
- Add a short smoke test that launches the system for 5-10 seconds and ensures core nodes do not crash.
- Add launch tests (for example, `launch_testing`) to exercise core launch files.
- Add a general launch that starts the core stack and allows toggling visualization on/off via a flag (planner stays in the core set).
- Add a flag to choose the map/trajectory type (circle, straight line, or default/normal).
- Implement trajectory-type handling in the planner so map selection stays active.
- Fix the 90-degree B-spline projection issue.
  Notes
  - Potential fallback: when projection jumps, prefer global minimal-distance search instead of local Newton refinement.
  - Use vehicle heading to bias the search window (restrict candidate samples to headings within a threshold).
  - Add a continuity gate: reject t jumps beyond a threshold and fall back to closest sample in a bounded window.
  - Add a max-jump sanity check on projection t and clamp or hold when exceeded.

## Maintenance Rules

- Keep content concise; avoid dumping logs or large outputs.
- Prefer linking to paths (for example, `src/sj_sim/sj_sim/sim_node.py`) rather than duplicating code.
- Remove completed plans after they have been closed for a while to keep this file short.
