# P0/P1 Benchmark Strategy

## Goal
Run the `P0`/`P1` backlog gates continuously while keeping the MPC model as simple as possible without breaking launch/path-following behavior.

## Scope (Now)
- `P0`: fast phased reliability gate (`scripts/test_phased_fast.sh`)
- `P0`: launch path-following stability checks (`3dof` + `6dof`, full-lap remains opt-in)
- `P0`: safe command fallback on solver failure
- `P1`: MPC regression behavior checks
- `P1`: remove/suppress horizon deprecation noise during benchmark runs

## Model Policy
- Default to a simplified MPC prediction model (`model_use_coupling: false`) for 3-DOF style runs.
- Keep coupling enabled for 6-DOF launch config (`model_use_coupling: true`) because circle stability needs it.
- Keep actuator/safety saturation strict (`clamp_rotor_command`) so solver failures always publish safe zero commands.

## Benchmark Commands
Run inside Docker:

```bash
./run_docker_min.sh bash -lc '
if [ ! -d /usr/include/numpy ]; then
  for candidate in \
    /usr/local/lib/python3.10/dist-packages/numpy/_core/include/numpy \
    /usr/local/lib/python3.10/dist-packages/numpy/core/include/numpy \
    /usr/lib/python3/dist-packages/numpy/core/include/numpy; do
    if [[ -d "${candidate}" ]]; then ln -s "${candidate}" /usr/include/numpy; break; fi
  done
fi
cd /root/code && source /root/code/common_scripts.sh &&
colcon build --packages-select sj_controller sj_launch --symlink-install &&
bash scripts/test_phased_fast.sh &&
colcon test --packages-select sj_controller --pytest-args -k "test_mpc_controller or test_controller_command_safety or test_mpc_phases" --event-handlers console_direct+ &&
colcon test --packages-select sj_launch --pytest-args -k "path_following_3dof_launch or path_following_6dof_launch" --event-handlers console_direct+
'
```

## Pass Criteria
- `scripts/test_phased_fast.sh` passes under `SJ_FAST_MAX_SEC` (default 60s).
- `test_mpc_controller`, `test_controller_command_safety`, `test_mpc_phases` pass.
- `test_path_following_3dof_launch` and `test_path_following_6dof_launch` pass in default mode.
- Full-lap circle tests remain opt-in with `SJ_ENABLE_FULL_CIRCLE_TEST=1`.

## Next Optimization Loop
1. Keep simplified model as default.
2. If a benchmark regresses, first tune weights/bounds; do not re-complexify immediately.
3. Re-enable coupling only per-scenario where required (currently 6-DOF).
4. When stable, freeze parameters and record benchmark deltas in `artifacts/`.
