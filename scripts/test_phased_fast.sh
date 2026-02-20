#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MAX_SEC="${SJ_FAST_MAX_SEC:-60}"

export PYTHONPATH="${ROOT_DIR}/src/sj_controller:${ROOT_DIR}/src/sj_sim:${ROOT_DIR}/src/sj_utils:${PYTHONPATH:-}"

start_ts="$(date +%s)"

if command -v pytest >/dev/null 2>&1; then
  PYTEST_CMD=(pytest)
else
  PYTEST_CMD=(python3 -m pytest)
fi

"${PYTEST_CMD[@]}" -q \
  "${ROOT_DIR}/src/sj_controller/test/test_controller_command_safety.py" \
  "${ROOT_DIR}/src/sj_controller/test/test_mpc_phases.py" \
  "${ROOT_DIR}/src/sj_sim/test/test_fossen_phases.py"

end_ts="$(date +%s)"
elapsed_sec="$((end_ts - start_ts))"
echo "Fast phased suite runtime: ${elapsed_sec}s (target <= ${MAX_SEC}s)."

if (( elapsed_sec > MAX_SEC )); then
  echo "Fast phased suite exceeded runtime target." >&2
  exit 2
fi
