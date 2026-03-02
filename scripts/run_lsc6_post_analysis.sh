#!/usr/bin/env bash
set -euo pipefail

usage() {
  cat <<'EOF'
Run lsc6, pick the newest rosbag, and analyze it.

Usage:
  scripts/run_lsc6_post_analysis.sh [script options] [--] [lsc6 args]

Script options:
  --assert                  Fail if analyzer thresholds fail.
  --report-json PATH        Output path for analysis JSON report.
  --bag-dir PATH            Rosbag directory (default: artifacts/rosbags).
  -h, --help                Show this help message.

Examples:
  scripts/run_lsc6_post_analysis.sh
  scripts/run_lsc6_post_analysis.sh -- --PATH=CIRCLE duration=30
  scripts/run_lsc6_post_analysis.sh --assert --report-json artifacts/circle_report.json -- --PATH=CIRCLE
EOF
}

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo_root="$(cd "${script_dir}/.." && pwd)"

# If called from the host, rerun inside the minimal Docker runtime.
if [[ ! -f /root/code/common_scripts.sh ]]; then
  quoted_args=""
  for arg in "$@"; do
    quoted_args+=" $(printf "%q" "${arg}")"
  done
  exec "${repo_root}/run_docker_min.sh" bash -lc "cd /root/code && ./scripts/run_lsc6_post_analysis.sh${quoted_args}"
fi

assert_mode=0
report_json=""
bag_dir="artifacts/rosbags"
lsc6_args=()

while (($# > 0)); do
  case "$1" in
    --assert)
      assert_mode=1
      shift
      ;;
    --report-json)
      shift
      if (($# == 0)); then
        echo "error: --report-json requires a value" >&2
        exit 2
      fi
      report_json="$1"
      shift
      ;;
    --report-json=*)
      report_json="${1#*=}"
      shift
      ;;
    --bag-dir)
      shift
      if (($# == 0)); then
        echo "error: --bag-dir requires a value" >&2
        exit 2
      fi
      bag_dir="$1"
      shift
      ;;
    --bag-dir=*)
      bag_dir="${1#*=}"
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    --)
      shift
      lsc6_args+=("$@")
      break
      ;;
    *)
      lsc6_args+=("$1")
      shift
      ;;
  esac
done

cd /root/code
mkdir -p "${bag_dir}"
before_latest="$(ls -td "${bag_dir}"/sim_controller_* 2>/dev/null | head -n1 || true)"

# Prevent concurrent runs across agents/sessions on the same workspace.
lock_file="artifacts/.run_lsc6_post_analysis.lock"
if command -v flock >/dev/null 2>&1; then
  exec 9>"${lock_file}"
  if ! flock -n 9; then
    echo "error: another run_lsc6_post_analysis.sh instance is already running" >&2
    exit 3
  fi
else
  lock_dir="${lock_file}.d"
  if ! mkdir "${lock_dir}" 2>/dev/null; then
    echo "error: another run_lsc6_post_analysis.sh instance is already running" >&2
    exit 3
  fi
  trap 'rmdir "${lock_dir}" 2>/dev/null || true' EXIT
fi

# setup.bash may reference optional vars that are unset under nounset.
set +u
source /root/code/common_scripts.sh
set -u
lsc6 "${lsc6_args[@]}"

latest_bag="$(ls -td "${bag_dir}"/sim_controller_* 2>/dev/null | head -n1 || true)"
if [[ -z "${latest_bag}" ]]; then
  echo "error: no rosbag directory found under ${bag_dir}" >&2
  exit 1
fi
if [[ "${latest_bag}" == "${before_latest}" ]]; then
  echo "warning: newest rosbag did not change; analyzing ${latest_bag}" >&2
fi

if [[ -z "${report_json}" ]]; then
  report_json="artifacts/tracking_report_$(basename "${latest_bag}").json"
fi

analyze_cmd=(python3 scripts/analyze_tracking_bag.py "${latest_bag}" --report-json "${report_json}")
if [[ "${assert_mode}" -eq 1 ]]; then
  analyze_cmd+=(--assert)
fi
"${analyze_cmd[@]}"

echo "Latest bag: ${latest_bag}"
echo "Analysis JSON: ${report_json}"
