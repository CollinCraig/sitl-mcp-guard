#!/usr/bin/env bash
# Linux / WSL. Each case gets a new simulator, parameter store and loopback link.
# PYTHON           interpreter with this package's dependencies (default ~/sitl-mcp-guard.venv/bin/python)
# ARDUPILOT_DIR    ArduPilot checkout with a built Copter SITL binary (default ~/ardupilot)
# CASE_TIMEOUT_S   wall-clock limit for one case (default 240). On expiry the runner and
#                  its simulator are stopped and this script exits 124.
set -euo pipefail
if (( $# < 1 || $# > 2 )); then
  echo "usage: run_sitl_fault_scenarios.sh NEW_OUT_DIR [A|B|C]" >&2
  exit 2
fi
PYTHON="${PYTHON:-$HOME/sitl-mcp-guard.venv/bin/python}"
ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot}"
repo="$(cd "$(dirname "$0")/.." && pwd)"
out="$(realpath -m -- "$1")"
cases=(A B C)
if (( $# == 2 )); then cases=("$2"); fi
for scenario in "${cases[@]}"; do
  # timeout signals its whole process group, so the simulator started by the runner stops too.
  timeout -k 10 "${CASE_TIMEOUT_S:-240}" unshare -Urn bash -euc 'ip link set lo up; exec "$@"' _ \
    "$PYTHON" "$repo/scripts/run_sitl_fault_scenarios.py" \
    "$scenario" "$out" --ardupilot "$ARDUPILOT_DIR"
done
