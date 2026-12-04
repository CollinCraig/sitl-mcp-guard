#!/usr/bin/env bash
# Linux / WSL. Each case gets a new simulator, parameter store and loopback link.
set -euo pipefail
if (( $# < 1 || $# > 2 )); then
  echo "usage: run_sitl_fault_scenarios.sh NEW_OUT_DIR [A|B|C]" >&2
  exit 2
fi
repo="$(cd "$(dirname "$0")/.." && pwd)"
out="$(realpath -m -- "$1")"
cases=(A B C)
if (( $# == 2 )); then cases=("$2"); fi
for scenario in "${cases[@]}"; do
  unshare -Urn bash -euc 'ip link set lo up; exec "$@"' _ \
    "$HOME/sitl-mcp-guard.venv/bin/python" "$repo/scripts/run_sitl_fault_scenarios.py" \
    "$scenario" "$out" --ardupilot "${ARDUPILOT_DIR:-$HOME/src/ardupilot}"
done
