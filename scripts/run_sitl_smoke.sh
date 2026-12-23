#!/usr/bin/env bash
# Start ArduPilot Copter SITL and run scripts/sitl_smoke_test.py against it.
# Both run inside a private network namespace with only a loopback interface, so this
# run cannot talk to, or be disturbed by, any other MAVLink process on the machine.
# Linux or WSL only. Needs unprivileged user namespaces (unshare -Urn).
#
# Usage: ARDUPILOT_DIR=~/ardupilot PYTHON=~/venv/bin/python bash scripts/run_sitl_smoke.sh OUT_DIR
# Exit codes: 0 pass, 1 a check failed, 2 usage, 3 SITL binary not found (skipped).
set -euo pipefail

repo="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
[ "$#" -eq 1 ] || { echo "usage: run_sitl_smoke.sh OUT_DIR" >&2; exit 2; }
ardupilot="$(realpath -m -- "${ARDUPILOT_DIR:-$HOME/ardupilot}")"  # absolute: the simulator runs from a scratch directory
binary="$ardupilot/build/sitl/bin/arducopter"
[ -x "$binary" ] || { echo "SKIPPED: no ArduPilot SITL binary at $binary"; exit 3; }

# Make OUT_DIR and a relative PYTHON absolute now, for the same reason.
# -s keeps a venv's python symlink as it is, so the venv is still used.
out="$(realpath -m -- "$1")"
python="${PYTHON:-python3}"
case "$python" in */*) python="$(realpath -m -s -- "$python")" ;; esac

if [ -z "${SITL_SMOKE_IN_NAMESPACE:-}" ]; then
  export SITL_SMOKE_IN_NAMESPACE=1 PYTHON="$python"
  exec unshare -Urn bash "$(readlink -f "$0")" "$out"
fi

ip link set lo up
links="$(ip -o link show | wc -l)"
[ "$links" -eq 1 ] || { echo "expected only lo in the namespace, found $links interfaces" >&2; exit 2; }
echo "private network namespace $(readlink /proc/self/ns/net), interfaces: lo only"
echo "arducopter: $binary"

work="$(mktemp -d "${TMPDIR:-/tmp}/sitl-mcp-guard-smoke.XXXXXX")"
sitl_pid=""
cleanup() {
  if [ -n "$sitl_pid" ]; then
    kill "$sitl_pid" 2>/dev/null || true
    wait "$sitl_pid" 2>/dev/null || true
  fi
  cd /
  case "$work" in */sitl-mcp-guard-smoke.*) rm -rf -- "$work" ;; esac  # the scratch directory only, never OUT_DIR
}
trap cleanup EXIT

cd "$work"
nice -n 19 "$binary" --model + --speedup "${SITL_SPEEDUP:-1}" --sysid 1 \
  --home -35.363261,149.165230,584,353 \
  --defaults "$ardupilot/Tools/autotest/default_params/copter.parm" \
  --serial0 udpclient:127.0.0.1:14550 > "$work/arducopter.log" 2>&1 &
sitl_pid=$!
echo "SITL pid $sitl_pid, scratch directory $work (removed on exit)"

status=0
nice -n 19 timeout "${SMOKE_TIMEOUT_S:-900}" "$python" "$repo/scripts/sitl_smoke_test.py" \
  --connect udpin:127.0.0.1:14550 --out "$out" || status=$?
exit "$status"
