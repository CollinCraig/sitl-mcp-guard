#!/usr/bin/env bash
# Start ArduPilot Copter SITL and run scripts/sitl_smoke_test.py against it.
# Both run inside a private network namespace with only a loopback interface, so this
# run cannot talk to, or be disturbed by, any other MAVLink process on the machine.
# Linux or WSL only. Needs unprivileged user namespaces (unshare -Urn).
#
# Usage: ARDUPILOT_DIR=~/ardupilot PYTHON=~/venv/bin/python scripts/run_sitl_smoke.sh OUT_DIR
# Exit codes: 0 pass, 1 a check failed, 2 usage, 3 SITL binary not found (skipped).
set -euo pipefail

repo="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
out="${1:?usage: run_sitl_smoke.sh OUT_DIR}"
ardupilot="${ARDUPILOT_DIR:-$HOME/ardupilot}"
python="${PYTHON:-python3}"
binary="$ardupilot/build/sitl/bin/arducopter"
[ -x "$binary" ] || { echo "SKIPPED: no ArduPilot SITL binary at $binary"; exit 3; }

if [ -z "${SITL_SMOKE_IN_NAMESPACE:-}" ]; then
  export SITL_SMOKE_IN_NAMESPACE=1
  exec unshare -Urn bash "$0" "$@"
fi

ip link set lo up
links="$(ip -o link show | wc -l)"
[ "$links" -eq 1 ] || { echo "expected only lo in the namespace, found $links interfaces" >&2; exit 2; }
echo "private network namespace $(readlink /proc/self/ns/net), interfaces: lo only"
echo "arducopter: $binary"

work="$(mktemp -d "${TMPDIR:-/tmp}/sitl-mcp-guard-smoke.XXXXXX")"
cd "$work"
nice -n 19 "$binary" --model + --speedup "${SITL_SPEEDUP:-1}" --sysid 1 \
  --home -35.363261,149.165230,584,353 \
  --defaults "$ardupilot/Tools/autotest/default_params/copter.parm" \
  --serial0 udpclient:127.0.0.1:14550 > "$work/arducopter.log" 2>&1 &
sitl_pid=$!
trap 'kill "$sitl_pid" 2>/dev/null || true' EXIT
echo "SITL pid $sitl_pid, work dir $work"

status=0
nice -n 19 timeout "${SMOKE_TIMEOUT_S:-900}" "$python" "$repo/scripts/sitl_smoke_test.py" \
  --connect udpin:127.0.0.1:14550 --out "$out" || status=$?
exit "$status"
