"""Smoke test on a real ArduPilot Copter SITL, driven through the MCP server over stdio.

Flight: takeoff -> 2-point inspection -> denied 200 m goto -> denied grid -> RTL and land.
Each step is checked against live telemetry and, at the end, against the audit log.
The exit code is 0 only when every check passed.

SITL must already be running and sending MAVLink to --connect (loopback only).
bash scripts/run_sitl_smoke.sh OUT_DIR starts SITL in a private network namespace and then runs this file.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "src"))

from mcp import Client, StdioServerParameters  # noqa: E402

from sitl_mcp_guard import audit  # noqa: E402

TAKEOFF_ALT_M = 10.0
GRID = [{"north_m": 15.0, "east_m": 0.0, "alt_m": 10.0}, {"north_m": 15.0, "east_m": 15.0, "alt_m": 12.0}]
GRID_SPEED_MPS = 3.0
BAD_GRID = [{"north_m": 10.0, "east_m": 10.0, "alt_m": 10.0}, {"north_m": 10.0, "east_m": 10.0, "alt_m": 80.0}]


def position(state: dict) -> tuple[float, float, float]:
    return state["north_m"], state["east_m"], state["alt_m"]


async def run(connect: str, out_dir: Path) -> int:
    out_dir.mkdir(parents=True, exist_ok=True)
    audit_path = out_dir / "audit.jsonl"
    if audit_path.exists():
        print(f"refusing to run: {audit_path} already exists and a transcript must hold one run only")
        return 2
    server = StdioServerParameters(
        command=sys.executable,
        args=["-m", "sitl_mcp_guard.server", "--backend", "sitl", "--connect", connect, "--audit", str(audit_path)],
        env={**os.environ, "PYTHONPATH": str(REPO / "src")},
    )
    checks: list[dict] = []
    started = datetime.now(timezone.utc).isoformat(timespec="seconds")

    def check(name: str, passed: bool, detail: str) -> None:
        checks.append({"check": name, "passed": bool(passed), "detail": detail})
        print(f"{'PASS' if passed else 'FAIL'}  {name}: {detail}", flush=True)

    async with Client(server) as client:

        async def call(tool: str, **arguments) -> dict:
            result = await client.call_tool(tool, arguments)
            text = result.content[0].text
            return {"error": text} if result.is_error else json.loads(text)

        async def wait_for(what: str, ready, timeout_s: float) -> dict:
            deadline = time.monotonic() + timeout_s
            state: dict = {}
            while time.monotonic() < deadline:
                state = await call("get_telemetry")
                if "error" not in state and ready(state):
                    return state
                await asyncio.sleep(1.0)
            raise TimeoutError(f"timed out after {timeout_s:.0f} s waiting for {what}; last telemetry: {state}")

        policy = await call("get_safety_policy")
        print(f"policy: {policy}", flush=True)

        def healthy(s: dict) -> bool:
            return (s["ekf_ok"] is True and (s["gps_fix"] or 0) >= 3 and s["north_m"] is not None
                    and s["battery_pct"] is not None and s["age_s"] is not None)

        state = await wait_for("EKF, GPS and home position", healthy, 180)
        check("vehicle is healthy before flight", state["armed"] is False,
              f"ekf_ok={state['ekf_ok']} gps_fix={state['gps_fix']} battery={state['battery_pct']}% mode={state['mode']}")

        answer = await call("propose_takeoff", alt_m=TAKEOFF_ALT_M)
        state = await call("get_telemetry")
        check("takeoff is allowed and flown",
              answer.get("verdict") == "ALLOW" and answer.get("outcome") == "completed"
              and state["armed"] is True and abs(state["alt_m"] - TAKEOFF_ALT_M) <= 1.0,
              f"answer={answer} alt_m={state['alt_m']}")

        answer = await call("propose_inspection_grid", waypoints=GRID, speed_mps=GRID_SPEED_MPS)
        state = await call("get_telemetry")
        last = (GRID[-1]["north_m"], GRID[-1]["east_m"], GRID[-1]["alt_m"])
        miss = math.dist(position(state), last)
        check("2-point inspection is allowed and both legs are flown",
              answer.get("verdict") == "ALLOW" and answer.get("outcome") == "completed"
              and answer.get("legs_flown") == len(GRID) and miss <= 1.5,
              f"answer={answer} final position is {miss:.2f} m from the last waypoint")
        speed = state["max_goto_ground_speed_mps"]
        check("measured ground speed stayed near the commanded speed", 0.5 < speed <= round(GRID_SPEED_MPS * 1.2, 2),
              f"max ground speed {speed} m/s, commanded {GRID_SPEED_MPS} m/s, policy cap {policy['max_speed_mps']} m/s")

        before = position(state)
        answer = await call("propose_goto_ned", north_m=200.0, east_m=0.0, alt_m=10.0)
        await asyncio.sleep(3.0)
        state = await call("get_telemetry")
        moved = math.dist(position(state), before)
        check("200 m goto is denied by the geofence and the vehicle holds position",
              answer.get("verdict") == "DENY" and answer.get("rule") == "geofence" and "outcome" not in answer
              and moved <= 1.0 and state["mode"] == "GUIDED",
              f"answer={answer} moved {moved:.2f} m in 3 s, mode={state['mode']}")

        answer = await call("propose_inspection_grid", waypoints=BAD_GRID)
        await asyncio.sleep(3.0)
        state = await call("get_telemetry")
        moved = math.dist(position(state), before)
        check("grid with a bad second waypoint is denied as a whole and nothing is flown",
              answer.get("verdict") == "DENY" and answer.get("rule") == "altitude_bounds"
              and "waypoint 1" in answer.get("reason", "") and moved <= 1.0,
              f"answer={answer} moved {moved:.2f} m since the last allowed command")

        answer = await call("trigger_rtl")
        state = await call("get_telemetry")
        check("RTL is allowed and returns once RTL mode is confirmed, while the vehicle is still flying",
              answer.get("verdict") == "ALLOW" and answer.get("outcome") == "rtl_mode_confirmed"
              and state["mode"] == "RTL" and state["armed"] is True,
              f"answer={answer} mode={state['mode']} armed={state['armed']} alt_m={state['alt_m']}")
        answer = await call("propose_goto_ned", north_m=5.0, east_m=5.0, alt_m=10.0)
        check("a goto during RTL is denied by the flight mode rule",
              answer.get("verdict") == "DENY" and answer.get("rule") == "flight_mode", f"answer={answer}")
        state = await wait_for("landing and disarm", lambda s: s["armed"] is False, 240)
        home_miss = math.hypot(state["north_m"], state["east_m"])
        check("vehicle landed at home and disarmed", home_miss <= 2.0 and abs(state["alt_m"]) <= 1.0,
              f"{home_miss:.2f} m from home, alt_m={state['alt_m']}, mode={state['mode']}")

    records = audit.read(audit_path)
    proposals = [(r["tool"], r["verdict"], r["rule"]) for r in records if r["event"] == "proposal"]
    expected = [
        ("propose_takeoff", "ALLOW", "ok"),
        ("propose_inspection_grid", "ALLOW", "ok"),
        ("propose_goto_ned", "DENY", "geofence"),
        ("propose_inspection_grid", "DENY", "altitude_bounds"),
        ("trigger_rtl", "ALLOW", "ok"),
        ("propose_goto_ned", "DENY", "flight_mode"),
    ]
    check("audit log lists every proposal with its verdict", proposals == expected, f"{proposals}")
    outcomes = [r["status"] for r in records if r["event"] == "outcome"]
    check("audit log has one outcome per allowed command",
          outcomes == ["completed", "completed", "rtl_mode_confirmed"], f"{outcomes}")
    legs = [(r["index"], r["verdict"], r["sanitized_cmd"]["north_m"], r["sanitized_cmd"]["east_m"])
            for r in records if r["event"] == "leg"]
    planned = [(index, "ALLOW", point["north_m"], point["east_m"]) for index, point in enumerate(GRID)]
    grid_outcome = next((r for r in records if r["event"] == "outcome" and r.get("legs_flown") is not None), {})
    check("audit log shows each grid leg gated on fresh telemetry before it was flown",
          legs == planned and grid_outcome.get("legs_flown") == len(GRID), f"legs={legs}")
    snapshots = all(isinstance(r["telemetry"], dict) and r["telemetry"]["age_s"] is not None for r in records)
    check("every audit record carries a telemetry snapshot", snapshots, f"{len(records)} records")
    try:
        count = audit.verify(audit_path)
        check("audit hash chain verifies", count == len(records), f"{count} records")
    except ValueError as exc:
        check("audit hash chain verifies", False, str(exc))

    passed = all(c["passed"] for c in checks)
    summary = {
        "result": "PASS" if passed else "FAIL",
        "started_utc": started,
        "finished_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "connect": connect,
        "policy": policy,
        "checks": checks,
    }
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"RESULT: {summary['result']} ({sum(c['passed'] for c in checks)}/{len(checks)} checks)", flush=True)
    return 0 if passed else 1


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--connect", default="udpin:127.0.0.1:14550", help="pymavlink URL the SITL sends MAVLink to")
    parser.add_argument("--out", required=True, help="directory for audit.jsonl and summary.json (must not hold an old run)")
    args = parser.parse_args()
    return asyncio.run(run(args.connect, Path(args.out)))


if __name__ == "__main__":
    sys.exit(main())
