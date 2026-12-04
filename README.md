# sitl-mcp-guard

An MCP server that lets an AI agent fly a simulated ArduPilot copter, with a deterministic safety gate between the agent and the vehicle.

The agent never sends a flight command. It sends a proposal. A small, pure Python function checks the proposal against explicit limits and the current telemetry, and only an approved, rebuilt command reaches the vehicle adapter. Every proposal and verdict is written to an audit log.

**Scope:** ArduPilot Copter SITL (the simulator) and an offline fake vehicle. Nothing here has flown on physical hardware, and it is not a substitute for the autopilot's own failsafes and fence. It is a prototype.

## How it works

```
agent (MCP client)
   |  propose_goto_ned(north_m=200, ...)
   v
server.py        six MCP tools, no flight logic
   v
guard.py         1. read telemetry   2. ask the gate   3. write the audit record
   |             4. execute only decision.sanitized_cmd   5. write the outcome
   v
safety_gate.py   evaluate(cmd, telemetry, policy) -> GateDecision      (pure, 144 lines)
   v
adapters/        fake_vehicle.py (offline, deterministic)  |  sitl_mavlink.py (pymavlink, real SITL)
```

The gate is the file to read first: [src/sitl_mcp_guard/safety_gate.py](src/sitl_mcp_guard/safety_gate.py).

## What the gate enforces

Positions are metres from home: `north_m`, `east_m`, and `alt_m` as height above home. Defaults are in `SafetyPolicy`.

| Rule name | Denies when | Default |
|---|---|---|
| `geofence` | horizontal distance from home is over the limit (a circle, like ArduPilot's `FENCE_RADIUS`) | 50 m |
| `altitude_bounds` | commanded height is outside the band | 2 m to 30 m |
| `speed_cap` | speed is zero, negative or over the cap | 5 m/s |
| `step_distance` | one leg, measured from the previous point, is too long | 40 m |
| `battery_floor` | battery is below the floor | 25 % |
| `ekf_unhealthy` | `ekf_ok` is anything other than `true` | |
| `gps_fix` | GPS fix type is below 3D | 3 |
| `telemetry_missing` | telemetry is absent, or a field is missing, non-finite or the wrong type | |
| `telemetry_stale` | the oldest telemetry reading is too old | 2 s |
| `armed_state` | takeoff while armed, or goto / grid while disarmed | |
| `non_finite` | a command number is `NaN`, infinite, `None`, a string or a bool | |
| `empty_mission`, `mission_too_long` | waypoint list is empty, not a list, or too long | 20 |
| `malformed_command` | the command or a waypoint is not an object, or the type is unknown | |
| `gate_error` | the gate itself raised an exception (a bug must never become an allow) | |
| `rejected_before_gate` | the MCP SDK refused the arguments before a tool ran (audited as a DENY) | |

Design points:

- **Fail closed.** `evaluate()` has one line that builds an allow. Every other path, including an unexpected exception, returns a denial.
- **Pure.** No I/O, no clock, no state. Same inputs, same decision. That is what makes it testable at every boundary.
- **Sanitized output.** The gate returns a rebuilt command that holds only known keys and finite floats. The adapter executes that, never the agent's original dict.
- **Whole mission first.** `propose_inspection_grid` validates every waypoint before the first one is flown. One bad waypoint denies the mission.
- **Health is checked again in flight.** Before each leg of an approved grid the guard asks the gate again. If battery, EKF, GPS or telemetry freshness fails, it commands RTL.
- **RTL is always allowed.** `trigger_rtl` passes the gate with any telemetry, including none.

## MCP tools

| Tool | Gated | What it does |
|---|---|---|
| `get_telemetry()` | read-only | position, battery, EKF, GPS, armed, mode |
| `get_safety_policy()` | read-only | the limits in force |
| `propose_takeoff(alt_m)` | yes | arm and climb |
| `propose_goto_ned(north_m, east_m, alt_m, speed_mps=2.0)` | yes | fly to one position |
| `propose_inspection_grid(waypoints, speed_mps=2.0)` | yes | fly a list of `{north_m, east_m, alt_m}` in order |
| `trigger_rtl()` | always allowed | return to launch and land |

A gated tool answers `{"verdict": "ALLOW" | "DENY", "rule": ..., "reason": ...}` and, when allowed, an `outcome`.

## Audit log

`audit.jsonl` is append-only, one JSON object per line: the proposal as received, the verdict, the rule, the sanitized command and the telemetry snapshot the gate saw. A second record holds the outcome after execution. Each line stores the SHA-256 of the previous line, so an edited, removed or reordered line is found by `audit.verify()`. The chain makes tampering evident. It does not prevent it: someone who can rewrite the whole file can rebuild the chain, and the last line has no successor to protect it.

## Quick start

```
python -m venv .venv
.venv\Scripts\activate            (Linux and macOS: source .venv/bin/activate)
pip install -e ".[dev]"
python -m pytest
python scripts/mutation_check.py
python -m sitl_mcp_guard.server --backend fake
```

The server speaks MCP over stdio. To use the simulator, install the `sitl` extra, start ArduPilot Copter SITL with MAVLink going to a UDP port, and run:

```
python -m sitl_mcp_guard.server --backend sitl --connect udpin:127.0.0.1:14550 --audit audit.jsonl
```

`--policy limits.json` replaces any `SafetyPolicy` defaults.

## Verification

| Check | Result | How to run it |
|---|---|---|
| Unit tests for the gate | 238 passed in about 0.2 s | `python -m pytest tests/test_safety_gate.py` |
| End-to-end MCP tests on the fake vehicle | 25 passed in about 2 s (most of it is importing the MCP SDK) | `python -m pytest tests/test_mcp_offline.py` |
| Mutation check | 49 of 49 mutants caught | `python scripts/mutation_check.py` |
| Real ArduPilot SITL smoke test | PASS, 12 of 12 checks, ArduPilot 4.7.2 (fb773567) Copter SITL, 2026-12-04 | `scripts/run_sitl_smoke.sh OUT_DIR` |

The mutation check weakens or removes one safety check at a time in a temporary copy of the gate (limit off, limit loosened by 0.5, type check off, catch-all turned into an allow, and so on) and requires the gate's unit tests to fail for each one.

The SITL smoke test starts `arducopter` in a private network namespace and drives it through the MCP server over stdio: takeoff, a 2-point inspection, a 200 m goto that the geofence denies, a grid with a bad second waypoint that is denied as a whole, then RTL and landing. The audit transcript and check summary of the recorded run are in [evidence/sitl-smoke-2026-12-04/](evidence/sitl-smoke-2026-12-04/).

The first SITL run failed one check, and that run is kept in [evidence/sitl-smoke-try1-speed-bug/](evidence/sitl-smoke-try1-speed-bug/). It measured 5.54 m/s on a leg commanded at 3 m/s. Copter's guided mode resets its speed limit when the first position target arrives after a takeoff, so a speed sent before the target was discarded. The adapter now sends the speed after the target, and the recorded run measured 3.08 m/s. The gate was right in both runs. The bug was in the adapter, and only the simulator could show it.

## Limits

- Simulator and fake vehicle only. No hardware flight.
- The gate checks commanded targets, not the path between them, and it knows nothing about obstacles or terrain.
- The fence is a cylinder around home. The local frame uses a flat-earth conversion, which is fine at tens of metres and not at long range.
- The gate's speed cap is a commanded speed. The adapter sets it with `MAV_CMD_DO_CHANGE_SPEED`; the autopilot is what holds it.
- Tools block until the vehicle finishes a move, so one slow move holds the MCP call open.
- Health is re-checked between legs, not during a leg.
- One vehicle, one client, no authentication. The stdio transport trusts whoever started the process.
- The MCP SDK converts some JSON values before a tool runs (for example `"12"` becomes `12.0`). The gate then checks the converted number, which is the number that would be executed.

## Layout

```
src/sitl_mcp_guard/safety_gate.py        the gate (read this first)
src/sitl_mcp_guard/guard.py              gate -> audit -> execute, abort to RTL
src/sitl_mcp_guard/audit.py              hash-chained JSONL log
src/sitl_mcp_guard/server.py             MCP tools and the command line
src/sitl_mcp_guard/adapters/             fake_vehicle.py, sitl_mavlink.py
tests/                                   gate unit tests, MCP end-to-end tests
scripts/mutation_check.py                mutation check
scripts/sitl_smoke_test.py               smoke test on a running SITL
scripts/run_sitl_smoke.sh                starts SITL in a private namespace, then the smoke test
evidence/                                audit transcript of a real SITL run
```

## License

MIT. See [LICENSE](LICENSE).
