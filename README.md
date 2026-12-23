# Command Safety Gate (sitl-mcp-guard)

[![CI](https://github.com/CollinCraig/sitl-mcp-guard/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/CollinCraig/sitl-mcp-guard/actions/workflows/ci.yml)

![sitl-mcp-guard: MCP agent to safety gate to ArduPilot Copter SITL, with live SITL results](docs/assets/sitl-mcp-guard-preview.png)

`sitl-mcp-guard` is an MCP server for ArduPilot Copter SITL. An agent never
sends raw MAVLink. It sends proposals like "take off to 10 m" or "fly this
grid", and a pure Python safety gate decides whether each one flies.

Every decision comes back as `verdict`, `rule` and `reason`, so the agent
knows exactly why it was told no. Every proposal, grid leg and outcome is
written to a hash-chained JSONL audit log.

It runs against ArduPilot Copter SITL or an offline fake vehicle, alongside
the autopilot's own failsafes and geofence.

## What live SITL caught

The offline fake vehicle could not show this one. The gate allowed a 3.0 m/s
leg, yet Copter peaked at 5.54 m/s horizontal ground speed, over even the
5.0 m/s cap. A speed set before the first position target after takeoff did
not stick in `GUIDED`.

The fix sends `MAV_CMD_DO_CHANGE_SPEED` after `SET_POSITION_TARGET_GLOBAL_INT`,
which brought the peak to 3.08 m/s (pass threshold: 1.2x commanded speed).
`test_goto_sends_the_position_target_before_the_speed` in
`tests/test_sitl_mavlink_offline.py` pins the order, and the failing run is
kept in [evidence/sitl-smoke-try1-speed-bug/](evidence/sitl-smoke-try1-speed-bug/).

## Quick start

```bash
python -m venv .venv             # Python 3.10 or newer
source .venv/bin/activate        # Windows: .venv\Scripts\Activate.ps1
pip install -e ".[dev]"

python -m pytest                 # offline suite, no simulator needed
python scripts/mutation_check.py # every weakened gate rule must fail a test
```

Start the server against the offline fake vehicle. It speaks MCP over stdio,
so it waits quietly for a client:

```bash
python -m sitl_mcp_guard.server --backend fake
```

Client config, using the installed `sitl-mcp-guard` entry point. If the client
does not start inside the virtual environment, use the full path to it
(`.venv/bin/sitl-mcp-guard`, or `.venv\Scripts\sitl-mcp-guard.exe` on Windows).
Add `"--audit"` and a full path to choose where the log goes:

```json
{
  "mcpServers": {
    "sitl-mcp-guard": {
      "command": "sitl-mcp-guard",
      "args": ["--backend", "fake"]
    }
  }
}
```

### Against ArduPilot Copter SITL

Needs Linux or WSL and a built ArduPilot checkout (see
[docs/sitl-verification.md](docs/sitl-verification.md)). Start Copter SITL
on loopback, then point the server at it:

```bash
~/ardupilot/build/sitl/bin/arducopter --model + --sysid 1 \
  --home -35.363261,149.165230,584,353 \
  --defaults ~/ardupilot/Tools/autotest/default_params/copter.parm \
  --serial0 udpclient:127.0.0.1:14550

python -m sitl_mcp_guard.server --backend sitl --connect udpin:127.0.0.1:14550 --audit audit.jsonl
```

`--connect` only accepts loopback addresses. Custom limits, signed audit
checkpoints and the rest of the flags are in
[docs/REFERENCE.md](docs/REFERENCE.md#install-and-command-line).

## What a call looks like

From the recorded SITL run in
[evidence/sitl-smoke-2026-12-04-final/](evidence/sitl-smoke-2026-12-04-final/summary.json):

```text
propose_takeoff(alt_m=10.0)
{"verdict": "ALLOW", "rule": "ok", "reason": "all checks passed", "outcome": "completed"}

propose_goto_ned(north_m=200.0, east_m=0.0, alt_m=10.0)
{"verdict": "DENY", "rule": "geofence", "reason": "target is 200.0 m from home, outside the fence"}
```

## How it works

```text
agent (MCP client)
   |  propose_goto_ned(north_m=200, ...)
   v
server.py        six MCP tools, strict JSON number types, no flight logic
   v
guard.py         read telemetry -> ask the gate -> write audit -> execute -> write outcome
   v
safety_gate.py   evaluate(cmd, telemetry, policy) -> GateDecision   (pure, no I/O)
   v
adapters/        fake_vehicle.py (offline)  |  sitl_mavlink.py (pymavlink, loopback only)
```

Start reading at [safety_gate.py](src/sitl_mcp_guard/safety_gate.py).

- **Fail closed.** One line in `evaluate()` builds an allow. Every other
  path, including an exception or a bad policy, denies.
- **Sanitized output.** The adapter flies `decision.sanitized_cmd`, rebuilt
  from known keys and finite floats, never the raw request.
- **Whole mission, then each leg.** A grid is checked in full before the
  first leg flies, then each leg is gated again on fresh telemetry.
- **Pilot takeover wins.** If the vehicle leaves `GUIDED` or disarms, the
  guard stops the mission and sends no automatic RTL.
- **RTL always passes the gate.** If Copter does not confirm RTL, the guard
  tries `LAND`, `BRAKE`, then `LOITER`, once each.
- **No client, no flight.** If the MCP session ends while a vehicle this
  server is flying is still armed in `GUIDED`, the guard sends RTL before
  any call that still waits, with the same fallback.
- **No log, no flight.** If an audit write fails, nothing else is sent and
  the flight is stopped as in an abort.
- **Only its own flight.** The guard never sends an automatic RTL to a
  vehicle it has not flown, or one that a pilot has taken over.

## What the gate checks

Positions are metres from home. Defaults live in `SafetyPolicy`.

| Rule | Denies when | Default |
|---|---|---|
| `geofence` | target is too far from home | 50 m radius |
| `altitude_bounds` | `alt_m` is out of range | 2 m to 30 m |
| `speed_cap` | commanded speed is out of range | 0.1 to 5 m/s |
| `step_distance` | one hop is too long | 40 m |
| `battery_floor` | battery is too low | 25% |
| `gps_fix` | fix is worse than required | 3D fix |
| `telemetry_stale` | telemetry is too old | 2 s |
| `mission_too_long` | grid has too many waypoints | 20 |

Health and state rules (`flight_mode`, `armed_state`, `ekf_unhealthy`,
`telemetry_missing`) and input rules (`non_finite`, `malformed_command`,
`empty_mission`, `invalid_policy`, `gate_error`, `rejected_before_gate`)
are in the [full rule table](docs/REFERENCE.md#what-the-gate-enforces).

## MCP tools

| Tool | Gated |
|---|---|
| `get_telemetry()` | read-only |
| `get_safety_policy()` | read-only |
| `propose_takeoff(alt_m)` | yes |
| `propose_goto_ned(north_m, east_m, alt_m, speed_mps=2.0)` | yes |
| `propose_inspection_grid(waypoints, speed_mps=2.0)` | yes |
| `trigger_rtl()` | always allowed |

Abort metadata, argument types and RTL behavior: [REFERENCE](docs/REFERENCE.md#mcp-tools).

## Verified so far

There are two levels of evidence here, and they cover different code.

**Offline model.** The test suite runs against the fake vehicle, with no
simulator. It includes Hypothesis property tests that restate the gate's
rules independently, and a mutation check that weakens one gate check at a
time and expects a test to fail each time. CI runs the suite on Linux and
Windows with Python 3.10 to 3.13. One Linux job runs the mutation check and
verifies the hash chain of every recorded audit log.

**Live Copter SITL, recorded 2026-12-04** on ArduPilot 4.7.2 (`fb773567`):

- The smoke test on commit `45c1055` passed: takeoff, a 2-point grid with
  both legs gated, a geofence denial, an altitude denial, RTL confirmed in
  flight, then a `flight_mode` denial during RTL.
- Three fault flights, replayed from their audit logs by
  `tests/test_fault_scenarios.py`:

| Case | Fault | What the guard did |
|---|---|---|
| [A. Low charge](evidence/sitl-fault-scenarios-2026-12-04/A/) | battery reset to 20% after leg 1 | leg 2 read 19%, denied with `battery_floor`, sent 1 RTL |
| [B. Pilot takeover](evidence/sitl-fault-scenarios-2026-12-04/B/) | second link switches to `LOITER` mid-leg | stopped with `flight_mode`, sent 0 further messages |
| [C. GPS loss](evidence/sitl-fault-scenarios-2026-12-04/C/) | fix drops from 6 to 1, EKF still healthy | denied the next goto with `gps_fix`, sent 0 position targets |

Changes after those runs (takeover hardening, signed checkpoints, property
tests, RTL fallback, stop on audit failure, stop on cancel or disconnect,
MAVLink link handling) have no recorded SITL run here. The offline suite
covers them.
Method and provenance: [docs/sitl-verification.md](docs/sitl-verification.md).

## Limits

- Simulator and offline fake vehicle only. No hardware flight.
- The gate checks target points, not the path between them. It knows nothing
  about obstacles or terrain.
- The geofence is a flat-earth cylinder around home, fine at tens of metres.
- Speed limits apply to commanded speed. Nothing checks measured ground
  speed at runtime.
- Battery, EKF, GPS and freshness are re-checked between legs, not mid-leg.
- Calls are serialized. Even `trigger_rtl` waits for an in-flight move to
  finish.
- It only guards calls through this server. Another process on loopback can
  still open its own MAVLink link.
- One vehicle, one client, no authentication.

The full list is in [docs/REFERENCE.md](docs/REFERENCE.md#limits).

## Docs

- [docs/REFERENCE.md](docs/REFERENCE.md): flags, rules, tool semantics, audit commands, limits, layout
- [docs/audit-and-diagnostics.md](docs/audit-and-diagnostics.md): audit schema, signed checkpoints, diagnostics
- [docs/sitl-verification.md](docs/sitl-verification.md): SITL smoke and fault runs, transcripts, provenance

## License

MIT. See [LICENSE](LICENSE).
