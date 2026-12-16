# sitl-mcp-guard

[![CI](https://github.com/CollinCraig/sitl-mcp-guard/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/CollinCraig/sitl-mcp-guard/actions/workflows/ci.yml)

An MCP server for ArduPilot Copter SITL built on `pymavlink`. An agent never sends raw MAVLink commands: it sends proposals to a guard ([guard.py](src/sitl_mcp_guard/guard.py)) backed by a pure Python safety gate ([safety_gate.py](src/sitl_mcp_guard/safety_gate.py)). The gate checks limits and telemetry before transmission and vets multi-waypoint grids upfront; the guard writes every decision to a hash-chained JSONL audit log and returns structured `verdict`/`rule`/`reason` feedback.

Running the server against live Copter SITL caught an adapter bug the offline fake vehicle could not show. The gate allowed a 3.0 m/s leg, yet Copter peaked at 5.54 m/s horizontal ground speed (above even the 5.0 m/s maximum speed the gate permits an agent to request) because a speed set before the first position target after takeoff did not stick in `GUIDED` mode. Moving `MAV_CMD_DO_CHANGE_SPEED` after `SET_POSITION_TARGET_GLOBAL_INT` (pinned by `tests/test_sitl_mavlink_offline.py::test_goto_sends_the_position_target_before_the_speed`) brought peak ground speed to 3.08 m/s (smoke test pass threshold: `<= 1.2x` commanded speed). The failing transcript is kept in `evidence/`.

**Scope:** ArduPilot Copter SITL (the simulator) and an offline fake vehicle only. Nothing here has flown on physical hardware, and this server does not replace the autopilot's own failsafes or geofence. It is a prototype.

## Quick start

Requires Python 3.10+ (CI tests 3.11 and 3.12; audit serialization tests rely on Python's default 4300-digit integer-to-string limit, present in Python 3.10.7+).

```bash
# Linux / macOS / WSL
python -m venv .venv
source .venv/bin/activate
pip install -e ".[dev]"
```

```powershell
# Windows PowerShell
python -m venv .venv
.venv\Scripts\Activate.ps1
pip install -e ".[dev]"
```

Install extras:

- `pip install -e .` installs `mcp` only (enough for `--backend fake`).
- `pip install -e ".[sitl]"` adds `pymavlink` for ArduPilot SITL.
- `pip install -e ".[dev]"` adds `pytest`, `hypothesis`, and `pymavlink`.

Run the offline checks:

```bash
python -m pytest
python scripts/mutation_check.py
```

Start the MCP server against the offline fake vehicle (it speaks MCP over stdio and waits on stdin for an MCP client rather than printing an interactive prompt):

```bash
python -m sitl_mcp_guard.server --backend fake
```

You can also invoke the installed entry point `sitl-mcp-guard` in place of `python -m sitl_mcp_guard.server`. Minimal stdio MCP client configuration:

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

### Connecting to ArduPilot Copter SITL

Requires Linux or WSL and a built ArduPilot checkout (see [docs/sitl-verification.md](docs/sitl-verification.md)). Launch Copter SITL with MAVLink routed to loopback (the same launch arguments used by `scripts/run_sitl_smoke.sh`):

```bash
~/ardupilot/build/sitl/bin/arducopter --model + --sysid 1 \
  --home -35.363261,149.165230,584,353 \
  --defaults ~/ardupilot/Tools/autotest/default_params/copter.parm \
  --serial0 udpclient:127.0.0.1:14550
```

Then connect the MCP server to that loopback port:

```bash
python -m sitl_mcp_guard.server --backend sitl --connect udpin:127.0.0.1:14550 --audit audit.jsonl
```

- `--connect` accepts only `tcp:`, `tcpin:`, `udp:`, `udpin:`, or `udpout:` on `127.0.0.1` or `localhost` (ports 1 to 65535). Serial ports and non-loopback hosts are refused at startup and again in the adapter.
- `--policy examples/policy-tight.json` overrides `SafetyPolicy` defaults from a JSON object (see [examples/policy-tight.json](examples/policy-tight.json)). Unknown keys, `NaN`, `Infinity`, bools, strings, integers too large for a float, or contradictory bounds stop the server at startup.
- `--checkpoint-key-file PATH` or `--checkpoint-key-env ENV_VAR` enables the optional HMAC-SHA256 signed audit checkpoint (`--checkpoint-path PATH` overrides `<audit>.checkpoint.json`).

### Example tool calls

Every gated tool returns `verdict`, `rule`, and `reason`, plus `outcome` when allowed (from [evidence/sitl-smoke-2026-12-04-final/summary.json](evidence/sitl-smoke-2026-12-04-final/summary.json)):

`propose_takeoff(alt_m=10.0)`:

```json
{"verdict": "ALLOW", "rule": "ok", "reason": "all checks passed", "outcome": "completed"}
```

`propose_goto_ned(north_m=200.0, east_m=0.0, alt_m=10.0)`:

```json
{"verdict": "DENY", "rule": "geofence", "reason": "target is 200.0 m from home, outside the fence"}
```

## How it works

```text
agent (MCP client)
   |  propose_goto_ned(north_m=200, ...)
   v
server.py        six MCP tools, strict JSON number types, no flight logic
   v
guard.py         1. read telemetry   2. ask the gate   3. write the audit record
   |             4. execute only decision.sanitized_cmd   5. write the outcome
   |             one guard call at a time (a lock covers telemetry and gated calls)
   v
safety_gate.py   evaluate(cmd, telemetry, policy) -> GateDecision      (pure, 184 lines)
   v
adapters/        fake_vehicle.py (offline, deterministic)  |  sitl_mavlink.py (pymavlink, loopback SITL only)
```

Start with [src/sitl_mcp_guard/safety_gate.py](src/sitl_mcp_guard/safety_gate.py).

## What the gate enforces

Positions are metres from home: `north_m`, `east_m`, and `alt_m` (height above home, positive up). Defaults live in `SafetyPolicy`.

| Rule name | Denies when | Default |
|---|---|---|
| `geofence` | target horizontal distance from home exceeds `max_radius_m` (circular, like ArduPilot `FENCE_RADIUS`), or takeoff is proposed while outside the fence | 50 m |
| `altitude_bounds` | commanded `alt_m` is outside `[min_alt_m, max_alt_m]` | 2 m to 30 m |
| `speed_cap` | `speed_mps` is below `min_speed_mps` (blocks zero, negative, and subnormals like `1e-320`) or above `max_speed_mps` | 0.1 to 5 m/s |
| `step_distance` | 3D distance from the previous point exceeds `max_step_m` | 40 m |
| `flight_mode` | `goto_ned`, `inspection_grid`, or per-leg check runs while not in `GUIDED` | |
| `armed_state` | takeoff while armed, or goto / grid while disarmed | |
| `battery_floor` | battery is below `min_battery_pct` or above 100% | 25% |
| `ekf_unhealthy` | `ekf_ok` is anything other than `true` | |
| `gps_fix` | `gps_fix` is not an integer in `[min_gps_fix, 8]` (3D fix through MAVLink PPP) | 3 |
| `telemetry_missing` | telemetry is absent, or a required field is missing, non-finite, or wrong type | |
| `telemetry_stale` | telemetry `age_s` is negative or exceeds `max_telemetry_age_s` | 2 s |
| `non_finite` | a command number is `NaN`, infinite, `None`, a string, or a bool | |
| `empty_mission` | `waypoints` is not a list or is empty | |
| `mission_too_long` | `waypoints` has more than `max_waypoints` entries | 20 |
| `malformed_command` | command or waypoint is not a JSON object, or command `type` is unknown | |
| `invalid_policy` | `SafetyPolicy` has non-finite, wrong-typed, non-positive, or contradictory limits | |
| `gate_error` | `evaluate()` raised an exception, including `OverflowError` on an integer too large for a float (a bug or conversion error never becomes an allow) | |
| `rejected_before_gate` | MCP schema validation refused arguments before the tool ran (audited as `DENY`) | |

Design points:

- **Fail closed.** `evaluate()` has one return line that constructs an allow (including `rtl`, which bypasses policy and health checks in `_check()` before returning through it). Every other path, including an exception or bad policy, returns a denial.
- **Pure.** No I/O, no clock, no mutable state. Same inputs give the same decision.
- **Sanitized output.** The gate rebuilds an allowed command with only known keys and finite floats. The adapter executes `decision.sanitized_cmd`, never the raw request dict.
- **Whole mission first, then each leg.** `propose_inspection_grid` checks every waypoint before flying. Before each leg, the guard reads fresh telemetry and re-gates the leg from the vehicle's measured position so a short arrival (up to 0.5 m) cannot stretch the next leg past `max_step_m`, and a health or mode change stops the grid.
- **Observed takeovers suppress automatic RTL.** On abort, if the adapter directly observed a mode takeover or disarm (before transmitting or in a mid-move `HEARTBEAT`), or if between-leg telemetry reports a takeover or disarm even when position is missing, the guard sends no RTL. If telemetry is stale or missing and a follow-up read still leaves state unknown, or if the vehicle is armed and still in `GUIDED`, the guard commands RTL.
- **RTL is never denied by the gate, but it cannot preempt a running call.** `trigger_rtl` passes the gate with any telemetry (including none) and any policy, yet it waits behind the guard lock until any in-flight move or active grid finishes (up to `max_waypoints`, default 20, at up to 120 s per move wait, roughly 40 minutes of move waits alone). Stopping a move mid-leg requires an independent mode switch on a second MAVLink link (as in fault case B).
- **A refused RTL has a bounded fallback.** Copter refuses RTL without a position estimate, and a lost position is a common reason to stop. When the vehicle does not confirm RTL, in an abort or in `trigger_rtl`, the guard tries `LAND`, then `BRAKE`, then `LOITER`, once each: at most four mode commands, never a retry loop. Before each attempt it reads the vehicle again, and telemetry that shows a disarm or any mode other than `GUIDED` ends the sequence, so a failsafe that acted in the meantime is not overridden. The outcome names what was commanded, and `fallback_mode` is the confirmed mode or `null`.
- **An audit write failure stops the flight.** When a record cannot be written (a full disk, a locked file, a checkpoint that cannot be replaced, a second writer), nothing more is executed. The guard stops the flight exactly as an abort does (RTL with the same fallback, unless the vehicle is disarmed or already in another mode), tries once to record that with `abort_rule` `audit_failure`, and the call ends with an `AuditWriteError` that says what was done with the vehicle. A vehicle is never left armed in `GUIDED` because the log failed.

## MCP tools

| Tool | Gated | What it does |
|---|---|---|
| `get_telemetry()` | read-only | position, battery, EKF, GPS, armed, mode, age |
| `get_safety_policy()` | read-only | active `SafetyPolicy` limits |
| `propose_takeoff(alt_m)` | yes | switch to `GUIDED`, arm, re-check health and fence, climb |
| `propose_goto_ned(north_m, east_m, alt_m, speed_mps=2.0)` | yes | fly to one position relative to home (requires `GUIDED`) |
| `propose_inspection_grid(waypoints, speed_mps=2.0)` | yes | fly a list of `{north_m, east_m, alt_m}` waypoints in order |
| `trigger_rtl()` | always allowed | switch to `RTL` mode (fallback: `LAND`, `BRAKE`, `LOITER`) |

Tool semantics:

- **Abort metadata:** An aborted grid reports `legs_flown`, and aborts report `abort_rule` (the denying gate rule for a grid leg, `flight_mode` or `armed_state` for an observed takeover/disarm, or `adapter_error`; the older recorded fault case A transcript predates `abort_rule` on gate-denied legs). Trigger telemetry and post-abort telemetry are saved to the audit log.
- **Strict argument types:** Top-level numeric parameters (`alt_m`, `north_m`, `east_m`, `speed_mps`) require JSON numbers (`StrictInt | StrictFloat`), and `waypoints` must be a list of JSON objects (`list[dict]`). Booleans, strings such as `"12"`, and non-object waypoints are rejected at the MCP schema layer (returning an MCP error and logging a `DENY` with `rejected_before_gate`). Bad numeric values inside a waypoint dict reach the gate and return a normal `DENY` with `non_finite` (calling `evaluate()` directly with a non-object waypoint denies as `malformed_command`).
- **Oversized numbers:** A number with more than 600 digits before its decimal point or exponent is replaced by a short string before the stdio message is parsed. Without that, the MCP SDK's JSON parser stops at 4300 digits and drops the whole message, with no reply and no audit record. With the replacement the call is answered and audited like any other bad value: `rejected_before_gate` for a top-level argument, `non_finite` inside a waypoint. If the oversized number is the request `id`, the reply carries the replacement string as its `id`.
- **`trigger_rtl` returns on mode confirmation:** It returns `"outcome": "rtl_mode_confirmed"` as soon as the vehicle reports `RTL`, without waiting for landing. When RTL is not confirmed, the outcome starts with `RTL command FAILED` and names the fallback that was commanded, and `fallback_mode` is `"LAND"`, `"BRAKE"`, `"LOITER"` or `null`. On SITL, poll `get_telemetry()` until `armed` is `false`. On `FakeVehicle`, `FakeVehicle.complete_rtl()` is a Python test helper only; an MCP stdio client using `--backend fake` cannot trigger landing and must restart the server after `trigger_rtl()`.
- **Serialized guard calls:** One lock covers `get_telemetry()`, every gated call (including all legs of a grid), and schema-rejection logging; `get_safety_policy()` reads the static policy without taking the lock. Calls cannot preempt an in-flight move, including `trigger_rtl`.

## Audit log and diagnostics

Every proposal, grid leg, and outcome is appended to `audit.jsonl` with a per-line SHA-256 hash chain (`seq`, `ts`, `prev_sha256`). Values that cannot be stored as strict JSON (`NaN`, infinities, integers over 2048 bits, which are stored as their bit length and a SHA-256 of their hex form) are stored as short descriptions, circular references are abbreviated, and nesting past 64 levels is cut off so denials are always logged.

```bash
# Verify an unsigned hash chain
python -m sitl_mcp_guard.audit verify evidence/sitl-smoke-2026-12-04/audit.jsonl

# Generate a signing key outside the log directory (exclusive create; 0o600 applies on POSIX only)
python -c "import os, secrets; fd = os.open('../guard.key', os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600); os.write(fd, (secrets.token_hex(32) + '\n').encode()); os.close(fd)"

# Sign and verify a local copy of a recorded audit without running an MCP client
python -c "import shutil; shutil.copyfile('evidence/sitl-fault-scenarios-2026-12-04/B/audit.jsonl', 'demo-audit.jsonl')"
python -m sitl_mcp_guard.audit checkpoint demo-audit.jsonl --key-file ../guard.key
python -m sitl_mcp_guard.audit verify demo-audit.jsonl --key-file ../guard.key

# Or start a keyed stdio MCP server in its own session (creates the log and checkpoint on the first gated call)
python -m sitl_mcp_guard.server --backend fake --audit signed-audit.jsonl --checkpoint-key-file ../guard.key

# Render a verified timeline, or export a sparse telemetry JSON prompt packet (refuses to overwrite)
python -m sitl_mcp_guard.diagnostics evidence/sitl-fault-scenarios-2026-12-04/B/audit.jsonl
python -m sitl_mcp_guard.diagnostics evidence/sitl-fault-scenarios-2026-12-04/C/audit.jsonl --triage-json gps-packet.json
```

See [docs/audit-and-diagnostics.md](docs/audit-and-diagnostics.md) for the full record schema, signed checkpoint format, key handling, crash recovery, threat model, and telemetry prompt export details.

One writer per log. A server holds an exclusive operating system lock on `audit.jsonl.lock` (the audit path plus `.lock`) for as long as it runs, and a second server started on the same audit path exits at once with a one-line error and writes nothing. The operating system drops the lock when the process ends, so a lock file left by a crash does not block the next start. The lock is advisory, so every append also checks that the file is exactly as long as this writer left it and refuses to write when it is not. A write that fails part way is taken back to the end of the last complete record.

## Verification

CI runs `python -m pytest -q` on Linux and Windows with Python 3.10 to 3.13, plus the mutation check and `audit verify` on every recorded evidence log. The live SITL wrappers are run locally.

| Check | Scope | Command |
|---|---|---|
| Gate unit tests | Bounds, types, policy validation, fail-closed paths | `python -m pytest tests/test_safety_gate.py` |
| End-to-end MCP tests | Six MCP tools, schema rejections, audit chain, aborts on `FakeVehicle` | `python -m pytest tests/test_mcp_offline.py` |
| SITL adapter tests | `SitlMavlinkVehicle` over a fake MAVLink link | `python -m pytest tests/test_sitl_mavlink_offline.py` |
| Diagnostics and fault replay | Timeline diffing, triage export, recorded fault evidence replay | `python -m pytest tests/test_diagnostics.py tests/test_fault_scenarios.py` |
| Signed audit checkpoint | HMAC signing, verification, key loading, crash recovery, tamper cases | `python -m pytest tests/test_audit_checkpoint.py` |
| Audit hardening regressions | Stop on audit write failure, oversized integers, single-writer lock, RTL fallback chain | `python -m pytest tests/test_audit_hardening.py` |
| Property tests (Hypothesis) | Independent gate model, audit/checkpoint tampering, guard invariants (39 properties) | `python -m pytest tests/test_properties.py` |
| Full offline test suite | All offline unit, adapter, replay, checkpoint, hardening, and property tests | `python -m pytest` |
| Gate mutation check | 81 hand-written single-check mutants injected into `safety_gate.py` | `python scripts/mutation_check.py` (or `--all-tests`) |
| Live ArduPilot SITL smoke test | Recorded PASS (14/14 checks on `45c1055`, Copter 4.7.2) | `bash scripts/run_sitl_smoke.sh OUT_DIR` |
| Live ArduPilot SITL fault scenarios | Recorded PASS (cases A, B, C, Copter 4.7.2, 2026-12-04) | `bash scripts/run_sitl_fault_scenarios.sh OUT_DIR` |

Property testing (`tests/test_properties.py`) found three edge cases before merge (none commanded the vehicle): unserializable oversized or deeply nested proposals, `RecursionError` on deeply nested audit/checkpoint JSON, and `OverflowError` in `policy_problem()` on integers too large for a float.

### Recorded live SITL runs (2026-12-04, ArduPilot 4.7.2 `fb773567`)

All recorded live SITL transcripts in `evidence/` were captured on 2026-12-04 and predate the subsequent observed-takeover hardening, signed checkpoint, and property-test changes. Those later changes are verified by the offline test suite only (audit replay checks the recorded 2026-12-04 transcripts against the flight checker, not the newer code paths).

- **Smoke runs:** Four recorded transcripts track the initial failing speed run (5.54 m/s peak on a 3.0 m/s leg), the command-ordering fix (3.08 m/s), and the `45c1055` pass (14/14 checks, 3.1 m/s peak, both grid legs gated, RTL confirmed in flight). See [docs/sitl-verification.md](docs/sitl-verification.md) for all four transcripts.
- **Fault scenarios** (recorded 2026-12-04 20:34 to 20:37 UTC, replayed unmodified by `tests/test_fault_scenarios.py`; durations are vehicle `boot_ms` time at `--speedup 2`):

| Case | Fault injected | Observed response |
|---|---|---|
| [A. Low charge](evidence/sitl-fault-scenarios-2026-12-04/A/) | After leg 1 arrival, `SIM_BATT_VOLTAGE=11.5` and battery 1 reset to 20%. | Leg 2 read 19%, denied with `battery_floor`, guard sent 1 RTL command; Copter disarmed 0.014 m from home on reported position. |
| [B. Pilot takeover](evidence/sitl-fault-scenarios-2026-12-04/B/) | Mid-leg 1, second link centered throttle and switched to `LOITER`. | Stopped with `flight_mode`; guard sent 0 further messages; 5 hold samples over 4.0 s stayed armed in `LOITER` at 9.991 to 9.997 m. |
| [C. GPS loss](evidence/sitl-fault-scenarios-2026-12-04/C/) | Hovering at 10 m, `SIM_GPS1_ENABLE=0` dropped fix from 6 to 1 while EKF still reported healthy. | Next goto denied with `gps_fix`; guard sent 0 position targets. |

See [docs/sitl-verification.md](docs/sitl-verification.md) for Linux/WSL runner prerequisites, environment variables, two-clock (`ts` vs `boot_ms`) notes, property-test fuzzing, and full provenance.

## Limits

- Simulator and offline fake vehicle only. No hardware flight.
- The loopback check inspects only the connection string. Local port forwarding or a serial-to-UDP bridge could still expose a real vehicle on loopback; do not do that.
- The gate checks target coordinates, not the path between them, and knows nothing about obstacles or terrain.
- The geofence is a cylinder around home using a flat-earth local conversion (suitable at tens of metres, not long range).
- Speed limits apply to commanded speed (`MAV_CMD_DO_CHANGE_SPEED`); nothing checks measured ground speed at runtime (the smoke test checked one 3.0 m/s leg).
- Telemetry `age_s` is measured from local packet receipt time, not a vehicle timestamp. It checks link liveness, not internal vehicle or simulator latency.
- Guard calls (`get_telemetry()` and gated tools) are serialized behind one lock and cannot preempt an in-flight move, not even `trigger_rtl` (`get_safety_policy()` bypasses the lock). A grid holds the lock across all legs (up to `max_waypoints`, default 20, with up to 120 s per move wait), plus telemetry reads, abort handling, and any queued calls ahead of it.
- A very slow leg that cannot finish within the 120 s move timeout is aborted even though the gate allowed it (for example 40 m at 0.1 m/s).
- Battery, EKF, GPS, and telemetry freshness are re-checked between legs, not mid-leg. During a move, the adapter watches `HEARTBEAT` only for disarm or mode change.
- If recording to the audit log or checkpoint fails (for example a Windows file lock while a reader holds the sidecar open), nothing more is dispatched, the flight is stopped as in an abort, and the call raises `AuditWriteError`. A pre-write failure leaves the log and checkpoint matching; a checkpoint replacement failure leaves the log ahead until re-signed.
- The RTL fallback and the stop after an audit write failure are tested on the fake vehicle and on a fake MAVLink link, not flown on SITL. A refused request fails at once. In the worst case, when every mode request is accepted but never confirmed, the four attempts take about 40 s on the SITL adapter before the guard reports that nothing was accepted, and the vehicle is then still in `GUIDED`.
- After `BRAKE` or `LOITER` the vehicle is holding, not landing. Both need a position estimate, so they do not help when RTL was refused for lack of one. `LAND` is the fallback that matters.
- The audit writer lock is advisory and depends on the file system supporting locks. Where the lock cannot be taken, the server refuses to start.
- The gate guards calls routed through this MCP server only; it cannot stop another process (or an agent with local shell access) from opening a direct MAVLink link to loopback.
- One vehicle, one client, no authentication. Stdio trusts whoever spawned the server.

## Layout

```text
src/sitl_mcp_guard/safety_gate.py        the gate (read this first)
src/sitl_mcp_guard/guard.py              gate -> audit -> execute, per-leg checks, abort, RTL fallback, stop on audit failure
src/sitl_mcp_guard/audit.py              hash-chained JSONL log, single-writer lock, verifier, optional HMAC-SHA256 checkpoint
src/sitl_mcp_guard/diagnostics.py        verified audit timeline and telemetry prompt packet export
src/sitl_mcp_guard/server.py             MCP tools, policy loading, CLI
src/sitl_mcp_guard/adapters/             fake_vehicle.py, sitl_mavlink.py, loopback check
docs/audit-and-diagnostics.md            audit schema, signed checkpoint spec, diagnostics reference
docs/sitl-verification.md                offline/live SITL test guide, provenance, property test findings
examples/policy-tight.json               example custom SafetyPolicy JSON file
tests/                                   gate, MCP, adapter, checkpoint, hardening, diagnostics, replay, and property tests
.github/workflows/ci.yml                 tests on Linux and Windows, mutation check, verification of every evidence log
scripts/mutation_check.py                hand-written single-check mutant suite for safety_gate.py
scripts/sitl_smoke_test.py               smoke test against a running SITL
scripts/run_sitl_smoke.sh                starts SITL in a private network namespace, runs smoke test
scripts/run_sitl_fault_scenarios.py      one fault flight (A, B, or C) on a fresh SITL + audit replay check
scripts/run_sitl_fault_scenarios.sh      runs fault scenarios in isolated namespaces with per-case timeout
evidence/                                recorded audit transcripts and summaries from live SITL runs
```

## License

MIT. See [LICENSE](LICENSE).
