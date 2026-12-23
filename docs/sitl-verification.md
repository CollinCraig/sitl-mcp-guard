# Verification and live SITL runs

This document covers how to reproduce the offline checks (unit tests, mutation check, Hypothesis property tests) and the live ArduPilot Copter SITL tests, plus provenance notes for the recorded runs in `evidence/`.

Everything here runs against an offline fake vehicle or ArduPilot Copter SITL on loopback. Nothing has been tested on physical hardware.

## Offline test suite

Install the development extras (`pytest`, `hypothesis`, and `pymavlink`):

```bash
pip install -e ".[dev]"
python -m pytest
```

Test modules:

- `tests/test_safety_gate.py`: boundary, type, policy, and rule checks on `safety_gate.py`.
- `tests/test_mcp_offline.py`: end-to-end MCP tool calls, schema rejections, audit chain, and abort handling against `FakeVehicle`.
- `tests/test_sitl_mavlink_offline.py`: `SitlMavlinkVehicle` behavior over a fake MAVLink link (including mid-move mode takeover, disarm, missing `GLOBAL_POSITION_INT`, fence check after arming, and busy-link deadline guards).
- `tests/test_diagnostics.py` and `tests/test_fault_scenarios.py`: timeline rendering, `sitl-log-triage` export, and replay checks over the recorded SITL fault audits.
- `tests/test_sitl_mavlink_sockets.py`: the same adapter over real loopback sockets, for what `pymavlink` itself does with other heartbeats, closed connections and restarts.
- `tests/test_audit_hardening.py`: stop on audit write failure, oversized integers, refused requests, single-writer lock, RTL fallback, cancelled calls, client disconnect, and leaving somebody else's flight alone.
- `tests/test_audit_checkpoint.py`: signed checkpoint creation, verification, key handling, crash recovery, and tamper cases.
- `tests/test_properties.py`: Hypothesis property tests.

## Mutation check

```bash
python scripts/mutation_check.py
python scripts/mutation_check.py --all-tests
```

`scripts/mutation_check.py` copies the repo into a temporary directory, injects 81 hand-written single-check defects one at a time into `src/sitl_mcp_guard/safety_gate.py` (covering bounds, types, policy validation, geofence geometry, 3D step distance, command sanitization, RTL escape hatch, and exception catch-alls), and requires `pytest` to fail on every mutant. By default it runs `tests/test_safety_gate.py`; `--all-tests` runs the full suite (including `evidence/` replay tests) against each mutant. CI runs the default form on Linux with Python 3.13. Run `--all-tests` locally.

## Hypothesis property tests

`tests/test_properties.py` contains 39 property tests covering the safety gate, the hash chain, the signed checkpoint, and the guard:

- **Gate model check:** compares `evaluate()` against an independent implementation of the documented rules on generated commands, telemetry, and policies, including `NaN`, infinities, bools, subnormals, and integers too large for a float. Dedicated properties also check exact limit edges, one float step outside each limit, and wrong types in every position so coverage does not depend on random draws. They also verify that inputs are never mutated and that allowed `sanitized_cmd` dicts hold only known keys and finite floats.
- **Audit and checkpoint tampering:** writes random logs, then edits fields, flips single bytes, removes/swaps/repeats lines, truncates at any byte, appends trailing bytes, or alters checkpoint fields. The chain alone may miss only edits to the last record or removal of complete records from the end; the signed checkpoint must catch both.
- **Guard invariant:** checks across generated call sequences that the vehicle only receives commands the gate allowed and every proposal is logged.

Default runs are repeatable (`derandomize=True`, no Hypothesis example database, no deadline).

To search wider with random examples, multiply the example budgets via `SITL_MCP_GUARD_FUZZ`:

```bash
# Linux / macOS / WSL
SITL_MCP_GUARD_FUZZ=50 python -m pytest tests/test_properties.py
```

```powershell
# Windows PowerShell
$env:SITL_MCP_GUARD_FUZZ=50; python -m pytest tests/test_properties.py; Remove-Item Env:SITL_MCP_GUARD_FUZZ
```

### Edge cases found by property testing

Property testing surfaced three edge cases (fixed before merge; in all three cases the vehicle was never commanded):

1. A proposal containing an integer with more than 4300 digits, deeply nested containers, or a self-referential structure was denied by the gate, but `json.dumps()` or recursion raised before the denial could be appended to the audit log. `_plain()` in `audit.py` now records short descriptions and stops at depth 64.
2. A log line or checkpoint file nested deeper than Python's JSON parser supports raised `RecursionError` from `scan()`, `verify()`, `verify_checkpoint()`, `AuditLog()`, and the CLI instead of `ValueError`. Both `json.loads()` paths now report `ValueError`.
3. `policy_problem()` raised `OverflowError` on a policy limit integer too large to convert to a float, affecting `load_policy()` and `build_server()` (`evaluate()` already denied it with `gate_error`). `policy_problem()` now catches and returns the reason string.

## Live SITL smoke test

Prerequisites: Linux or WSL with unprivileged user namespaces (`unshare -Urn`), a built ArduPilot Copter SITL binary (`$ARDUPILOT_DIR/build/sitl/bin/arducopter`), and a Python environment with this package's dependencies (`mcp` and `pymavlink`).

```bash
ARDUPILOT_DIR=~/ardupilot PYTHON=.venv/bin/python bash scripts/run_sitl_smoke.sh /tmp/sitl-smoke-out
```

`run_sitl_smoke.sh` starts `arducopter` inside a private loopback-only network namespace and drives it through `scripts/sitl_smoke_test.py` over the MCP stdio server:

1. Wait for healthy EKF, 3D+ GPS fix, and home position.
2. Takeoff to 10 m.
3. Fly a 2-point inspection grid at 3.0 m/s and verify peak horizontal ground speed (`max_goto_ground_speed_mps`, rounded to 2 decimal places) stays within `0.5 < speed <= 3.6 m/s` (`1.2x` commanded speed).
4. Propose a 200 m goto (denied by `geofence`; vehicle holds position).
5. Propose a grid with an 80 m second waypoint (denied as a whole by `altitude_bounds`; nothing flown).
6. Call `trigger_rtl`, confirm it returns `rtl_mode_confirmed` while airborne, verify a goto during RTL is denied by `flight_mode`, wait for landing and disarm at home.
7. Verify every audit record, leg entry, telemetry snapshot, and hash chain.

Environment variables for `run_sitl_smoke.sh`:

| Variable | Default | Purpose |
|---|---|---|
| `ARDUPILOT_DIR` | `~/ardupilot` | ArduPilot checkout containing `build/sitl/bin/arducopter` |
| `PYTHON` | `python3` | Python interpreter with `sitl-mcp-guard` dependencies |
| `SITL_SPEEDUP` | `1` | Simulator clock speedup factor |
| `SMOKE_TIMEOUT_S` | `900` | Wall-clock timeout in seconds for the smoke test |

Exit codes: `0` pass, `1` check failed, `2` usage error, existing `audit.jsonl` in `OUT_DIR`, or explicit namespace interface check failure (more than `lo` present), `3` SITL binary not found (skipped), `124` timeout (`SMOKE_TIMEOUT_S` expired). Errors from `unshare` itself propagate its exit code.

### Recorded smoke runs (2026-12-04)

All four transcripts in `evidence/` were recorded on 2026-12-04 against ArduPilot 4.7.2 (`fb773567`) Copter SITL:

| Transcript | Code under test | Result |
|---|---|---|
| [evidence/sitl-smoke-try1-speed-bug/](../evidence/sitl-smoke-try1-speed-bug/) | Pre-fix prototype (before `55b029e`; transcript committed in `55b029e`) | FAIL (11/12): 5.54 m/s peak on a 3.0 m/s leg |
| [evidence/sitl-smoke-2026-12-04/](../evidence/sitl-smoke-2026-12-04/) | Commit `55b029e` (with speed ordering fix) | PASS (12/12): 3.08 m/s peak |
| [evidence/sitl-smoke-2026-12-04-review-fixes/](../evidence/sitl-smoke-2026-12-04-review-fixes/) | Commit `9827f90` (per-leg gating and in-flight RTL confirmation) | PASS (14/14): 3.1 m/s peak, both grid legs gated, RTL confirmed in flight |
| [evidence/sitl-smoke-2026-12-04-final/](../evidence/sitl-smoke-2026-12-04-final/) | Commit `45c1055` (pre-transmit gate check, post-arming fence check, wait-loop monitoring) | PASS (14/14): 3.1 m/s peak, both grid legs gated, RTL confirmed in flight |

Notes on provenance:

- The first run caught an adapter bug: a speed set before the first position target after takeoff did not stick in `GUIDED` mode, so Copter peaked at 5.54 m/s on a 3.0 m/s leg (above the 5.0 m/s maximum commanded speed). Moving `MAV_CMD_DO_CHANGE_SPEED` after `SET_POSITION_TARGET_GLOBAL_INT` (pinned by `tests/test_sitl_mavlink_offline.py::test_goto_sends_the_position_target_before_the_speed`) brought peak ground speed to 3.08 m/s. The first two transcripts predate per-leg gating and in-flight RTL confirmation, so their RTL outcome reads `completed` and they contain no `leg` records.
- `sitl-smoke-2026-12-04-final` ran on commit `45c1055`, exercising the normal paths of the pre-transmit gate check, post-arming fence check, heartbeat monitoring in wait loops, and deadline guards. Mid-move mode takeover was later exercised on SITL in fault scenario B below; disarm during a move, vehicle outside the fence after arming, and a busy link that never drains are covered by `tests/test_sitl_mavlink_offline.py`. The later observed-takeover, signed checkpoint, property-test, RTL fallback, audit-failure stop, cancel and disconnect, and MAVLink link changes have no recorded live SITL run in this repository and are covered by the offline test suite (audit replay checks the recorded 2026-12-04 transcripts against the flight checker, not the newer code paths).

## Live fault scenarios (A, B, C)

`scripts/run_sitl_fault_scenarios.sh` runs three isolated fault flights on Linux or WSL against ArduPilot Copter 4.7.2 (`fb773567` or any Copter 4.7.2 build; `run_sitl_fault_scenarios.py` checks that reported firmware starts with `ArduPilot 4.7.2 (`). Each case starts a fresh simulator in its own loopback-only network namespace (`unshare -Urn`), drives the same `Guard` and `SitlMavlinkVehicle` used by the MCP server, injects a fault on a second MAVLink link (`udpin:127.0.0.1:14551`), records every packet leaving the guard socket (`guard_tx`), and replays acceptance checks from the verified audit chain.

```bash
# Run all three cases (A, B, C)
ARDUPILOT_DIR=~/ardupilot PYTHON=.venv/bin/python \
  bash scripts/run_sitl_fault_scenarios.sh /tmp/guard-flights

# Or run a single case in its own fresh output directory
ARDUPILOT_DIR=~/ardupilot PYTHON=.venv/bin/python \
  bash scripts/run_sitl_fault_scenarios.sh /tmp/guard-flight-b B

# Inspect a recorded or new run (--triage-json refuses to overwrite an existing file)
python -m sitl_mcp_guard.diagnostics /tmp/guard-flight-b/B/audit.jsonl
python -m sitl_mcp_guard.diagnostics evidence/sitl-fault-scenarios-2026-12-04/C/audit.jsonl --triage-json gps-packet.json
```

Environment variables for `run_sitl_fault_scenarios.sh`:

| Variable | Default | Purpose |
|---|---|---|
| `ARDUPILOT_DIR` | `~/ardupilot` | ArduPilot 4.7.2 checkout containing `build/sitl/bin/arducopter` |
| `PYTHON` | `python3` | Python interpreter with `sitl-mcp-guard` dependencies |
| `CASE_TIMEOUT_S` | `240` | Wall-clock timeout in seconds per case (exits 124 and stops SITL on expiry) |

Each case requires a fresh output subdirectory (`<out>/<case>` must not already exist). The script checks that the `arducopter` binary exists before creating the directory.

### Two clocks in fault logs

The fault runner launches SITL with `--speedup 2`, so vehicle time runs twice as fast as wall time:

- Record `ts` is host wall-clock UTC.
- Telemetry `boot_ms` is `GLOBAL_POSITION_INT.time_boot_ms` (vehicle milliseconds since boot).

Durations reported for fault scenarios use vehicle time: for example, the five hold samples in case B span 4.0 s of `boot_ms` and 2.0 s of wall-clock `ts`. Because the guard link and observer link read `GLOBAL_POSITION_INT` independently, two adjacent records can carry `boot_ms` values a few hundred milliseconds apart.

### Recorded fault runs (2026-12-04)

Recorded on 2026-12-04 between 20:34 and 20:37 UTC against ArduPilot 4.7.2 (`fb773567`) and committed together with the fault runner:

| Case | Fault injected | Observed response |
|---|---|---|
| [A. Low charge](../evidence/sitl-fault-scenarios-2026-12-04/A/) | After leg 1 arrival, a runner hook paused return to the grid loop while the injector set `SIM_BATT_VOLTAGE=11.5` and reset battery 1 charge to 20% (`MAV_CMD_BATTERY_RESET`). | Leg 2 read 19% at 11.5 V, denied with `battery_floor`, and the guard transmitted exactly 1 RTL command. Copter landed and disarmed 0.014 m from home on reported position (`alt_m=-0.011`). |
| [B. Pilot takeover](../evidence/sitl-fault-scenarios-2026-12-04/B/) | During leg 1 (`north_m=5.89`), the second link centered pilot throttle (`rc_channels_override_send`, channel 3 = 1500) and switched the vehicle to `LOITER`. | The adapter stopped the move with `abort_rule="flight_mode"` and sent zero further messages. Five hold samples over 4.0 s of vehicle time stayed armed in `LOITER` at 9.991 to 9.997 m. |
| [C. GPS loss](../evidence/sitl-fault-scenarios-2026-12-04/C/) | In a 10 m hover, `SIM_GPS1_ENABLE=0` dropped `gps_fix` from 6 to 1 while `ekf_ok` remained `true`. | The next `propose_goto_ned` was denied with `gps_fix`. The guard sent zero position targets. |

Provenance note: each recorded `summary.json` pins its audit record count and `head_sha256`. The `speedup`, `commit`, and `dirty` summary fields were added to the runner afterwards and appear in new runs only. The recorded files are kept unmodified and replayed by `tests/test_fault_scenarios.py`, so they retain the original status wording from that capture (for example `left GUIDED during the move, now in LOITER`, and an abort outcome in case A without `abort_rule`).
