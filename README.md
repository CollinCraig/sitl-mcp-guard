# sitl-mcp-guard

An MCP server for ArduPilot Copter SITL, built on `pymavlink`. A pure, 182-line Python bounds check (`safety_gate.py`) sits in front of the MAVLink adapter. An offline fake vehicle keeps the tests fast, and every gated call and its verdict go to a hash-chained JSONL log.

Running it against real SITL found a bug the fake vehicle could not show. Copter's `GUIDED` mode resets its speed limit on the first position target after takeoff, so a leg commanded at 3.0 m/s was measured at 5.54 m/s. The adapter now sends the speed after the target (3.08 m/s measured), and the failing run is kept in `evidence/`.

**Scope:** ArduPilot Copter SITL (the simulator) and an offline fake vehicle. Nothing here has flown on physical hardware, and it is not a substitute for the autopilot's own failsafes and fence. It is a prototype.

## How it works

```
agent (MCP client)
   |  propose_goto_ned(north_m=200, ...)
   v
server.py        six MCP tools, strict JSON number types, no flight logic
   v
guard.py         1. read telemetry   2. ask the gate   3. write the audit record
   |             4. execute only decision.sanitized_cmd   5. write the outcome
   |             one call at a time (a lock covers all five steps)
   v
safety_gate.py   evaluate(cmd, telemetry, policy) -> GateDecision      (pure, 182 lines)
   v
adapters/        fake_vehicle.py (offline, deterministic)  |  sitl_mavlink.py (pymavlink, loopback SITL only)
```

The gate is the file to read first: [src/sitl_mcp_guard/safety_gate.py](src/sitl_mcp_guard/safety_gate.py).

## What the gate enforces

Positions are metres from home: `north_m`, `east_m`, and `alt_m` as height above home. Defaults are in `SafetyPolicy`.

| Rule name | Denies when | Default |
|---|---|---|
| `geofence` | a target is farther from home than the limit (a circle, like ArduPilot's `FENCE_RADIUS`), or a takeoff is requested while the vehicle itself sits outside the fence | 50 m |
| `altitude_bounds` | commanded height is outside the band | 2 m to 30 m |
| `speed_cap` | speed is below `min_speed_mps` (so zero, negative and values like `1e-320` are out) or over `max_speed_mps` | 0.1 to 5 m/s |
| `step_distance` | one leg, measured from the previous point, is too long | 40 m |
| `flight_mode` | goto, grid or the per-leg check while the vehicle is not in `GUIDED` | |
| `armed_state` | takeoff while armed, or goto / grid while disarmed | |
| `battery_floor` | battery is below the floor, or reported above 100 % | 25 % |
| `ekf_unhealthy` | `ekf_ok` is anything other than `true` | |
| `gps_fix` | GPS fix type is below 3D, or above 8 (the highest MAVLink value) | 3 |
| `telemetry_missing` | telemetry is absent, or a field is missing, non-finite or the wrong type | |
| `telemetry_stale` | the oldest telemetry reading is too old | 2 s |
| `non_finite` | a command number is `NaN`, infinite, `None`, a string or a bool | |
| `empty_mission`, `mission_too_long` | waypoint list is empty, not a list, or too long | 20 |
| `malformed_command` | the command or a waypoint is not an object, or the type is unknown | |
| `invalid_policy` | the policy itself is not usable: a limit is non-finite, a bool, zero or negative where it must be positive, or the limits contradict each other | |
| `gate_error` | the gate itself raised an exception (a bug must never become an allow) | |
| `rejected_before_gate` | the MCP layer refused the arguments before a tool ran (audited as a DENY) | |

Design points:

- **Fail closed.** `evaluate()` has one line that builds an allow. Every other path, including an unexpected exception and a bad policy, returns a denial.
- **Pure.** No I/O, no clock, no state. Same inputs, same decision. That is what makes it testable at every boundary.
- **Sanitized output.** The gate returns a rebuilt command that holds only known keys and finite floats. The adapter executes that, never the agent's original dict.
- **Whole mission first, then every leg again.** `propose_inspection_grid` validates every waypoint before the first one is flown. Then, just before each leg, the guard reads fresh telemetry and gates that leg from the vehicle's measured position. An arrival that stops 0.5 m short cannot stretch a limit-length next leg past `max_step_m`, and a change of health or flight mode stops the mission.
- **An abort does not fight a failsafe.** When a mission is stopped, the guard commands RTL only if the vehicle is armed and still in `GUIDED`, or if its state is unknown. A vehicle that is disarmed, or that a failsafe or a pilot already moved to `LAND`, `RTL`, `BRAKE`, `LOITER` or another mode, is left in that mode. The telemetry that triggered the abort is stored in the audit record. When the SITL adapter itself sees the takeover or the disarm, in its last check before transmitting or in a `HEARTBEAT` during the move, that observation decides. The guard sends no RTL even if `GLOBAL_POSITION_INT` has stopped arriving or the next telemetry read fails.
- **RTL is always allowed.** `trigger_rtl` passes the gate with any telemetry, including none, and with any policy.
- **A refused RTL has a bounded fallback.** Copter refuses RTL when it has no position estimate, and a lost position is a common reason to stop a mission. When the vehicle does not confirm RTL, in an abort or in `trigger_rtl`, the guard tries `LAND`, then `BRAKE`, then `LOITER`, once each: at most four mode commands, never a retry loop. `LAND` needs no position. `BRAKE` and `LOITER` only hold. Before each attempt the vehicle is read again, and fresh telemetry that shows a disarm or any mode other than `GUIDED` ends the sequence, so a failsafe that acted in the meantime is not overridden. The outcome says what was commanded, and `fallback_mode` is the mode that was confirmed, or `null`.
- **An audit write failure stops the flight.** When a record cannot be written (a full disk, a locked file, a checkpoint that cannot be replaced, a second writer), nothing more is executed. The guard stops the flight exactly as an abort does, tries once to record that, and the call ends with an error that says what was done with the vehicle. A vehicle is never left armed in `GUIDED` because the log failed.

## MCP tools

| Tool | Gated | What it does |
|---|---|---|
| `get_telemetry()` | read-only | position, battery, EKF, GPS, armed, mode |
| `get_safety_policy()` | read-only | the limits in force |
| `propose_takeoff(alt_m)` | yes | switch to `GUIDED`, arm, check health once more, climb |
| `propose_goto_ned(north_m, east_m, alt_m, speed_mps=2.0)` | yes | fly to one position (needs `GUIDED`) |
| `propose_inspection_grid(waypoints, speed_mps=2.0)` | yes | fly a list of `{north_m, east_m, alt_m}` in order |
| `trigger_rtl()` | always allowed | switch to RTL mode (fallback: `LAND`, `BRAKE`, `LOITER`) |

A gated tool answers `{"verdict": "ALLOW" | "DENY", "rule": ..., "reason": ...}` and, when allowed, an `outcome` (a grid also reports `legs_flown`). An aborted command also reports `abort_rule`: the gate rule that denied a grid leg (`battery_floor`, `gps_fix`, ...), `flight_mode` or `armed_state` when the adapter saw the vehicle leave `GUIDED` or disarm, and `adapter_error` for any other failure while executing. For a takeover seen in a `HEARTBEAT` during a move, the audit stores the mode, the armed state and, when a `GLOBAL_POSITION_INT` arrived in the same window, the position and boot time (`null` otherwise). A separate telemetry read records the state after the abort.

- Top-level numeric arguments (`alt_m`, `north_m`, `east_m`, `speed_mps`) must be JSON numbers. `true`, `false` and strings such as `"12"` are refused by the tool schema: the call returns an MCP error, no tool runs, and the audit log records a DENY with rule `rejected_before_gate`. The objects inside `waypoints` are not typed by the schema. A bad value there reaches the gate and is denied as `non_finite`, with a normal DENY answer.
- A number with more than 600 digits before its decimal point or exponent is replaced by a short string before the message is parsed. The MCP SDK's JSON parser stops at 4300 digits and then drops the whole message, with no reply and no audit record. With the replacement the call is answered and audited like any other bad value: `rejected_before_gate` for a top-level argument, `non_finite` inside a waypoint. If the oversized number is the request `id`, the reply carries the replacement string as its `id`. The audit log itself stores an integer of more than 2048 bits as its bit length and a hash, because Python cannot print it.
- `trigger_rtl` answers `"outcome": "rtl_mode_confirmed"` as soon as the vehicle reports RTL mode. It does not wait for the landing. When RTL is not confirmed, the outcome starts with `RTL command FAILED` and names the fallback that was commanded, and `fallback_mode` is `"LAND"`, `"BRAKE"`, `"LOITER"` or `null`. On SITL, poll `get_telemetry` until `armed` is `false`. The fake backend does not move by itself: polling changes nothing there, and a test finishes the return by calling `FakeVehicle.complete_rtl()` directly in Python.
- Calls run one at a time. The lock is held for a whole call, and a `propose_inspection_grid` call covers every leg of the grid. A `trigger_rtl` that arrives in the middle of a grid waits until that grid has finished or aborted, not just until the current leg ends. A move in flight cannot be preempted through this server. One goto waits at most 120 s.

## Audit log

`audit.jsonl` is append-only, one JSON object per line. A `proposal` record holds the tool arguments as received, the verdict, the rule, the sanitized command and the telemetry snapshot the gate saw. A `leg` record holds the same for each grid leg. An `outcome` record holds the result, the telemetry afterwards and, for an abort, `abort_trigger_telemetry`.

Each line stores the SHA-256 of the previous line, so an edited, removed or reordered line is found by the verifier:

```
python -m sitl_mcp_guard.audit verify evidence/sitl-smoke-2026-12-04/audit.jsonl
```

It prints the record count and the head hash, and exits non-zero on a broken chain, a line that is not a JSON object, a `seq` that is not an integer, a non-standard number such as `NaN`, or a file that does not end with a newline. The chain makes tampering evident. It does not prevent it. Someone who can rewrite the whole file can rebuild the chain. The final record has no successor, so a change to it, or the removal of complete records from the end, leaves a log that still verifies. Catching either needs something saved outside the log: the printed head hash kept somewhere else, or the signed checkpoint below.

One writer per log. A server holds an exclusive operating system lock on `audit.jsonl.lock` (the audit path plus `.lock`) for as long as it runs. A second server started on the same audit path exits at once with a one-line error and writes nothing. Before the lock, two servers on one log each wrote their own record 0, 1, 2 and the chain was broken for good. The operating system drops the lock when the process ends, however it ends, so a lock file left behind by a crash does not block the next start. The lock file is never deleted. The lock is advisory: it stops other writers of this package, not a program that ignores it. For that case every append first checks that the file is exactly as long as this writer left it and refuses to write when it is not. A write that fails part way is taken back to the end of the last complete record. `verify` and the other readers take no lock.

### Signed checkpoint (optional)

With a secret key, the writer keeps a small file beside the log, `audit.jsonl.checkpoint.json`:

```json
{"version": 1, "record_count": 17, "tail_sha256": "644f...b882", "ts": "2026-12-04T20:35:37.981+00:00", "hmac_sha256": "..."}
```

`tail_sha256` is the hash of the last line, the same value `verify` prints as the head. `hmac_sha256` is HMAC-SHA256 with the key over the UTF-8 bytes of `sitl-mcp-guard:audit-checkpoint:v1\n{record_count}\n{tail_sha256}\n{ts}`. Only `hmac` and `hashlib` from the standard library are used. The checkpoint is rewritten after every append: temporary file in the same directory, `fsync`, then `os.replace`, so a crash leaves the old checkpoint or the new one.

```
python -m sitl_mcp_guard.server --backend fake --audit audit.jsonl --checkpoint-key-file guard.key
python -m sitl_mcp_guard.audit verify audit.jsonl --key-file guard.key
python -m sitl_mcp_guard.audit checkpoint old-audit.jsonl --key-file guard.key
python -m sitl_mcp_guard.diagnostics audit.jsonl --key-env GUARD_AUDIT_KEY
```

With a key, `verify` checks the chain first and then the checkpoint. It exits non-zero when:

- the log has fewer records than the checkpoint signed (`audit log truncated: checkpoint expects 17 records, log has 16`). This is the case the chain alone cannot see.
- the log has more records than were signed, or its last line is not the signed one (records appended without the key, or a rewritten log with a rebuilt chain).
- the HMAC does not match (wrong key, or any checkpoint field was changed), or the checkpoint is missing, is not strict JSON, or has a missing, extra or wrongly typed field.

`checkpoint` signs the current state of a log whose chain is intact and refuses a broken one. `--checkpoint PATH` names a checkpoint file other than the default in `verify`, `checkpoint` and `diagnostics`. The server takes `--checkpoint-key-file` or `--checkpoint-key-env`, and `--checkpoint-path`.

Key handling: the key comes from `--key-file PATH` or `--key-env ENV_VAR`, never from a command line value. A key file is read as raw bytes and trailing CR and LF bytes are removed. Nothing else is stripped, so a leading space is part of the key. An environment variable is used as its UTF-8 bytes, unchanged. The same text in a file (with or without a final newline) and in a variable is the same key. An empty key is refused. The key is never written to the log or the checkpoint.

A writer that is given a key and finds existing records verifies the checkpoint before it appends. It refuses to start on a log that is shorter than its checkpoint, longer, rewritten, or missing its checkpoint, because appending would replace the evidence with a fresh signature. The longer case also follows a crash between writing a record and replacing the checkpoint. After looking at the log, sign its current state with the `checkpoint` command to continue.

Without a key nothing changes: no checkpoint is read or written, the JSONL bytes are the same, and `verify PATH` prints what it always printed. The recorded logs in `evidence/` are unsigned.

What the checkpoint does not do:

- It does not stop someone who can read the key. The writing process needs the key, so whoever controls that process or its key file can sign anything. Keep the key file outside the log's directory and readable only by the account that runs the server.
- It does not stop a rollback to an older signed state. Someone who saved an earlier checkpoint can put it back together with the log cut to the length it signed, and that pair verifies. Only the `ts` inside the checkpoint, which is covered by the HMAC, then shows an earlier time than the last record should have.
- Someone without the key can delete the checkpoint. Verification with the key then fails, which shows the removal and not what was removed.

Like the chain, it detects and does not prevent.

## Quick start

```
python -m venv .venv
.venv\Scripts\activate            (Linux and macOS: source .venv/bin/activate)
pip install -e ".[dev]"
python -m pytest
python scripts/mutation_check.py
python -m sitl_mcp_guard.server --backend fake
```

The server speaks MCP over stdio. To use the simulator, start ArduPilot Copter SITL with MAVLink going to a loopback port, and run:

```
python -m sitl_mcp_guard.server --backend sitl --connect udpin:127.0.0.1:14550 --audit audit.jsonl
```

`--connect` accepts only `tcp:`, `tcpin:`, `udp:`, `udpin:` or `udpout:` on `127.0.0.1` or `localhost`. Serial ports and other hosts are refused at startup and again in the adapter.

`--policy limits.json` replaces `SafetyPolicy` defaults. The file is checked strictly: unknown keys, `NaN`, `Infinity`, bools, strings and inconsistent limits stop the server with an error.

## Verification

| Check | Result | How to run it |
|---|---|---|
| Unit tests for the gate | 383 passed | `python -m pytest tests/test_safety_gate.py` |
| End-to-end MCP tests on the fake vehicle | 147 passed | `python -m pytest tests/test_mcp_offline.py` |
| SITL adapter tests on a fake MAVLink link | 83 passed | `python -m pytest tests/test_sitl_mavlink_offline.py` |
| Diagnostics and fault evidence replay | 74 passed | `python -m pytest tests/test_diagnostics.py tests/test_fault_scenarios.py` |
| Signed audit checkpoint | 94 passed | `python -m pytest tests/test_audit_checkpoint.py` |
| Audit failure, oversized integer, single writer and RTL fallback regressions | 61 passed | `python -m pytest tests/test_audit_hardening.py` |
| All tests | 842 passed | `python -m pytest` |
| Mutation check | 80 of 80 mutants caught | `python scripts/mutation_check.py` (add `--all-tests` to run the whole suite against each mutant) |
| Real ArduPilot SITL smoke test | PASS, 14 of 14 checks on commit `45c1055` (recorded runs below) | `bash scripts/run_sitl_smoke.sh OUT_DIR` |

The mutation check weakens or removes one safety check at a time in a temporary copy of the gate (limit off, limit loosened, type check off, policy check skipped, catch-all turned into an allow, and so on) and requires the gate's unit tests to fail for each one.

The SITL smoke test starts `arducopter` in a private network namespace and drives it through the MCP server over stdio: takeoff, a 2-point inspection, a 200 m goto that the geofence denies, a grid with a bad second waypoint that is denied as a whole, then RTL and landing. `ARDUPILOT_DIR` points at an ArduPilot checkout with a built SITL binary and `PYTHON` at an interpreter with this package's dependencies.

Recorded runs, all on 2026-12-04 against ArduPilot 4.7.2 (fb773567) Copter SITL:

| Transcript | Code under test | Result |
|---|---|---|
| [evidence/sitl-smoke-try1-speed-bug/](evidence/sitl-smoke-try1-speed-bug/) | first version | FAIL, 11 of 12 checks: 5.54 m/s measured on a leg commanded at 3 m/s |
| [evidence/sitl-smoke-2026-12-04/](evidence/sitl-smoke-2026-12-04/) | first version with the speed fix | PASS, 12 of 12 checks: 3.08 m/s measured |
| [evidence/sitl-smoke-2026-12-04-review-fixes/](evidence/sitl-smoke-2026-12-04-review-fixes/) | the version after the first round of review fixes | PASS, 14 of 14 checks: 3.1 m/s measured, both grid legs gated and flown, RTL confirmed in flight |
| [evidence/sitl-smoke-2026-12-04-final/](evidence/sitl-smoke-2026-12-04-final/) | commit `45c1055`, after both review rounds | PASS, 14 of 14 checks: 3.1 m/s measured, both grid legs gated and flown, RTL confirmed in flight |

The first run found a real adapter bug. Copter's guided mode resets its speed limit when the first position target arrives after a takeoff, so a speed sent before the target was discarded. The adapter now sends the speed after the target. The gate was right in both runs, and only the simulator could show the bug. The first two transcripts were recorded before the review fixes: their RTL outcome reads `completed`, and they have no `leg` records.

The last run was made after the second review round, on the code of commit `45c1055`. It runs the adapter changes from that round on the real simulator along their normal path: the last gate check before a goto is transmitted, the fence check after arming, the disarm and mode monitoring inside the takeoff and goto wait loops, and the deadline guards. Their failure paths (a failsafe or a disarm during a move, a vehicle outside the fence after arming, a link that never goes quiet) did not occur in that flight and are covered by the offline adapter tests. The commit that added its transcript changed only this README and `evidence/`.

## Live fault scenarios

The [three flight audits](evidence/sitl-fault-scenarios-2026-12-04/) record Copter 4.7.2 (`fb773567`). Each run starts a fresh simulator in a loopback-only network namespace under Linux or WSL. The runner calls the same Guard and MAVLink adapter used by the MCP tools. A second MAVLink link injects the fault and observes the aircraft. After connection setup, the audit records each message written to the guard's socket.

Two clocks appear in these logs. The simulator runs with `--speedup 2`, so vehicle time passes twice as fast as wall time. The `ts` of an audit record is wall-clock UTC on the machine that ran the test. `boot_ms` in a telemetry snapshot is `GLOBAL_POSITION_INT.time_boot_ms`, the vehicle's own milliseconds since boot. Durations in the table below are vehicle time: the five hold samples of case B span 4.0 s of `boot_ms` and 2.0 s of `ts`. The guard link and the observer link each read their own `GLOBAL_POSITION_INT`, so two records written close together can carry boot times a few hundred milliseconds apart.

Provenance: the three runs were recorded on 2026-12-04 between 20:34 and 20:37 UTC and committed together with the runner in `98c0e95`. Their `summary.json` files pin the record count and the head hash of each audit. They do not name a commit: the `speedup`, `commit` and `dirty` fields were added to the runner afterwards and appear in the summaries of new runs only. The recorded files are not regenerated or edited. The tests replay them as they are, so they keep the wording of that version (for example `left GUIDED during the move, now in LOITER`, and an abort outcome in case A without `abort_rule`).

| Case | Injection and observed response |
|---|---|
| [A. Low charge](evidence/sitl-fault-scenarios-2026-12-04/A/) | A runner hook waits for the adapter to finish leg 1 and pauses its return to the grid loop. The injector stepped the pack to 11.5 V and set the analog monitor's charge estimate to 20%. Leg 2 saw 19%, denied with `battery_floor`, and the guard transmitted one RTL command. Copter disarmed within 2 cm of home on the reported position. |
| [B. Pilot takeover](evidence/sitl-fault-scenarios-2026-12-04/B/) | During leg 1 the simulated pilot selected LOITER with a centered throttle stick. The move stopped with `flight_mode`. Five samples over 4.0 s of vehicle time showed armed LOITER at 9.991 to 9.997 m. The guard sent zero further messages. |
| [C. GPS loss](evidence/sitl-fault-scenarios-2026-12-04/C/) | In a hover, `SIM_GPS1_ENABLE=0` took the fix from 6 to 1. The next goto was denied with `gps_fix` while EKF still reported healthy. The guard sent zero position targets. |

Run all three with a built Copter 4.7.2 checkout and an interpreter that has the package dependencies. `ARDUPILOT_DIR` defaults to `~/ardupilot` and `PYTHON` to `~/sitl-mcp-guard.venv/bin/python`. Append `A`, `B` or `C` to run one case. Each case requires a new output subdirectory, and the runner checks for the `arducopter` binary before it creates one. A case that runs longer than `CASE_TIMEOUT_S` (default 240 s of wall time) is stopped together with its simulator.

```sh
ARDUPILOT_DIR=~/src/ardupilot bash scripts/run_sitl_fault_scenarios.sh /tmp/guard-flights
python -m sitl_mcp_guard.diagnostics /tmp/guard-flights/B/audit.jsonl
python -m sitl_mcp_guard.diagnostics /tmp/guard-flights/C/audit.jsonl --triage-json /tmp/gps-packet.json
```

Diagnostics verifies the chain before printing the timeline, and the signed checkpoint as well when a key is given. The summary beside each recorded audit pins its final hash and record count. Older audits support the timeline. Each telemetry snapshot is printed as the fields that changed since the previous snapshot from the same link. Observation records come from the second link, whose adapter has its own `age_s` and its own `max_goto_ground_speed_mps`, so they are compared with each other and not with the guard's snapshots. A leg is printed with both numbers, `leg 2 (waypoint 1)`, because the audit counts waypoints from 0 and its abort text says `before waypoint 1`.

`--triage-json` writes an input packet for `sitl-log-triage`, a separate repository that scores model diagnoses of ArduPilot flight logs. The packet has that evaluator's fields: the `prompt`, its `input_sha256`, `preprocess_s`, and `bin_sha256`, which is null here because the samples come from the audit and not from a DataFlash log. `audit_head_sha256` names the audit it was made from. The prompt holds boot-timed telemetry only, without scenario labels, verdicts or outcomes. Only complete snapshots are exported. The six-field snapshot a move loop records at a takeover (case B, record 11) is skipped, because as a sample it would read as battery, voltage, GPS and EKF all dropping out between two healthy readings. A log in which `boot_ms` steps back by more than 5 s holds more than one boot or simulator run and is refused. A restart is not detected when the new boot time happens to be later than the last one recorded, so export one flight per log. Samples cover decision points and recorded observations. They cannot establish an onset between samples.

## Limits

- Simulator and fake vehicle only. No hardware flight.
- The loopback-only check looks at the connection string. It cannot know what is behind the port: local port forwarding or a serial-to-UDP bridge could still put a real vehicle on loopback. Do not do that.
- The gate checks commanded targets, not the path between them, and it knows nothing about obstacles or terrain.
- The fence is a cylinder around home. The local frame uses a flat-earth conversion, which is fine at tens of metres and not at long range.
- The gate's speed limits apply to the commanded speed. The adapter sets it with `MAV_CMD_DO_CHANGE_SPEED`; the autopilot is what holds it.
- Telemetry age is measured from when each message was received here, not from a vehicle timestamp. It shows that the link is alive. It cannot show a delay inside the vehicle or the simulator.
- Execution is serialized and a call in progress cannot be preempted, not even by `trigger_rtl`. The longest wait is one whole grid: up to 20 legs of at most 120 s each.
- A slow leg that cannot finish inside the 120 s ceiling is aborted, although the gate allowed it (40 m at 0.1 m/s, for example).
- Battery, EKF, GPS and telemetry freshness are re-checked between legs, not during a leg. During a move the adapter only watches the heartbeat for a disarm or a mode change.
- The RTL fallback and the stop after an audit write failure are tested on the fake vehicle and on a fake MAVLink link. They have not been flown on SITL. A refused request fails at once. In the worst case, when every mode request is accepted but never confirmed, the four attempts take about 40 s on the SITL adapter before the guard reports that nothing was accepted, and the vehicle is then still in `GUIDED`.
- After `BRAKE` or `LOITER` the vehicle is holding, not landing. Both need a position estimate, so they do not help in the case where RTL was refused for lack of one. `LAND` is the fallback that matters.
- The writer lock on the audit log is advisory, and it depends on the file system supporting locks. Where the lock cannot be taken, the server refuses to start.
- One vehicle, one client, no authentication. The stdio transport trusts whoever started the process.

## Layout

```
src/sitl_mcp_guard/safety_gate.py        the gate (read this first)
src/sitl_mcp_guard/guard.py              gate -> audit -> execute, per-leg checks, abort, RTL fallback, stop on audit failure
src/sitl_mcp_guard/audit.py              hash-chained JSONL log, single-writer lock, its verifier, optional HMAC-SHA256 checkpoint
src/sitl_mcp_guard/diagnostics.py        verified timeline of an audit, sitl-log-triage packet export
src/sitl_mcp_guard/server.py             MCP tools, policy loading, the command line
src/sitl_mcp_guard/adapters/             fake_vehicle.py, sitl_mavlink.py, loopback check
tests/                                   gate, MCP end-to-end, adapter, checkpoint, hardening, diagnostics and flight replay tests
.github/workflows/ci.yml                 tests on Linux and Windows, mutation check, verification of every evidence log
scripts/mutation_check.py                mutation check
scripts/sitl_smoke_test.py               smoke test on a running SITL
scripts/run_sitl_smoke.sh                starts SITL in a private namespace, then the smoke test
scripts/run_sitl_fault_scenarios.py      one fault flight (A, B or C) on a fresh SITL, and the replay check of its audit
scripts/run_sitl_fault_scenarios.sh      runs the cases, each in its own private namespace with a time limit
evidence/                                audit transcripts of real SITL runs
```

## License

MIT. See [LICENSE](LICENSE).
