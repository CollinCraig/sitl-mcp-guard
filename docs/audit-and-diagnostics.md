# Audit log, signed checkpoint, and diagnostics

`sitl-mcp-guard` writes an append-only JSONL audit log (`audit.jsonl` by default) for every gated tool call, grid leg, and outcome. You can verify the hash chain standalone, add an optional HMAC-SHA256 signed checkpoint to catch tail truncation, render a readable timeline, or export a sparse telemetry JSON prompt packet.

## Audit log format

Each line is one UTF-8 JSON object (`sort_keys=True`, `allow_nan=False`), terminated by `\n`, flushed and `fsync`ed on every append.

Every line carries three chain fields added by `AuditLog.append()` (placed last so a record cannot overwrite them):

- `seq`: 0-based integer sequence number (`0, 1, 2, ...`).
- `ts`: UTC ISO-8601 timestamp with millisecond precision from the host machine.
- `prev_sha256`: lowercase 64-hex SHA-256 of the previous line's raw bytes (without the trailing `\n`), or 64 zeros (`GENESIS`) on line 1 (`seq: 0`).

### Event types

- `proposal`: written for every gated tool call and for calls refused by MCP schema validation or by the protocol layer (`rule: "rejected_before_gate"`; a line that is not readable JSON, or a `tools/call` that is not a valid JSON-RPC request, is recorded under the tool name `(unreadable message)`, cut to 2000 characters) and for calls that were cancelled, or whose client left, before they started (`rule: "cancelled"`). Holds `tool`, `proposal` (arguments as received), `verdict` (`"ALLOW"` or `"DENY"`), `rule`, `reason`, `sanitized_cmd` (or `null` on deny), and `telemetry` (snapshot seen by the gate). `telemetry` is `null` when the read failed, when the call was cancelled before the vehicle was read for it, and for every call handled after the client left, except a valid `trigger_rtl`. A call cancelled during that read keeps its snapshot: it is denied with `cancelled`, or with the gate's own rule when the gate denies it anyway.
- `leg`: written just before each waypoint of an allowed `propose_inspection_grid`. Holds `tool`, `index` (0-based waypoint index), `verdict`, `rule`, `reason`, `sanitized_cmd`, and fresh `telemetry`.
- `outcome`: written after an allowed command finishes or aborts. Holds `tool`, `status`, post-action `telemetry`, and optionally:
  - `legs_flown`: completed legs of an inspection grid.
  - `abort_rule`: what stopped the command (`battery_floor`, `gps_fix`, etc. when a grid leg was denied; `flight_mode` or `armed_state` when the adapter observed a mode takeover or disarm; `adapter_error` for other execution errors; `cancelled` when the client cancelled a grid in flight; `client_gone` when the session ended with the vehicle in the air, recorded under the tool name `client_disconnect`; `audit_failure` when an audit record could not be written and the guard stopped the flight).
  - `fallback_mode`: present when RTL was not confirmed and the guard tried `LAND`, `BRAKE` and `LOITER` in turn. Holds the confirmed mode, or `null` when none was accepted or a takeover ended the sequence.
  - `abort_trigger_telemetry`: telemetry snapshot that triggered the abort. When a takeover or disarm is seen in a `HEARTBEAT` during a move, this holds the six observed fields (`mode`, `armed`, and when a `GLOBAL_POSITION_INT` arrived in the same window, `north_m`, `east_m`, `alt_m`, `boot_ms`; otherwise `null`).
  - `abort_recheck_telemetry`: present when the trigger snapshot was missing or stale and the guard performed one follow-up telemetry read before deciding whether to command RTL.

Live fault-scenario runs (`scripts/run_sitl_fault_scenarios.py`) also append three runner-level events to the same chain: `observation` (telemetry read on the second MAVLink link), `injection` (confirmed fault injection), and `guard_tx` (every MAVLink packet written to the guard's socket after setup).

### Safe serialization

Every record is passed through `_plain()` before `json.dumps()` so a hostile or malformed proposal is still logged as a denial instead of raising:

- `NaN`, `inf`, and `-inf` are stored by their Python `repr` string.
- Integers of more than 2048 bits (617 digits, under every interpreter print limit) are stored as `<integer of N bits, too large to record: sha256 of hex form ...>`, so two different oversized values still give different records.
- Non-JSON objects are stored via `repr()`, or `<TypeName that cannot be printed: ExcType>` if `repr()` raises.
- Circular references (including branching cycles) are abbreviated as `<cycle>`, and nesting deeper than 64 levels is cut off at depth 64 (`<nested deeper than 64 levels>`).

## Hash chain verification

```bash
python -m sitl_mcp_guard.audit verify evidence/sitl-smoke-2026-12-04/audit.jsonl
```

`verify` prints the record count and the head SHA-256 (hash of the final line) and exits 0 if intact. It exits 1 on:

- a broken `prev_sha256` link or out-of-order `seq`,
- a `seq` that is not a plain JSON integer (`true`, `1.0`, strings are refused),
- a line that is not a JSON object, contains non-standard JSON constants (`NaN`, `Infinity`), or is nested deeper than Python's JSON parser accepts,
- a non-empty file that does not end with `\n`.

### Limits of the hash chain alone

The chain makes mid-file edits, deletions, and reordering evident, but it does not prevent tampering:

- Someone who can rewrite the file can rebuild a valid chain from scratch.
- The last line has no successor, so editing the last line or deleting complete lines from the end leaves a file whose chain still verifies.

Detecting either requires state stored outside the JSONL file: saving the printed head SHA-256 elsewhere, or using the signed checkpoint below.

## Optional signed checkpoint

When started with a secret key, `AuditLog` maintains a JSON sidecar file beside the log (default: `<audit_path>.checkpoint.json`). Illustrative checkpoint example:

```json
{
  "version": 1,
  "record_count": 17,
  "tail_sha256": "644f...b882",
  "ts": "2026-12-04T20:35:38.012+00:00",
  "hmac_sha256": "..."
}
```

### Signature format and atomic writes

- `tail_sha256` is the SHA-256 of the last line in the log (the same value `verify` prints as the head hash).
- `ts` is the UTC ISO-8601 millisecond timestamp recorded when the checkpoint was signed (not the last audit record's `ts`).
- `hmac_sha256` is lowercase hex HMAC-SHA256 using the secret key over the UTF-8 bytes of a domain label and three fields joined with LF (`\n`), with no trailing newline:
  ```text
  sitl-mcp-guard:audit-checkpoint:v1
  {record_count}
  {tail_sha256}
  {ts}
  ```
- Only `hmac` and `hashlib` from the Python standard library are used.
- After every append, the checkpoint is written to a temporary file in the same directory, flushed, `fsync`ed, and atomically moved into place with `os.replace()`. A crash leaves either the previous checkpoint or the new one, never a half-written file.

### Commands

```bash
# Sign the current state of an intact existing unsigned log (refuses a broken chain)
python -m sitl_mcp_guard.audit checkpoint old-audit.jsonl --key-file /path/to/guard.key

# Verify both the hash chain and the signed checkpoint
python -m sitl_mcp_guard.audit verify old-audit.jsonl --key-file /path/to/guard.key

# Verify with a key from an environment variable and render the timeline
python -m sitl_mcp_guard.diagnostics old-audit.jsonl --key-env GUARD_AUDIT_KEY

# Run a keyed stdio MCP server in a separate session (creates the log and checkpoint on the first gated call)
python -m sitl_mcp_guard.server --backend fake --audit signed-audit.jsonl --checkpoint-key-file /path/to/guard.key
```

Use `--checkpoint PATH` on `audit verify`, `audit checkpoint`, and `diagnostics` (or `--checkpoint-path PATH` on `server`) to store the checkpoint somewhere other than `<audit_path>.checkpoint.json`. Passing a custom checkpoint path without a key flag is a CLI error. Checkpoint output paths that resolve to the audit log, its `.lock` file or the key file (`--key-file` / `--checkpoint-key-file`) are refused so signing cannot overwrite them. `audit checkpoint` is also refused while a writer has the log open: stop the server first. It creates `<audit_path>.lock` when there is none, so it needs write access to the directory of the log even with `--checkpoint`. To sign a log in a read-only archive, sign a copy.

Without a key, no checkpoint is read or written, the JSONL output is unchanged, and `audit verify PATH` checks only the hash chain. The recorded transcripts in `evidence/` are unsigned.

### Key handling

- Keys are supplied via `--key-file PATH` or `--key-env ENV_VAR` (on `server`: `--checkpoint-key-file` or `--checkpoint-key-env`). A key is never accepted as a direct command-line argument.
- A key file is read as raw bytes with trailing `\r` and `\n` bytes stripped. Nothing else is stripped (a leading space stays part of the key).
- An environment variable is used as its exact bytes (on Windows, as UTF-8). The same text in a file (with or without a trailing newline) and in an environment variable produces the same key.
- Empty keys are refused. The key is never written to the audit log or the checkpoint file.

### What checkpoint verification catches

With a key, `verify` checks the hash chain first, then the checkpoint. It exits 1 when:

- the log has fewer records than signed (`audit log truncated: checkpoint expects N records, log has M`),
- the log has more records than signed (records appended without the key, or after a crash between appending the log line and replacing the checkpoint),
- the log's final hash differs from `tail_sha256` (rewritten log with a rebuilt chain),
- the HMAC does not match (wrong key or modified field),
- the checkpoint file is missing, is not strict JSON, has extra/missing/wrongly typed fields, or has an unsupported `version`.

### Single writer

An `AuditLog` holds an exclusive operating system lock on `<audit_path>.lock` from the moment it opens until `close()` or the end of the process. Symlinks in the path are followed first, so an alias of the log takes the same lock. A hard link is not recognised. A second `AuditLog` on the same log, in this process or another, is refused with `AuditConflictError`, and the server exits with a one-line error. Two writers would each keep their own `seq` and head hash and fork the chain for good. The operating system drops the lock when the process ends, so a stale lock file does not block a restart, and the lock file is never deleted. The lock is advisory: before every append the writer also checks that the file is exactly as long as it left it, and refuses to write when something else changed it. A write that fails part way is truncated back to the last complete record. `audit checkpoint` takes the same lock before it reads the log and holds it until the checkpoint is stored, so no writer can add a record in between. It also leaves the lock file behind. Readers (`verify`, `scan`, `read`, diagnostics) take no lock.

### Startup check and crash recovery

If a keyed `AuditLog` opens a log that already has records (or already has a checkpoint file), it verifies the existing log against the checkpoint before appending. It refuses to start on a truncated, extended, rewritten, or uncheckpointed log so that appending cannot silently overwrite evidence of tampering.

If any audit record cannot be written (a proposal, a grid leg or an outcome), nothing more is dispatched. The guard stops the flight the same way an abort does (RTL, then the `LAND`, `BRAKE`, `LOITER` fallback, unless the vehicle is disarmed, already in another mode, or not flown by this guard), tries once to append an `outcome` with `abort_rule: "audit_failure"`, and raises `AuditWriteError` with what was done to the vehicle. When the failed record was itself the outcome of an abort or RTL, nothing more is commanded. A pre-write failure can leave the log and checkpoint matching; a crash or checkpoint replacement failure (for example a Windows file lock while a reader holds the sidecar open) after writing a JSONL record leaves the log ahead of its checkpoint so the next keyed startup is refused. Inspect the log and re-sign its current intact state explicitly with `python -m sitl_mcp_guard.audit checkpoint PATH --key-file KEYFILE` before restarting.

### What the checkpoint does not prevent

- **Compromised key:** the server process needs the key to sign appends, so anyone who can read the key file or control the server process can forge signatures. Store the key file outside the log directory with permissions restricted to the server account.
- **Rollback to an older signed pair:** someone who saved an earlier `(audit.jsonl, checkpoint.json)` pair can restore both together, and the pair will verify. Only the signed `ts` field inside the checkpoint then shows an earlier timestamp than expected.
- **Checkpoint deletion:** someone without the key can delete the checkpoint file. Keyed verification will fail (showing the checkpoint is missing), though it cannot show what records were removed.
- **Deleting both files:** deleting both the audit log and its checkpoint allows a keyed writer to start a fresh pair that verifies.
- **Concurrent read during append:** because the JSONL record is written before the sidecar is replaced, a keyed `verify` running concurrently with an active writer can transiently report extra unsigned records (and on Windows can block the writer's `os.replace`). Any `verify` can catch a record half written and report that the last record is incomplete. Run it again.

## Diagnostics timeline and telemetry prompt export

`python -m sitl_mcp_guard.diagnostics` verifies the hash chain (and the signed checkpoint when a key is given) on a single snapshot of the file before printing a timeline:

```bash
python -m sitl_mcp_guard.diagnostics evidence/sitl-fault-scenarios-2026-12-04/B/audit.jsonl
```

Timeline details:

- Each telemetry snapshot prints only the fields that changed since the previous snapshot from the same source. Guard records and `observation` records (which come from a second MAVLink link with its own `age_s` and `max_goto_ground_speed_mps`) are diffed separately so link-specific fields do not show false changes.
- Grid legs are printed with both 1-based and 0-based indices, such as `leg 2 (waypoint 1)`, matching the 0-based `waypoint N` wording in abort reasons.

### Exporting a telemetry prompt packet (`--triage-json`)

```bash
python -m sitl_mcp_guard.diagnostics evidence/sitl-fault-scenarios-2026-12-04/C/audit.jsonl --triage-json gps-packet.json
```

`--triage-json NEW_PACKET` creates a new file (refusing to overwrite an existing file) containing a sparse telemetry prompt packet modeled on the input shape of a separate, unlinked `sitl-log-triage` experiment. No external consumer schema or version is pinned in this repository; tests verify local packet construction only.

- Fields: `prompt`, `input_sha256`, `preprocess_s`, `bin_sha256` (`null`, because samples come from the audit log rather than a DataFlash `.bin` log), and `audit_head_sha256`.
- Prompt channels: `boot_ms`, `north_m`, `east_m`, `alt_m`, `battery_pct`, `voltage_v`, `gps_fix`, `ekf_ok`, `armed`, `mode`. Scenario labels, gate verdicts, and outcomes are excluded so the packet does not leak the answer.
- Only complete snapshots with an integer `boot_ms`, non-null `age_s`, and `battery_pct`, `gps_fix`, and `ekf_ok` present are exported. Partial six-field takeover snapshots (such as record 11 in fault case B) are skipped so they do not appear as simultaneous sensor dropouts.
- If a sample's `boot_ms` is more than 5000 ms (5 s) behind the highest `boot_ms` seen so far, export fails because the log contains more than one boot or simulator run. (Small offsets of a few hundred ms between the guard and observer links are allowed.) A restart whose new boot time happens to exceed the previous high-water mark is not detected, so keep one flight per log when exporting.
- Samples come from decision points and recorded observations only; they cannot establish an exact onset between samples.
