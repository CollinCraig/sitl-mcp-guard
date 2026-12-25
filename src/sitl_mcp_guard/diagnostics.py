"""Render a verified guard audit and optionally export a sparse telemetry JSON prompt packet.

With --key-file or --key-env the signed checkpoint beside the audit is verified as well,
against the same file snapshot that is rendered.
"""

import argparse
import errno
import hashlib
import json
import os
import sys
import time
from pathlib import Path

from sitl_mcp_guard import audit
from sitl_mcp_guard.audit import verified_read

SNAPSHOTS = ("abort_trigger_telemetry", "abort_recheck_telemetry", "telemetry")
# A snapshot without these is partial (the six fields a move loop saw at a takeover, or a
# read that missed a message). It is shown in the timeline and left out of the triage packet.
CORE_CHANNELS = ("battery_pct", "gps_fix", "ekf_ok")
# The guard link and the observer link sample the same boot clock a little out of phase, so
# a later record can be a few hundred ms older. A larger step back is another boot.
MAX_BOOT_STEP_BACK_MS = 5000


def compact(value, allow_nan=True):
    return json.dumps(value, ensure_ascii=True, sort_keys=True, separators=(",", ":"), allow_nan=allow_nan)


def printable(text):
    """ASCII without control characters. A tool name is the client's own text: it must not add or erase lines."""
    return "".join(c if " " <= c <= "~" else c.encode("unicode_escape").decode("ascii") for c in text)


def describe(row):
    event = row["event"]
    if event in ("proposal", "leg"):
        # The audit numbers waypoints from 0 and its abort text says "before waypoint N".
        # Naming both here keeps "leg 2" and "waypoint 1" from reading as two different legs.
        subject = row["tool"] if event == "proposal" else f"leg {row['index'] + 1} (waypoint {row['index']})"
        cmd = row.get("proposal" if event == "proposal" else "sanitized_cmd")
        return f"{subject} {row['verdict']} {row['rule']} ({row['reason']})" + (f" {compact(cmd)}" if event == "proposal" or cmd is not None else "")
    if event == "outcome":
        text = f"{row['tool']} {row['status']}"
        if "abort_rule" in row:
            text += f" [{row['abort_rule']}]"
        if "legs_flown" in row:
            text += f" legs_flown={row['legs_flown']}"
        return text
    if event == "guard_tx":
        msg = row["message"]
        if msg["mavpackettype"] == "COMMAND_LONG":
            params = [msg[f"param{i}"] for i in range(1, 8)]
            return f"guard TX COMMAND_LONG {msg['command']} {compact(params)}"
        return f"guard TX {compact(msg)}"
    return f"{event} {row.get('label', '')}".rstrip()


def timeline(rows):
    """One line per record, then each telemetry snapshot as the fields that changed.

    A snapshot is compared with the previous one from the same source. Observation records
    come from a second MAVLink link with its own adapter, so age_s and
    max_goto_ground_speed_mps there belong to that link. Compared with the guard's values
    they would show changes that never happened, such as a speed maximum falling to zero.
    """
    seen = {"guard": {}, "observation": {}}
    for row in rows:
        yield f"{row['seq']:03d} {row['ts']}  {describe(row)}"
        previous = seen["observation" if row["event"] == "observation" else "guard"]
        for key in SNAPSHOTS:
            if key not in row:
                continue
            state = row[key]
            if state is None:
                yield f"    {key} unavailable"
                previous.clear()
                continue
            if not isinstance(state, dict):
                raise ValueError(f"record {row['seq']} has invalid {key}")
            changes = []
            for field, value in sorted(state.items()):
                if field not in previous:
                    changes.append(f"{field}={compact(value)}")
                elif previous[field] != value:
                    changes.append(f"{field}={compact(previous[field])}->{compact(value)}")
            yield f"    {key} " + (" ".join(changes) or "unchanged")
            previous.update(state)


def triage_packet(rows, head, started):
    # Only measured, boot-timed channels go into the model input. Operator labels
    # and the guard's own diagnosis would disclose the answer.
    channels = ("boot_ms", "north_m", "east_m", "alt_m", "battery_pct", "voltage_v", "gps_fix", "ekf_ok", "armed", "mode")
    samples, latest_boot_ms = [], None
    for row in rows:
        for field in SNAPSHOTS:
            state = row.get(field)
            if not isinstance(state, dict) or type(state.get("boot_ms")) is not int:
                continue
            boot_ms = state["boot_ms"]
            if latest_boot_ms is not None and latest_boot_ms - boot_ms > MAX_BOOT_STEP_BACK_MS:
                raise ValueError(
                    f"record {row['seq']}: vehicle boot time steps back {latest_boot_ms - boot_ms} ms. "
                    "The log holds more than one boot or simulator run: export one flight per packet"
                )
            latest_boot_ms = boot_ms if latest_boot_ms is None else max(latest_boot_ms, boot_ms)
            # A partial snapshot would read as several channels dropping out between two
            # healthy samples. That dropout was never measured, so the snapshot is skipped.
            if state.get("age_s") is None or any(name not in state for name in CORE_CHANNELS):
                continue
            samples.append(tuple(state.get(k) for k in channels))
    # A leg denial and its outcome can reference the same measured sample.
    samples = list(dict.fromkeys(samples))
    if not samples:
        raise ValueError("triage export needs complete samples with vehicle boot time")
    # 1e999 is valid JSON and reads as infinity. Written back it would be Infinity, which is not JSON.
    lines = [compact(sample, allow_nan=False) for sample in sorted(samples, key=lambda sample: sample[0])]
    prompt = ("Diagnose these sparse Copter telemetry samples. Report first observed onset in seconds since boot. "
              'Return JSON {"predictions":[]} or entries with fault_class, onset_s and evidence. '
              "Classes: gps_loss, gps_glitch, baro, compass, vibration, battery_sag, rc_loss. "
              "Each array follows this field order:\n"
              + compact(channels) + "\n" + "\n".join(lines) + "\n")
    return {"prompt": prompt, "input_sha256": hashlib.sha256(prompt.encode()).hexdigest(),
            "preprocess_s": time.monotonic() - started, "bin_sha256": None, "audit_head_sha256": head}


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog="python -m sitl_mcp_guard.diagnostics",
        description=__doc__,
    )
    parser.add_argument("audit", type=Path, help="audit log (JSONL) to verify and render")
    parser.add_argument("--triage-json", type=Path, metavar="NEW_PACKET",
                        help="write a sparse telemetry JSON prompt packet to a new file (refuses to overwrite)")
    parser.add_argument("--checkpoint", type=Path, metavar="PATH",
                        help="signed checkpoint file (default: AUDIT.checkpoint.json); requires --key-file or --key-env")
    audit.add_key_arguments(parser)
    args = parser.parse_args(argv)
    if args.checkpoint is not None and args.key_file is None and args.key_env is None:
        parser.error("--checkpoint needs --key-file or --key-env")
    started = time.monotonic()
    try:
        key = audit.load_key(args)
        rows, head = verified_read(args.audit)
        if key is not None:
            sidecar = audit.default_checkpoint_path(args.audit) if args.checkpoint is None else args.checkpoint
            audit.check_checkpoint(len(rows), head, key, sidecar)
        lines = list(timeline(rows))
        if args.triage_json:
            packet = triage_packet(rows, head, started)
            with args.triage_json.open("x", encoding="utf-8") as output:
                output.write(json.dumps(packet) + "\n")
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(f"FAILED: {exc}", file=sys.stderr)
        return 1
    try:
        print(f"Verified {len(rows)} records, head SHA-256 {head}" + (" (checkpoint verified)" if key is not None else ""))
        for line in lines:
            print(printable(line))
        sys.stdout.flush()
    except OSError as exc:
        if exc.errno != errno.EPIPE and not (os.name == "nt" and exc.errno == errno.EINVAL):
            raise  # a full disk, for example, is not a reader that left
        # The reader closed the pipe early, as "| head" does. Windows reports that as EINVAL.
        null = os.open(os.devnull, os.O_WRONLY)
        try:
            os.dup2(null, sys.stdout.fileno())  # keeps the flush at exit quiet
        finally:
            os.close(null)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
