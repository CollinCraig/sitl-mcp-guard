"""Render a verified guard audit and optionally export a sitl-log-triage input packet."""

import argparse
import hashlib
import json
import sys
import time
from pathlib import Path

from sitl_mcp_guard.audit import verified_read

SNAPSHOTS = ("abort_trigger_telemetry", "abort_recheck_telemetry", "telemetry")


def compact(value):
    return json.dumps(value, ensure_ascii=True, sort_keys=True, separators=(",", ":"))


def describe(row):
    event = row["event"]
    if event in ("proposal", "leg"):
        subject = row["tool"] if event == "proposal" else f"leg {row['index'] + 1}"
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
    previous = {}
    for row in rows:
        yield f"{row['seq']:03d} {row['ts']}  {describe(row)}"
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
    samples = []
    for row in rows:
        for field in SNAPSHOTS:
            state = row.get(field)
            if isinstance(state, dict) and type(state.get("boot_ms")) is int:
                samples.append(tuple(state.get(k) for k in channels))
    # A leg denial and its outcome can reference the same measured sample.
    samples = list(dict.fromkeys(samples))
    if not samples:
        raise ValueError("triage export needs samples with vehicle boot time")
    prompt = ("Diagnose these sparse Copter telemetry samples. Report first observed onset in seconds since boot. "
              'Return JSON {"predictions":[]} or entries with fault_class, onset_s and evidence. '
              "Classes: gps_loss, gps_glitch, baro, compass, vibration, battery_sag, rc_loss. "
              "Each array follows this field order:\n"
              + compact(channels) + "\n" + "\n".join(compact(s) for s in sorted(samples, key=lambda s: s[0])) + "\n")
    return {"prompt": prompt, "input_sha256": hashlib.sha256(prompt.encode()).hexdigest(),
            "preprocess_s": time.monotonic() - started, "bin_sha256": None, "audit_head_sha256": head}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("audit", type=Path)
    parser.add_argument("--triage-json", type=Path, metavar="NEW_PACKET")
    args = parser.parse_args(argv)
    started = time.monotonic()
    try:
        rows, head = verified_read(args.audit)
        lines = list(timeline(rows))
        if args.triage_json:
            packet = triage_packet(rows, head, started)
            with args.triage_json.open("x", encoding="utf-8") as output:
                output.write(json.dumps(packet) + "\n")
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(f"FAILED: {exc}", file=sys.stderr)
        return 1
    print(f"Verified {len(rows)} records, head SHA-256 {head}")
    for line in lines:
        print(line)
    return 0


if __name__ == "__main__":
    sys.exit(main())
