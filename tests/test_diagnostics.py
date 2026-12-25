import errno
import hashlib
import json
import os
import re
import subprocess
import sys
from pathlib import Path

import pytest

from sitl_mcp_guard import audit, diagnostics

EVIDENCE = Path(__file__).resolve().parents[1] / "evidence/sitl-fault-scenarios-2026-12-04"
KEY = "diagnostics test key"


def snapshot(boot_ms, **changes):
    """A complete adapter snapshot, as the SITL adapter returns it when every message arrived."""
    return {"north_m": 0.0, "east_m": 0.0, "alt_m": 10.0, "boot_ms": boot_ms, "voltage_v": 12.4,
            "battery_pct": 98.0, "ekf_ok": True, "gps_fix": 6, "armed": True, "mode": "GUIDED",
            "firmware": "test", "max_goto_ground_speed_mps": 0.0, "age_s": 0.01, **changes}


def samples(packet):
    """The sample rows of a packet prompt: everything after the line that names the field order."""
    lines = packet["prompt"].splitlines()
    header = next(i for i, line in enumerate(lines) if line.startswith('["boot_ms"'))
    return json.loads(lines[header]), [json.loads(line) for line in lines[header + 1:]]


def test_verified_timeline_distinguishes_trigger_recheck_and_outcome(tmp_path, capsys):
    path = tmp_path / "audit.jsonl"
    log = audit.AuditLog(path)
    log.append({"event": "proposal", "tool": "grid", "proposal": {"type": "inspection_grid"},
                "verdict": "ALLOW", "rule": "ok", "reason": "ok", "telemetry": snapshot(2000)})
    log.append({"event": "observation", "label": "monitor", "telemetry": snapshot(2000)})
    log.append({"event": "outcome", "tool": "grid", "status": "aborted", "legs_flown": 1,
                "abort_trigger_telemetry": snapshot(5000, battery_pct=19.0),
                "abort_recheck_telemetry": None, "telemetry": snapshot(6000, battery_pct=19.0, mode="RTL")})
    dest = tmp_path / "packet.json"
    assert diagnostics.main([str(path), "--triage-json", str(dest)]) == 0
    text = capsys.readouterr().out
    assert "Verified 3 records" in text and "grid ALLOW ok" in text and "checkpoint" not in text
    assert "abort_trigger_telemetry battery_pct=98.0->19.0" in text
    assert "abort_recheck_telemetry unavailable" in text
    assert 'mode="RTL"' in text and "legs_flown=1" in text
    packet = json.loads(dest.read_bytes())
    assert packet["audit_head_sha256"] == audit.scan(path)[1]
    assert packet["input_sha256"] == hashlib.sha256(packet["prompt"].encode()).hexdigest()
    assert packet["bin_sha256"] is None and packet["preprocess_s"] >= 0
    assert packet["prompt"].count("[2000,") == 1
    assert "5000" in packet["prompt"] and "inspection_grid" not in packet["prompt"]
    assert "abort_trigger_telemetry" not in packet["prompt"]


@pytest.mark.parametrize("damage", ["edit", "reorder", "incomplete"])
def test_broken_chain_emits_neither_timeline_nor_packet(tmp_path, capsys, damage):
    path = tmp_path / "audit.jsonl"
    log = audit.AuditLog(path)
    for label in ("sample1", "sample2"):
        log.append({"event": "observation", "label": label})
    lines = path.read_bytes().splitlines(keepends=True)
    if damage == "edit":
        lines[0] = lines[0].replace(b"sample1", b"altered")
    elif damage == "reorder":
        lines.reverse()
    else:
        lines[-1] = lines[-1].rstrip()
    path.write_bytes(b"".join(lines))
    dest = tmp_path / "packet.json"
    assert diagnostics.main([str(path), "--triage-json", str(dest)]) == 1
    output = capsys.readouterr()
    assert output.out == "" and "FAILED" in output.err and not dest.exists()


def test_legacy_audit_has_timeline_and_requires_boot_clock_for_triage(tmp_path, capsys):
    path = tmp_path / "audit.jsonl"
    audit.AuditLog(path).append({"event": "outcome", "tool": "trigger_rtl", "status": "completed",
                                 "telemetry": {"mode": "RTL"}})
    assert diagnostics.main([str(path)]) == 0
    assert "trigger_rtl completed" in capsys.readouterr().out
    assert diagnostics.main([str(path), "--triage-json", str(tmp_path / "packet")]) == 1
    assert "vehicle boot time" in capsys.readouterr().err


def test_export_cannot_overwrite_audit(tmp_path, capsys):
    path = tmp_path / "audit.jsonl"
    audit.AuditLog(path).append({"event": "observation", "label": "ready", "telemetry": snapshot(200)})
    original = path.read_bytes()
    assert diagnostics.main([str(path), "--triage-json", str(path)]) == 1
    assert "exists" in capsys.readouterr().err  # the export was complete: only the existing file stopped it
    assert path.read_bytes() == original


# ---- the timeline compares each snapshot with the previous one from the same link ----


def test_an_observer_snapshot_does_not_reset_the_guard_links_speed_maximum():
    def guard_row(seq, event, boot_ms, speed):
        return {"seq": seq, "ts": "t", "event": event, "tool": "grid", "index": 0, "verdict": "ALLOW", "rule": "ok",
                "reason": "ok", "status": "completed", "sanitized_cmd": None,
                "telemetry": snapshot(boot_ms, max_goto_ground_speed_mps=speed)}

    rows = [
        guard_row(0, "leg", 1000, 0.0),
        guard_row(1, "outcome", 2000, 2.01),
        {"seq": 2, "ts": "t", "event": "observation", "label": "watch", "telemetry": snapshot(2500, age_s=0.09)},
        guard_row(3, "leg", 3000, 2.01),
        {"seq": 4, "ts": "t", "event": "observation", "label": "watch", "telemetry": snapshot(3500, age_s=0.09, alt_m=9.0)},
    ]
    lines = list(diagnostics.timeline(rows))
    text = "\n".join(lines)
    assert text.count("max_goto_ground_speed_mps=0.0->2.01") == 1  # the guard link's maximum rises once
    assert "2.01->0.0" not in text  # and the observer's own zero never reads as a reset
    assert lines[7] == "    telemetry boot_ms=2000->3000"  # guard to guard: age_s 0.01 and the maximum did not change
    assert lines[9] == "    telemetry alt_m=10.0->9.0 boot_ms=2500->3500"  # observer to observer


def test_an_unavailable_snapshot_only_resets_its_own_link():
    rows = [
        {"seq": 0, "ts": "t", "event": "observation", "label": "watch", "telemetry": snapshot(1000)},
        {"seq": 1, "ts": "t", "event": "outcome", "tool": "x", "status": "completed", "telemetry": None},
        {"seq": 2, "ts": "t", "event": "observation", "label": "watch", "telemetry": snapshot(2000)},
    ]
    assert list(diagnostics.timeline(rows))[-1] == "    telemetry boot_ms=1000->2000"


@pytest.mark.parametrize("case", "ABC")
def test_recorded_flights_render_without_a_fake_maximum_reset_and_with_one_leg_numbering(case, capsys):
    assert diagnostics.main([str(EVIDENCE / case / "audit.jsonl")]) == 0
    text = capsys.readouterr().out
    assert re.search(r"max_goto_ground_speed_mps=[0-9.]+->0\.0\b", text) is None
    if case == "A":
        assert "max_goto_ground_speed_mps=0.0->2.01" in text
        assert "leg 1 (waypoint 0) ALLOW ok" in text
        # The denied leg and the abort text it leads to name the same waypoint.
        assert "leg 2 (waypoint 1) DENY battery_floor" in text and "(before waypoint 1: battery_floor" in text
    assert re.search(r"^\d+ \S+  leg \d+ [A-Z]", text, re.MULTILINE) is None  # no leg line without its waypoint index


# ---- triage packet ----


@pytest.mark.parametrize("case,expected", [("A", 10), ("B", 12), ("C", 6)])
def test_recorded_flights_export_complete_monotonic_samples(case, expected):
    rows, head = audit.verified_read(EVIDENCE / case / "audit.jsonl")
    packet = diagnostics.triage_packet(rows, head, 0.0)
    channels, rows_out = samples(packet)
    assert len(rows_out) == expected and packet["audit_head_sha256"] == head
    boot = [row[0] for row in rows_out]
    assert boot == sorted(boot) and len(set(boot)) == len(boot)
    for name in ("battery_pct", "gps_fix", "ekf_ok", "armed", "mode", "alt_m"):
        assert all(row[channels.index(name)] is not None for row in rows_out), name


def test_the_partial_takeover_snapshot_is_not_exported_as_a_channel_dropout():
    """Case B record 11 holds the six fields the move loop saw. Exported, it would be a null gap in four channels."""
    rows, head = audit.verified_read(EVIDENCE / "B" / "audit.jsonl")
    trigger = rows[11]["abort_trigger_telemetry"]
    assert sorted(trigger) == ["alt_m", "armed", "boot_ms", "east_m", "mode", "north_m"]
    channels, rows_out = samples(diagnostics.triage_packet(rows, head, 0.0))
    assert trigger["boot_ms"] not in [row[0] for row in rows_out]
    assert not any(None in row for row in rows_out)


@pytest.mark.parametrize("partial", [
    {"age_s": None},  # a read that missed a message
    {"battery_pct": "absent"}, {"gps_fix": "absent"}, {"ekf_ok": "absent"}, {"age_s": "absent"},
])
def test_partial_snapshots_are_skipped_and_a_log_with_nothing_else_is_refused(partial):
    state = snapshot(3000)
    for name, value in partial.items():
        if value == "absent":
            del state[name]
        else:
            state[name] = value
    row = {"seq": 0, "event": "observation", "label": "x", "telemetry": state}
    with pytest.raises(ValueError, match="complete samples with vehicle boot time"):
        diagnostics.triage_packet([row], "head", 0.0)
    full = {"seq": 1, "event": "observation", "label": "x", "telemetry": snapshot(4000)}
    _, rows_out = samples(diagnostics.triage_packet([row, full], "head", 0.0))
    assert [r[0] for r in rows_out] == [4000]


def test_a_measured_unknown_in_a_complete_snapshot_is_kept():
    row = {"seq": 0, "event": "observation", "label": "x", "telemetry": snapshot(3000, battery_pct=None, ekf_ok=False)}
    channels, rows_out = samples(diagnostics.triage_packet([row], "head", 0.0))
    assert rows_out[0][channels.index("battery_pct")] is None and rows_out[0][channels.index("ekf_ok")] is False


def test_a_number_too_large_for_a_float_never_becomes_infinity_in_a_packet(tmp_path, capsys):
    path, dest = tmp_path / "audit.jsonl", tmp_path / "packet.json"
    with audit.AuditLog(path) as log:
        log.append({"event": "observation", "label": "x", "telemetry": snapshot(3000, alt_m=12345.5)})
    path.write_bytes(path.read_bytes().replace(b"12345.5", b"1e999"))  # valid JSON, and Python reads it as infinity
    assert audit.verify(path) == 1
    assert diagnostics.main([str(path), "--triage-json", str(dest)]) == 1
    assert "FAILED" in capsys.readouterr().err and not dest.exists()


@pytest.mark.parametrize("step_back_ms,accepted", [(300, True), (5000, True), (5001, False), (40000, False)])
def test_a_large_step_back_in_boot_time_is_another_boot_and_is_refused(step_back_ms, accepted):
    rows = [{"seq": seq, "event": "observation", "label": "x", "telemetry": snapshot(boot_ms)}
            for seq, boot_ms in enumerate([60000, 61000, 61000 - step_back_ms, 70000])]
    if accepted:  # the two links of one flight sample the same clock slightly out of phase
        _, rows_out = samples(diagnostics.triage_packet(rows, "head", 0.0))
        assert [r[0] for r in rows_out] == sorted([60000, 61000, 61000 - step_back_ms, 70000])
    else:
        with pytest.raises(ValueError, match=f"record 2: vehicle boot time steps back {step_back_ms} ms"):
            diagnostics.triage_packet(rows, "head", 0.0)


def test_small_backward_steps_cannot_hide_a_restart():
    rows = [{"seq": i, "telemetry": snapshot(ms)} for i, ms in enumerate([61000, 58000, 55999])]
    with pytest.raises(ValueError, match="record 2: vehicle boot time steps back 5001 ms"):
        diagnostics.triage_packet(rows, "head", 0.0)


def test_a_restart_is_detected_through_a_partial_snapshot_too():
    restart = {"mode": "GUIDED", "armed": True, "north_m": 0.0, "east_m": 0.0, "alt_m": 0.0, "boot_ms": 1000}
    rows = [{"seq": 0, "event": "observation", "label": "x", "telemetry": snapshot(60000)},
            {"seq": 1, "event": "outcome", "tool": "x", "status": "aborted", "abort_trigger_telemetry": restart,
             "telemetry": None}]
    with pytest.raises(ValueError, match="more than one boot"):
        diagnostics.triage_packet(rows, "head", 0.0)


def test_two_flights_in_one_log_produce_no_packet(tmp_path, capsys):
    path = tmp_path / "audit.jsonl"
    log = audit.AuditLog(path)
    for boot_ms in (41000, 90000, 41000, 90000):  # the simulator was restarted between the two flights
        log.append({"event": "observation", "label": "x", "telemetry": snapshot(boot_ms)})
    dest = tmp_path / "packet.json"
    assert diagnostics.main([str(path), "--triage-json", str(dest)]) == 1
    output = capsys.readouterr()
    assert output.out == "" and "more than one boot" in output.err and not dest.exists()
    assert diagnostics.main([str(path)]) == 0  # the timeline of such a log is still available


# ---- signed checkpoint ----


@pytest.fixture
def signed(tmp_path):
    path = tmp_path / "audit.jsonl"
    log = audit.AuditLog(path, checkpoint_key=KEY)
    for label in ("one", "two", "three"):
        log.append({"event": "observation", "label": label, "telemetry": snapshot(1000)})
    key_file = tmp_path / "key"
    key_file.write_bytes(KEY.encode() + b"\r\n")
    return path, key_file


def test_diagnostics_verifies_the_checkpoint_with_a_key_file_or_an_environment_variable(signed, capsys, monkeypatch):
    path, key_file = signed
    assert diagnostics.main([str(path), "--key-file", str(key_file)]) == 0
    assert "Verified 3 records" in capsys.readouterr().out.splitlines()[0]
    monkeypatch.setenv("GUARD_TEST_KEY", KEY)
    assert diagnostics.main([str(path), "--key-env", "GUARD_TEST_KEY"]) == 0
    first = capsys.readouterr().out.splitlines()[0]
    assert first.endswith("(checkpoint verified)") and KEY not in first
    moved = path.parent / "elsewhere.json"
    audit.default_checkpoint_path(path).rename(moved)
    assert diagnostics.main([str(path), "--key-env", "GUARD_TEST_KEY", "--checkpoint", str(moved)]) == 0
    capsys.readouterr()
    assert diagnostics.main([str(path), "--key-env", "GUARD_TEST_KEY"]) == 1  # the default checkpoint is gone now
    assert "does not exist" in capsys.readouterr().err


def test_diagnostics_refuses_a_truncated_signed_log_that_still_has_an_intact_chain(signed, capsys, monkeypatch, tmp_path):
    path, key_file = signed
    lines = path.read_bytes().splitlines(keepends=True)
    path.write_bytes(b"".join(lines[:2]))
    assert diagnostics.main([str(path)]) == 0  # without the key the shorter chain looks complete
    capsys.readouterr()
    dest = tmp_path / "packet.json"
    assert diagnostics.main([str(path), "--key-file", str(key_file), "--triage-json", str(dest)]) == 1
    output = capsys.readouterr()
    assert output.out == "" and not dest.exists()
    assert "audit log truncated: checkpoint expects 3 records, log has 2" in output.err


def test_diagnostics_key_errors(signed, capsys, monkeypatch):
    path, key_file = signed
    monkeypatch.setenv("GUARD_TEST_KEY", "another key")
    assert diagnostics.main([str(path), "--key-env", "GUARD_TEST_KEY"]) == 1
    assert "HMAC does not match" in capsys.readouterr().err
    monkeypatch.delenv("GUARD_TEST_KEY")
    assert diagnostics.main([str(path), "--key-env", "GUARD_TEST_KEY"]) == 1
    assert "GUARD_TEST_KEY is not set" in capsys.readouterr().err
    assert diagnostics.main([str(path), "--key-file", str(key_file) + ".missing"]) == 1
    capsys.readouterr()
    for arguments in (["--key-file", str(key_file), "--key-env", "GUARD_TEST_KEY"],  # one key source only
                      ["--checkpoint", str(path) + ".checkpoint.json"]):  # a checkpoint cannot be checked without a key
        with pytest.raises(SystemExit) as stop:
            diagnostics.main([str(path), *arguments])
        assert stop.value.code == 2


def test_a_tool_name_cannot_add_or_erase_timeline_lines(tmp_path, capsys):
    path = tmp_path / "audit.jsonl"
    with audit.AuditLog(path) as log:
        log.append({"event": "proposal", "tool": "x\x1b[2K\r\n009 forged \u043e", "proposal": {}, "verdict": "DENY",
                    "rule": "rejected_before_gate", "reason": "Unknown tool"})
    assert diagnostics.main([str(path)]) == 0
    lines = capsys.readouterr().out.splitlines()
    assert len(lines) == 2 and "x\\x1b[2K\\r\\n009 forged \\u043e DENY" in lines[1]


class BrokenOutput:
    """A standard output whose every write fails."""

    def __init__(self, code: int):
        self.code = code

    def write(self, text):
        raise OSError(self.code, os.strerror(self.code))

    def fileno(self):
        return 99


def test_the_null_device_that_replaces_a_closed_pipe_is_closed_again(monkeypatch):
    done = []
    monkeypatch.setattr(sys, "stdout", BrokenOutput(errno.EPIPE))
    monkeypatch.setattr(diagnostics.os, "open", lambda *args: 98)
    monkeypatch.setattr(diagnostics.os, "dup2", lambda *args: done.append(("dup2", *args)))
    monkeypatch.setattr(diagnostics.os, "close", lambda *args: done.append(("close", *args)))
    result = diagnostics.main([str(EVIDENCE / "B" / "audit.jsonl")])
    monkeypatch.undo()
    assert result == 1 and done == [("dup2", 98, 99), ("close", 98)]


@pytest.mark.parametrize("code", [errno.ENOSPC, errno.EIO, *([errno.EINVAL] if os.name != "nt" else [])])
def test_an_output_error_that_is_no_closed_pipe_is_not_hidden(monkeypatch, code):
    monkeypatch.setattr(sys, "stdout", BrokenOutput(code))
    with pytest.raises(OSError) as caught:
        diagnostics.main([str(EVIDENCE / "B" / "audit.jsonl")])
    monkeypatch.undo()
    assert caught.value.errno == code


def test_a_reader_that_closes_the_pipe_early_gets_no_traceback():
    env = {**os.environ, "PYTHONPATH": str(Path(__file__).resolve().parents[1] / "src")}
    log = Path(__file__).resolve().parents[1] / "evidence/sitl-fault-scenarios-2026-12-04/B/audit.jsonl"
    command = [sys.executable, "-m", "sitl_mcp_guard.diagnostics", str(log)]
    process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=env)
    process.stdout.close()  # what "| head" does, before the first line is written
    assert process.stderr.read() == b"" and process.wait(20) == 1
    process.stderr.close()
