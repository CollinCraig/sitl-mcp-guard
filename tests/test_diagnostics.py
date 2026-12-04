import hashlib
import json

import pytest

from sitl_mcp_guard import audit, diagnostics


def test_verified_timeline_distinguishes_trigger_recheck_and_outcome(tmp_path, capsys):
    path = tmp_path / "audit.jsonl"
    log = audit.AuditLog(path)
    log.append({"event": "proposal", "tool": "grid", "proposal": {"type": "inspection_grid"},
                "verdict": "ALLOW", "rule": "ok", "reason": "ok",
                "telemetry": {"battery_pct": 98, "mode": "GUIDED", "boot_ms": 2000}})
    log.append({"event": "observation", "label": "monitor",
                "telemetry": {"battery_pct": 98, "mode": "GUIDED", "boot_ms": 2000}})
    log.append({"event": "outcome", "tool": "grid", "status": "aborted", "legs_flown": 1,
                "abort_trigger_telemetry": {"battery_pct": 19, "boot_ms": 5000},
                "abort_recheck_telemetry": None, "telemetry": {"mode": "RTL", "boot_ms": 6000}})
    dest = tmp_path / "packet.json"
    assert diagnostics.main([str(path), "--triage-json", str(dest)]) == 0
    text = capsys.readouterr().out
    assert "Verified 3 records" in text and "grid ALLOW ok" in text
    assert "abort_trigger_telemetry battery_pct=98->19" in text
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


def test_export_cannot_overwrite_audit(tmp_path):
    path = tmp_path / "audit.jsonl"
    audit.AuditLog(path).append({"event": "observation", "label": "ready", "telemetry": {"boot_ms": 200}})
    original = path.read_bytes()
    assert diagnostics.main([str(path), "--triage-json", str(path)]) == 1
    assert path.read_bytes() == original
