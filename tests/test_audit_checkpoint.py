"""The optional HMAC-SHA256 checkpoint beside an audit log.

The hash chain alone cannot see that complete records were cut off the end. These tests
pin down that the signed checkpoint can, what else it catches, and that a log written
without a key behaves exactly as before.
"""

from __future__ import annotations

import asyncio
import hashlib
import hmac
import io
import json
import os
import sys
import threading
from pathlib import Path

import pytest
from mcp import Client

from sitl_mcp_guard import audit, server
from sitl_mcp_guard.adapters.fake_vehicle import FakeVehicle
from sitl_mcp_guard.guard import AuditWriteError, Guard
from sitl_mcp_guard.safety_gate import SafetyPolicy

KEY = b"correct horse battery staple"
EVIDENCE = Path(__file__).resolve().parents[1] / "evidence"
RECORDED = sorted(EVIDENCE.glob("**/audit.jsonl"))


def write_log(path, records=3, **options) -> audit.AuditLog:
    log = audit.AuditLog(path, **options)
    for number in range(records):
        log.append({"event": "observation", "label": f"sample {number}"})
    return log


@pytest.fixture
def signed(tmp_path) -> Path:
    path = tmp_path / "audit.jsonl"
    write_log(path, checkpoint_key=KEY)
    return path


def checkpoint_of(path) -> dict:
    return json.loads(audit.default_checkpoint_path(path).read_text(encoding="utf-8"))


def rewrite_checkpoint(path, **changes) -> None:
    audit.default_checkpoint_path(path).write_text(json.dumps({**checkpoint_of(path), **changes}), encoding="utf-8")


def drop_last_record(path) -> None:
    lines = path.read_bytes().splitlines(keepends=True)
    path.write_bytes(b"".join(lines[:-1]))


# ---- format ----


def test_default_checkpoint_path_is_beside_the_log(tmp_path):
    assert audit.default_checkpoint_path("runs/audit.jsonl") == Path("runs/audit.jsonl.checkpoint.json")
    assert audit.default_checkpoint_path(tmp_path / "a.jsonl") == tmp_path / "a.jsonl.checkpoint.json"
    assert audit.CHECKPOINT_VERSION == 1


def test_every_append_signs_the_new_count_and_head(tmp_path):
    path = tmp_path / "audit.jsonl"
    log = audit.AuditLog(path, checkpoint_key=KEY)
    assert not audit.default_checkpoint_path(path).exists()  # nothing is written before the first record
    for expected in (1, 2, 3):
        log.append({"event": "observation", "label": "x"})
        checkpoint = checkpoint_of(path)
        assert (checkpoint["record_count"], checkpoint["tail_sha256"]) == audit.scan(path) == (expected, log._head)
        assert audit.verify_checkpoint(path, KEY) == audit.scan(path)


def test_the_checkpoint_holds_exactly_the_documented_fields_and_signature(signed):
    checkpoint = checkpoint_of(signed)
    assert set(checkpoint) == {"version", "record_count", "tail_sha256", "ts", "hmac_sha256"}
    count, head = audit.scan(signed)
    assert (checkpoint["version"], checkpoint["record_count"], checkpoint["tail_sha256"]) == (1, count, head)
    assert checkpoint["ts"].endswith("+00:00")  # UTC, ISO 8601
    payload = f"sitl-mcp-guard:audit-checkpoint:v1\n{count}\n{head}\n{checkpoint['ts']}".encode("utf-8")
    assert checkpoint["hmac_sha256"] == hmac.new(KEY, payload, hashlib.sha256).hexdigest()


def test_the_key_never_reaches_the_log_the_checkpoint_or_a_leftover_file(signed):
    for item in signed.parent.iterdir():
        assert KEY not in item.read_bytes(), item.name
    assert sorted(item.name for item in signed.parent.iterdir()) == ["audit.jsonl", "audit.jsonl.checkpoint.json", "audit.jsonl.lock"]


def test_a_str_key_is_its_utf8_bytes(tmp_path):
    path = tmp_path / "audit.jsonl"
    write_log(path, checkpoint_key="schlüssel")
    assert audit.verify_checkpoint(path, "schlüssel".encode("utf-8")) == audit.scan(path)
    with pytest.raises(ValueError, match="HMAC does not match"):
        audit.verify_checkpoint(path, "schlüssel".encode("latin-1"))


@pytest.mark.parametrize("key", [b"", "", 12345, 1.5, ["k"], bytearray(b"key"), True])
def test_an_empty_key_or_a_key_of_the_wrong_type_is_refused_everywhere(tmp_path, key):
    path = tmp_path / "audit.jsonl"
    with pytest.raises(ValueError, match="checkpoint key must"):
        audit.AuditLog(path, checkpoint_key=key)
    write_log(path)
    for call in (audit.write_checkpoint, audit.verify_checkpoint):
        with pytest.raises(ValueError, match="checkpoint key must"):
            call(path, key)
    assert not audit.default_checkpoint_path(path).exists()


def test_a_custom_checkpoint_path_is_used_and_its_directory_created(tmp_path):
    path, sidecar = tmp_path / "audit.jsonl", tmp_path / "signed" / "head.json"
    write_log(path, checkpoint_key=KEY, checkpoint_path=sidecar)
    assert sidecar.exists() and not audit.default_checkpoint_path(path).exists()
    assert audit.verify_checkpoint(path, KEY, sidecar) == audit.scan(path)
    assert audit.verify_checkpoint(path, KEY, str(sidecar)) == audit.scan(path)
    with pytest.raises(ValueError, match="does not exist"):
        audit.verify_checkpoint(path, KEY)


# ---- what the checkpoint catches ----


def test_tail_truncation_passes_the_chain_and_fails_the_checkpoint(signed):
    drop_last_record(signed)
    assert audit.verify(signed) == 2  # the documented blind spot of the chain alone
    with pytest.raises(ValueError, match="audit log truncated: checkpoint expects 3 records, log has 2"):
        audit.verify_checkpoint(signed, KEY)
    signed.write_bytes(b"")
    assert audit.verify(signed) == 0
    with pytest.raises(ValueError, match="audit log truncated: checkpoint expects 3 records, log has 0"):
        audit.verify_checkpoint(signed, KEY)


def test_a_rewritten_log_with_a_rebuilt_chain_is_caught(tmp_path, monkeypatch):
    monkeypatch.setattr(audit, "_now", lambda: "2026-12-04T00:00:00.000+00:00")
    signed = tmp_path / "audit.jsonl"
    write_log(signed, checkpoint_key=KEY)
    forged = tmp_path / "forged.jsonl"
    log = audit.AuditLog(forged)
    for label in ("changed", "sample 1", "sample 2"):
        log.append({"event": "observation", "label": label})
    assert audit.scan(forged)[1] != audit.scan(signed)[1]
    signed.write_bytes(forged.read_bytes())
    assert audit.verify(signed) == 3
    with pytest.raises(ValueError, match="checkpoint mismatch: the last record differs"):
        audit.verify_checkpoint(signed, KEY)


def test_branching_cycles_are_cut_without_losing_shared_values(tmp_path, monkeypatch):
    monkeypatch.setattr(audit, "_MAX_DEPTH", 8)
    loop = []
    loop.extend([loop, loop])
    shared = {"value": [1, 2]}
    path = tmp_path / "audit.jsonl"
    audit.AuditLog(path, KEY).append({"loop": loop, "shared": [shared, shared]})
    assert audit.verify_checkpoint(path, KEY)[0] == 1
    record = audit.read(path)[0]
    assert record["loop"] == ["<cycle>", "<cycle>"]
    assert record["shared"] == [shared, shared]


def test_failed_leg_checkpoint_prevents_dispatch_and_stops_the_flight(tmp_path, monkeypatch):
    path = tmp_path / "audit.jsonl"
    vehicle = FakeVehicle()
    guard = Guard(vehicle, SafetyPolicy(), audit.AuditLog(path, KEY))
    guard.propose("propose_takeoff", {"type": "takeoff", "alt_m": 10})
    replace = os.replace

    def fail_leg(source, target):
        if audit.read(path)[-1]["event"] == "leg":
            raise PermissionError("checkpoint locked")
        replace(source, target)

    monkeypatch.setattr(audit.os, "replace", fail_leg)
    cmd = {"type": "inspection_grid", "waypoints": [{"north_m": 5, "east_m": 0, "alt_m": 10}], "speed_mps": 2}
    with pytest.raises(AuditWriteError, match="checkpoint locked") as caught:
        guard.propose("propose_inspection_grid", cmd)
    assert isinstance(caught.value.__cause__, PermissionError)
    # The leg is never flown. This guard's vehicle was armed in GUIDED, so the flight is stopped with RTL.
    assert vehicle.calls == [("takeoff", 10), ("rtl",)]
    rows, _ = audit.verified_read(path)
    assert [row["event"] for row in rows] == ["proposal", "outcome", "proposal", "leg", "outcome"]
    assert rows[-1]["abort_rule"] == "audit_failure"
    assert audit.verify_checkpoint(path, KEY)[0] == 5  # the outcome append re-signed the whole log


@pytest.mark.parametrize(("failure", "state", "expect_rtl"), [
    ("checkpoint", "low", True),
    ("checkpoint", "unknown", True),
    ("checkpoint", "takeover", False),
    ("checkpoint", "disarmed", False),
    ("checkpoint", "healthy", True),  # an allowed leg that cannot be recorded is not flown: RTL
    ("leg", "low", True),
    ("outcome", "low", True),
    pytest.param("locked", "low", True, marks=pytest.mark.skipif(sys.platform != "win32", reason="Windows sharing")),
])
def test_grid_recording_failure(tmp_path, monkeypatch, failure, state, expect_rtl):
    path = tmp_path / "audit.jsonl"
    log = audit.AuditLog(path, KEY)
    vehicle = FakeVehicle()
    guard = Guard(vehicle, SafetyPolicy(), log)
    guard.propose("propose_takeoff", {"type": "takeoff", "alt_m": 10})
    move, append, replace = vehicle.goto_ned, log.append, os.replace
    error = PermissionError("recording failed")
    handle = None

    def first_move(*args):
        nonlocal handle
        move(*args)
        if state == "low":
            vehicle.inject_low_battery(19)
        elif state == "unknown":
            vehicle.inject_telemetry_loss()
        elif state == "takeover":
            vehicle.inject_mode_change("LOITER")
        elif state == "disarmed":
            vehicle.armed = False
        if failure == "locked":
            handle = log.checkpoint_path.open("rb")

    def record(row):
        if failure == row["event"] and row.get("index", 1) == 1:
            raise error
        append(row)

    def checkpoint(source, target):
        if failure == "checkpoint" and audit.read(path)[-1].get("index") == 1:
            raise error
        replace(source, target)

    monkeypatch.setattr(vehicle, "goto_ned", first_move)
    monkeypatch.setattr(log, "append", record)
    monkeypatch.setattr(audit.os, "replace", checkpoint)
    points = [{"north_m": n, "east_m": 0, "alt_m": 10} for n in (10, 20)]
    try:
        with pytest.raises(AuditWriteError) as caught:
            guard.propose("propose_inspection_grid", {"type": "inspection_grid", "speed_mps": 2, "waypoints": points})
    finally:
        if handle is not None:
            handle.close()
    if failure == "locked":
        assert handle is not None and caught.value.__cause__.winerror in (5, 32)
    else:
        assert caught.value.__cause__ is error
    assert [call[0] for call in vehicle.calls] == ["takeoff", "goto_ned"] + (["rtl"] if expect_rtl else [])
    rows, _ = audit.verified_read(path)
    grid_outcomes = [row for row in rows if row["event"] == "outcome" and row["tool"] == "propose_inspection_grid"]
    if failure == "outcome":
        # The abort already stopped the flight. Its outcome could not be written, and nothing more is commanded.
        assert len(rows) == 5 and grid_outcomes == []
        assert "outcome not recorded" in str(caught.value)
    else:
        # The stop after the failed write is recorded once, as an audit_failure outcome.
        assert [row["abort_rule"] for row in grid_outcomes] == ["audit_failure"]
        assert len(rows) == (5 if failure == "leg" else 6)
    if failure in ("checkpoint", "locked"):
        leg = rows[4]
        assert (leg["event"], leg["index"]) == ("leg", 1)
        assert leg["verdict"] == ("ALLOW" if state == "healthy" else "DENY")
    if failure == "locked":
        # The reader still held the checkpoint, so the outcome could not be signed either.
        assert json.loads(log.checkpoint_path.read_bytes())["record_count"] == 4
        with pytest.raises(ValueError, match="checkpoint mismatch"):
            audit.verify_checkpoint(path, KEY)
        log.close()
        with pytest.raises(ValueError, match="checkpoint mismatch"):
            audit.AuditLog(path, KEY)
    else:
        assert audit.verify_checkpoint(path, KEY)[0] == len(rows)


def test_a_record_appended_without_the_key_is_caught(signed):
    audit.AuditLog(signed).append({"event": "observation", "label": "unsigned"})
    assert audit.verify(signed) == 4
    with pytest.raises(ValueError, match="checkpoint mismatch: log has 4 records, checkpoint covers 3"):
        audit.verify_checkpoint(signed, KEY)


def test_a_wrong_key_is_caught(signed):
    with pytest.raises(ValueError, match="HMAC does not match"):
        audit.verify_checkpoint(signed, KEY + b"!")
    with pytest.raises(ValueError, match="HMAC does not match"):
        audit.verify_checkpoint(signed, KEY.decode().upper())


def test_a_broken_chain_is_reported_before_the_checkpoint_is_read(signed):
    lines = signed.read_bytes().splitlines(keepends=True)
    signed.write_bytes(b"".join([lines[0], lines[2]]))
    audit.default_checkpoint_path(signed).unlink()
    with pytest.raises(ValueError, match="audit chain is broken at line 2"):
        audit.verify_checkpoint(signed, KEY)


@pytest.mark.parametrize("field,value,message", [
    ("record_count", 2, "HMAC does not match"),  # a lower count would hide a truncation
    ("record_count", 4, "HMAC does not match"),
    ("tail_sha256", "0" * 64, "HMAC does not match"),
    ("ts", "2026-01-01T00:00:00.000+00:00", "HMAC does not match"),
    ("hmac_sha256", "0" * 64, "HMAC does not match"),
    ("version", 2, "version 2 is not supported"),
    ("version", True, "version True is not supported"),  # True == 1 in Python
    ("version", 1.0, "version 1.0 is not supported"),
    ("version", "1", "version '1' is not supported"),
    ("record_count", -1, "record_count is not a non-negative integer"),
    ("record_count", 3.0, "record_count is not a non-negative integer"),
    ("record_count", True, "record_count is not a non-negative integer"),
    ("record_count", "3", "record_count is not a non-negative integer"),
    ("record_count", None, "record_count is not a non-negative integer"),
    ("tail_sha256", "A" * 64, "tail_sha256 is not 64 lowercase hex digits"),
    ("tail_sha256", "a" * 63, "tail_sha256 is not 64 lowercase hex digits"),
    ("tail_sha256", "a" * 64 + "\n", "tail_sha256 is not 64 lowercase hex digits"),
    ("tail_sha256", None, "tail_sha256 is not 64 lowercase hex digits"),
    ("hmac_sha256", "g" * 64, "hmac_sha256 is not 64 lowercase hex digits"),
    ("hmac_sha256", 0, "hmac_sha256 is not 64 lowercase hex digits"),
    ("ts", "", "ts is not a non-empty string"),
    ("ts", 20261204, "ts is not a non-empty string"),
])
def test_a_tampered_checkpoint_field_is_caught(signed, field, value, message):
    rewrite_checkpoint(signed, **{field: value})
    with pytest.raises(ValueError, match=message):
        audit.verify_checkpoint(signed, KEY)


def test_an_uppercase_signature_of_the_right_value_is_still_refused(signed):
    rewrite_checkpoint(signed, hmac_sha256=checkpoint_of(signed)["hmac_sha256"].upper())
    with pytest.raises(ValueError, match="hmac_sha256 is not 64 lowercase hex digits"):
        audit.verify_checkpoint(signed, KEY)


@pytest.mark.parametrize("content,message", [
    (b"", "not valid JSON"),
    (b"{", "not valid JSON"),
    (b"\xff\xfe", "utf-8"),
    (b"[]", "must be one JSON object"),
    (b"null", "must be one JSON object"),
    (b'{"version": 1}', "must be one JSON object with exactly"),
    (b'{"version": NaN, "record_count": 3, "tail_sha256": "", "ts": "", "hmac_sha256": ""}', "NaN is not standard JSON"),
])
def test_a_corrupt_checkpoint_is_caught(signed, content, message):
    audit.default_checkpoint_path(signed).write_bytes(content)
    with pytest.raises(ValueError, match=message):
        audit.verify_checkpoint(signed, KEY)


def test_an_extra_unsigned_field_in_the_checkpoint_is_refused(signed):
    rewrite_checkpoint(signed, note="looks fine")
    with pytest.raises(ValueError, match="must be one JSON object with exactly"):
        audit.verify_checkpoint(signed, KEY)


def test_a_missing_checkpoint_is_caught(signed):
    audit.default_checkpoint_path(signed).unlink()
    with pytest.raises(ValueError, match="does not exist"):
        audit.verify_checkpoint(signed, KEY)


def test_the_signature_is_compared_in_constant_time(signed, monkeypatch):
    calls = []
    real = hmac.compare_digest
    monkeypatch.setattr(audit.hmac, "compare_digest", lambda a, b: calls.append((a, b)) or real(a, b))
    audit.verify_checkpoint(signed, KEY)
    assert len(calls) == 1 and calls[0][1] == checkpoint_of(signed)["hmac_sha256"]


# ---- writing ----


def test_the_checkpoint_is_replaced_atomically_and_synced(signed, monkeypatch):
    synced, replaced = [], []
    real_fsync, real_replace = os.fsync, os.replace
    monkeypatch.setattr(audit.os, "fsync", lambda fd: synced.append(fd) or real_fsync(fd))

    def replace(source, target):
        source = Path(source)
        # The complete new checkpoint is on disk in the same directory before the swap.
        assert source.parent == signed.parent and source.name.startswith("audit.jsonl.checkpoint.json.")
        assert json.loads(source.read_text(encoding="utf-8"))["record_count"] == 4
        assert checkpoint_of(signed)["record_count"] == 3  # the old one is still whole
        replaced.append((source, Path(target)))
        real_replace(source, target)

    monkeypatch.setattr(audit.os, "replace", replace)
    audit.AuditLog(signed, checkpoint_key=KEY).append({"event": "observation", "label": "fourth"})
    assert len(synced) == 2  # the log record first, then the temporary checkpoint file
    assert [target for _, target in replaced] == [audit.default_checkpoint_path(signed)]
    assert audit.verify_checkpoint(signed, KEY)[0] == 4
    assert sorted(item.name for item in signed.parent.iterdir()) == ["audit.jsonl", "audit.jsonl.checkpoint.json", "audit.jsonl.lock"]  # no temporary file is left


def test_a_failed_checkpoint_write_keeps_the_old_checkpoint_and_leaves_no_temporary_file(signed, monkeypatch):
    log = audit.AuditLog(signed, checkpoint_key=KEY)
    before = audit.default_checkpoint_path(signed).read_bytes()

    def refuse(source, target):
        raise PermissionError("checkpoint is locked")

    monkeypatch.setattr(audit.os, "replace", refuse)
    with pytest.raises(PermissionError):
        log.append({"event": "observation", "label": "fourth"})
    monkeypatch.undo()
    assert audit.default_checkpoint_path(signed).read_bytes() == before
    assert sorted(item.name for item in signed.parent.iterdir()) == ["audit.jsonl", "audit.jsonl.checkpoint.json", "audit.jsonl.lock"]
    # The record is in the log, the old checkpoint does not cover it, and that is reported.
    with pytest.raises(ValueError, match="log has 4 records, checkpoint covers 3"):
        audit.verify_checkpoint(signed, KEY)
    log.append({"event": "observation", "label": "fifth"})  # the writer's state still matches the file
    assert audit.verify_checkpoint(signed, KEY)[0] == 5


def test_concurrent_appends_leave_a_checkpoint_for_the_last_record(tmp_path):
    path = tmp_path / "audit.jsonl"
    log = audit.AuditLog(path, checkpoint_key=KEY)
    threads = [threading.Thread(target=lambda: [log.append({"event": "observation"}) for _ in range(10)]) for _ in range(4)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    assert audit.verify_checkpoint(path, KEY)[0] == 40


def test_write_checkpoint_signs_an_existing_log_and_refuses_a_broken_one(tmp_path):
    path = tmp_path / "audit.jsonl"
    write_log(path)
    written = audit.write_checkpoint(path, KEY)
    assert written == checkpoint_of(path) and written["record_count"] == 3
    assert audit.verify_checkpoint(path, KEY) == (3, written["tail_sha256"])
    lines = path.read_bytes().splitlines(keepends=True)
    path.write_bytes(b"".join(reversed(lines)))
    before = audit.default_checkpoint_path(path).read_bytes()
    with pytest.raises(ValueError, match="audit chain is broken"):
        audit.write_checkpoint(path, KEY)
    assert audit.default_checkpoint_path(path).read_bytes() == before
    with pytest.raises(OSError):
        audit.write_checkpoint(tmp_path / "missing.jsonl", KEY)
    assert not audit.lock_path(tmp_path / "missing.jsonl").exists()
    assert not audit.default_checkpoint_path(tmp_path / "missing.jsonl").exists()


def test_signing_is_refused_while_a_writer_has_the_log_open(tmp_path, key_file, capsys):
    # The writer could append and sign between the scan and the store, and the older checkpoint would win.
    path = tmp_path / "audit.jsonl"
    log = write_log(path, checkpoint_key=KEY)
    before = checkpoint_of(path)
    with pytest.raises(audit.AuditConflictError, match="already open for writing"):
        audit.write_checkpoint(path, KEY)
    assert audit.main(["checkpoint", path, "--key-file", key_file]) == 1
    assert capsys.readouterr().err.startswith("FAILED: ") and checkpoint_of(path) == before
    log.close()
    assert audit.main(["checkpoint", path, "--key-file", key_file]) == 0
    audit.AuditLog(path, checkpoint_key=KEY).close()  # signing released the lock


@pytest.mark.parametrize("opened_by", ["writer", "signer"])
def test_the_checkpoint_cannot_replace_the_lock_file(tmp_path, opened_by):
    path = tmp_path / "audit.jsonl"
    write_log(path).close()
    with pytest.raises(ValueError, match="conflicts with an input file"):
        if opened_by == "writer":
            audit.AuditLog(path, checkpoint_key=KEY, checkpoint_path=audit.lock_path(path))
        else:
            audit.write_checkpoint(path, KEY, audit.lock_path(path))
    assert audit.lock_path(path).read_bytes() == b""


def test_an_intact_log_is_ok_when_the_console_cannot_show_its_path(tmp_path, key_file, monkeypatch):
    path = tmp_path / "log-\N{GREEK CAPITAL LETTER OMEGA}.jsonl"
    write_log(path).close()
    for arguments in (["verify", path], ["checkpoint", path, "--key-file", key_file], ["verify", path, "--key-file", key_file]):
        raw = io.BytesIO()
        monkeypatch.setattr(sys, "stdout", io.TextIOWrapper(raw, encoding="cp1252"))
        assert audit.main(arguments) == 0
        sys.stdout.flush()
        assert raw.getvalue().startswith(b"OK: ") and b"log-\\u03a9.jsonl: 3 records" in raw.getvalue()


@pytest.mark.skipif(os.name == "nt", reason="environment variables are text on Windows")
def test_a_key_that_is_not_utf8_is_the_same_from_a_file_and_from_the_environment(tmp_path, monkeypatch):
    path, key_file = tmp_path / "audit.jsonl", tmp_path / "raw.key"
    write_log(path).close()
    key_file.write_bytes(b"sec\xffret\n")
    monkeypatch.setenv("GUARD_TEST_KEY", os.fsdecode(b"sec\xffret"))
    assert audit.main(["checkpoint", path, "--key-file", key_file]) == 0
    assert audit.main(["verify", path, "--key-env", "GUARD_TEST_KEY"]) == 0


def test_an_empty_log_can_be_signed_and_verified(tmp_path):
    path = tmp_path / "audit.jsonl"
    path.write_bytes(b"")
    assert audit.write_checkpoint(path, KEY)["tail_sha256"] == audit.GENESIS
    assert audit.verify_checkpoint(path, KEY) == (0, audit.GENESIS)
    assert audit.lock_path(path).exists()  # kept, as a writer keeps it


def test_a_writer_cannot_start_while_a_log_without_a_lock_file_is_being_signed(tmp_path, monkeypatch):
    # The writer used to get in after the scan and sign record 1. The signer then stored its checkpoint for 0 records.
    path = tmp_path / "audit.jsonl"
    path.write_bytes(b"")
    scan, refused = audit.scan, []

    def scan_then_a_writer_starts(log_path):
        state = scan(log_path)
        try:
            write_log(path, checkpoint_key=KEY)
        except audit.AuditConflictError as exc:
            refused.append(exc)
        return state

    monkeypatch.setattr(audit, "scan", scan_then_a_writer_starts)
    audit.write_checkpoint(path, KEY)
    monkeypatch.undo()
    assert len(refused) == 1
    assert audit.verify_checkpoint(path, KEY) == (0, audit.GENESIS)
    write_log(path, checkpoint_key=KEY)  # and afterwards it can
    assert audit.verify_checkpoint(path, KEY)[0] == 3


# ---- opening a log with a key ----


def test_reopening_a_signed_log_continues_it(signed):
    audit.AuditLog(signed, checkpoint_key=KEY).append({"event": "observation", "label": "next run"})
    assert audit.verify_checkpoint(signed, KEY)[0] == 4


def test_a_writer_refuses_to_sign_over_a_truncated_log(signed):
    """Appending would replace the only evidence of the cut with a checkpoint for the shorter log."""
    drop_last_record(signed)
    before = audit.default_checkpoint_path(signed).read_bytes()
    with pytest.raises(ValueError, match="audit log truncated: checkpoint expects 3 records, log has 2"):
        audit.AuditLog(signed, checkpoint_key=KEY)
    signed.unlink()  # the whole log removed, the checkpoint left behind
    with pytest.raises(ValueError, match="audit log truncated: checkpoint expects 3 records, log has 0"):
        audit.AuditLog(signed, checkpoint_key=KEY)
    assert audit.default_checkpoint_path(signed).read_bytes() == before and not signed.exists()


@pytest.mark.parametrize("damage,message", [
    (lambda path: audit.AuditLog(path).append({"event": "observation"}), "checkpoint covers 3"),
    (lambda path: audit.default_checkpoint_path(path).unlink(), "does not exist"),
    (lambda path: audit.default_checkpoint_path(path).write_bytes(b"{}"), "must be one JSON object"),
])
def test_a_writer_refuses_a_log_its_checkpoint_does_not_cover(signed, damage, message):
    damage(signed)
    with pytest.raises(ValueError, match=message):
        audit.AuditLog(signed, checkpoint_key=KEY)
    with pytest.raises(ValueError):
        audit.AuditLog(signed, checkpoint_key=b"another key")
    audit.write_checkpoint(signed, KEY)  # the operator signs the current state on purpose
    audit.AuditLog(signed, checkpoint_key=KEY).append({"event": "observation"})
    assert audit.verify_checkpoint(signed, KEY)[0] == audit.verify(signed)


def test_a_writer_with_the_wrong_key_is_refused(signed):
    with pytest.raises(ValueError, match="HMAC does not match"):
        audit.AuditLog(signed, checkpoint_key=b"another key")


# ---- no key: nothing changes ----


def test_without_a_key_no_checkpoint_is_written_or_read(tmp_path):
    path = tmp_path / "audit.jsonl"
    log = write_log(path)
    assert log.checkpoint_path is None
    assert sorted(item.name for item in tmp_path.iterdir()) == ["audit.jsonl", "audit.jsonl.lock"]
    log.close()  # one writer at a time: the next one below needs the lock
    audit.default_checkpoint_path(path).write_bytes(b"not a checkpoint")  # ignored by an unsigned writer and verifier
    audit.AuditLog(path, checkpoint_path=tmp_path / "unused.json").append({"event": "observation"})
    assert audit.verify(path) == 4 and audit.main(["verify", path]) == 0
    assert not (tmp_path / "unused.json").exists()
    assert audit.default_checkpoint_path(path).read_bytes() == b"not a checkpoint"


def test_signed_and_unsigned_writers_produce_the_same_log_lines(tmp_path, monkeypatch):
    monkeypatch.setattr(audit, "_now", lambda: "2026-12-04T00:00:00.000+00:00")
    write_log(tmp_path / "plain.jsonl")
    write_log(tmp_path / "signed.jsonl", checkpoint_key=KEY)
    assert (tmp_path / "plain.jsonl").read_bytes() == (tmp_path / "signed.jsonl").read_bytes()


@pytest.mark.parametrize("path", RECORDED, ids=lambda path: path.parent.relative_to(EVIDENCE).as_posix())
def test_recorded_unsigned_logs_verify_as_before_and_a_copy_can_be_signed(path, tmp_path, capsys):
    before = path.read_bytes()
    count, head = audit.scan(path)
    summary = json.loads((path.parent / "summary.json").read_text(encoding="utf-8"))
    if "head_sha256" in summary:
        assert (summary["records"], summary["head_sha256"]) == (count, head)
    assert audit.main(["verify", str(path)]) == 0
    assert capsys.readouterr().out == f"OK: {path}: {count} records, chain intact, head sha256 {head}\n"
    copy = tmp_path / "audit.jsonl"  # signing leaves a lock file: never beside the recorded evidence
    copy.write_bytes(before)
    audit.write_checkpoint(copy, KEY)
    assert audit.verify_checkpoint(path, KEY, audit.default_checkpoint_path(copy)) == (count, head)
    assert path.read_bytes() == before
    assert not audit.default_checkpoint_path(path).exists() and not audit.lock_path(path).exists()


def test_there_are_recorded_logs_to_check():
    assert len(RECORDED) == 7


# ---- command line ----


@pytest.fixture
def key_file(tmp_path) -> Path:
    path = tmp_path / "checkpoint.key"
    path.write_bytes(KEY + b"\n")
    return path


def test_writer_rejects_checkpoint_at_new_log_path(tmp_path):
    path = tmp_path / "audit.jsonl"
    with pytest.raises(ValueError):
        audit.AuditLog(path, checkpoint_key=KEY, checkpoint_path=path)
    assert not path.exists()


@pytest.mark.parametrize("late_alias", [False, True])
def test_signing_refuses_hard_link_to_log(tmp_path, late_alias):
    path = tmp_path / "audit.jsonl"
    alias = tmp_path / "alias"
    if late_alias:
        log = audit.AuditLog(path, checkpoint_key=KEY, checkpoint_path=alias)
        path.touch()
    else:
        write_log(path)
    before = path.read_bytes()
    try:
        os.link(path, alias)
    except (OSError, NotImplementedError):
        pytest.skip("hard links unavailable")
    with pytest.raises(ValueError):
        if late_alias:
            log.append({"event": "observation"})
        else:
            audit.write_checkpoint(path, KEY, alias)
    assert alias.samefile(path)
    assert path.read_bytes() == before


def test_signing_preserves_log_at_checkpoint_path(tmp_path):
    path = tmp_path / "audit.jsonl"
    write_log(path)
    before = path.read_bytes()
    with pytest.raises(ValueError):
        audit.write_checkpoint(path, KEY, path)
    assert path.read_bytes() == before


@pytest.mark.parametrize("collision", ["log", "key", "default_key"])
def test_cli_checkpoint_preserves_inputs(tmp_path, key_file, collision):
    path = tmp_path / "audit.jsonl"
    write_log(path)
    if collision == "default_key":
        key_file = audit.default_checkpoint_path(path)
        key_file.write_bytes(KEY)
    args = ["checkpoint", path, "--key-file", key_file]
    if collision != "default_key":
        args.extend(["--checkpoint", path if collision == "log" else key_file])
    before = path.read_bytes(), key_file.read_bytes()
    result = audit.main(args)
    assert (path.read_bytes(), key_file.read_bytes()) == before
    assert result == 1


def test_cli_checkpoint_then_verify(tmp_path, key_file, capsys):
    path = tmp_path / "audit.jsonl"
    write_log(path)
    count, head = audit.scan(path)
    assert audit.main(["checkpoint", str(path), "--key-file", str(key_file)]) == 0
    sidecar = audit.default_checkpoint_path(path)
    assert capsys.readouterr().out == f"OK: {path}: {count} records, head {head} (checkpoint written to {sidecar})\n"
    assert audit.main(["verify", str(path), "--key-file", str(key_file)]) == 0
    assert capsys.readouterr().out == f"OK: {path}: {count} records, head {head} (checkpoint verified)\n"
    assert audit.main(["verify", str(path)]) == 0  # the plain form is unchanged
    assert capsys.readouterr().out == f"OK: {path}: {count} records, chain intact, head sha256 {head}\n"
    assert audit.verify_checkpoint(path, KEY) == (count, head)  # the file key is the key without its final newline


def test_cli_reports_truncation_only_when_a_key_is_given(signed, key_file, capsys):
    drop_last_record(signed)
    assert audit.main(["verify", str(signed)]) == 0
    capsys.readouterr()
    assert audit.main(["verify", str(signed), "--key-file", str(key_file)]) == 1
    output = capsys.readouterr()
    assert output.out == ""
    assert output.err == f"FAILED: {signed}: audit log truncated: checkpoint expects 3 records, log has 2\n"


@pytest.mark.parametrize("ending", [b"", b"\n", b"\r\n", b"\n\n"])
def test_cli_key_file_ignores_only_trailing_line_endings(signed, tmp_path, ending, capsys):
    key_file = tmp_path / "k"
    key_file.write_bytes(KEY + ending)
    assert audit.main(["verify", str(signed), "--key-file", str(key_file)]) == 0
    key_file.write_bytes(b" " + KEY + ending)  # other whitespace is part of the key
    assert audit.main(["verify", str(signed), "--key-file", str(key_file)]) == 1
    assert "HMAC does not match" in capsys.readouterr().err


def test_cli_key_file_may_hold_raw_bytes(tmp_path, capsys):
    path, key_file = tmp_path / "audit.jsonl", tmp_path / "k"
    raw = bytes(range(128, 160))  # not valid UTF-8
    key_file.write_bytes(raw)
    write_log(path)
    assert audit.main(["checkpoint", str(path), "--key-file", str(key_file)]) == 0
    assert audit.verify_checkpoint(path, raw) == audit.scan(path)


def test_cli_key_from_the_environment_matches_the_same_key_from_a_file(tmp_path, key_file, capsys, monkeypatch):
    path, sidecar = tmp_path / "audit.jsonl", tmp_path / "other.json"
    write_log(path)
    monkeypatch.setenv("GUARD_TEST_KEY", KEY.decode())
    assert audit.main(["checkpoint", str(path), "--key-env", "GUARD_TEST_KEY", "--checkpoint", str(sidecar)]) == 0
    assert sidecar.exists() and not audit.default_checkpoint_path(path).exists()
    assert audit.main(["verify", str(path), "--key-file", str(key_file), "--checkpoint", str(sidecar)]) == 0
    assert audit.main(["verify", str(path), "--key-env", "GUARD_TEST_KEY", "--checkpoint", str(sidecar)]) == 0
    output = capsys.readouterr()
    assert KEY.decode() not in output.out + output.err
    assert audit.main(["verify", str(path), "--key-env", "GUARD_TEST_KEY"]) == 1  # no checkpoint at the default path
    assert "does not exist" in capsys.readouterr().err


def test_cli_key_failures_exit_1_and_write_nothing(tmp_path, capsys, monkeypatch):
    path = tmp_path / "audit.jsonl"
    write_log(path)
    monkeypatch.delenv("GUARD_TEST_KEY", raising=False)
    assert audit.main(["checkpoint", str(path), "--key-env", "GUARD_TEST_KEY"]) == 1
    assert "GUARD_TEST_KEY is not set or is empty" in capsys.readouterr().err
    monkeypatch.setenv("GUARD_TEST_KEY", "")
    assert audit.main(["checkpoint", str(path), "--key-env", "GUARD_TEST_KEY"]) == 1
    empty = tmp_path / "empty.key"
    empty.write_bytes(b"\r\n")
    assert audit.main(["checkpoint", str(path), "--key-file", str(empty)]) == 1
    assert "checkpoint key must not be empty" in capsys.readouterr().err
    assert audit.main(["checkpoint", str(path), "--key-file", str(tmp_path / "missing.key")]) == 1
    assert audit.main(["checkpoint", str(tmp_path / "missing.jsonl"), "--key-file", str(empty)]) == 1
    assert [item.name for item in tmp_path.iterdir() if "checkpoint.json" in item.name] == []


def test_cli_refuses_to_sign_a_broken_chain(signed, key_file, capsys):
    lines = signed.read_bytes().splitlines(keepends=True)
    signed.write_bytes(b"".join(reversed(lines)))
    before = audit.default_checkpoint_path(signed).read_bytes()
    assert audit.main(["checkpoint", str(signed), "--key-file", str(key_file)]) == 1
    assert "audit chain is broken" in capsys.readouterr().err
    assert audit.default_checkpoint_path(signed).read_bytes() == before


@pytest.mark.parametrize("arguments", [
    [],
    ["verify"],
    ["check", "audit.jsonl"],
    ["checkpoint", "audit.jsonl"],  # signing needs a key source
    ["verify", "audit.jsonl", "extra"],
    ["verify", "audit.jsonl", "--key-file", "a", "--key-env", "B"],  # one key source only
    ["verify", "audit.jsonl", "--checkpoint", "c.json"],  # a checkpoint cannot be checked without a key
    ["verify", "audit.jsonl", "--key", "secret"],  # the key is never a command line value
    ["checkpoint", "audit.jsonl", "--key", "secret"],
])
def test_cli_usage_errors_exit_2(arguments, capsys):
    assert audit.main(arguments) == 2
    assert "usage: python -m sitl_mcp_guard.audit" in capsys.readouterr().err


def test_cli_runs_as_a_module(signed, key_file):
    import subprocess

    command = [sys.executable, "-m", "sitl_mcp_guard.audit", "verify", str(signed), "--key-file", str(key_file)]
    done = subprocess.run(command, capture_output=True, text=True)
    assert done.returncode == 0 and done.stdout.rstrip().endswith("(checkpoint verified)")


# ---- server ----


def test_the_server_signs_its_audit_log_when_given_a_key(tmp_path):
    path = tmp_path / "audit.jsonl"
    built = server.build_server(FakeVehicle(), None, path, checkpoint_key=KEY)

    async def go():
        async with Client(built) as client:
            await client.call_tool("propose_takeoff", {"alt_m": 10})
            await client.call_tool("propose_goto_ned", {"north_m": 200, "east_m": 0, "alt_m": 10})

    asyncio.run(go())
    assert audit.verify_checkpoint(path, KEY) == audit.scan(path) and audit.verify(path) == 3
    built.audit_log.close()  # the first server has stopped
    drop_last_record(path)
    with pytest.raises(ValueError, match="audit log truncated"):
        server.build_server(FakeVehicle(), None, path, checkpoint_key=KEY)  # the next start refuses the cut log


def test_server_refuses_key_collision_before_backend_start(tmp_path, key_file, monkeypatch):
    before = key_file.read_bytes()
    monkeypatch.setattr(sys, "argv", ["sitl-mcp-guard", "--audit", str(tmp_path / "log"),
                                     "--checkpoint-key-file", str(key_file), "--checkpoint-path", str(key_file)])
    monkeypatch.setattr(server, "build_server", lambda *args: pytest.fail("unexpected server startup"))
    with pytest.raises(ValueError, match="conflicts with an input file"):
        server.main()
    assert key_file.read_bytes() == before


def test_the_server_command_line_passes_the_key_and_the_checkpoint_path(tmp_path, key_file, monkeypatch):
    seen = []

    class Stop(Exception):
        pass

    def build(vehicle, policy, log):
        seen.append((log.path, log._checkpoint_key, log.checkpoint_path))
        log.close()
        raise Stop

    monkeypatch.setattr(server, "build_server", build)
    base = ["sitl-mcp-guard", "--audit", str(tmp_path / "a.jsonl")]
    for extra in ([], ["--checkpoint-key-file", str(key_file)],
                  ["--checkpoint-key-env", "GUARD_TEST_KEY", "--checkpoint-path", str(tmp_path / "c.json")]):
        monkeypatch.setenv("GUARD_TEST_KEY", "from the environment")
        monkeypatch.setattr(sys, "argv", base + extra)
        with pytest.raises(Stop):
            server.main()
    assert seen == [
        (tmp_path / "a.jsonl", None, None),
        (tmp_path / "a.jsonl", KEY, tmp_path / "a.jsonl.checkpoint.json"),
        (tmp_path / "a.jsonl", b"from the environment", tmp_path / "c.json"),
    ]
    monkeypatch.setattr(sys, "argv", base + ["--checkpoint-path", str(tmp_path / "c.json")])
    with pytest.raises(SystemExit) as stop:
        server.main()
    assert stop.value.code == 2
