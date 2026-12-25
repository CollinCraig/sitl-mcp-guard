"""Regression tests for the failure paths found by the December 2026 audits. The first four:

1. An audit write that fails while the vehicle is flying must stop the flight, not strand it in GUIDED.
2. An integer too large to print must not lose a request or an audit record.
3. Two writers must not fork the hash chain of one audit log.
4. An abort must still get the vehicle out of GUIDED when the autopilot refuses RTL.
"""

from __future__ import annotations

import asyncio
import importlib.metadata
import json
import os
import queue
import re
import signal
import subprocess
import sys
import threading
import time
import tracemalloc
from pathlib import Path

import pytest

from sitl_mcp_guard import audit, server
from sitl_mcp_guard.adapters import FALLBACK_MODES
from sitl_mcp_guard.adapters.fake_vehicle import FakeVehicle
from sitl_mcp_guard.guard import AuditWriteError, Guard
from sitl_mcp_guard.safety_gate import SafetyPolicy

SRC = Path(__file__).resolve().parents[1] / "src"
TAKEOFF = {"type": "takeoff", "alt_m": 10.0}
GRID = {
    "type": "inspection_grid",
    "speed_mps": 2.0,
    "waypoints": [{"north_m": 10.0, "east_m": 0.0, "alt_m": 10.0}, {"north_m": 10.0, "east_m": 10.0, "alt_m": 10.0},
                  {"north_m": 0.0, "east_m": 10.0, "alt_m": 10.0}],
}
GOTO = {"type": "goto_ned", "north_m": 10.0, "east_m": 0.0, "alt_m": 10.0, "speed_mps": 2.0}
LEG_1, LEG_2 = ("goto_ned", 10.0, 0.0, 10.0, 2.0), ("goto_ned", 10.0, 10.0, 10.0, 2.0)


class Bench:
    """A guard on a fake vehicle that is already hovering at 10 m, with a real audit log."""

    def __init__(self, tmp_path, **log_options):
        self.path = tmp_path / "audit.jsonl"
        self.vehicle = FakeVehicle()
        self.log = audit.AuditLog(self.path, **log_options)
        self.guard = Guard(self.vehicle, SafetyPolicy(), self.log)
        assert self.guard.propose("propose_takeoff", TAKEOFF)["outcome"] == "completed"
        self.vehicle.calls.clear()

    def records(self) -> list[dict]:
        return audit.read(self.path)

    def fail_appends(self, monkeypatch, from_seq: int = 0, once_at: int | None = None) -> None:
        """Appends fail like a full disk: from record from_seq on, or one time only at record once_at."""
        real, failed = audit.AuditLog.append, []

        def append(log, record):
            if once_at is None and log._count >= from_seq or log._count == once_at and not failed:
                failed.append(record)
                raise OSError(28, "No space left on device")
            real(log, record)

        monkeypatch.setattr(audit.AuditLog, "append", append)


@pytest.fixture
def bench(tmp_path) -> Bench:
    return Bench(tmp_path)


# ---- 1. an audit write failure stops the flight ----


def test_an_audit_failure_in_the_middle_of_a_grid_sends_the_vehicle_home(bench, monkeypatch):
    # The audit's own case. Records 0 and 1 are the takeoff. The grid writes its proposal (2) and
    # two legs (3, 4). The record for the third leg is the sixth, and the log is full by then.
    bench.fail_appends(monkeypatch, from_seq=5)
    with pytest.raises(AuditWriteError) as raised:
        bench.guard.propose("propose_inspection_grid", GRID)
    message = str(raised.value)
    assert message == "aborted, RTL commanded (audit write failed: OSError: [Errno 28] No space left on device)"
    assert isinstance(raised.value.__cause__, OSError)
    # Two legs were flown, the third was never sent, and the vehicle is on its way home.
    assert bench.vehicle.calls == [LEG_1, LEG_2, ("rtl",)]
    assert (bench.vehicle.armed, bench.vehicle.mode) == (True, "RTL")
    # The log could not take the abort either. It ends on the last leg it did record, and still verifies.
    assert [(r["event"], r.get("verdict")) for r in bench.records()[2:]] == [
        ("proposal", "ALLOW"), ("leg", "ALLOW"), ("leg", "ALLOW"),
    ]
    assert audit.verify(bench.path) == 5


def test_a_single_failed_leg_record_still_gets_an_outcome_record_when_the_log_recovers(bench, monkeypatch):
    bench.fail_appends(monkeypatch, once_at=4)  # the record of the second leg, one time
    with pytest.raises(AuditWriteError, match="aborted, RTL commanded"):
        bench.guard.propose("propose_inspection_grid", GRID)
    assert bench.vehicle.calls == [LEG_1, ("rtl",)]  # the second leg was never sent: its record comes first
    outcome = bench.records()[-1]
    assert (outcome["event"], outcome["abort_rule"], outcome["legs_flown"]) == ("outcome", "audit_failure", 1)
    assert outcome["status"].startswith("aborted, RTL commanded (audit write failed: OSError")
    assert outcome["abort_trigger_telemetry"]["mode"] == "GUIDED"  # the state the failed record was about
    assert outcome["telemetry"]["mode"] == "RTL"  # and the state after the stop
    assert audit.verify(bench.path) == 5  # takeoff (2), proposal, first leg, outcome: the lost leg record is the gap


def test_a_failed_checkpoint_write_in_the_middle_of_a_grid_stops_the_flight(tmp_path, monkeypatch):
    bench = Bench(tmp_path, checkpoint_key=b"key")
    real_replace, calls = os.replace, []

    def replace(source, target):
        calls.append(target)
        if len(calls) == 3:  # proposal, first leg, then the second leg: its checkpoint cannot be replaced
            raise PermissionError("checkpoint is locked")
        real_replace(source, target)

    monkeypatch.setattr(audit.os, "replace", replace)
    with pytest.raises(AuditWriteError, match="aborted, RTL commanded .audit write failed: PermissionError"):
        bench.guard.propose("propose_inspection_grid", GRID)
    assert bench.vehicle.calls == [LEG_1, ("rtl",)]
    # The leg record reached the log before its checkpoint failed. The outcome written after the
    # stop signed both, so the log and its checkpoint agree again.
    assert [r["event"] for r in bench.records()[2:]] == ["proposal", "leg", "leg", "outcome"]
    assert bench.records()[-1]["abort_rule"] == "audit_failure"
    assert audit.verify_checkpoint(bench.path, b"key")[0] == 6


def test_an_outcome_that_cannot_be_recorded_after_a_completed_move_sends_the_vehicle_home(bench, monkeypatch):
    bench.fail_appends(monkeypatch, from_seq=3)  # the goto's proposal is record 2, its outcome would be 3
    with pytest.raises(AuditWriteError, match="aborted, RTL commanded"):
        bench.guard.propose("propose_goto_ned", GOTO)
    assert bench.vehicle.calls == [LEG_1, ("rtl",)]


@pytest.mark.parametrize("cmd", [GOTO, GRID, {"type": "goto_ned", "north_m": 900.0, "east_m": 0.0, "alt_m": 10.0}])
def test_a_proposal_that_cannot_be_recorded_executes_nothing_and_sends_an_airborne_vehicle_home(bench, monkeypatch, cmd):
    bench.fail_appends(monkeypatch)
    with pytest.raises(AuditWriteError, match="aborted, RTL commanded"):
        bench.guard.propose("propose", cmd)
    assert bench.vehicle.calls == [("rtl",)]  # allowed or denied, the proposal itself never reached the vehicle


def test_a_rejected_call_that_cannot_be_recorded_sends_an_airborne_vehicle_home(bench, monkeypatch):
    bench.fail_appends(monkeypatch)
    with pytest.raises(AuditWriteError, match="aborted, RTL commanded"):
        bench.guard.reject("propose_takeoff", {"alt_m": "ten"}, "schema")
    assert bench.vehicle.calls == [("rtl",)]


def test_trigger_rtl_still_sends_rtl_when_the_audit_log_is_dead(bench, monkeypatch):
    bench.fail_appends(monkeypatch)
    with pytest.raises(AuditWriteError, match="aborted, RTL commanded"):
        bench.guard.propose("trigger_rtl", {"type": "rtl"})
    assert bench.vehicle.calls == [("rtl",)] and bench.vehicle.mode == "RTL"


def test_an_audit_failure_on_the_ground_commands_nothing(tmp_path, monkeypatch):
    vehicle = FakeVehicle()
    guard = Guard(vehicle, SafetyPolicy(), audit.AuditLog(tmp_path / "audit.jsonl"))
    monkeypatch.setattr(audit.AuditLog, "append", lambda log, record: (_ for _ in ()).throw(OSError("read-only")))
    with pytest.raises(AuditWriteError, match="aborted, no RTL sent: vehicle is disarmed"):
        guard.propose("propose_takeoff", TAKEOFF)
    assert vehicle.calls == [] and vehicle.armed is False


@pytest.mark.parametrize("mode", ["LAND", "RTL", "LOITER", "STABILIZE"])
def test_an_audit_failure_does_not_override_a_failsafe_or_a_pilot(bench, monkeypatch, mode):
    bench.vehicle.inject_mode_change(mode)
    bench.fail_appends(monkeypatch)
    with pytest.raises(AuditWriteError, match=f"aborted, no RTL sent: vehicle is already in {mode} mode"):
        bench.guard.propose("propose_goto_ned", GOTO)
    assert bench.vehicle.calls == [] and bench.vehicle.mode == mode


def test_an_audit_failure_with_unknown_vehicle_state_sends_rtl(bench, monkeypatch):
    bench.vehicle.inject_telemetry_loss()
    bench.fail_appends(monkeypatch)
    with pytest.raises(AuditWriteError, match="aborted, RTL commanded"):
        bench.guard.propose("propose_goto_ned", GOTO)
    assert bench.vehicle.calls == [("rtl",)]


def test_an_abort_outcome_that_cannot_be_recorded_does_not_command_the_vehicle_twice(bench, monkeypatch):
    bench.vehicle.inject_ekf_failure(at_clock_s=bench.vehicle.clock_s + 1.0)  # the check before leg 2 denies
    bench.fail_appends(monkeypatch, from_seq=5)  # proposal 2, leg 3, denied leg 4, then the abort outcome
    with pytest.raises(AuditWriteError) as raised:
        bench.guard.propose("propose_inspection_grid", GRID)
    assert "outcome not recorded: aborted, RTL commanded (before waypoint 1: ekf_unhealthy" in str(raised.value)
    assert bench.vehicle.calls == [LEG_1, ("rtl",)]  # one RTL from the abort, none from the audit failure


def test_an_audit_failure_falls_back_to_land_when_rtl_is_refused(bench, monkeypatch):
    bench.vehicle.inject_mode_refusal("RTL")
    bench.fail_appends(monkeypatch, from_seq=4)  # the grid's proposal (2) and first leg (3) are recorded
    with pytest.raises(AuditWriteError, match="aborted, RTL command FAILED, LAND commanded .audit write failed"):
        bench.guard.propose("propose_inspection_grid", GRID)
    assert bench.vehicle.calls == [LEG_1, ("rtl",), ("fallback_mode", "LAND")]
    assert bench.vehicle.mode == "LAND"


def test_the_fail_safe_text_reaches_the_mcp_client(tmp_path, monkeypatch):
    import asyncio

    from mcp import Client

    vehicle = FakeVehicle()
    built = server.build_server(vehicle, None, tmp_path / "audit.jsonl")

    def call(tool, **arguments):
        async def go():
            async with Client(built) as client:
                return await client.call_tool(tool, arguments)

        return asyncio.run(go())

    assert not call("propose_takeoff", alt_m=10).is_error
    monkeypatch.setattr(audit.AuditLog, "append", lambda log, record: (_ for _ in ()).throw(OSError("disk full")))
    result = call("propose_goto_ned", north_m=10, east_m=0, alt_m=10)
    assert result.is_error
    assert result.content[0].text.endswith("aborted, RTL commanded (audit write failed: OSError: disk full)")
    assert vehicle.calls == [("takeoff", 10.0), ("rtl",)]


# ---- 2. integers too large to print ----

HUGE = 7 * 10**5000  # 5001 digits: int("7" * 5000) itself would hit the limit this section is about


def test_an_oversized_integer_is_recorded_as_a_short_description(tmp_path):
    path = tmp_path / "audit.jsonl"
    log = audit.AuditLog(path)
    log.append({"event": "note", "value": HUGE, "nested": [{"deep": -HUGE}], "flag": True, "small": 12})
    log.append({"event": "note", "value": HUGE + 1})
    first, second = audit.read(path)
    assert first["value"].startswith(f"<integer of {HUGE.bit_length()} bits, too large to record: sha256 of hex form ")
    assert len(first["value"]) < 150
    assert first["nested"][0]["deep"].startswith("<integer of ") and first["nested"][0]["deep"] != first["value"]
    assert (first["flag"], first["small"]) == (True, 12)
    assert second["value"] != first["value"]  # another integer gives another description
    assert audit.verify(path) == 2


def test_the_largest_integer_still_recorded_as_a_number_prints_under_the_lowest_interpreter_limit(tmp_path):
    path = tmp_path / "audit.jsonl"
    edge = 2 ** audit.MAX_INT_BITS - 1
    before = sys.get_int_max_str_digits()
    sys.set_int_max_str_digits(sys.int_info.str_digits_check_threshold)  # 640: no setting is lower
    try:
        log = audit.AuditLog(path)
        log.append({"event": "note", "edge": edge, "past": edge + 1, "negative": -edge - 1})
        record = audit.read(path)[0]
    finally:
        sys.set_int_max_str_digits(before)
    assert record["edge"] == edge
    assert record["past"].startswith(f"<integer of {audit.MAX_INT_BITS + 1} bits")
    assert record["negative"].startswith(f"<integer of {audit.MAX_INT_BITS + 1} bits")


def test_a_proposal_with_an_oversized_integer_is_denied_and_audited_not_raised(bench):
    answer = bench.guard.propose("propose_goto_ned", {**GOTO, "north_m": HUGE})
    assert (answer["verdict"], answer["rule"]) == ("DENY", "gate_error")
    assert bench.vehicle.calls == []
    record = bench.records()[-1]
    assert record["verdict"] == "DENY" and record["proposal"]["north_m"].startswith("<integer of ")
    assert audit.verify(bench.path) == 3


def test_an_oversized_integer_in_a_key_the_gate_ignores_does_not_break_the_audit_of_an_allowed_grid(bench):
    cmd = {**GRID, "waypoints": [{**point, "note": HUGE} for point in GRID["waypoints"]]}
    answer = bench.guard.propose("propose_inspection_grid", cmd)
    assert (answer["verdict"], answer["outcome"], answer["legs_flown"]) == ("ALLOW", "completed", 3)
    proposal = bench.records()[2]
    assert proposal["proposal"]["waypoints"][0]["note"].startswith("<integer of ")
    assert "note" not in proposal["sanitized_cmd"]["waypoints"][0]  # the vehicle never saw the extra key
    assert audit.verify(bench.path) == 7


def message(arguments: str, request_id: str = "5") -> str:
    return ('{"jsonrpc":"2.0","id":%s,"method":"tools/call","params":{"name":"propose_takeoff","arguments":%s}}'
            % (request_id, arguments))


@pytest.mark.parametrize("line", [
    message('{"alt_m":10}'),
    message('{"alt_m":-12.5e-3}'),
    message('{"alt_m":%s}' % ("9" * server.MAX_INT_DIGITS)),  # exactly at the limit
    message('{"alt_m":0.%s}' % ("1" * 5000)),  # many digits, but after the decimal point
    message('{"alt_m":1e%s}' % ("9" * 5000)),  # many digits, but in the exponent
    message('{"note":"%s"}' % ("1" * 5000)),  # digits inside a string are text
    message('{"note":"a \\" quote, a \\\\ backslash and %s"}' % ("1" * 5000)),
    "not json at all",
    "",
])
def test_ordinary_lines_pass_the_integer_bound_unchanged(line):
    assert server.bound_json_integers(line) == line


@pytest.mark.parametrize("number", [
    "9" * (server.MAX_INT_DIGITS + 1), "1" * 4301, "-" + "1" * 5000, "1" * 5000 + ".5", "-" + "1" * 5000 + "e3",
    "1" * 5000 + ".25E-7",
])
def test_a_number_with_too_many_integer_digits_becomes_a_string_and_the_line_still_parses(number):
    digits = len(number.lstrip("-").split(".")[0].split("e")[0])
    line = server.bound_json_integers(message('{"alt_m":%s,"speed_mps":2.5,"note":"%s"}' % (number, number)))
    parsed = json.loads(line)
    arguments = parsed["params"]["arguments"]
    assert arguments["alt_m"] == f"<number with {digits} integer digits: too large to read>"
    assert arguments["speed_mps"] == 2.5 and arguments["note"] == number  # the rest is untouched
    assert parsed["id"] == 5


def test_the_integer_bound_is_linear_on_hostile_lines():
    hostile = [
        '"' + '\\"' * 200_000,  # a string that never ends
        '"' * 200_000,
        '"' + "a" * 200_000 + "\\",  # ends in the middle of an escape
        "1" * 200_000 + ".",
        "-" * 200_000,
        ("1" * 700 + ".5,") * 500,
    ]
    started = time.perf_counter()
    for line in hostile:
        server.bound_json_integers(line)
    assert time.perf_counter() - started < 5.0  # a quadratic scan of these would take minutes


@pytest.mark.parametrize("text", ["a" * 200_000, "\\n" * 100_000], ids=["plain", "escapes"])
def test_the_integer_bound_does_not_multiply_the_memory_of_a_long_string(text):
    line = message('{"note":"%s","alt_m":%s}' % (text, "1" * 700))
    tracemalloc.start()
    try:
        bounded = server.bound_json_integers(line)
        peak = tracemalloc.get_traced_memory()[1]
    finally:
        tracemalloc.stop()
    assert bounded == line.replace("1" * 700, '"<number with 700 integer digits: too large to read>"')
    assert peak < 10 * len(line)  # it was more than 60 times the line


def _mcp_version() -> tuple[int, ...]:
    raw = importlib.metadata.version("mcp")
    parts = [int(m) for m in re.findall(r"\d+", raw)[:3]]
    return tuple(parts)


class StdioServer:
    """The real server process on --backend fake, driven with raw JSON-RPC lines over its pipes.

    With a script, that Python code runs instead and gets the audit path as its argument.
    """

    def __init__(self, audit_path, cwd, script=None):
        command = [sys.executable, "-m", "sitl_mcp_guard.server", "--backend", "fake", "--audit", str(audit_path)]
        if script is not None:
            command = [sys.executable, "-c", script, str(audit_path)]
        env = {**os.environ, "PYTHONPATH": str(SRC)}
        self.process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        stderr=subprocess.PIPE, cwd=cwd, env=env)
        self._lines: queue.Queue[bytes] = queue.Queue()
        self._errors: list[bytes] = []
        self._readers = [threading.Thread(target=pump, daemon=True) for pump in (self._pump_stdout, self._pump_stderr)]
        for reader in self._readers:
            reader.start()

    def _pump_stdout(self) -> None:
        try:
            for line in iter(self.process.stdout.readline, b""):
                self._lines.put(line)
        except ValueError:
            pass
        finally:
            self._lines.put(b"")

    def _pump_stderr(self) -> None:
        """The SDK logs every refused call. Left unread, a full pipe (4 KB on Windows) would stop the server."""
        try:
            for line in iter(self.process.stderr.readline, b""):
                self._errors.append(line)
        except ValueError:
            pass

    def errors(self) -> str:
        """Everything the server wrote to stderr. For after it has closed its output."""
        self._readers[1].join(5)
        return b"".join(self._errors).decode("utf-8", "replace")

    def send(self, line: str) -> None:
        self.process.stdin.write(line.encode("utf-8") + b"\n")
        self.process.stdin.flush()

    def reply(self, timeout: float = 20.0) -> dict:
        try:
            line = self._lines.get(timeout=timeout)
        except queue.Empty:
            self.kill()
            raise AssertionError(f"the server did not reply within {timeout:.1f}s")
        assert line, f"the server closed its output: {self.errors()[-2000:]}"
        return json.loads(line)

    def initialize(self) -> None:
        self.send(json.dumps({"jsonrpc": "2.0", "id": 0, "method": "initialize", "params": {
            "protocolVersion": "2025-06-18", "capabilities": {}, "clientInfo": {"name": "test", "version": "0"}}}))
        assert self.reply()["id"] == 0
        self.send('{"jsonrpc":"2.0","method":"notifications/initialized"}')

    def call(self, request_id, tool: str, arguments: str) -> dict:
        self.send('{"jsonrpc":"2.0","id":%s,"method":"tools/call","params":{"name":"%s","arguments":%s}}'
                  % (request_id, tool, arguments))
        return self.reply()

    def stop(self) -> int:
        if self.process.poll() is None:
            self.process.stdin.close()
        try:
            return self.process.wait(timeout=20)
        finally:
            for reader in self._readers if self.process.poll() is not None else ():
                reader.join(5)
            for pipe in (self.process.stdout, self.process.stderr):
                pipe.close()

    def kill(self) -> None:
        self.process.kill()
        self.process.wait(timeout=20)
        for pipe in (self.process.stdin, self.process.stdout, self.process.stderr):
            pipe.close()


@pytest.fixture
def stdio(tmp_path):
    servers = []

    def start(audit_path=None, script=None) -> StdioServer:
        servers.append(StdioServer(audit_path or tmp_path / "audit.jsonl", tmp_path, script))
        return servers[-1]

    yield start
    for running in servers:
        if running.process.poll() is None:
            running.kill()


def test_a_call_with_an_oversized_integer_is_answered_and_audited_over_stdio(stdio, tmp_path):
    running = stdio()
    running.initialize()
    # 4300 digits is the last length the SDK's parser accepts, 4301 the first it drops.
    for request_id, digits in ((1, 4300), (2, 4301), (3, 5000)):
        answer = running.call(request_id, "propose_takeoff", '{"alt_m":%s}' % ("1" * digits))
        assert answer["id"] == request_id
        assert answer["result"]["isError"] is True and "alt_m" in answer["result"]["content"][0]["text"]
    answer = running.call(4, "propose_takeoff", '{"alt_m":-%s.5}' % ("1" * 5000))
    assert answer["id"] == 4 and answer["result"]["isError"] is True
    # An oversized request id cannot be echoed as a number. The call is still answered.
    answer = running.call("9" * 5000, "get_telemetry", "{}")
    assert answer["id"] == "<number with 5000 integer digits: too large to read>" and "result" in answer
    # The server is still healthy afterwards.
    answer = running.call(6, "propose_takeoff", '{"alt_m":10}')
    assert json.loads(answer["result"]["content"][0]["text"])["outcome"] == "completed"
    # Inside a waypoint the schema lets the value through, and the gate denies it.
    grid = '{"waypoints":[{"north_m":%s,"east_m":0,"alt_m":10}]}' % ("1" * 5000)
    answer = json.loads(running.call(7, "propose_inspection_grid", grid)["result"]["content"][0]["text"])
    assert (answer["verdict"], answer["rule"]) == ("DENY", "non_finite")
    assert running.stop() == 0

    path = tmp_path / "audit.jsonl"
    records = audit.read(path)
    assert [(r["event"], r.get("verdict"), r.get("rule")) for r in records] == [
        ("proposal", "DENY", "rejected_before_gate"), ("proposal", "DENY", "rejected_before_gate"),
        ("proposal", "DENY", "rejected_before_gate"), ("proposal", "DENY", "rejected_before_gate"),
        ("proposal", "ALLOW", "ok"), ("outcome", None, None), ("proposal", "DENY", "non_finite"),
        ("outcome", None, None),  # the client left with the vehicle in the air
    ]
    assert records[-1]["abort_rule"] == "client_gone"
    assert records[2]["proposal"] == {"alt_m": "<number with 5000 integer digits: too large to read>"}
    assert audit.verify(path) == 8


# ---- 3. one writer per audit log ----


def test_a_second_writer_on_the_same_log_is_refused_until_the_first_closes(tmp_path):
    path = tmp_path / "audit.jsonl"
    first = audit.AuditLog(path)
    first.append({"event": "note", "writer": "first"})
    with pytest.raises(audit.AuditConflictError, match="already open for writing"):
        audit.AuditLog(path)
    with pytest.raises(audit.AuditConflictError):
        audit.AuditLog(str(path), checkpoint_key=b"key")
    assert audit.verify(path) == 1  # readers are not locked out
    first.append({"event": "note", "writer": "first"})  # and the holder keeps writing

    first.close()
    first.close()  # closing twice is harmless
    with pytest.raises(ValueError, match="is closed"):
        first.append({"event": "note"})
    with audit.AuditLog(path) as second:
        second.append({"event": "note", "writer": "second"})
    with pytest.raises(ValueError, match="is closed"):
        second.append({"event": "note"})
    assert [r["seq"] for r in audit.read(path)] == [0, 1, 2] and audit.verify(path) == 3


def test_the_two_writer_fork_from_the_audit_can_no_longer_happen(tmp_path):
    # Before the lock: two AuditLog objects on one path each wrote a record 0, and verify() then
    # failed with "audit chain is broken at line 2" for good.
    path = tmp_path / "audit.jsonl"
    one = audit.AuditLog(path)
    with pytest.raises(audit.AuditConflictError):
        audit.AuditLog(path)
    for number in range(3):
        one.append({"event": "note", "number": number})
    assert audit.verify(path) == 3


def test_a_log_that_is_refused_at_opening_does_not_stay_locked(tmp_path):
    path = tmp_path / "audit.jsonl"
    path.write_bytes(b"not json\n")
    with pytest.raises(ValueError, match="line 1 is not valid JSON"):
        audit.AuditLog(path)
    path.write_bytes(b"")
    audit.AuditLog(path).append({"event": "note"})  # the failed opening released the lock
    assert audit.verify(path) == 1


def test_a_writer_that_is_dropped_without_close_releases_its_lock(tmp_path):
    path = tmp_path / "audit.jsonl"
    audit.AuditLog(path).append({"event": "note"})
    audit.AuditLog(path).append({"event": "note"})
    assert audit.verify(path) == 2


HOLDER = """
import os, sys
from sitl_mcp_guard import audit
log = audit.AuditLog(sys.argv[1])
log.append({"event": "note", "writer": "other process"})
print(os.getpid(), flush=True)
sys.stdin.read()
"""


def open_when_the_lock_is_free(path, timeout_s: float = 20.0) -> audit.AuditLog:
    """Open the log, allowing the operating system a moment to release a dead process's lock."""
    deadline = time.monotonic() + timeout_s
    while True:
        try:
            return audit.AuditLog(path)
        except audit.AuditConflictError:
            if time.monotonic() >= deadline:
                raise
            time.sleep(0.05)


def test_a_symlink_to_the_log_takes_the_same_lock(tmp_path):
    path, alias = tmp_path / "audit.jsonl", tmp_path / "latest.jsonl"
    try:
        alias.symlink_to(path)
    except OSError:
        pytest.skip("symlinks unavailable")
    with audit.AuditLog(path) as log:
        log.append({"event": "note"})
        with pytest.raises(audit.AuditConflictError, match="already open for writing"):
            audit.AuditLog(alias)


def test_a_writer_in_another_process_is_refused_and_a_killed_holder_leaves_no_lock_behind(tmp_path):
    path = tmp_path / "audit.jsonl"
    holder = subprocess.Popen([sys.executable, "-c", HOLDER, str(path)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              env={**os.environ, "PYTHONPATH": str(SRC)})
    try:
        # The interpreter's own process id: under a virtual environment on Windows the process
        # started here is only a launcher, and killing the launcher would not kill the lock holder.
        holder_pid = int(holder.stdout.readline())
        with pytest.raises(audit.AuditConflictError, match="already open for writing"):
            audit.AuditLog(path)
        assert audit.verify(path) == 1  # a reader in this process still works while the other one holds the lock
        # No clean shutdown: the operating system has to release the lock.
        os.kill(holder_pid, getattr(signal, "SIGKILL", signal.SIGTERM))
    finally:
        holder.kill()
        holder.wait(timeout=20)
        holder.stdin.close()
        holder.stdout.close()
    assert audit.lock_path(path).exists()  # the file stays, the lock is gone
    log = open_when_the_lock_is_free(path)
    log.append({"event": "note", "writer": "this process"})
    assert audit.verify(path) == 2


def test_a_second_server_process_on_the_same_audit_log_exits_and_the_first_keeps_its_chain(stdio, tmp_path):
    path = tmp_path / "audit.jsonl"
    first = stdio(path)
    first.initialize()
    assert json.loads(first.call(1, "propose_takeoff", '{"alt_m":10}')["result"]["content"][0]["text"])["verdict"] == "ALLOW"

    second = stdio(path)
    assert second.process.wait(timeout=30) == 1
    stderr = second.errors()
    assert stderr.startswith("sitl-mcp-guard: audit log ") and "already open for writing" in stderr
    assert "Traceback" not in stderr
    assert second._lines.get(timeout=20) == b""  # it never spoke MCP

    answer = first.call(2, "propose_goto_ned", '{"north_m":10,"east_m":0,"alt_m":10}')
    assert json.loads(answer["result"]["content"][0]["text"])["outcome"] == "completed"
    assert first.stop() == 0
    # Record 4: the first client left with the vehicle in the air.
    assert [r["seq"] for r in audit.read(path)] == [0, 1, 2, 3, 4] and audit.verify(path) == 5

    third = stdio(path)  # after the first one stopped, the next server starts on the same log
    third.initialize()
    assert third.call(3, "get_telemetry", "{}")["id"] == 3
    assert third.stop() == 0


def test_a_writer_that_ignores_the_lock_is_noticed_before_the_chain_forks(bench):
    foreign = json.dumps({"event": "note", "seq": 2, "ts": "t", "prev_sha256": audit.scan(bench.path)[1]})
    with open(bench.path, "ab") as handle:
        handle.write(foreign.encode("utf-8") + b"\n")
    before = bench.path.read_bytes()
    with pytest.raises(audit.AuditConflictError, match="something else changed it. Nothing was appended"):
        bench.log.append({"event": "note"})
    assert bench.path.read_bytes() == before and audit.verify(bench.path) == 3  # the chain is still one chain
    # For the guard this is an audit failure like any other: the flight is stopped.
    with pytest.raises(AuditWriteError, match="aborted, RTL commanded .audit write failed: AuditConflictError"):
        bench.guard.propose("propose_goto_ned", GOTO)
    assert bench.vehicle.calls == [("rtl",)]


def test_a_write_that_fails_half_way_is_taken_back_and_the_log_stays_usable(tmp_path, monkeypatch):
    path = tmp_path / "audit.jsonl"
    log = audit.AuditLog(path)
    log.append({"event": "note", "number": 0})
    intact = path.read_bytes()
    real_fsync = os.fsync

    def fsync_fails(descriptor):
        raise OSError(28, "No space left on device")

    monkeypatch.setattr(audit.os, "fsync", fsync_fails)
    with pytest.raises(OSError, match="No space left"):
        log.append({"event": "note", "number": 1})
    assert path.read_bytes() == intact  # the unconfirmed line is gone, the confirmed record is untouched
    monkeypatch.setattr(audit.os, "fsync", real_fsync)
    log.append({"event": "note", "number": 2})
    assert [(r["seq"], r["number"]) for r in audit.read(path)] == [(0, 0), (1, 2)] and audit.verify(path) == 2


def test_a_short_write_is_an_error_and_is_taken_back(tmp_path, monkeypatch):
    path = tmp_path / "audit.jsonl"
    log = audit.AuditLog(path)
    log.append({"event": "note", "number": 0})
    intact = path.read_bytes()
    real_open = open

    class HalfWriter:
        """A file that takes only half of what it is given, like a disk that fills up mid-record."""

        def __init__(self, handle):
            self._handle = handle

        def __enter__(self):
            return self

        def __exit__(self, *exc_info):
            self._handle.close()

        def __getattr__(self, name):
            return getattr(self._handle, name)

        def write(self, data):
            return self._handle.write(data[: len(data) // 2])

    monkeypatch.setattr(audit, "open", lambda *args, **kwargs: HalfWriter(real_open(*args, **kwargs)), raising=False)
    with pytest.raises(OSError, match="short write"):
        log.append({"event": "note", "number": 1})
    assert path.read_bytes() == intact
    monkeypatch.undo()
    log.append({"event": "note", "number": 2})
    assert audit.verify(path) == 2


# ---- 4. the abort has a bounded fallback when RTL is refused ----


def fail_ekf_before_leg_2(bench) -> None:
    bench.vehicle.inject_ekf_failure(at_clock_s=bench.vehicle.clock_s + 1.0)


@pytest.mark.parametrize("refused,expected", [
    (("RTL",), "LAND"),
    (("RTL", "LAND"), "BRAKE"),
    (("RTL", "LAND", "BRAKE"), "LOITER"),
])
def test_an_abort_falls_back_in_order_when_rtl_is_refused(bench, refused, expected):
    fail_ekf_before_leg_2(bench)
    bench.vehicle.inject_mode_refusal(*refused)
    answer = bench.guard.propose("propose_inspection_grid", GRID)
    assert answer["outcome"].startswith(
        f"aborted, RTL command FAILED, {expected} commanded (before waypoint 1: ekf_unhealthy"
    )
    assert "RTL error: RuntimeError: vehicle refused mode RTL" in answer["outcome"]
    assert (answer["fallback_mode"], answer["abort_rule"], answer["legs_flown"]) == (expected, "ekf_unhealthy", 1)
    tried = FALLBACK_MODES[: FALLBACK_MODES.index(expected) + 1]
    assert bench.vehicle.calls == [LEG_1, ("rtl",), *(("fallback_mode", mode) for mode in tried)]
    assert bench.vehicle.mode == expected
    outcome = bench.records()[-1]
    assert (outcome["status"], outcome["fallback_mode"]) == (answer["outcome"], expected)
    assert outcome["telemetry"]["mode"] == expected


def test_the_fallback_is_bounded_when_every_mode_is_refused(bench):
    fail_ekf_before_leg_2(bench)
    bench.vehicle.inject_mode_refusal("RTL", *FALLBACK_MODES)
    answer = bench.guard.propose("propose_inspection_grid", GRID)
    assert answer["outcome"].startswith("aborted, RTL command FAILED, no fallback mode accepted (before waypoint 1")
    for mode in ("RTL", *FALLBACK_MODES):
        assert f"{mode} error: RuntimeError: vehicle refused mode {mode}" in answer["outcome"]
    assert answer["fallback_mode"] is None
    # Four mode commands, each exactly once, and then the guard stops trying.
    assert bench.vehicle.calls == [LEG_1, ("rtl",), ("fallback_mode", "LAND"), ("fallback_mode", "BRAKE"),
                                   ("fallback_mode", "LOITER")]
    assert bench.vehicle.mode == "GUIDED"
    assert audit.verify(bench.path) == 6


def test_a_successful_rtl_abort_reports_no_fallback(bench):
    fail_ekf_before_leg_2(bench)
    answer = bench.guard.propose("propose_inspection_grid", GRID)
    assert answer["outcome"].startswith("aborted, RTL commanded (before waypoint 1: ekf_unhealthy")
    assert "fallback_mode" not in answer and "fallback_mode" not in bench.records()[-1]
    assert bench.vehicle.calls == [LEG_1, ("rtl",)]


def test_trigger_rtl_falls_back_to_land_when_rtl_is_refused(bench):
    bench.vehicle.inject_mode_refusal("RTL")
    answer = bench.guard.propose("trigger_rtl", {"type": "rtl"})
    assert answer["verdict"] == "ALLOW"
    assert answer["outcome"] == "RTL command FAILED, LAND commanded (RTL error: RuntimeError: vehicle refused mode RTL)"
    assert answer["fallback_mode"] == "LAND"
    assert bench.vehicle.calls == [("rtl",), ("fallback_mode", "LAND")] and bench.vehicle.mode == "LAND"
    assert bench.records()[-1]["fallback_mode"] == "LAND"


def test_trigger_rtl_reports_when_no_mode_is_accepted(bench):
    bench.vehicle.inject_mode_refusal("RTL", *FALLBACK_MODES)
    answer = bench.guard.propose("trigger_rtl", {"type": "rtl"})
    assert answer["outcome"].startswith("RTL command FAILED, no fallback mode accepted (RTL error: ")
    assert answer["fallback_mode"] is None and len(bench.vehicle.calls) == 4


def test_trigger_rtl_that_works_is_unchanged(bench):
    assert bench.guard.propose("trigger_rtl", {"type": "rtl"}) == {
        "verdict": "ALLOW", "rule": "ok", "reason": "all checks passed", "outcome": "rtl_mode_confirmed",
    }
    assert bench.vehicle.calls == [("rtl",)]


def test_no_fallback_is_sent_once_a_failsafe_has_taken_the_vehicle(bench):
    fail_ekf_before_leg_2(bench)

    def rtl_refused_then_the_autopilot_lands_by_itself():
        bench.vehicle.calls.append(("rtl",))
        bench.vehicle.mode = "LAND"  # the EKF failsafe acted between the refusal and the fallback
        raise RuntimeError("vehicle refused mode RTL")

    bench.vehicle.rtl = rtl_refused_then_the_autopilot_lands_by_itself
    answer = bench.guard.propose("propose_inspection_grid", GRID)
    assert answer["outcome"].startswith(
        "aborted, RTL command FAILED, no fallback sent: vehicle is already in LAND mode (before waypoint 1"
    )
    assert answer["fallback_mode"] is None
    assert bench.vehicle.calls == [LEG_1, ("rtl",)]


def test_no_fallback_is_sent_when_rtl_took_effect_and_only_its_confirmation_was_lost(bench):
    def rtl_without_confirmation():
        bench.vehicle.calls.append(("rtl",))
        bench.vehicle.mode = "RTL"
        raise TimeoutError("timed out after 5 s waiting for mode RTL")

    bench.vehicle.rtl = rtl_without_confirmation
    answer = bench.guard.propose("trigger_rtl", {"type": "rtl"})
    assert answer["outcome"].startswith("RTL command FAILED, no fallback sent: vehicle is already in RTL mode (")
    assert bench.vehicle.calls == [("rtl",)] and bench.vehicle.mode == "RTL"


def test_the_fallback_is_still_tried_when_the_vehicle_state_is_unknown(bench):
    after_first_goto = []
    goto = bench.vehicle.goto_ned

    def goto_then_lose_the_link(*args):
        goto(*args)
        if not after_first_goto:
            after_first_goto.append(True)
            bench.vehicle.inject_telemetry_loss()

    bench.vehicle.goto_ned = goto_then_lose_the_link
    bench.vehicle.inject_mode_refusal("RTL")
    answer = bench.guard.propose("propose_inspection_grid", GRID)
    assert answer["outcome"].startswith("aborted, RTL command FAILED, LAND commanded (before waypoint 1: telemetry_missing")
    assert bench.vehicle.calls[-2:] == [("rtl",), ("fallback_mode", "LAND")]


def test_an_adapter_without_fallback_modes_is_reported_not_crashed(bench):
    class OldAdapter:
        """Only the four methods the protocol had before fallback_mode was added."""

        def __init__(self, vehicle):
            self.telemetry, self.takeoff, self.goto_ned = vehicle.telemetry, vehicle.takeoff, vehicle.goto_ned

        def rtl(self):
            raise RuntimeError("vehicle refused mode RTL")

    bench.guard.vehicle = OldAdapter(bench.vehicle)
    answer = bench.guard.propose("trigger_rtl", {"type": "rtl"})
    assert answer["outcome"].startswith("RTL command FAILED, no fallback mode accepted (RTL error: ")
    assert "LAND error: AttributeError" in answer["outcome"] and answer["fallback_mode"] is None


def test_the_fake_vehicle_refuses_a_mode_that_is_not_a_fallback():
    vehicle = FakeVehicle()
    with pytest.raises(ValueError, match="not a fallback mode"):
        vehicle.fallback_mode("STABILIZE")
    assert vehicle.fallback_mode("BRAKE") == "brake_mode_confirmed" and vehicle.mode == "BRAKE"


# ---- cancelled calls ----


def test_a_call_cancelled_while_it_waited_is_denied_and_audited(bench):
    assert bench.guard.propose("propose_goto_ned", GOTO, lambda: True)["rule"] == "cancelled"
    assert bench.vehicle.calls == [] and bench.records()[-1]["rule"] == "cancelled"


def test_a_cancelled_grid_stops_before_the_next_leg_and_goes_home(bench):
    answers = iter([False, False, False, True])  # before and after the gate, then before each leg
    answer = bench.guard.propose("propose_inspection_grid", GRID, lambda: next(answers))
    assert (answer["abort_rule"], answer["legs_flown"]) == ("cancelled", 1)
    assert bench.vehicle.calls == [LEG_1, ("rtl",)]


def test_a_cancelled_rtl_is_still_sent(bench):
    assert bench.guard.propose("trigger_rtl", {"type": "rtl"}, lambda: True)["outcome"] == "rtl_mode_confirmed"


# ---- a client that goes away ----


def test_a_vehicle_in_guided_is_sent_home_when_the_client_goes_away(bench):
    bench.guard.client_gone()
    assert bench.vehicle.calls == [("rtl",)] and bench.records()[-1]["abort_rule"] == "client_gone"


@pytest.mark.parametrize("mode", ["RTL", "LAND", "LOITER"])
def test_a_client_that_goes_away_does_not_override_another_mode(bench, mode):
    bench.vehicle.inject_mode_change(mode)
    bench.guard.client_gone()
    assert bench.vehicle.calls == []


@pytest.mark.parametrize("fail", ["leg", "proposal"])
def test_an_audit_failure_does_not_stop_somebody_elses_flight(tmp_path, monkeypatch, fail):
    vehicle = FakeVehicle()
    vehicle.takeoff(10.0)  # not through the guard
    vehicle.calls.clear()
    with audit.AuditLog(tmp_path / "audit.jsonl") as log:
        append = log.append

        def failing(record):
            if record["event"] == fail:
                raise OSError(28, "No space left on device")
            append(record)

        monkeypatch.setattr(log, "append", failing)
        with pytest.raises(AuditWriteError, match="aborted, no RTL sent: this guard is not flying the vehicle"):
            Guard(vehicle, SafetyPolicy(), log).propose("propose_inspection_grid", GRID)
    assert vehicle.calls == []


@pytest.mark.parametrize("refused", [(), ("RTL",)])
def test_a_confirmed_stop_ends_the_guards_hold_on_the_flight(bench, refused):
    bench.vehicle.inject_mode_refusal(*refused)
    read = bench.vehicle.telemetry
    bench.vehicle.telemetry = lambda: {**read(), "age_s": 99.0}  # never current
    bench.guard.propose("trigger_rtl", {"type": "rtl"})
    sent = list(bench.vehicle.calls)
    bench.guard.client_gone()  # a pilot may have the vehicle by now, and the guard cannot see it
    assert bench.vehicle.calls == sent


def test_calls_that_wait_when_the_client_leaves_let_the_rtl_go_first_and_do_not_read_the_vehicle(bench):
    moving, move_on, order = threading.Event(), threading.Event(), []
    goto, rtl, read, append = bench.vehicle.goto_ned, bench.vehicle.rtl, bench.vehicle.telemetry, bench.log.append

    def slow_goto(*args):
        moving.set()
        assert move_on.wait(20)
        goto(*args)

    bench.vehicle.goto_ned = slow_goto
    bench.vehicle.rtl = lambda: (order.append("rtl"), rtl())[1]
    bench.vehicle.telemetry = lambda: (order.append("read"), read())[1]
    bench.log.append = lambda record: (order.append(record.get("rule") or record["event"]), append(record))
    calls = [lambda: bench.guard.propose("propose_goto_ned", GOTO)]
    calls += [lambda: bench.guard.propose("propose_takeoff", {"type": "takeoff", "alt_m": 900.0})] * 5
    calls += [lambda: bench.guard.reject("propose_takeoff", {}, "bad"), bench.guard.telemetry] * 5
    threads = [threading.Thread(target=call) for call in calls]
    threads[0].start()
    assert moving.wait(20)
    for thread in threads[1:]:
        thread.start()
    leaving = threading.Thread(target=bench.guard.client_gone)
    leaving.start()
    deadline = time.monotonic() + 20
    while not bench.guard._leaving and time.monotonic() < deadline:
        time.sleep(0.001)
    order.clear()
    move_on.set()
    for thread in (*threads, leaving):
        thread.join(20)
        assert not thread.is_alive()
    # The running move ends with its outcome, then comes the RTL. Then the ten calls, without a single read.
    assert order[:5] == ["read", "outcome", "read", "rtl", "read"] and order[5] == "outcome"
    assert sorted(order[6:]) == ["cancelled"] * 5 + ["rejected_before_gate"] * 5
    assert audit.verify(bench.path) == len(bench.records())


def test_a_client_that_never_flew_leaves_the_vehicle_alone(tmp_path):
    vehicle = FakeVehicle()
    vehicle.armed, vehicle.mode = True, "GUIDED"
    with audit.AuditLog(tmp_path / "audit.jsonl") as log:
        Guard(vehicle, SafetyPolicy(), log).client_gone()
    assert vehicle.calls == []


@pytest.mark.parametrize("tool, arguments, parses", [
    ("propose_goto_ned", "[900,0,10]", True),
    ("propose_takeoff", '"900"', True),
    ("propose_inspection_grid", '{"waypoints":[{"north_m":"\\ud800","east_m":0,"alt_m":10}]}', False),
    ("propose_inspection_grid", '{"waypoints":[{"north_m":%s,"east_m":0,"alt_m":10}]}' % ("[" * 300 + "]" * 300), False),
], ids=["list", "string", "surrogate", "deep"])
def test_a_proposal_the_protocol_layer_refuses_is_still_audited(stdio, tmp_path, tool, arguments, parses):
    running = stdio()
    running.initialize()
    answer = running.call(1, tool, arguments) if parses else None
    if not parses:
        # Only mcp 2.4 and later (Python 3.11 and later) answers a line it cannot parse.
        running.send('{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"%s","arguments":%s}}'
                     % (tool, arguments))
        after = running.call(2, "get_telemetry", "{}")
        if after["id"] == 1:
            answer, after = after, running.reply()
        assert after["id"] == 2 and "result" in after  # the server is still healthy
    if parses or _mcp_version() >= (2, 4):
        assert answer is not None and "error" in answer
    else:
        assert answer is None or "error" in answer
    assert running.stop() == 0
    records = audit.read(tmp_path / "audit.jsonl")
    assert [(r["verdict"], r["rule"]) for r in records] == [("DENY", "rejected_before_gate")]


@pytest.mark.parametrize("message", [
    '{"jsonrpc":"2.0","id":null,"method":"tools/call","params":%s}',
    '{"jsonrpc":"2.0","id":1.5,"method":"tools/call","params":%s}',
    '{"jsonrpc":"1.0","id":1,"method":"tools/call","params":%s}',
    '{"jsonrpc":"2.0","id":1,"method":"tools/call","params":[%s]}',
    '{"jsonrpc":"2.0","method":"tools/call","params":%s}',
    '[{"jsonrpc":"2.0","id":1,"method":"tools/call","params":%s}]',
], ids=["null-id", "float-id", "version", "params", "no-id", "batch"])
def test_a_tool_call_that_is_not_a_valid_request_is_audited(message):
    refused = []

    async def read():
        async def lines():
            yield message % '{"name":"propose_goto_ned","arguments":{"north_m":900,"east_m":0,"alt_m":10}}'
            yield '{"jsonrpc":"2.0","method":"notifications/initialized"}'
            yield '{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"get_telemetry"}}'
            yield "\n"

        unreadable = lambda line, reason: refused.append((line, reason))  # noqa: E731
        seen = []
        async for line in server._bounded_lines(lines(), unreadable, lambda: ended.append(1)):
            seen.append(line)
            calls.append(server._incoming_call.get())
        return seen

    calls, ended = [], []
    lines = asyncio.run(read())
    assert calls == [None, None, {"params": {"name": "get_telemetry"}, "handled": False}, None] and ended == [1]
    assert len(lines) == 4  # the SDK still sees every line and answers it as it likes
    assert [line for line, _ in refused] == lines[:1] and refused[0][1]


def test_a_refused_call_with_a_dead_log_stops_the_flight_and_keeps_the_session(stdio, tmp_path):
    running = stdio()
    running.initialize()
    assert "result" in running.call(1, "propose_takeoff", '{"alt_m":10}')
    with open(tmp_path / "audit.jsonl", "ab") as handle:
        handle.write(b"not from this writer")  # every later append is refused
    # The protocol layer refuses this one. It used to end the whole server.
    running.send('{"jsonrpc":"2.0","method":"tools/call","params":{"name":"propose_takeoff"}}')
    deadline = time.monotonic() + 20
    while json.loads(running.call(2, "get_telemetry", "{}")["result"]["content"][0]["text"])["mode"] != "RTL":
        assert time.monotonic() < deadline, "the flight was not stopped"
    # The schema refuses this one. The agent used to read "Internal server error" and nothing about the vehicle.
    answer = running.call(3, "propose_takeoff", '{"alt_m":"ten"}')
    assert "audit write failed" in answer["error"]["message"] and "already in RTL mode" in answer["error"]["message"]
    assert running.stop() == 0


# A hovering vehicle that is slow to read, like SITL with its 1 Hz heartbeat. It logs how many reads came before RTL.
SLOW_VEHICLE = """
import sys, time, anyio
from sitl_mcp_guard.adapters.fake_vehicle import FakeVehicle
from sitl_mcp_guard.server import build_server, serve_stdio

class Slow(FakeVehicle):
    reads = 0
    def telemetry(self):
        self.reads += 1
        time.sleep(0.05)
        return super().telemetry()
    def rtl(self):
        server.audit_log.append({"event": "note", "reads": self.reads})
        return super().rtl()

vehicle = Slow()
server = build_server(vehicle, None, sys.argv[1])
server.guard.propose("propose_takeoff", {"type": "takeoff", "alt_m": 10})
anyio.run(serve_stdio, server)
server.audit_log.append({"event": "note", "reads": vehicle.reads})
"""


@pytest.mark.parametrize("line, audited", [
    ('{"jsonrpc":"2.0","id":%d,"method":"tools/call","params":{"name":', True),
    ('{"jsonrpc":"2.0","id":%d,"method":"tools/call","params":{"name":"get_telemetry","arguments":{}}}', False),
    ('{"jsonrpc":"2.0","id":%d,"method":"tools/call","params":{"name":"propose_takeoff","arguments":{"alt_m":900}}}', True),
    ('{"jsonrpc":"2.0","id":%d,"method":"tools/call","params":{"name":"propose_takeoff","arguments":{"alt_m":"ten"}}}', True),
], ids=["unreadable", "telemetry", "denied-takeoff", "invalid-takeoff"])
def test_queued_messages_do_not_hold_up_the_rtl_after_the_client_has_gone(stdio, tmp_path, line, audited):
    """100 messages: more than the 40 worker threads, so some calls never get one. None may go unrecorded."""
    running = stdio(script=SLOW_VEHICLE)
    running.initialize()
    for number in range(1, 101):
        running.send(line % number)
    assert running.stop() == 0
    records = audit.read(tmp_path / "audit.jsonl")
    at_rtl, at_end = [index for index, record in enumerate(records) if record["event"] == "note"]
    reads = records[at_rtl]["reads"]
    assert reads < 30, f"RTL was sent after {reads} reads"
    assert at_rtl < 30, f"RTL was sent after {at_rtl} records"
    assert records[at_rtl + 1]["abort_rule"] == "client_gone"
    assert records[at_end]["reads"] == reads + 1  # the outcome of the RTL. Nothing that waited read the vehicle.
    assert sum(record.get("verdict") == "DENY" for record in records) == (100 if audited else 0)
    assert audit.verify(tmp_path / "audit.jsonl") == len(records)


def test_no_waiting_call_slips_in_before_the_thread_for_the_rtl_starts(stdio, tmp_path):
    slow_start = "real = server.guard.client_gone\nserver.guard.client_gone = lambda: (time.sleep(3), real())\nanyio.run("
    running = stdio(script=SLOW_VEHICLE.replace("anyio.run(", slow_start))
    running.initialize()
    for number in range(1, 41):
        running.send(TAKEOFF_CALL.replace("%d", '"ten"') % (number, ""))
    assert running.stop() == 0
    records = audit.read(tmp_path / "audit.jsonl")
    at_rtl = next(index for index, record in enumerate(records) if record["event"] == "note")
    assert at_rtl < 20, f"RTL was sent after {at_rtl} records"  # 3 s are enough for all 40
    assert sum(record.get("rule") == "rejected_before_gate" for record in records) == 40


def test_a_call_that_waits_when_the_client_leaves_waits_for_the_rtl(bench):
    order = []
    rtl, append = bench.vehicle.rtl, bench.log.append
    bench.vehicle.rtl = lambda: (order.append("rtl"), rtl())[1]
    bench.log.append = lambda record: (order.append(record["event"]), append(record))
    with bench.guard._turn():
        waiting = threading.Thread(target=bench.guard.reject, args=("propose_takeoff", {}, "bad"))
        waiting.start()
        bench.guard.client_leaving()
    waiting.join(0.3)  # the guard is free, and client_gone() has not started yet
    assert waiting.is_alive() and order == []
    bench.guard.client_gone()
    waiting.join(20)
    assert order == ["rtl", "outcome", "proposal"]


@pytest.mark.parametrize("call", [
    lambda guard: guard.propose("propose_takeoff", TAKEOFF),
    lambda guard: guard.reject("propose_takeoff", {}, "bad"),
], ids=["proposal", "rejection"])
def test_a_withdrawn_call_that_cannot_be_recorded_does_not_read_the_vehicle(tmp_path, call):
    vehicle, reads, tried = FakeVehicle(), [], []
    read = vehicle.telemetry
    vehicle.telemetry = lambda: (reads.append(1), read())[1]
    with audit.AuditLog(tmp_path / "audit.jsonl") as log:
        guard = Guard(vehicle, SafetyPolicy(), log)
        guard.client_gone()

        def dead(record):
            tried.append(record)
            raise OSError(28, "No space left on device")

        log.append = dead
        with pytest.raises(AuditWriteError, match="aborted, no RTL sent: this guard is not flying the vehicle"):
            call(guard)
    assert reads == [] and vehicle.calls == []
    assert [record["event"] for record in tried] == ["proposal", "outcome"]  # the failure record is still tried
    assert tried[1]["abort_rule"] == "audit_failure" and tried[1]["telemetry"] is None


def test_a_call_withdrawn_during_its_read_and_denied_by_the_gate_does_not_read_again(tmp_path):
    vehicle, reads = FakeVehicle(), []
    read = vehicle.telemetry
    vehicle.telemetry = lambda: (reads.append(1), read())[1]
    with audit.AuditLog(tmp_path / "audit.jsonl") as log:
        log.append = lambda record: (_ for _ in ()).throw(OSError(28, "No space left on device"))
        with pytest.raises(AuditWriteError, match="this guard is not flying the vehicle"):
            Guard(vehicle, SafetyPolicy(), log).propose(
                "propose_takeoff", {"type": "takeoff", "alt_m": 900}, lambda: bool(reads))
    assert reads == [1] and vehicle.calls == []


def withdrawn_while_recording(guard, vehicle, event, tool, cmd, leave) -> tuple[list, list]:
    """Run a proposal whose client leaves during the append of the first such record, which fails.

    Returns the telemetry reads after that moment and the records that were tried from then on.
    """
    reads, tried, cancelled = [], [], []
    read, append = vehicle.telemetry, guard.audit.append
    vehicle.telemetry = lambda: (tried and reads.append(1), read())[1]

    def failing(record):
        if not tried and record["event"] != event:
            return append(record)
        if not tried:
            guard.client_leaving() if leave == "disconnect" else cancelled.append(1)
        tried.append(record)
        raise OSError(28, "No space left on device")

    guard.audit.append = failing
    with pytest.raises(AuditWriteError, match="aborted, no RTL sent: "):
        guard.propose(tool, cmd, lambda: bool(cancelled))
    return reads, tried


@pytest.mark.parametrize("leave", ["cancel", "disconnect"])
def test_a_grid_leg_withdrawn_while_its_record_fails_does_not_read_the_vehicle_again(tmp_path, leave):
    vehicle = FakeVehicle()
    vehicle.armed, vehicle.mode, vehicle.alt_m = True, "GUIDED", 10.0  # somebody else's flight
    read, answers = vehicle.telemetry, [True, False]  # the gate gets an answer, the first leg does not
    vehicle.telemetry = lambda: read() if not answers or answers.pop(0) else None
    with audit.AuditLog(tmp_path / "audit.jsonl") as log:
        guard = Guard(vehicle, SafetyPolicy(), log)
        reads, tried = withdrawn_while_recording(guard, vehicle, "leg", "propose_inspection_grid", GRID, leave)
    assert reads == [] and vehicle.calls == []
    assert [record["event"] for record in tried] == ["leg", "outcome"]  # one attempt to record the failure
    assert tried[1]["abort_rule"] == "audit_failure" and tried[1]["legs_flown"] == 0 and tried[1]["telemetry"] is None


@pytest.mark.parametrize("leave", ["cancel", "disconnect"])
@pytest.mark.parametrize("tool, cmd", [
    ("propose_goto_ned", GOTO), ("propose_inspection_grid", {**GRID, "waypoints": GRID["waypoints"][:1]}),
], ids=["move", "grid"])
def test_a_completed_call_seen_disarmed_and_withdrawn_does_not_read_the_vehicle_again(bench, tool, cmd, leave):
    move = bench.vehicle.goto_ned
    bench.vehicle.goto_ned = lambda *args: (move(*args), setattr(bench.vehicle, "armed", False))
    reads, tried = withdrawn_while_recording(bench.guard, bench.vehicle, "outcome", tool, cmd, leave)
    assert reads == [] and bench.vehicle.calls == [LEG_1]
    assert [record["status"].split(",")[0] for record in tried] == ["completed", "aborted"]
    assert tried[0]["telemetry"]["armed"] is False
    assert tried[1]["abort_rule"] == "audit_failure" and tried[1]["telemetry"] is None


def test_a_withdrawn_call_that_cannot_be_recorded_still_stops_this_guards_own_flight(bench, monkeypatch):
    bench.fail_appends(monkeypatch)
    with pytest.raises(AuditWriteError, match="aborted, RTL commanded"):
        bench.guard.propose("propose_goto_ned", GOTO, lambda: True)
    assert bench.vehicle.calls == [("rtl",)]


def test_a_trigger_rtl_that_never_got_a_thread_is_still_sent_when_the_client_leaves(stdio, tmp_path):
    # Nobody has flown through this guard, so leaving alone sends nothing: the RTL has to come from the call.
    running = stdio(script="\n".join(line for line in SLOW_VEHICLE.splitlines() if "propose_takeoff" not in line))
    running.initialize()
    for number in range(1, 61):
        running.send('{"jsonrpc":"2.0","id":%d,"method":"tools/call","params":{"name":"get_telemetry","arguments":{}}}' % number)
    running.send('{"jsonrpc":"2.0","id":61,"method":"tools/call","params":{"name":"trigger_rtl","arguments":{}}}')
    assert running.stop() == 0
    records = [record for record in audit.read(tmp_path / "audit.jsonl") if record["event"] != "note"]
    assert [(r["tool"], r.get("verdict"), r.get("status")) for r in records] == [
        ("trigger_rtl", "ALLOW", None), ("trigger_rtl", None, "rtl_mode_confirmed"),
    ]


ENVELOPE = '"_meta":{"io.modelcontextprotocol/protocolVersion":"%s","io.modelcontextprotocol/clientCapabilities":{}}'
TAKEOFF_CALL = '{"jsonrpc":"2.0","id":%s,"method":"tools/call","params":{"name":"propose_takeoff","arguments":{"alt_m":%d}%s}}'


def test_a_call_of_another_protocol_era_is_audited_once(stdio, tmp_path):
    running = stdio()
    running.initialize()  # 2025-06-18
    # Two calls with one id: only the first is refused by the protocol layer.
    running.send(TAKEOFF_CALL % (5, 11, "," + ENVELOPE % "2026-07-28"))
    running.send(TAKEOFF_CALL % (5, 900, ""))
    answers = [running.reply(), running.reply()]
    assert sorted("error" in answer for answer in answers) == [False, True]
    refused = next(answer["error"] for answer in answers if "error" in answer)
    assert refused["code"] == -32600
    assert "error" in running.call(6, "propose_takeoff", "[1]")  # this one the server's own middleware records
    assert running.stop() == 0
    records = audit.read(tmp_path / "audit.jsonl")
    assert sorted((r["verdict"], r["rule"], json.dumps(r["proposal"])) for r in records) == [
        ("DENY", "altitude_bounds", '{"alt_m": 900, "type": "takeoff"}'),
        ("DENY", "rejected_before_gate", "[1]"),
        ("DENY", "rejected_before_gate", '{"alt_m": 11}'),
    ]
    assert {r["tool"] for r in records} == {"propose_takeoff"}
    assert next(r["reason"] for r in records if r["proposal"] == {"alt_m": 11}) == refused["message"]


# The second call of a pair reaches the server's middleware only after the first one has been answered.
LATE_SECOND_CALL = """
import sys, anyio
from sitl_mcp_guard.adapters.fake_vehicle import FakeVehicle
from sitl_mcp_guard.server import build_server, serve_stdio

async def late(ctx, call_next):
    if ctx.method == "tools/call" and isinstance(ctx.params["arguments"], dict):
        await anyio.sleep(1.0)
    return await call_next(ctx)

server = build_server(FakeVehicle(), None, sys.argv[1])
server._lowlevel_server.middleware.insert(0, late)
anyio.run(serve_stdio, server)
"""


def test_an_error_is_never_charged_to_another_call_with_the_same_id(stdio, tmp_path):
    running = stdio(script=LATE_SECOND_CALL)
    running.initialize()
    running.send('{"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"propose_takeoff","arguments":[1]}}')
    running.send(TAKEOFF_CALL % (5, 900, ""))
    assert "error" in running.reply() and "result" in running.reply()
    assert running.stop() == 0
    records = audit.read(tmp_path / "audit.jsonl")
    assert [(r["rule"], r["proposal"]) for r in records] == [
        ("rejected_before_gate", [1]), ("altitude_bounds", {"type": "takeoff", "alt_m": 900}),
    ]


@pytest.mark.parametrize("extra", ["", "," + ENVELOPE % "2099-01-01"], ids=["no-envelope", "unknown-version"])
def test_a_call_a_2026_connection_refuses_is_audited_once(stdio, tmp_path, extra):
    running = stdio()
    running.send(TAKEOFF_CALL % (1, 900, "," + ENVELOPE % "2026-07-28"))  # opens the connection in the new era
    assert "result" in running.reply()
    running.send(TAKEOFF_CALL % (2, 10, extra))
    assert "error" in running.reply()
    assert running.stop() == 0
    records = audit.read(tmp_path / "audit.jsonl")
    assert [(r["verdict"], r["rule"], r["tool"]) for r in records] == [
        ("DENY", "altitude_bounds", "propose_takeoff"), ("DENY", "rejected_before_gate", "propose_takeoff"),
    ]
    assert records[1]["proposal"] == {"alt_m": 10}


def test_a_telemetry_read_withdrawn_while_it_waited_is_skipped(bench):
    bench.vehicle.telemetry = lambda: pytest.fail("the vehicle was read")
    assert bench.guard.telemetry(lambda: True) is None
