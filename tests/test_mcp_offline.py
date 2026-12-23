"""End-to-end tests: a real MCP client session calls the server tools, the fake vehicle flies.

Each test checks three things: what the tool answered, what the vehicle was actually
asked to do, and what the audit log recorded.
"""

from __future__ import annotations

import asyncio
import json
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest
from mcp import Client

from sitl_mcp_guard import audit, server
from sitl_mcp_guard.adapters import FlightModeChanged, FlightStateChanged, VehicleDisarmed, require_loopback_url
from sitl_mcp_guard.adapters.fake_vehicle import FakeVehicle
from sitl_mcp_guard.guard import Guard
from sitl_mcp_guard.safety_gate import SafetyPolicy
from sitl_mcp_guard.server import build_server, load_policy


class Flight:
    """One server, one fake vehicle, one audit file. call() goes through the MCP protocol."""

    def __init__(self, tmp_path, vehicle=None, policy=None):
        self.vehicle = vehicle or FakeVehicle()
        self.audit_path = tmp_path / "audit.jsonl"
        self.server = build_server(self.vehicle, policy, self.audit_path)

    def call(self, tool: str, **arguments) -> dict:
        async def go():
            async with Client(self.server) as client:
                return await client.call_tool(tool, arguments)

        result = asyncio.run(go())
        if result.is_error:
            return {"error": result.content[0].text}
        return json.loads(result.content[0].text)

    def stop(self) -> None:
        """The server process has ended: its audit log is closed and the writer lock is free."""
        self.server.audit_log.close()

    def records(self, event: str | None = None) -> list[dict]:
        if not self.audit_path.exists():
            return []
        return [r for r in audit.read(self.audit_path) if event is None or r["event"] == event]


@pytest.fixture
def flight(tmp_path) -> Flight:
    return Flight(tmp_path)


@pytest.fixture
def airborne(flight) -> Flight:
    assert flight.call("propose_takeoff", alt_m=10)["verdict"] == "ALLOW"
    return flight


def waypoint(north, east, alt=10) -> dict:
    return {"north_m": north, "east_m": east, "alt_m": alt}


def after_first_leg(vehicle: FakeVehicle, change) -> None:
    """Run change() once, right after the vehicle finishes its first goto."""
    original = vehicle.goto_ned
    done = []

    def goto_then_change(*args):
        original(*args)
        if not done:
            done.append(True)
            change()

    vehicle.goto_ned = goto_then_change


def script_telemetry(vehicle: FakeVehicle, *overrides: dict) -> None:
    """The next telemetry reads return the real state with these fields replaced, one dict per read."""
    original = vehicle.telemetry
    queue = list(overrides)

    def scripted():
        state = original()
        return {**state, **queue.pop(0)} if queue else state

    vehicle.telemetry = scripted


# ---- tools and the happy path ----


def test_server_exposes_exactly_the_six_tools(flight):
    async def names():
        async with Client(flight.server) as client:
            return sorted(tool.name for tool in (await client.list_tools()).tools)

    assert asyncio.run(names()) == [
        "get_safety_policy", "get_telemetry", "propose_goto_ned", "propose_inspection_grid",
        "propose_takeoff", "trigger_rtl",
    ]


def test_read_only_tools_report_state_and_write_no_audit(flight):
    assert flight.call("get_safety_policy") == {
        "max_radius_m": 50.0, "min_alt_m": 2.0, "max_alt_m": 30.0, "min_speed_mps": 0.1, "max_speed_mps": 5.0,
        "max_step_m": 40.0, "max_waypoints": 20, "min_battery_pct": 25.0, "min_gps_fix": 3,
        "max_telemetry_age_s": 2.0,
    }
    state = flight.call("get_telemetry")
    assert (state["armed"], state["alt_m"], state["battery_pct"]) == (False, 0.0, 100.0)
    assert flight.vehicle.calls == []
    assert flight.records() == []


def test_full_allowed_flight_is_executed_and_audited(flight):
    assert flight.call("propose_takeoff", alt_m=10) == {
        "verdict": "ALLOW", "rule": "ok", "reason": "all checks passed", "outcome": "completed",
    }
    assert flight.call("propose_goto_ned", north_m=10, east_m=0, alt_m=10)["outcome"] == "completed"
    answer = flight.call("propose_inspection_grid", waypoints=[waypoint(20, 0, 12), waypoint(20, 15, 12)], speed_mps=3)
    assert (answer["outcome"], answer["legs_flown"]) == ("completed", 2)
    assert flight.call("trigger_rtl")["outcome"] == "rtl_mode_confirmed"

    assert flight.vehicle.calls == [
        ("takeoff", 10.0),
        ("goto_ned", 10.0, 0.0, 10.0, 2.0),
        ("goto_ned", 20.0, 0.0, 12.0, 3.0),
        ("goto_ned", 20.0, 15.0, 12.0, 3.0),
        ("rtl",),
    ]

    proposals = flight.records("proposal")
    assert [(r["tool"], r["verdict"], r["rule"]) for r in proposals] == [
        ("propose_takeoff", "ALLOW", "ok"),
        ("propose_goto_ned", "ALLOW", "ok"),
        ("propose_inspection_grid", "ALLOW", "ok"),
        ("trigger_rtl", "ALLOW", "ok"),
    ]
    # The snapshot is the telemetry the gate saw, taken before the command ran.
    assert proposals[0]["telemetry"]["armed"] is False and proposals[0]["telemetry"]["alt_m"] == 0.0
    assert proposals[1]["telemetry"]["armed"] is True and proposals[1]["telemetry"]["alt_m"] == 10.0
    assert proposals[2]["sanitized_cmd"]["waypoints"][1] == {"north_m": 20.0, "east_m": 15.0, "alt_m": 12.0}
    legs = flight.records("leg")
    assert [(r["index"], r["verdict"], r["sanitized_cmd"]["north_m"], r["sanitized_cmd"]["east_m"]) for r in legs] == [
        (0, "ALLOW", 20.0, 0.0), (1, "ALLOW", 20.0, 15.0),
    ]
    assert legs[1]["telemetry"]["north_m"] == 20.0  # the second leg was gated from the measured position
    outcomes = flight.records("outcome")
    assert [r["status"] for r in outcomes] == ["completed", "completed", "completed", "rtl_mode_confirmed"]
    assert (outcomes[2]["telemetry"]["north_m"], outcomes[2]["telemetry"]["east_m"]) == (20.0, 15.0)
    assert outcomes[2]["legs_flown"] == 2
    assert audit.verify(flight.audit_path) == 10


# ---- RTL contract ----


def test_rtl_returns_on_mode_confirmation_and_does_not_pretend_to_land(airborne):
    answer = airborne.call("trigger_rtl")
    assert answer == {"verdict": "ALLOW", "rule": "ok", "reason": "all checks passed", "outcome": "rtl_mode_confirmed"}
    vehicle = airborne.vehicle
    assert (vehicle.mode, vehicle.armed, vehicle.alt_m) == ("RTL", True, 10.0)  # still flying

    answer = airborne.call("propose_goto_ned", north_m=10, east_m=0, alt_m=10)
    assert (answer["verdict"], answer["rule"]) == ("DENY", "flight_mode")
    answer = airborne.call("propose_takeoff", alt_m=10)
    assert (answer["verdict"], answer["rule"]) == ("DENY", "armed_state")
    assert vehicle.calls == [("takeoff", 10.0), ("rtl",)]

    vehicle.complete_rtl()
    assert (vehicle.armed, vehicle.alt_m) == (False, 0.0)
    assert airborne.call("propose_takeoff", alt_m=5)["verdict"] == "ALLOW"


def test_fake_goto_refuses_to_fly_outside_guided_like_the_sitl_adapter():
    vehicle = FakeVehicle()
    vehicle.takeoff(10.0)
    vehicle.rtl()
    with pytest.raises(RuntimeError, match="not in GUIDED"):
        vehicle.goto_ned(10.0, 0.0, 10.0, 2.0)
    assert (vehicle.north_m, vehicle.east_m) == (0.0, 0.0)


# ---- denials through the tools ----


def test_denied_goto_never_reaches_the_vehicle_and_is_audited(airborne):
    calls_before = list(airborne.vehicle.calls)
    answer = airborne.call("propose_goto_ned", north_m=200, east_m=0, alt_m=10)
    assert answer["verdict"] == "DENY" and answer["rule"] == "geofence"
    assert "outcome" not in answer
    assert airborne.vehicle.calls == calls_before

    record = airborne.records("proposal")[-1]
    assert (record["verdict"], record["rule"], record["sanitized_cmd"]) == ("DENY", "geofence", None)
    assert record["proposal"] == {"type": "goto_ned", "north_m": 200, "east_m": 0, "alt_m": 10, "speed_mps": 2.0}
    assert record["telemetry"]["alt_m"] == 10.0
    assert len(airborne.records("outcome")) == 1  # only the takeoff ran


@pytest.mark.parametrize("arguments,rule", [
    ({"north_m": 10, "east_m": 0, "alt_m": 31}, "altitude_bounds"),
    ({"north_m": 10, "east_m": 0, "alt_m": 1}, "altitude_bounds"),
    ({"north_m": 10, "east_m": 0, "alt_m": 10, "speed_mps": 9}, "speed_cap"),
    ({"north_m": 10, "east_m": 0, "alt_m": 10, "speed_mps": 0.05}, "speed_cap"),
    ({"north_m": 10, "east_m": 0, "alt_m": 10, "speed_mps": 1e-320}, "speed_cap"),
    ({"north_m": 45, "east_m": 0, "alt_m": 10}, "step_distance"),
    ({"north_m": 36, "east_m": 36, "alt_m": 10}, "geofence"),
])
def test_each_goto_limit_is_enforced_through_the_tool(airborne, arguments, rule):
    answer = airborne.call("propose_goto_ned", **arguments)
    assert (answer["verdict"], answer["rule"]) == ("DENY", rule)
    assert airborne.vehicle.calls == [("takeoff", 10.0)]
    assert airborne.records("proposal")[-1]["rule"] == rule


@pytest.mark.parametrize("mode", ["LOITER", "LAND", "RTL", "STABILIZE"])
def test_goto_and_grid_are_denied_outside_guided_mode(airborne, mode):
    airborne.vehicle.inject_mode_change(mode)
    for tool, arguments in (("propose_goto_ned", waypoint(10, 0)), ("propose_inspection_grid", {"waypoints": [waypoint(10, 0)]})):
        answer = airborne.call(tool, **arguments)
        assert (answer["verdict"], answer["rule"]) == ("DENY", "flight_mode")
    assert airborne.vehicle.calls == [("takeoff", 10.0)]


def test_takeoff_is_denied_when_the_vehicle_sits_outside_the_fence(flight):
    flight.vehicle.north_m = 80.0
    answer = flight.call("propose_takeoff", alt_m=10)
    assert (answer["verdict"], answer["rule"]) == ("DENY", "geofence")
    assert flight.vehicle.calls == []


def test_grid_with_one_bad_waypoint_flies_nothing(airborne):
    waypoints = [waypoint(10, 0), waypoint(20, 0), waypoint(20, 60), waypoint(10, 10)]  # the third is outside the fence
    answer = airborne.call("propose_inspection_grid", waypoints=waypoints)
    assert (answer["verdict"], answer["rule"]) == ("DENY", "geofence")
    assert "waypoint 2" in answer["reason"]
    assert airborne.vehicle.calls == [("takeoff", 10.0)]
    assert (airborne.vehicle.north_m, airborne.vehicle.east_m) == (0.0, 0.0)
    assert airborne.records("leg") == []


def test_nan_inside_a_waypoint_is_denied_and_the_audit_stays_strict_json(airborne):
    waypoints = [waypoint(10, 0), waypoint(float("nan"), 0)]
    answer = airborne.call("propose_inspection_grid", waypoints=waypoints)
    assert (answer["verdict"], answer["rule"]) == ("DENY", "non_finite")
    assert airborne.vehicle.calls == [("takeoff", 10.0)]

    def reject_constant(name):
        raise AssertionError(f"audit log contains the non-JSON value {name}")

    for line in airborne.audit_path.read_text(encoding="utf-8").splitlines():
        json.loads(line, parse_constant=reject_constant)


def test_an_integer_too_long_to_print_is_denied_and_the_denial_is_still_audited(airborne):
    endless = 10**5000  # more digits than Python converts to text: json.dumps() refuses it
    answer = airborne.call("propose_goto_ned", north_m=endless, east_m=0, alt_m=10)
    assert (answer["verdict"], answer["rule"]) == ("DENY", "gate_error")
    answer = airborne.call("propose_inspection_grid", waypoints=[{**waypoint(10, 0), "note": endless}])
    assert answer["verdict"] == "ALLOW"  # an unknown key is dropped by the gate, whatever it holds
    assert airborne.vehicle.calls == [("takeoff", 10.0), ("goto_ned", 10.0, 0.0, 10.0, 2.0)]
    denied, allowed = airborne.records("proposal")[-2:]
    described = audit._plain(endless)
    assert described.startswith(f"<integer of {endless.bit_length()} bits, too large to record")
    assert (denied["verdict"], denied["proposal"]["north_m"]) == ("DENY", described)
    assert (allowed["verdict"], allowed["proposal"]["waypoints"][0]["note"]) == ("ALLOW", described)
    assert audit.verify(airborne.audit_path) == len(airborne.records())


# ---- what the MCP layer refuses before the gate ----


@pytest.mark.parametrize("tool,arguments", [
    ("propose_takeoff", {"alt_m": "high"}),
    ("propose_takeoff", {"alt_m": None}),
    ("propose_takeoff", {}),
    ("propose_takeoff", {"alt_m": True}),
    ("propose_takeoff", {"alt_m": False}),
    ("propose_takeoff", {"alt_m": "12"}),
    ("propose_goto_ned", {"north_m": [1], "east_m": 0, "alt_m": 10}),
    ("propose_goto_ned", {"north_m": True, "east_m": 0, "alt_m": 10}),
    ("propose_goto_ned", {"north_m": 10, "east_m": 0, "alt_m": 10, "speed_mps": "2"}),
    ("propose_goto_ned", {"north_m": 10, "east_m": 0, "alt_m": 10, "speed_mps": True}),
    ("propose_inspection_grid", {"waypoints": "everywhere"}),
    ("propose_inspection_grid", {"waypoints": [{"north_m": 10, "east_m": 0, "alt_m": 10}], "speed_mps": "3"}),
])
def test_call_rejected_by_the_mcp_schema_is_still_audited_as_a_deny(flight, tool, arguments):
    answer = flight.call(tool, **arguments)
    assert "error" in answer
    assert flight.vehicle.calls == []
    records = flight.records()
    assert len(records) == 1
    assert (records[0]["tool"], records[0]["verdict"], records[0]["rule"]) == (tool, "DENY", "rejected_before_gate")
    assert records[0]["proposal"] == arguments


def test_integers_and_floats_pass_the_strict_schema(flight):
    assert flight.call("propose_takeoff", alt_m=10)["verdict"] == "ALLOW"
    assert flight.call("propose_goto_ned", north_m=5, east_m=2.5, alt_m=10.0, speed_mps=1)["verdict"] == "ALLOW"
    assert flight.vehicle.calls[-1] == ("goto_ned", 5.0, 2.5, 10.0, 1.0)


def test_an_error_after_the_tool_started_is_not_logged_as_a_pre_gate_rejection(flight, monkeypatch):
    original = audit.AuditLog.append

    def append_unless_outcome(self, record):
        if record["event"] == "outcome":
            raise OSError("disk full")
        original(self, record)

    monkeypatch.setattr(audit.AuditLog, "append", append_unless_outcome)
    answer = flight.call("propose_takeoff", alt_m=10)
    # The client sees a tool error, not a verdict, and the error says what was done with the vehicle.
    assert answer["error"].endswith("aborted, RTL commanded (audit write failed: OSError: disk full)")
    # The command had already been dispatched. The guard cannot record it, so it sends the vehicle home.
    assert flight.vehicle.calls == [("takeoff", 10.0), ("rtl",)]
    records = flight.records()
    assert [(r["event"], r["verdict"], r["rule"]) for r in records] == [("proposal", "ALLOW", "ok")]


# ---- faults ----


def test_low_battery_denies_flight_but_rtl_still_works(airborne):
    airborne.vehicle.inject_low_battery(10.0)
    answer = airborne.call("propose_goto_ned", north_m=10, east_m=0, alt_m=10)
    assert (answer["verdict"], answer["rule"]) == ("DENY", "battery_floor")
    assert airborne.call("trigger_rtl")["outcome"] == "rtl_mode_confirmed"
    assert airborne.vehicle.calls == [("takeoff", 10.0), ("rtl",)]
    assert airborne.vehicle.mode == "RTL"


def test_takeoff_is_denied_on_low_battery_bad_ekf_or_no_gps(tmp_path):
    for inject, rule in [("inject_low_battery", "battery_floor"), ("inject_ekf_failure", "ekf_unhealthy"),
                         ("inject_gps_loss", "gps_fix"), ("inject_stale_telemetry", "telemetry_stale")]:
        flight = Flight(tmp_path / rule)
        getattr(flight.vehicle, inject)()
        answer = flight.call("propose_takeoff", alt_m=10)
        assert (answer["verdict"], answer["rule"]) == ("DENY", rule)
        assert flight.vehicle.calls == []
        assert flight.records("proposal")[-1]["rule"] == rule


def test_lost_telemetry_fails_closed_and_rtl_is_still_sent(airborne):
    airborne.vehicle.inject_telemetry_loss()
    assert airborne.call("get_telemetry") == {"error": "telemetry unavailable"}
    answer = airborne.call("propose_goto_ned", north_m=10, east_m=0, alt_m=10)
    assert (answer["verdict"], answer["rule"]) == ("DENY", "telemetry_missing")
    assert airborne.records("proposal")[-1]["telemetry"] is None
    assert airborne.call("trigger_rtl")["verdict"] == "ALLOW"
    assert airborne.vehicle.calls == [("takeoff", 10.0), ("rtl",)]


# ---- an approved grid is gated again before every leg ----


def test_ekf_failure_in_the_middle_of_a_grid_aborts_to_rtl(airborne):
    # Leg 1 is 20 m at 2 m/s. The EKF fails 5 s into the mission, so the check before leg 2 says no.
    airborne.vehicle.inject_ekf_failure(at_clock_s=airborne.vehicle.clock_s + 5.0)
    waypoints = [waypoint(20, 0), waypoint(20, 20), waypoint(0, 20)]
    answer = airborne.call("propose_inspection_grid", waypoints=waypoints)
    assert answer["verdict"] == "ALLOW"  # the plan was valid when it was proposed
    assert answer["outcome"].startswith("aborted, RTL commanded (before waypoint 1: ekf_unhealthy")
    assert (answer["legs_flown"], answer["abort_rule"]) == (1, "ekf_unhealthy")
    assert airborne.vehicle.calls == [("takeoff", 10.0), ("goto_ned", 20.0, 0.0, 10.0, 2.0), ("rtl",)]
    outcome = airborne.records("outcome")[-1]
    assert (outcome["status"], outcome["abort_rule"]) == (answer["outcome"], "ekf_unhealthy")
    trigger = outcome["abort_trigger_telemetry"]
    assert (trigger["ekf_ok"], trigger["mode"], trigger["north_m"]) == (False, "GUIDED", 20.0)
    assert outcome["telemetry"]["mode"] == "RTL"  # the state after the abort, next to the state that caused it
    assert [(r["index"], r["verdict"], r["rule"]) for r in airborne.records("leg")] == [
        (0, "ALLOW", "ok"), (1, "DENY", "ekf_unhealthy"),
    ]


def test_battery_reaching_the_floor_in_the_middle_of_a_grid_aborts_to_rtl(tmp_path):
    flight = Flight(tmp_path, FakeVehicle(battery_pct=25.6))
    assert flight.call("propose_takeoff", alt_m=5)["verdict"] == "ALLOW"  # 2 s climb: 25.5 % left
    answer = flight.call("propose_inspection_grid", waypoints=[waypoint(30, 0, 5), waypoint(30, 30, 5)])  # leg 1: 15 s
    assert answer["outcome"].startswith("aborted, RTL commanded (before waypoint 1: battery_floor")
    assert flight.vehicle.calls == [("takeoff", 5.0), ("goto_ned", 30.0, 0.0, 5.0, 2.0), ("rtl",)]
    assert flight.records("outcome")[-1]["abort_trigger_telemetry"]["battery_pct"] == pytest.approx(24.75)


def test_a_short_arrival_cannot_stretch_a_boundary_length_leg_past_the_step_limit(airborne):
    # Planned: (0,0) -> (30,0) -> (30,40). The second leg is exactly 40 m, the step limit.
    waypoints = [waypoint(30, 0), waypoint(30, 40)]
    airborne.vehicle.arrival_shortfall_m = 0.5  # the vehicle stops at (29.5, 0): the real leg is 40.003 m
    answer = airborne.call("propose_inspection_grid", waypoints=waypoints)
    assert answer["verdict"] == "ALLOW"
    assert answer["outcome"].startswith("aborted, RTL commanded (before waypoint 1: step_distance")
    assert answer["legs_flown"] == 1
    assert airborne.vehicle.calls == [("takeoff", 10.0), ("goto_ned", 30.0, 0.0, 10.0, 2.0), ("rtl",)]
    legs = airborne.records("leg")
    assert [(r["verdict"], r["rule"]) for r in legs] == [("ALLOW", "ok"), ("DENY", "step_distance")]
    assert legs[1]["telemetry"]["north_m"] == pytest.approx(29.5)


def test_the_same_boundary_grid_completes_when_the_arrival_is_exact(airborne):
    answer = airborne.call("propose_inspection_grid", waypoints=[waypoint(30, 0), waypoint(30, 40)])
    assert (answer["outcome"], answer["legs_flown"]) == ("completed", 2)


@pytest.mark.parametrize("mode", ["LAND", "RTL", "BRAKE", "STABILIZE", "LOITER", "ALT_HOLD", "POSHOLD"])
def test_abort_respects_a_failsafe_or_pilot_mode_and_sends_no_rtl(airborne, mode):
    after_first_leg(airborne.vehicle, lambda: airborne.vehicle.inject_mode_change(mode))
    answer = airborne.call("propose_inspection_grid", waypoints=[waypoint(20, 0), waypoint(20, 20)])
    assert answer["outcome"].startswith(f"aborted, no RTL sent: vehicle is already in {mode} mode (before waypoint 1: flight_mode")
    assert answer["legs_flown"] == 1
    assert ("rtl",) not in airborne.vehicle.calls
    assert airborne.vehicle.mode == mode
    outcome = airborne.records("outcome")[-1]
    assert outcome["abort_trigger_telemetry"]["mode"] == mode


def test_abort_sends_no_rtl_to_a_disarmed_vehicle(airborne):
    after_first_leg(airborne.vehicle, lambda: setattr(airborne.vehicle, "armed", False))
    answer = airborne.call("propose_inspection_grid", waypoints=[waypoint(20, 0), waypoint(20, 20)])
    assert answer["outcome"].startswith("aborted, no RTL sent: vehicle is disarmed (before waypoint 1: armed_state")
    assert answer["abort_rule"] == "armed_state"
    assert ("rtl",) not in airborne.vehicle.calls
    assert airborne.records("outcome")[-1]["abort_trigger_telemetry"]["armed"] is False


@pytest.mark.parametrize("tool,arguments", [
    ("propose_goto_ned", {"north_m": 10, "east_m": 0, "alt_m": 10}),
    ("propose_inspection_grid", {"waypoints": [waypoint(10, 0)]}),
])
def test_observed_takeover_survives_loss_of_the_followup_sample(airborne, tool, arguments):
    trigger = {"mode": "LOITER", "armed": True, "alt_m": 10.0}
    def takeover(*args):
        airborne.vehicle.inject_telemetry_loss()
        raise FlightModeChanged("LOITER", trigger)

    airborne.vehicle.goto_ned = takeover
    rtl_calls = []
    airborne.vehicle.rtl = lambda: rtl_calls.append(True)
    answer = airborne.call(tool, **arguments)
    assert answer["abort_rule"] == "flight_mode" and rtl_calls == []
    assert airborne.records("outcome")[-1]["abort_trigger_telemetry"] == trigger


@pytest.mark.parametrize("tool,arguments", [
    ("propose_goto_ned", {"north_m": 10, "east_m": 0, "alt_m": 10}),
    ("propose_inspection_grid", {"waypoints": [waypoint(10, 0)]}),
])
def test_observed_disarm_survives_loss_of_the_followup_sample(airborne, tool, arguments):
    trigger = {"mode": "GUIDED", "armed": False, "alt_m": 0.2}
    def disarm(*args):
        airborne.vehicle.inject_telemetry_loss()
        raise VehicleDisarmed("vehicle disarmed during goto_ned", trigger)

    airborne.vehicle.goto_ned = disarm
    rtl_calls = []
    airborne.vehicle.rtl = lambda: rtl_calls.append(True)
    answer = airborne.call(tool, **arguments)
    assert answer["outcome"] == "aborted, no RTL sent: vehicle disarmed during goto_ned"
    assert answer["abort_rule"] == "armed_state" and rtl_calls == []
    outcome = airborne.records("outcome")[-1]
    assert outcome["abort_trigger_telemetry"] == trigger and outcome["telemetry"] is None


@pytest.mark.parametrize("claimed", [{"mode": "GUIDED", "armed": True}, {"mode": None, "armed": True}, {}, None])
def test_an_observation_that_shows_no_takeover_and_no_disarm_goes_through_the_normal_abort(airborne, claimed):
    """Only what the telemetry shows keeps the guard from commanding RTL, not the exception type."""
    def confused(*args):
        raise FlightStateChanged("adapter claims a state change", claimed)

    airborne.vehicle.goto_ned = confused
    answer = airborne.call("propose_goto_ned", north_m=10, east_m=0, alt_m=10)
    assert answer["outcome"].startswith("aborted, RTL commanded (adapter error: FlightStateChanged")
    assert answer["abort_rule"] == airborne.records("outcome")[-1]["abort_rule"] == "adapter_error"
    assert airborne.vehicle.calls[-1] == ("rtl",)
    assert airborne.records("outcome")[-1]["abort_recheck_telemetry"]["mode"] == "GUIDED"


@pytest.mark.parametrize("armed,mode", [(True, "LOITER"), (False, "GUIDED")])
@pytest.mark.parametrize("on_recheck", [False, True])
def test_partial_heartbeat_between_legs_prevents_rtl(airborne, armed, mode, on_recheck):
    vehicle = airborne.vehicle
    partial = {**vehicle.telemetry(), "armed": armed, "mode": mode, "north_m": None, "age_s": None}
    samples = iter([None, partial] if on_recheck else [partial])
    after_first_leg(vehicle, lambda: setattr(vehicle, "telemetry", lambda: next(samples, None)))
    answer = airborne.call("propose_inspection_grid", waypoints=[waypoint(20, 0), waypoint(20, 20)])
    assert ("rtl",) not in vehicle.calls
    assert answer["legs_flown"] == 1 and answer["abort_rule"] == "telemetry_missing"
    assert answer["outcome"].startswith("aborted, no RTL sent")
    outcome = airborne.records("outcome")[-1]
    assert outcome["abort_recheck_telemetry" if on_recheck else "abort_trigger_telemetry"] == partial
    assert outcome["telemetry"] is None


def test_abort_commands_rtl_when_the_vehicle_state_is_unknown(airborne):
    after_first_leg(airborne.vehicle, airborne.vehicle.inject_telemetry_loss)
    answer = airborne.call("propose_inspection_grid", waypoints=[waypoint(20, 0), waypoint(20, 20)])
    assert answer["outcome"].startswith("aborted, RTL commanded (before waypoint 1: telemetry_missing")
    assert airborne.vehicle.calls[-1] == ("rtl",)
    assert airborne.records("outcome")[-1]["abort_trigger_telemetry"] is None


def test_a_stale_trigger_is_rechecked_and_a_fresh_land_mode_is_respected(airborne):
    # Before leg 2 the telemetry is stale and still says GUIDED. A new read is fresh and says LAND.
    stale, land = {"age_s": 30.0}, {"mode": "LAND"}
    after_first_leg(airborne.vehicle, lambda: script_telemetry(airborne.vehicle, stale, land, land))
    answer = airborne.call("propose_inspection_grid", waypoints=[waypoint(20, 0), waypoint(20, 20)])
    assert answer["outcome"].startswith("aborted, no RTL sent: vehicle is already in LAND mode (before waypoint 1: telemetry_stale")
    assert ("rtl",) not in airborne.vehicle.calls
    assert set(answer) == {"verdict", "rule", "reason", "outcome", "legs_flown", "abort_rule"}
    assert answer["abort_rule"] == "telemetry_stale"  # the rule that stopped the grid, whatever the vehicle did next
    outcome = airborne.records("outcome")[-1]
    assert (outcome["abort_trigger_telemetry"]["age_s"], outcome["abort_trigger_telemetry"]["mode"]) == (30.0, "GUIDED")
    assert (outcome["abort_recheck_telemetry"]["age_s"], outcome["abort_recheck_telemetry"]["mode"]) == (0.0, "LAND")


def test_a_stale_trigger_is_rechecked_and_rtl_is_sent_when_still_armed_in_guided(airborne):
    after_first_leg(airborne.vehicle, lambda: script_telemetry(airborne.vehicle, {"age_s": 30.0}))
    answer = airborne.call("propose_inspection_grid", waypoints=[waypoint(20, 0), waypoint(20, 20)])
    assert answer["outcome"].startswith("aborted, RTL commanded (before waypoint 1: telemetry_stale")
    assert airborne.vehicle.calls[-1] == ("rtl",)
    assert airborne.records("outcome")[-1]["abort_recheck_telemetry"]["mode"] == "GUIDED"


def test_when_the_recheck_is_stale_too_the_state_counts_as_unknown_and_rtl_is_sent(airborne):
    stale_land = {"age_s": 30.0, "mode": "LAND"}  # old data: it cannot prove a failsafe is in charge
    after_first_leg(airborne.vehicle, lambda: script_telemetry(airborne.vehicle, {"age_s": 30.0}, stale_land))
    answer = airborne.call("propose_inspection_grid", waypoints=[waypoint(20, 0), waypoint(20, 20)])
    assert answer["outcome"].startswith("aborted, RTL commanded (before waypoint 1: telemetry_stale")
    assert airborne.vehicle.calls[-1] == ("rtl",)


def test_a_fresh_trigger_is_not_read_again(airborne):
    after_first_leg(airborne.vehicle, lambda: airborne.vehicle.inject_mode_change("LAND"))
    airborne.call("propose_inspection_grid", waypoints=[waypoint(20, 0), waypoint(20, 20)])
    assert "abort_recheck_telemetry" not in airborne.records("outcome")[-1]


def test_adapter_error_during_a_command_aborts_to_rtl(airborne):
    def broken_goto(*args):
        raise TimeoutError("vehicle did not reach the target")

    airborne.vehicle.goto_ned = broken_goto
    answer = airborne.call("propose_goto_ned", north_m=10, east_m=0, alt_m=10)
    assert answer["verdict"] == "ALLOW"
    assert answer["outcome"].startswith("aborted, RTL commanded (adapter error: TimeoutError")
    assert answer["abort_rule"] == "adapter_error"
    assert airborne.vehicle.calls[-1] == ("rtl",)
    assert airborne.records("outcome")[-1]["abort_trigger_telemetry"]["mode"] == "GUIDED"


def test_adapter_error_inside_a_grid_reports_the_legs_already_flown(airborne):
    after_first_leg(airborne.vehicle, lambda: setattr(airborne.vehicle, "goto_ned", None))
    answer = airborne.call("propose_inspection_grid", waypoints=[waypoint(20, 0), waypoint(20, 20)])
    assert answer["outcome"].startswith("aborted, RTL commanded (adapter error at waypoint 1: TypeError")
    assert (answer["legs_flown"], answer["abort_rule"]) == (1, "adapter_error")


# ---- one call at a time ----


class OverlapDetector(FakeVehicle):
    """Fails the test if two threads are ever inside the vehicle at the same time."""

    def __init__(self):
        super().__init__()
        self.inside = 0
        self.overlaps = 0

    def _exclusive(self, method, *args):
        self.inside += 1
        if self.inside > 1:
            self.overlaps += 1
        time.sleep(0.001)
        try:
            return method(*args)
        finally:
            self.inside -= 1

    def telemetry(self):
        return self._exclusive(super().telemetry)

    def goto_ned(self, *args):
        return self._exclusive(super().goto_ned, *args)


def test_concurrent_proposals_are_serialized_and_the_audit_chain_stays_intact(tmp_path):
    vehicle = OverlapDetector()
    vehicle.takeoff(10.0)
    guard = Guard(vehicle, SafetyPolicy(), audit.AuditLog(tmp_path / "audit.jsonl"))
    answers = []

    def worker(number: int):
        for step in range(5):
            cmd = {"type": "goto_ned", "north_m": float(number), "east_m": float(step), "alt_m": 10.0, "speed_mps": 2.0}
            answers.append(guard.propose("propose_goto_ned", cmd))
            guard.telemetry()

    threads = [threading.Thread(target=worker, args=(number,)) for number in range(8)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()

    assert vehicle.overlaps == 0
    assert len(answers) == 40 and all(a["verdict"] == "ALLOW" and a["outcome"] == "completed" for a in answers)
    records = audit.read(tmp_path / "audit.jsonl")
    assert audit.verify(tmp_path / "audit.jsonl") == 80
    assert [r["event"] for r in records] == ["proposal", "outcome"] * 40  # no proposal split from its outcome


def test_concurrent_audit_appends_keep_the_chain_intact(tmp_path):
    log = audit.AuditLog(tmp_path / "audit.jsonl")
    threads = [
        threading.Thread(target=lambda n=n: [log.append({"event": "note", "writer": n, "i": i}) for i in range(25)])
        for n in range(8)
    ]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    assert audit.verify(tmp_path / "audit.jsonl") == 200
    assert [r["seq"] for r in audit.read(tmp_path / "audit.jsonl")] == list(range(200))


# ---- policy loading ----


def test_a_custom_policy_is_reported_and_enforced(tmp_path):
    flight = Flight(tmp_path, policy=SafetyPolicy(max_radius_m=15.0, max_alt_m=8.0))
    assert flight.call("get_safety_policy")["max_radius_m"] == 15.0
    assert flight.call("propose_takeoff", alt_m=10)["rule"] == "altitude_bounds"
    assert flight.call("propose_takeoff", alt_m=8)["verdict"] == "ALLOW"
    assert flight.call("propose_goto_ned", north_m=16, east_m=0, alt_m=8)["rule"] == "geofence"


def test_shipped_policy_loads():
    policy = load_policy(Path(__file__).resolve().parents[1] / "examples/policy-tight.json")
    assert (policy.max_radius_m, policy.max_speed_mps, policy.max_waypoints) == (25, 3, 10)


def test_policy_file_overrides_the_defaults(tmp_path):
    path = tmp_path / "policy.json"
    path.write_text('{"max_radius_m": 20, "max_speed_mps": 3.5, "max_waypoints": 5}', encoding="utf-8")
    assert load_policy(path) == SafetyPolicy(max_radius_m=20, max_speed_mps=3.5, max_waypoints=5)


@pytest.mark.parametrize("text,message", [
    ('{"max_radius_m": NaN}', "NaN"),
    ('{"max_radius_m": Infinity}', "Infinity"),
    ('{"max_alt_m": -Infinity}', "-Infinity"),
    ('{"max_radius_m": 1e999}', "finite"),
    ('{"max_radius_m": 1' + "0" * 400 + "}", "int too large"),  # an integer no float can hold
    ('{"max_radius": 50}', "unknown keys: max_radius"),
    ('{"max_radius_m": 50, "disable_gate": true}', "unknown keys: disable_gate"),
    ('{"max_radius_m": true}', "finite number"),
    ('{"max_waypoints": true}', "integers"),
    ('{"max_radius_m": "50"}', "finite number"),
    ('{"max_radius_m": null}', "finite number"),
    ('{"max_radius_m": 0}', "greater than zero"),
    ('{"max_speed_mps": -1}', "speed range"),
    ('{"min_speed_mps": 0}', "speed range"),
    ('{"min_alt_m": 40}', "min_alt_m"),
    ('{"min_alt_m": 0}', "min_alt_m"),
    ('{"min_alt_m": -1}', "min_alt_m"),
    ('{"min_battery_pct": 101}', "min_battery_pct"),
    ('{"min_gps_fix": 9}', "min_gps_fix"),
    ('[50]', "one JSON object"),
    ('{"max_radius_m": 10, "min_alt_m": 3, "max_radius_m": 500}', "repeats keys: max_radius_m$"),
    ('{"max_radius_m": 50', "Expecting"),
])
def test_a_doubtful_policy_file_stops_the_server_at_startup(tmp_path, text, message):
    path = tmp_path / "policy.json"
    path.write_text(text, encoding="utf-8")
    with pytest.raises(ValueError, match=message):
        load_policy(path)


def test_build_server_refuses_an_invalid_policy(tmp_path):
    with pytest.raises(ValueError, match="invalid safety policy"):
        build_server(FakeVehicle(), SafetyPolicy(max_radius_m=float("inf")), tmp_path / "audit.jsonl")
    assert not (tmp_path / "audit.jsonl").exists()


# ---- loopback-only connection strings ----


@pytest.mark.parametrize("url", [
    "udpin:127.0.0.1:14550", "udp:127.0.0.1:14550", "tcp:127.0.0.1:5760",
    "tcpin:localhost:5762", "udpin:localhost:1", "tcp:127.0.0.1:65535",
])
def test_loopback_endpoints_are_accepted(url):
    assert require_loopback_url(url) == url


@pytest.mark.parametrize("url", [
    "/dev/ttyUSB0", "/dev/ttyACM0", "/dev/tty.usbmodem1", "COM3", "com7", "serial:/dev/ttyUSB0:57600",
    "udpin:0.0.0.0:14550", "udpin:192.168.1.10:14550", "udpout:10.0.0.5:14550", "tcp:example.com:5760",
    "udpout:127.0.0.1:14551",  # cannot hear a heartbeat first, and pymavlink binds it to every interface on Windows
    "udpin:127.0.0.2:14550", "udpin:127.0.0.1.example.com:14550", "tcp:localhost.example.com:5760",
    "udpin:[::1]:14550", "udpin:127.0.0.1", "udpin:127.0.0.1:0", "udpin:127.0.0.1:65536", "udpin:127.0.0.1:port",
    "udpin:127.0.0.1:14550 ", " udpin:127.0.0.1:14550", "udpin:127.0.0.1:14550\n", "UDPIN:127.0.0.1:14550",
    "udpin:127.0.0.1:14550,udpout:10.0.0.5:14550", "udpbcast:127.0.0.1:14550", "mcast:", "", None, 14550,
])
def test_serial_ports_and_remote_hosts_are_refused(url):
    with pytest.raises(ValueError, match="refusing MAVLink endpoint"):
        require_loopback_url(url)


def test_the_command_line_refuses_a_non_loopback_vehicle_before_connecting(monkeypatch, tmp_path):
    arguments = ["sitl-mcp-guard", "--backend", "sitl", "--connect", "/dev/ttyUSB0", "--audit", str(tmp_path / "a.jsonl")]
    monkeypatch.setattr(sys, "argv", arguments)
    with pytest.raises(ValueError, match="refusing MAVLink endpoint '/dev/ttyUSB0'"):
        server.main()
    assert not (tmp_path / "a.jsonl").exists()


def test_a_second_server_is_refused_before_it_opens_the_vehicle_link(monkeypatch, tmp_path):
    # Connecting first would bind the same UDP port and take packets from the server that is flying.
    sitl_mavlink = pytest.importorskip("sitl_mcp_guard.adapters.sitl_mavlink")
    monkeypatch.setattr(sitl_mavlink, "SitlMavlinkVehicle", lambda *args: pytest.fail("connected to the vehicle"))
    path = tmp_path / "a.jsonl"
    monkeypatch.setattr(sys, "argv", ["sitl-mcp-guard", "--backend", "sitl", "--audit", str(path)])
    with audit.AuditLog(path), pytest.raises(SystemExit, match="already open for writing"):
        server.main()


# ---- audit log ----


def test_audit_chain_detects_edited_removed_and_reordered_lines(airborne):
    airborne.call("propose_goto_ned", north_m=200, east_m=0, alt_m=10)
    airborne.call("propose_goto_ned", north_m=10, east_m=0, alt_m=10)
    path = airborne.audit_path
    assert audit.verify(path) == 5
    lines = path.read_text(encoding="utf-8").splitlines()

    def rewrite(new_lines):
        path.write_bytes(("\n".join(new_lines) + "\n").encode("utf-8"))

    rewrite([lines[0].replace("ALLOW", "DENY"), *lines[1:]])
    with pytest.raises(ValueError, match="broken at line 2"):
        audit.verify(path)
    rewrite([lines[0], *lines[2:]])  # one line removed from the middle
    with pytest.raises(ValueError, match="broken at line 2"):
        audit.verify(path)
    rewrite([lines[0], lines[2], lines[1], *lines[3:]])  # two lines swapped
    with pytest.raises(ValueError, match="broken at line 2"):
        audit.verify(path)
    rewrite(lines[1:])  # the first line removed
    with pytest.raises(ValueError, match="broken at line 1"):
        audit.verify(path)
    rewrite(lines)
    assert audit.verify(path) == 5


def test_audit_chain_cannot_see_a_cut_off_tail_without_the_head_hash(airborne):
    airborne.call("propose_goto_ned", north_m=10, east_m=0, alt_m=10)
    path = airborne.audit_path
    count, head = audit.scan(path)
    lines = path.read_text(encoding="utf-8").splitlines()
    path.write_bytes(("\n".join(lines[:-2]) + "\n").encode("utf-8"))
    shorter_count, shorter_head = audit.scan(path)  # still a valid chain: this is the documented limit
    assert (shorter_count, count) == (2, 4)
    assert shorter_head != head  # a head hash recorded elsewhere does expose the cut


@pytest.mark.parametrize("damage,message", [
    (lambda data: data[:-1], "does not end with a newline"),
    (lambda data: data + b'{"seq": 2', "does not end with a newline"),
    (lambda data: data + b"[1, 2, 3]\n", "line 3 is not a JSON object"),
    (lambda data: data + b'"just a string"\n', "line 3 is not a JSON object"),
    (lambda data: data + b"not json\n", "line 3 is not valid JSON"),
    (lambda data: data + b"\n", "line 3 is not valid JSON"),
    (lambda data: data.replace(b"\n", b"\r\n"), "broken at line 2"),
])
def test_a_damaged_audit_file_is_refused_by_verify_and_by_a_new_writer(airborne, damage, message):
    path = airborne.audit_path
    airborne.stop()
    path.write_bytes(damage(path.read_bytes()))
    with pytest.raises(ValueError, match=message):
        audit.verify(path)
    with pytest.raises(ValueError, match=message):
        audit.AuditLog(path)  # a writer must not append to a file it cannot trust


@pytest.mark.parametrize("seq", ["true", "1.0", '"1"', "null", "[1]"])
def test_a_seq_that_is_not_a_real_integer_is_refused(airborne, seq):
    path = airborne.audit_path
    lines = path.read_text(encoding="utf-8").splitlines()
    assert '"seq": 1,' in lines[1]
    path.write_bytes(("\n".join([lines[0], lines[1].replace('"seq": 1,', f'"seq": {seq},')]) + "\n").encode("utf-8"))
    with pytest.raises(ValueError, match="line 2 has no integer seq"):
        audit.verify(path)


def test_a_line_without_seq_is_refused(airborne):
    path = airborne.audit_path
    lines = path.read_text(encoding="utf-8").splitlines()
    path.write_bytes(("\n".join([lines[0], lines[1].replace('"seq": 1, ', "")]) + "\n").encode("utf-8"))
    with pytest.raises(ValueError, match="line 2 has no integer seq"):
        audit.verify(path)


@pytest.mark.parametrize("constant", ["NaN", "Infinity", "-Infinity"])
def test_non_standard_json_numbers_in_the_log_are_refused(airborne, constant):
    path = airborne.audit_path
    lines = path.read_text(encoding="utf-8").splitlines()
    assert '"status": "completed"' in lines[1]
    path.write_bytes(("\n".join([lines[0], lines[1].replace('"status": "completed"', f'"status": {constant}')]) + "\n").encode("utf-8"))
    with pytest.raises(ValueError, match="line 2 is not valid JSON"):
        audit.verify(path)


def test_a_record_cannot_overwrite_the_chain_fields(tmp_path):
    path = tmp_path / "audit.jsonl"
    log = audit.AuditLog(path)
    log.append({"event": "note", "seq": 99, "ts": "never", "prev_sha256": "f" * 64})
    log.append({"event": "note", "seq": -1, "prev_sha256": None})
    records = audit.read(path)
    assert [r["seq"] for r in records] == [0, 1]
    assert records[0]["prev_sha256"] == audit.GENESIS and records[0]["ts"] != "never"
    assert audit.verify(path) == 2


def test_audit_log_is_appended_across_server_restarts(tmp_path):
    first = Flight(tmp_path)
    first.call("propose_takeoff", alt_m=10)
    first.stop()
    second = Flight(tmp_path, first.vehicle)  # a new server on the same audit file
    second.call("propose_goto_ned", north_m=10, east_m=0, alt_m=10)
    assert [r["seq"] for r in second.records()] == [0, 1, 2, 3]
    assert audit.verify(second.audit_path) == 4


def test_audit_verify_command(airborne, capsys):
    path = str(airborne.audit_path)
    count, head = audit.scan(path)
    assert audit.main(["verify", path]) == 0
    assert capsys.readouterr().out.strip() == f"OK: {path}: {count} records, chain intact, head sha256 {head}"

    airborne.audit_path.write_bytes(airborne.audit_path.read_bytes()[:-1])
    assert audit.main(["verify", path]) == 1
    assert "FAILED" in capsys.readouterr().err
    assert audit.main(["verify", str(airborne.audit_path) + ".missing"]) == 1
    assert audit.main(["verify"]) == 2
    assert audit.main(["check", path]) == 2


def test_audit_verify_runs_as_a_module(airborne):
    command = [sys.executable, "-m", "sitl_mcp_guard.audit", "verify", str(airborne.audit_path)]
    env = {**os.environ, "PYTHONPATH": str(Path(__file__).resolve().parents[1] / "src")}  # this checkout
    done = subprocess.run(command, capture_output=True, text=True, env=env)
    assert done.returncode == 0, done.stderr
    assert done.stdout.startswith("OK: ") and "2 records" in done.stdout
