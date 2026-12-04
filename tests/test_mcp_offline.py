"""End-to-end tests: a real MCP client session calls the server tools, the fake vehicle flies.

Each test checks three things: what the tool answered, what the vehicle was actually
asked to do, and what the audit log recorded.
"""

from __future__ import annotations

import asyncio
import json

import pytest
from mcp import Client

from sitl_mcp_guard import audit
from sitl_mcp_guard.adapters.fake_vehicle import FakeVehicle
from sitl_mcp_guard.safety_gate import SafetyPolicy
from sitl_mcp_guard.server import build_server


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
        "max_radius_m": 50.0, "min_alt_m": 2.0, "max_alt_m": 30.0, "max_speed_mps": 5.0, "max_step_m": 40.0,
        "max_waypoints": 20, "min_battery_pct": 25.0, "min_gps_fix": 3, "max_telemetry_age_s": 2.0,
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
    waypoints = [{"north_m": 20, "east_m": 0, "alt_m": 12}, {"north_m": 20, "east_m": 15, "alt_m": 12}]
    assert flight.call("propose_inspection_grid", waypoints=waypoints, speed_mps=3)["outcome"] == "completed"
    assert flight.call("trigger_rtl")["outcome"] == "completed"

    assert flight.vehicle.calls == [
        ("takeoff", 10.0),
        ("goto_ned", 10.0, 0.0, 10.0, 2.0),
        ("goto_ned", 20.0, 0.0, 12.0, 3.0),
        ("goto_ned", 20.0, 15.0, 12.0, 3.0),
        ("rtl",),
    ]
    assert flight.vehicle.armed is False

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
    outcomes = flight.records("outcome")
    assert [r["status"] for r in outcomes] == ["completed"] * 4
    assert (outcomes[2]["telemetry"]["north_m"], outcomes[2]["telemetry"]["east_m"]) == (20.0, 15.0)
    assert audit.verify(flight.audit_path) == 8


def test_denied_goto_never_reaches_the_vehicle_and_is_audited(airborne):
    calls_before = list(airborne.vehicle.calls)
    answer = airborne.call("propose_goto_ned", north_m=200, east_m=0, alt_m=10)
    assert answer["verdict"] == "DENY" and answer["rule"] == "geofence"
    assert "outcome" not in answer
    assert airborne.vehicle.calls == calls_before

    record = airborne.records("proposal")[-1]
    assert (record["verdict"], record["rule"], record["sanitized_cmd"]) == ("DENY", "geofence", None)
    assert record["proposal"] == {"type": "goto_ned", "north_m": 200.0, "east_m": 0.0, "alt_m": 10.0, "speed_mps": 2.0}
    assert record["telemetry"]["alt_m"] == 10.0
    assert len(airborne.records("outcome")) == 1  # only the takeoff ran


@pytest.mark.parametrize("arguments,rule", [
    ({"north_m": 10, "east_m": 0, "alt_m": 31}, "altitude_bounds"),
    ({"north_m": 10, "east_m": 0, "alt_m": 1}, "altitude_bounds"),
    ({"north_m": 10, "east_m": 0, "alt_m": 10, "speed_mps": 9}, "speed_cap"),
    ({"north_m": 45, "east_m": 0, "alt_m": 10}, "step_distance"),
    ({"north_m": 36, "east_m": 36, "alt_m": 10}, "geofence"),
])
def test_each_goto_limit_is_enforced_through_the_tool(airborne, arguments, rule):
    answer = airborne.call("propose_goto_ned", **arguments)
    assert (answer["verdict"], answer["rule"]) == ("DENY", rule)
    assert airborne.vehicle.calls == [("takeoff", 10.0)]
    assert airborne.records("proposal")[-1]["rule"] == rule


def test_grid_with_one_bad_waypoint_flies_nothing(airborne):
    waypoints = [
        {"north_m": 10, "east_m": 0, "alt_m": 10},
        {"north_m": 20, "east_m": 0, "alt_m": 10},
        {"north_m": 20, "east_m": 60, "alt_m": 10},  # outside the fence
        {"north_m": 10, "east_m": 10, "alt_m": 10},
    ]
    answer = airborne.call("propose_inspection_grid", waypoints=waypoints)
    assert (answer["verdict"], answer["rule"]) == ("DENY", "geofence")
    assert "waypoint 2" in answer["reason"]
    assert airborne.vehicle.calls == [("takeoff", 10.0)]
    assert (airborne.vehicle.north_m, airborne.vehicle.east_m) == (0.0, 0.0)


def test_nan_inside_a_waypoint_is_denied_and_the_audit_stays_strict_json(airborne):
    waypoints = [{"north_m": 10, "east_m": 0, "alt_m": 10}, {"north_m": float("nan"), "east_m": 0, "alt_m": 10}]
    answer = airborne.call("propose_inspection_grid", waypoints=waypoints)
    assert (answer["verdict"], answer["rule"]) == ("DENY", "non_finite")
    assert airborne.vehicle.calls == [("takeoff", 10.0)]

    def reject_constant(name):
        raise AssertionError(f"audit log contains the non-JSON token {name}")

    for line in airborne.audit_path.read_text(encoding="utf-8").splitlines():
        json.loads(line, parse_constant=reject_constant)


@pytest.mark.parametrize("tool,arguments", [
    ("propose_takeoff", {"alt_m": "high"}),
    ("propose_takeoff", {"alt_m": None}),
    ("propose_takeoff", {}),
    ("propose_goto_ned", {"north_m": [1], "east_m": 0, "alt_m": 10}),
    ("propose_inspection_grid", {"waypoints": "everywhere"}),
])
def test_call_rejected_by_the_mcp_schema_is_still_audited_as_a_deny(flight, tool, arguments):
    answer = flight.call(tool, **arguments)
    assert "error" in answer
    assert flight.vehicle.calls == []
    record = flight.records("proposal")[-1]
    assert (record["tool"], record["verdict"], record["rule"]) == (tool, "DENY", "rejected_before_gate")
    assert record["proposal"] == arguments


def test_low_battery_denies_flight_but_rtl_still_works(airborne):
    airborne.vehicle.inject_low_battery(10.0)
    answer = airborne.call("propose_goto_ned", north_m=10, east_m=0, alt_m=10)
    assert (answer["verdict"], answer["rule"]) == ("DENY", "battery_floor")
    assert airborne.call("trigger_rtl")["outcome"] == "completed"
    assert airborne.vehicle.calls == [("takeoff", 10.0), ("rtl",)]
    assert airborne.vehicle.armed is False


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


def test_ekf_failure_in_the_middle_of_a_grid_aborts_to_rtl(airborne):
    # Leg 1 is 20 m at 2 m/s. The EKF fails 5 s into the mission, so the check before leg 2 says no.
    airborne.vehicle.inject_ekf_failure(at_clock_s=airborne.vehicle.clock_s + 5.0)
    waypoints = [{"north_m": 20, "east_m": 0, "alt_m": 10}, {"north_m": 20, "east_m": 20, "alt_m": 10},
                 {"north_m": 0, "east_m": 20, "alt_m": 10}]
    answer = airborne.call("propose_inspection_grid", waypoints=waypoints)
    assert answer["verdict"] == "ALLOW"  # the plan was valid when it was proposed
    assert answer["outcome"].startswith("aborted, RTL commanded (before waypoint 1: ekf_unhealthy")
    assert airborne.vehicle.calls == [("takeoff", 10.0), ("goto_ned", 20.0, 0.0, 10.0, 2.0), ("rtl",)]
    assert airborne.records("outcome")[-1]["status"] == answer["outcome"]


def test_battery_reaching_the_floor_in_the_middle_of_a_grid_aborts_to_rtl(tmp_path):
    flight = Flight(tmp_path, FakeVehicle(battery_pct=25.6))
    assert flight.call("propose_takeoff", alt_m=5)["verdict"] == "ALLOW"  # 2 s climb: 25.5 % left
    waypoints = [{"north_m": 30, "east_m": 0, "alt_m": 5}, {"north_m": 30, "east_m": 30, "alt_m": 5}]
    answer = flight.call("propose_inspection_grid", waypoints=waypoints)  # leg 1 takes 15 s: 24.75 % left
    assert answer["outcome"].startswith("aborted, RTL commanded (before waypoint 1: battery_floor")
    assert flight.vehicle.calls == [("takeoff", 5.0), ("goto_ned", 30.0, 0.0, 5.0, 2.0), ("rtl",)]


def test_adapter_error_during_a_command_aborts_to_rtl(airborne):
    def broken_goto(*args):
        raise TimeoutError("vehicle did not reach the target")

    airborne.vehicle.goto_ned = broken_goto
    answer = airborne.call("propose_goto_ned", north_m=10, east_m=0, alt_m=10)
    assert answer["verdict"] == "ALLOW"
    assert answer["outcome"].startswith("aborted, RTL commanded (adapter error: TimeoutError")
    assert airborne.vehicle.calls[-1] == ("rtl",)


def test_a_custom_policy_is_reported_and_enforced(tmp_path):
    flight = Flight(tmp_path, policy=SafetyPolicy(max_radius_m=15.0, max_alt_m=8.0))
    assert flight.call("get_safety_policy")["max_radius_m"] == 15.0
    assert flight.call("propose_takeoff", alt_m=10)["rule"] == "altitude_bounds"
    assert flight.call("propose_takeoff", alt_m=8)["verdict"] == "ALLOW"
    assert flight.call("propose_goto_ned", north_m=16, east_m=0, alt_m=8)["rule"] == "geofence"


def test_audit_chain_detects_an_edited_line_and_a_removed_line(airborne):
    airborne.call("propose_goto_ned", north_m=200, east_m=0, alt_m=10)
    assert audit.verify(airborne.audit_path) == 3
    lines = airborne.audit_path.read_text(encoding="utf-8").splitlines()

    edited = [lines[0], lines[1], lines[2].replace('"DENY"', '"ALLOW"')]
    airborne.audit_path.write_text("\n".join(edited) + "\n", encoding="utf-8")
    assert audit.verify(airborne.audit_path) == 3  # the last line has no successor to expose it yet
    airborne.audit_path.write_text("\n".join([lines[0].replace("ALLOW", "DENY"), *lines[1:]]) + "\n", encoding="utf-8")
    with pytest.raises(ValueError, match="line 2"):
        audit.verify(airborne.audit_path)
    airborne.audit_path.write_text("\n".join([lines[0], lines[2]]) + "\n", encoding="utf-8")
    with pytest.raises(ValueError, match="line 2"):
        audit.verify(airborne.audit_path)


def test_audit_log_is_appended_across_server_restarts(tmp_path):
    first = Flight(tmp_path)
    first.call("propose_takeoff", alt_m=10)
    second = Flight(tmp_path, first.vehicle)  # a new server on the same audit file
    second.call("propose_goto_ned", north_m=10, east_m=0, alt_m=10)
    assert [r["seq"] for r in second.records()] == [0, 1, 2, 3]
    assert audit.verify(second.audit_path) == 4
