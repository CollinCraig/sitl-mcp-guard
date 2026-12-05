"""Every rule of the safety gate, at and around its boundary. Pure function tests: no vehicle, no I/O."""

from __future__ import annotations

import math
from dataclasses import FrozenInstanceError, replace

import pytest

from sitl_mcp_guard.safety_gate import GateDecision, SafetyPolicy, evaluate, policy_problem

POLICY = SafetyPolicy()
NAN, INF = float("nan"), float("inf")
BAD_NUMBERS = [NAN, INF, -INF, None, "10", "abc", True, False, [10.0], {"v": 10.0}, 10 + 0j]


def telemetry(**changes) -> dict:
    """Healthy, armed, hovering 10 m above home. Tests change one field at a time."""
    base = {
        "north_m": 0.0,
        "east_m": 0.0,
        "alt_m": 10.0,
        "battery_pct": 80.0,
        "ekf_ok": True,
        "gps_fix": 3,
        "armed": True,
        "mode": "GUIDED",
        "age_s": 0.1,
    }
    return {**base, **changes}


def on_ground(**changes) -> dict:
    return telemetry(alt_m=0.0, armed=False, **changes)


def goto(north=10.0, east=0.0, alt=10.0, speed=2.0) -> dict:
    return {"type": "goto_ned", "north_m": north, "east_m": east, "alt_m": alt, "speed_mps": speed}


def grid(*points, speed=2.0) -> dict:
    waypoints = [{"north_m": n, "east_m": e, "alt_m": a} for n, e, a in points]
    return {"type": "inspection_grid", "waypoints": waypoints, "speed_mps": speed}


def assert_denied(decision: GateDecision, rule: str) -> None:
    assert decision.allowed is False
    assert decision.rule == rule, decision.reason
    assert decision.sanitized_cmd is None
    assert decision.reason


def assert_allowed(decision: GateDecision) -> None:
    assert decision.allowed is True, f"{decision.rule}: {decision.reason}"
    assert decision.rule == "ok"
    assert isinstance(decision.sanitized_cmd, dict)


# ---- happy paths and the sanitized command ----


def test_takeoff_allowed_from_the_ground():
    decision = evaluate({"type": "takeoff", "alt_m": 10}, on_ground())
    assert_allowed(decision)
    assert decision.sanitized_cmd == {"type": "takeoff", "alt_m": 10.0}


def test_goto_allowed_and_rebuilt_without_extra_keys():
    cmd = {**goto(10, 5, 12, 3), "frame": "GLOBAL", "disable_fence": True}
    decision = evaluate(cmd, telemetry())
    assert_allowed(decision)
    assert decision.sanitized_cmd == {
        "type": "goto_ned", "north_m": 10.0, "east_m": 5.0, "alt_m": 12.0, "speed_mps": 3.0,
    }


def test_grid_allowed_and_rebuilt_without_extra_keys():
    cmd = grid((10, 0, 10), (10, 10, 12))
    cmd["waypoints"][0]["loiter_s"] = 9999
    cmd["override"] = "yes"
    decision = evaluate(cmd, telemetry())
    assert_allowed(decision)
    assert decision.sanitized_cmd == {
        "type": "inspection_grid",
        "waypoints": [
            {"north_m": 10.0, "east_m": 0.0, "alt_m": 10.0},
            {"north_m": 10.0, "east_m": 10.0, "alt_m": 12.0},
        ],
        "speed_mps": 2.0,
    }


def test_integers_are_accepted_and_returned_as_floats():
    decision = evaluate(goto(10, 0, 10, 2), telemetry(battery_pct=80, north_m=0, age_s=0))
    assert_allowed(decision)
    assert all(type(decision.sanitized_cmd[k]) is float for k in ("north_m", "east_m", "alt_m", "speed_mps"))


def test_gate_is_deterministic_and_does_not_change_its_inputs():
    cmd, state = grid((10, 0, 10), (10, 10, 12)), telemetry()
    cmd_before, state_before = repr(cmd), repr(state)
    first, second = evaluate(cmd, state), evaluate(cmd, state)
    assert first == second
    assert (repr(cmd), repr(state)) == (cmd_before, state_before)


def test_a_decision_is_a_denial_unless_it_is_built_as_an_allow():
    assert_denied(GateDecision(), "no_decision")


def test_decision_and_policy_are_immutable():
    with pytest.raises(FrozenInstanceError):
        evaluate(goto(), telemetry()).allowed = True
    with pytest.raises(FrozenInstanceError):
        POLICY.max_radius_m = 1e9


# ---- malformed commands ----


@pytest.mark.parametrize("cmd", [None, "takeoff", 42, [], ["takeoff"], {}, {"type": None}, {"type": "land"},
                                 {"type": "GOTO_NED"}, {"type": ["rtl"]}, {"alt_m": 10}])
def test_malformed_or_unknown_command_is_denied(cmd):
    assert_denied(evaluate(cmd, telemetry()), "malformed_command")


def test_unknown_command_is_malformed_even_with_bad_telemetry():
    assert_denied(evaluate({"type": "land"}, None), "malformed_command")


# ---- non-finite and wrongly typed numbers ----


@pytest.mark.parametrize("bad", BAD_NUMBERS)
def test_takeoff_altitude_must_be_a_finite_number(bad):
    assert_denied(evaluate({"type": "takeoff", "alt_m": bad}, on_ground()), "non_finite")


def test_takeoff_without_altitude_is_denied():
    assert_denied(evaluate({"type": "takeoff"}, on_ground()), "non_finite")


@pytest.mark.parametrize("field", ["north_m", "east_m", "alt_m", "speed_mps"])
@pytest.mark.parametrize("bad", BAD_NUMBERS)
def test_goto_fields_must_be_finite_numbers(field, bad):
    assert_denied(evaluate({**goto(), field: bad}, telemetry()), "non_finite")


@pytest.mark.parametrize("field", ["north_m", "east_m", "alt_m", "speed_mps"])
def test_goto_with_a_missing_field_is_denied(field):
    cmd = goto()
    del cmd[field]
    assert_denied(evaluate(cmd, telemetry()), "non_finite")


def test_integer_too_large_for_a_float_is_denied_by_the_catch_all():
    assert_denied(evaluate(goto(north=10**400), telemetry()), "gate_error")


def test_an_exception_inside_the_gate_is_a_denial_not_a_crash():
    class Hostile(dict):
        def get(self, key, default=None):
            raise RuntimeError("boom")

    assert_denied(evaluate(Hostile(type="goto_ned"), telemetry()), "gate_error")
    assert_denied(evaluate(goto(), Hostile(telemetry())), "gate_error")


# ---- altitude bounds ----


@pytest.mark.parametrize("alt", [POLICY.min_alt_m, 10.0, POLICY.max_alt_m])
def test_altitude_inside_or_on_the_bounds_is_allowed(alt):
    assert_allowed(evaluate({"type": "takeoff", "alt_m": alt}, on_ground()))
    assert_allowed(evaluate(goto(north=0, alt=alt), telemetry()))


@pytest.mark.parametrize("alt", [POLICY.min_alt_m - 0.01, 0.0, -5.0, POLICY.max_alt_m + 0.01, 1e9])
def test_altitude_outside_the_bounds_is_denied(alt):
    assert_denied(evaluate({"type": "takeoff", "alt_m": alt}, on_ground()), "altitude_bounds")
    assert_denied(evaluate(goto(north=0, alt=alt), telemetry()), "altitude_bounds")
    assert_denied(evaluate(grid((0, 0, 10), (0, 0, alt)), telemetry()), "altitude_bounds")


# ---- geofence ----

# The fence tests use a policy without a step limit so only the fence decides.
FENCE_ONLY = replace(POLICY, max_step_m=1e6)


ON_THE_FENCE = [(50.0, 0.0), (-50.0, 0.0), (0.0, 50.0), (0.0, -50.0), (30.0, 40.0), (-30.0, -40.0)]


@pytest.mark.parametrize("north,east", ON_THE_FENCE)
def test_point_exactly_on_the_fence_is_allowed(north, east):
    assert math.hypot(north, east) == POLICY.max_radius_m
    assert_allowed(evaluate(goto(north, east), telemetry(), FENCE_ONLY))


@pytest.mark.parametrize("north,east", [(50.01, 0.0), (-50.01, 0.0), (0.0, 50.01), (0.0, -50.01), (30.01, 40.0),
                                         (36.0, 36.0), (200.0, 0.0), (1e12, 1e12)])
def test_point_outside_the_fence_is_denied(north, east):
    assert_denied(evaluate(goto(north, east), telemetry(), FENCE_ONLY), "geofence")
    assert_denied(evaluate(grid((north, east, 10)), telemetry(), FENCE_ONLY), "geofence")


def test_fence_is_a_circle_not_a_box():
    # (36, 36) is inside a 50 m box but 50.9 m from home.
    assert_denied(evaluate(goto(36, 36), telemetry(), FENCE_ONLY), "geofence")
    assert_allowed(evaluate(goto(35, 35), telemetry(), FENCE_ONLY))


def test_default_policy_denies_a_200_m_goto_as_geofence():
    assert_denied(evaluate(goto(north=200.0), telemetry()), "geofence")


# ---- step distance ----


def test_step_exactly_at_the_limit_is_allowed():
    assert_allowed(evaluate(goto(north=40.0), telemetry()))
    assert_allowed(evaluate(goto(north=24.0, east=32.0), telemetry()))  # 3-4-5 triangle: exactly 40 m


def test_step_over_the_limit_is_denied():
    assert_denied(evaluate(goto(north=40.01), telemetry()), "step_distance")
    assert_denied(evaluate(goto(north=30.0), telemetry(north_m=-30.0)), "step_distance")


def test_step_counts_the_vertical_part():
    # 39 m horizontal and 18 m up is a 42.95 m step.
    assert_denied(evaluate(goto(north=39.0, alt=28.0), telemetry()), "step_distance")
    assert_allowed(evaluate(goto(north=39.0, alt=10.0), telemetry()))


def test_grid_steps_are_measured_from_the_previous_waypoint():
    # Each point is within 40 m of the vehicle, but the second leg is 60 m long.
    assert_denied(evaluate(grid((30, 0, 10), (-30, 0, 10)), telemetry()), "step_distance")
    # Each leg is 40 m or less, although the last point is 45 m from the start.
    assert_allowed(evaluate(grid((40, 0, 10), (45, 0, 10)), telemetry()))


# ---- speed cap ----


@pytest.mark.parametrize("speed", [POLICY.min_speed_mps, 2.0, POLICY.max_speed_mps])
def test_speed_inside_or_on_the_cap_is_allowed(speed):
    assert_allowed(evaluate(goto(speed=speed), telemetry()))
    assert_allowed(evaluate(grid((10, 0, 10), speed=speed), telemetry()))


@pytest.mark.parametrize("speed", [POLICY.max_speed_mps + 0.01, 50.0, 1e9])
def test_speed_over_the_cap_is_denied(speed):
    assert_denied(evaluate(goto(speed=speed), telemetry()), "speed_cap")
    assert_denied(evaluate(grid((10, 0, 10), speed=speed), telemetry()), "speed_cap")


@pytest.mark.parametrize("speed", [POLICY.min_speed_mps - 0.001, 0.05, 1e-320, 0.0, -0.01, -2.0])
def test_speed_below_the_minimum_is_denied(speed):
    assert_denied(evaluate(goto(speed=speed), telemetry()), "speed_cap")
    assert_denied(evaluate(grid((10, 0, 10), speed=speed), telemetry()), "speed_cap")


# ---- inspection grid: the whole mission is validated up front ----


@pytest.mark.parametrize("waypoints", [[], None, "north", 5, {"north_m": 1}, ()])
def test_empty_or_malformed_waypoint_list_is_denied(waypoints):
    cmd = {"type": "inspection_grid", "waypoints": waypoints, "speed_mps": 2.0}
    assert_denied(evaluate(cmd, telemetry()), "empty_mission")


def test_grid_without_waypoints_key_is_denied():
    assert_denied(evaluate({"type": "inspection_grid", "speed_mps": 2.0}, telemetry()), "empty_mission")


@pytest.mark.parametrize("entry", [None, "10,0,10", 7, [10, 0, 10], (10, 0, 10)])
def test_waypoint_that_is_not_an_object_is_denied(entry):
    cmd = grid((10, 0, 10), (12, 0, 10))
    cmd["waypoints"][1] = entry
    assert_denied(evaluate(cmd, telemetry()), "malformed_command")


def test_mission_length_limit():
    points = [(float(i % 2), 0.0, 10.0) for i in range(POLICY.max_waypoints)]
    assert_allowed(evaluate(grid(*points), telemetry()))
    assert_denied(evaluate(grid(*points, (0.0, 0.0, 10.0)), telemetry()), "mission_too_long")


GOOD = (10.0, 0.0, 10.0)


@pytest.mark.parametrize("position", [0, 1, 2, 3])
@pytest.mark.parametrize("bad_point,rule", [
    ((NAN, 0.0, 10.0), "non_finite"),
    ((10.0, INF, 10.0), "non_finite"),
    ((10.0, 0.0, None), "non_finite"),
    ((10.0, 0.0, "10"), "non_finite"),
    ((10.0, 0.0, 1.0), "altitude_bounds"),
    ((10.0, 0.0, 31.0), "altitude_bounds"),
    ((49.0, 20.0, 10.0), "geofence"),
    ((-45.0, 0.0, 10.0), "step_distance"),
])
def test_one_bad_waypoint_anywhere_denies_the_whole_grid(position, bad_point, rule):
    points = [GOOD, GOOD, GOOD, GOOD]
    points[position] = bad_point
    decision = evaluate(grid(*points), telemetry())
    assert_denied(decision, rule)
    assert f"waypoint {position}" in decision.reason


# ---- vehicle health and fail-closed telemetry ----


def test_battery_at_the_floor_is_allowed_and_below_is_denied():
    assert_allowed(evaluate(goto(), telemetry(battery_pct=POLICY.min_battery_pct)))
    assert_denied(evaluate(goto(), telemetry(battery_pct=POLICY.min_battery_pct - 0.01)), "battery_floor")
    assert_denied(evaluate({"type": "takeoff", "alt_m": 10}, on_ground(battery_pct=10.0)), "battery_floor")
    assert_denied(evaluate(grid(GOOD), telemetry(battery_pct=0.0)), "battery_floor")


@pytest.mark.parametrize("ekf_ok", [False, None, 1, "true", 0])
def test_ekf_must_be_exactly_true(ekf_ok):
    assert_denied(evaluate(goto(), telemetry(ekf_ok=ekf_ok)), "ekf_unhealthy")
    assert_denied(evaluate({"type": "takeoff", "alt_m": 10}, on_ground(ekf_ok=ekf_ok)), "ekf_unhealthy")
    assert_denied(evaluate(grid(GOOD), telemetry(ekf_ok=ekf_ok)), "ekf_unhealthy")


@pytest.mark.parametrize("fix", [0, 1, 2, None, "3", 3.0, True, NAN])
def test_gps_fix_must_be_an_integer_of_at_least_3d(fix):
    assert_denied(evaluate(goto(), telemetry(gps_fix=fix)), "gps_fix")


@pytest.mark.parametrize("fix", [3, 4, 6, 8])
def test_gps_fix_3d_or_better_is_allowed(fix):
    assert_allowed(evaluate(goto(), telemetry(gps_fix=fix)))


@pytest.mark.parametrize("fix", [9, 255, 10**6])
def test_gps_fix_above_the_highest_mavlink_value_is_denied(fix):
    assert_denied(evaluate(goto(), telemetry(gps_fix=fix)), "gps_fix")


@pytest.mark.parametrize("battery", [100.01, 150.0, 1e9])
def test_battery_above_100_percent_is_denied_as_invalid(battery):
    assert_allowed(evaluate(goto(), telemetry(battery_pct=100.0)))
    assert_denied(evaluate(goto(), telemetry(battery_pct=battery)), "battery_floor")
    assert_denied(evaluate({"type": "takeoff", "alt_m": 10}, on_ground(battery_pct=battery)), "battery_floor")


def test_telemetry_age_limit():
    assert_allowed(evaluate(goto(), telemetry(age_s=0.0)))
    assert_allowed(evaluate(goto(), telemetry(age_s=POLICY.max_telemetry_age_s)))
    assert_denied(evaluate(goto(), telemetry(age_s=POLICY.max_telemetry_age_s + 0.01)), "telemetry_stale")
    assert_denied(evaluate(goto(), telemetry(age_s=-0.01)), "telemetry_stale")


@pytest.mark.parametrize("state", [None, {}, [], "ok", 42])
def test_missing_telemetry_fails_closed_for_every_gated_command(state):
    for cmd in ({"type": "takeoff", "alt_m": 10}, goto(), grid(GOOD), {"type": "continue_mission"}):
        assert_denied(evaluate(cmd, state), "telemetry_missing")


@pytest.mark.parametrize("field", ["north_m", "east_m", "alt_m", "battery_pct", "age_s", "armed"])
def test_each_missing_telemetry_field_fails_closed(field):
    state = telemetry()
    del state[field]
    assert_denied(evaluate(goto(), state), "telemetry_missing")


@pytest.mark.parametrize("field", ["ekf_ok", "gps_fix"])
def test_missing_health_field_fails_closed(field):
    state = telemetry()
    del state[field]
    assert evaluate(goto(), state).allowed is False


@pytest.mark.parametrize("field", ["north_m", "east_m", "alt_m", "battery_pct", "age_s"])
@pytest.mark.parametrize("bad", [NAN, INF, None, "5", True])
def test_non_finite_telemetry_number_fails_closed(field, bad):
    assert_denied(evaluate(goto(), telemetry(**{field: bad})), "telemetry_missing")


@pytest.mark.parametrize("armed", [None, 1, 0, "true"])
def test_armed_flag_must_be_a_real_bool(armed):
    assert_denied(evaluate(goto(), telemetry(armed=armed)), "telemetry_missing")


# ---- the policy itself is validated on every call ----

FLOAT_LIMITS = ["max_radius_m", "min_alt_m", "max_alt_m", "min_speed_mps", "max_speed_mps", "max_step_m",
                "min_battery_pct", "max_telemetry_age_s"]
ALL_LIMITS = [*FLOAT_LIMITS, "max_waypoints", "min_gps_fix"]


def assert_policy_refused(policy) -> None:
    for cmd, state in (({"type": "takeoff", "alt_m": 10}, on_ground()), (goto(), telemetry()),
                       (grid(GOOD), telemetry()), ({"type": "continue_mission"}, telemetry())):
        assert_denied(evaluate(cmd, state, policy), "invalid_policy")
    assert isinstance(policy_problem(policy), str)


@pytest.mark.parametrize("name", FLOAT_LIMITS)
@pytest.mark.parametrize("bad", [NAN, INF, -INF, None, "5", True, False])
def test_a_non_finite_or_wrongly_typed_policy_limit_is_refused(name, bad):
    assert_policy_refused(replace(POLICY, **{name: bad}))


@pytest.mark.parametrize("name", ["max_waypoints", "min_gps_fix"])
@pytest.mark.parametrize("bad", [NAN, INF, None, "3", True, 3.0])
def test_a_policy_count_that_is_not_an_integer_is_refused(name, bad):
    assert_policy_refused(replace(POLICY, **{name: bad}))


@pytest.mark.parametrize("name", ["max_radius_m", "max_alt_m", "max_speed_mps", "max_step_m", "max_telemetry_age_s",
                                  "max_waypoints"])
@pytest.mark.parametrize("bad", [0, -1])
def test_a_zero_or_negative_policy_maximum_is_refused(name, bad):
    assert_policy_refused(replace(POLICY, **{name: bad}))


@pytest.mark.parametrize("changes", [
    {"min_speed_mps": 0.0}, {"min_speed_mps": -0.1}, {"min_speed_mps": 5.01}, {"min_speed_mps": 1e-320, "max_speed_mps": 0.0},
    {"min_alt_m": 30.01}, {"min_alt_m": -5.0, "max_alt_m": -10.0},
    {"min_alt_m": 0.0}, {"min_alt_m": 0}, {"min_alt_m": -0.01}, {"min_alt_m": -5.0},
    {"min_battery_pct": -0.01}, {"min_battery_pct": 100.01},
    {"min_gps_fix": -1}, {"min_gps_fix": 9},
])
def test_an_inconsistent_policy_is_refused(changes):
    assert_policy_refused(replace(POLICY, **changes))


@pytest.mark.parametrize("policy", [None, {}, "default", 5, SafetyPolicy])
def test_something_that_is_not_a_policy_is_refused(policy):
    assert_policy_refused(policy)


def test_a_policy_limit_too_large_for_a_float_is_reported_not_raised():
    huge = replace(POLICY, max_radius_m=10**400)  # a real int: math.isfinite() raises OverflowError on it
    assert "OverflowError" in policy_problem(huge)
    assert_denied(evaluate(goto(), telemetry(), huge), "gate_error")


@pytest.mark.parametrize("changes", [
    {"min_speed_mps": 5.0}, {"min_alt_m": 30.0}, {"min_alt_m": 10.0, "max_alt_m": 10.0}, {"min_alt_m": 0.001},
    {"min_battery_pct": 0.0},
    {"min_battery_pct": 100.0}, {"min_gps_fix": 0}, {"min_gps_fix": 8}, {"max_waypoints": 1}, {"max_radius_m": 0.001},
])
def test_a_policy_on_its_own_limits_is_accepted(changes):
    policy = replace(POLICY, **changes)
    assert policy_problem(policy) is None
    assert evaluate(goto(), telemetry(), policy).rule != "invalid_policy"


def test_a_custom_policy_cannot_allow_a_takeoff_to_zero_or_below():
    for floor in (0.0, -2.0):
        policy = replace(POLICY, min_alt_m=floor)
        assert_denied(evaluate({"type": "takeoff", "alt_m": floor}, on_ground(), policy), "invalid_policy")
    lowest = replace(POLICY, min_alt_m=0.001)
    assert_allowed(evaluate({"type": "takeoff", "alt_m": 0.001}, on_ground(), lowest))
    assert_denied(evaluate({"type": "takeoff", "alt_m": 0.0}, on_ground(), lowest), "altitude_bounds")


def test_the_default_policy_is_valid_and_rtl_ignores_a_bad_policy():
    assert policy_problem(POLICY) is None
    assert_allowed(evaluate({"type": "rtl"}, None, replace(POLICY, max_radius_m=NAN)))
    assert_allowed(evaluate({"type": "rtl"}, None, None))


# ---- flight mode ----


@pytest.mark.parametrize("mode", ["RTL", "LAND", "LOITER", "STABILIZE", "BRAKE", "ALT_HOLD", "guided", "GUIDED ", "",
                                  None, 4, True, ["GUIDED"]])
def test_goto_grid_and_continue_need_guided_mode(mode):
    for cmd in (goto(), grid(GOOD), {"type": "continue_mission"}):
        assert_denied(evaluate(cmd, telemetry(mode=mode)), "flight_mode")


def test_missing_mode_is_denied():
    state = telemetry()
    del state["mode"]
    for cmd in (goto(), grid(GOOD), {"type": "continue_mission"}):
        assert_denied(evaluate(cmd, state), "flight_mode")


def test_takeoff_does_not_need_guided_mode():
    assert_allowed(evaluate({"type": "takeoff", "alt_m": 10}, on_ground(mode="STABILIZE")))


# ---- takeoff position ----


@pytest.mark.parametrize("north,east", ON_THE_FENCE)
def test_takeoff_on_the_fence_is_allowed(north, east):
    assert_allowed(evaluate({"type": "takeoff", "alt_m": 10}, on_ground(north_m=north, east_m=east)))


@pytest.mark.parametrize("north,east", [(50.01, 0.0), (0.0, -50.01), (36.0, 36.0), (500.0, 0.0)])
def test_takeoff_outside_the_fence_is_denied(north, east):
    assert_denied(evaluate({"type": "takeoff", "alt_m": 10}, on_ground(north_m=north, east_m=east)), "geofence")


# ---- armed state ----


def test_goto_and_grid_need_an_armed_vehicle():
    assert_denied(evaluate(goto(), telemetry(armed=False)), "armed_state")
    assert_denied(evaluate(grid(GOOD), telemetry(armed=False)), "armed_state")


def test_takeoff_is_denied_while_already_armed():
    assert_denied(evaluate({"type": "takeoff", "alt_m": 10}, telemetry(armed=True)), "armed_state")


def test_continue_mission_checks_health_and_armed_only():
    assert evaluate({"type": "continue_mission"}, telemetry()).sanitized_cmd == {"type": "continue_mission"}
    assert_denied(evaluate({"type": "continue_mission"}, telemetry(armed=False)), "armed_state")
    assert_denied(evaluate({"type": "continue_mission"}, telemetry(battery_pct=5.0)), "battery_floor")
    assert_denied(evaluate({"type": "continue_mission"}, telemetry(ekf_ok=False)), "ekf_unhealthy")


# ---- RTL escape hatch ----


@pytest.mark.parametrize("state", [
    None, {}, "garbage",
    telemetry(battery_pct=1.0), telemetry(ekf_ok=False), telemetry(gps_fix=0),
    telemetry(age_s=999.0), telemetry(armed=False), telemetry(north_m=NAN),
])
def test_rtl_is_always_allowed(state):
    decision = evaluate({"type": "rtl"}, state)
    assert_allowed(decision)
    assert decision.sanitized_cmd == {"type": "rtl"}


def test_rtl_drops_extra_keys():
    assert evaluate({"type": "rtl", "land_at": [999, 999]}, None).sanitized_cmd == {"type": "rtl"}


# ---- configurable policy ----


def test_a_tighter_policy_is_enforced():
    tight = SafetyPolicy(max_radius_m=20.0, max_alt_m=15.0, max_speed_mps=1.0, min_battery_pct=50.0)
    assert_denied(evaluate(goto(north=25.0, speed=1.0), telemetry(), tight), "geofence")
    assert_denied(evaluate(goto(alt=16.0, speed=1.0), telemetry(), tight), "altitude_bounds")
    assert_denied(evaluate(goto(speed=2.0), telemetry(), tight), "speed_cap")
    assert_denied(evaluate(goto(speed=1.0), telemetry(battery_pct=49.0), tight), "battery_floor")
    assert_allowed(evaluate(goto(north=20.0, speed=1.0), telemetry(), tight))
