"""Property-based tests (Hypothesis) for the safety gate, the audit chain and the signed checkpoint.

The other test files pin chosen cases. Each test here states a rule that must hold for every
input and lets Hypothesis search for a counterexample among generated commands, telemetry,
policies, audit records and tampered files.

The gate is compared with expected_command() below: a second statement of the rules, written
from the README and sharing no code with the gate.

A fixed set of a few dozen examples has gaps: one set of 50 never drew a height above the ceiling.
So what must be covered is not drawn. Every example of a limit test checks both ends of the
limit and the nearest float outside each (edges()), and the type, flag and policy tests run a
whole table of bad values against one command of every kind (allowed_calls()). Hypothesis adds
the values nobody thought of.

Runs are repeatable. Examples are derived from each test's own source (derandomize), no example
database is kept and there is no deadline. To search further with new random examples, multiply
every example budget, here by 50:

    SITL_MCP_GUARD_FUZZ=50 python -m pytest tests/test_properties.py
"""

from __future__ import annotations

import contextlib
import hashlib
import hmac
import io
import json
import math
import os
import re
from dataclasses import fields, replace
from pathlib import Path

import pytest
from hypothesis import HealthCheck, assume, event, example, given, settings
from hypothesis import strategies as st

from sitl_mcp_guard import audit
from sitl_mcp_guard.adapters.fake_vehicle import FakeVehicle
from sitl_mcp_guard.guard import Guard
from sitl_mcp_guard.safety_gate import GateDecision, SafetyPolicy, evaluate, policy_problem

FUZZ = int(os.environ.get("SITL_MCP_GUARD_FUZZ") or 0)


def budget(examples: int) -> settings:
    return settings(max_examples=examples * max(FUZZ, 1), derandomize=FUZZ == 0, database=None, deadline=None,
                    suppress_health_check=[HealthCheck.too_slow])


PURE = budget(30)  # no I/O: the gate
TABLE = budget(10)  # no I/O, and every example runs a whole table of cases against the gate
MEMORY = budget(20)  # the verifier on bytes in memory
DISK = budget(8)  # every example writes and reads real files

NAN, INF = float("nan"), float("inf")
TINY = 5e-324  # the smallest subnormal float
HUGE_INT = 10**400  # a real Python number that no float can hold
UNPRINTABLE_INT = 10**5000  # more digits than Python converts to text by default (4300)
TOO_BIG = [HUGE_INT, -HUGE_INT, UNPRINTABLE_INT]  # never listed in a strategy: Hypothesis prints listed values
NOT_A_NUMBER = [NAN, INF, -INF, None, True, False, "10", "", "nan", b"10", [10.0], (10.0,), {"v": 10.0}, 10 + 0j]

KINDS = ("rtl", "takeoff", "goto_ned", "inspection_grid", "continue_mission")
GATED = KINDS[1:]
POINT_KEYS = ("north_m", "east_m", "alt_m")
CMD_KEYS = ("type", *POINT_KEYS, "speed_mps", "waypoints")
STATE_NUMBERS = (*POINT_KEYS, "battery_pct", "age_s")
STATE_KEYS = (*STATE_NUMBERS, "ekf_ok", "gps_fix", "armed", "mode")
FLOAT_LIMITS = ("max_radius_m", "min_alt_m", "max_alt_m", "min_speed_mps", "max_speed_mps", "max_step_m",
                "min_battery_pct", "max_telemetry_age_s")
POLICY_FIELDS = tuple(field.name for field in fields(SafetyPolicy))
SHAPES = {"rtl": set(), "continue_mission": set(), "takeoff": {"alt_m"}, "goto_ned": {*POINT_KEYS, "speed_mps"},
          "inspection_grid": {"waypoints", "speed_mps"}}
DENIAL_RULES = {
    "malformed_command", "invalid_policy", "telemetry_missing", "telemetry_stale", "ekf_unhealthy", "gps_fix",
    "battery_floor", "armed_state", "flight_mode", "geofence", "non_finite", "altitude_bounds", "speed_cap",
    "empty_mission", "mission_too_long", "step_distance", "gate_error",
}  # fmt: skip


# ---- the rules, stated a second time ----


def number(value) -> float | None:
    """The float the gate works with, or None for anything that is not a finite int or float."""
    if type(value) not in (int, float):
        return None
    try:
        value = float(value)
    except OverflowError:
        return None
    return value if math.isfinite(value) else None


def policy_is_usable(policy) -> bool:
    if type(policy) is not SafetyPolicy:
        return False
    if any(number(getattr(policy, name)) is None for name in FLOAT_LIMITS):
        return False
    if type(policy.max_waypoints) is not int or type(policy.min_gps_fix) is not int:
        return False
    maxima = (policy.max_radius_m, policy.max_alt_m, policy.max_step_m, policy.max_telemetry_age_s, policy.max_waypoints)
    return (min(maxima) > 0 and 0 < policy.min_speed_mps <= policy.max_speed_mps
            and 0 < policy.min_alt_m <= policy.max_alt_m and 0 <= policy.min_battery_pct <= 100
            and 0 <= policy.min_gps_fix <= 8)


def expected_command(cmd, state, policy) -> dict | None:
    """What the adapter may be given for (cmd, state, policy), or None when the command must be denied."""
    if type(cmd) is not dict or cmd.get("type") not in KINDS:
        return None
    kind = cmd["type"]
    if kind == "rtl":
        return {"type": "rtl"}
    if not policy_is_usable(policy) or type(state) is not dict:
        return None
    north, east, height, battery, age = (number(state.get(name)) for name in STATE_NUMBERS)
    if None in (north, east, height, battery, age) or type(state.get("armed")) is not bool:
        return None
    fix = state.get("gps_fix")
    healthy = (0 <= age <= policy.max_telemetry_age_s and state.get("ekf_ok") is True and type(fix) is int
               and policy.min_gps_fix <= fix <= 8 and policy.min_battery_pct <= battery <= 100)
    if not healthy:
        return None
    if kind == "takeoff":
        alt = number(cmd.get("alt_m"))
        on_site = state["armed"] is False and math.hypot(north, east) <= policy.max_radius_m
        if on_site and alt is not None and policy.min_alt_m <= alt <= policy.max_alt_m:
            return {"type": "takeoff", "alt_m": alt}
        return None
    if state["armed"] is not True or state.get("mode") != "GUIDED":
        return None
    if kind == "continue_mission":
        return {"type": "continue_mission"}
    speed = number(cmd.get("speed_mps"))
    if speed is None or not policy.min_speed_mps <= speed <= policy.max_speed_mps:
        return None
    targets = [cmd] if kind == "goto_ned" else cmd.get("waypoints")
    if type(targets) is not list or not 1 <= len(targets) <= policy.max_waypoints:
        return None
    clean, previous = [], (north, east, height)
    for raw in targets:
        point = tuple(number(raw.get(key)) for key in POINT_KEYS) if type(raw) is dict else (None,)
        if None in point:
            return None
        inside = policy.min_alt_m <= point[2] <= policy.max_alt_m and math.hypot(point[0], point[1]) <= policy.max_radius_m
        if not inside or math.dist(point, previous) > policy.max_step_m:
            return None
        clean.append(dict(zip(POINT_KEYS, point)))
        previous = point
    if kind == "goto_ned":
        return {"type": "goto_ned", **clean[0], "speed_mps": speed}
    return {"type": "inspection_grid", "waypoints": clean, "speed_mps": speed}


def freeze(value):
    """A comparable copy that tells 1 from 1.0 from True and -0.0 from 0.0, and in which NaN equals itself."""
    if isinstance(value, dict):
        return ("dict", tuple(sorted(((freeze(key), freeze(item)) for key, item in value.items()), key=lambda pair: pair[0])))
    if isinstance(value, (list, tuple)):
        return (type(value).__name__, tuple(freeze(item) for item in value))
    if isinstance(value, SafetyPolicy):
        return ("policy", tuple(freeze(getattr(value, name)) for name in POLICY_FIELDS))
    if isinstance(value, float):
        return ("float", value.hex())
    if isinstance(value, int) and not isinstance(value, bool):
        return ("int", hex(value))  # hex() has no digit limit, repr() does
    return (type(value).__name__, repr(value))


def assert_well_formed(decision) -> None:
    assert type(decision) is GateDecision and type(decision.allowed) is bool
    assert type(decision.rule) is str and type(decision.reason) is str and decision.reason
    if decision.allowed:
        assert decision.rule == "ok"
        assert_only_known_keys_and_finite_floats(decision.sanitized_cmd)
    else:
        assert decision.rule in DENIAL_RULES, decision.rule
        assert decision.sanitized_cmd is None


def assert_only_known_keys_and_finite_floats(clean) -> None:
    assert type(clean) is dict and type(clean["type"]) is str
    assert set(clean) == {"type"} | SHAPES[clean["type"]]
    numbers = [clean[key] for key in clean if key not in ("type", "waypoints")]
    if "waypoints" in clean:
        assert type(clean["waypoints"]) is list and clean["waypoints"]
        for point in clean["waypoints"]:
            assert type(point) is dict and set(point) == set(POINT_KEYS)
            numbers.extend(point.values())
    assert all(type(item) is float and math.isfinite(item) for item in numbers)


def assert_verdict(decision, allowed: bool, rule: str) -> None:
    """Allowed, or denied by exactly this rule."""
    assert_well_formed(decision)
    assert decision.allowed is allowed, f"{decision.rule}: {decision.reason}"
    assert decision.rule == ("ok" if allowed else rule), decision.reason


def printable(value) -> bool:
    try:
        repr(value)
    except ValueError:  # an integer over Python's digit limit, alone or inside a list or a dict
        return False
    return True


def summary(decision) -> tuple:
    """A decision without its reason text, which may quote a number as it was spelled."""
    return decision.allowed, decision.rule, freeze(decision.sanitized_cmd)


# ---- generated inputs ----

finite = st.floats(allow_nan=False, allow_infinity=False)
too_big = st.sampled_from([400, -400, 5000]).map(lambda digits: 10**digits if digits > 0 else -(10**-digits))
not_a_number = st.sampled_from(NOT_A_NUMBER)
scalars = st.one_of(st.none(), st.booleans(), st.integers(-10**6, 10**6), st.floats(), st.text(max_size=6),
                    st.sampled_from([b"x", 1j]), too_big)
shallow = st.one_of(scalars, st.lists(scalars, max_size=2), st.dictionaries(st.text(max_size=3), scalars, max_size=2))
junk = st.one_of(scalars, st.lists(shallow, max_size=2), st.dictionaries(st.text(max_size=3), shallow, max_size=2))
ODDITIES = [*NOT_A_NUMBER, 0, 0.0, -0.0, TINY, -TINY, 2.2250738585072014e-308, 1.7e308, -1.7e308,
            "GUIDED", "RTL", "guided", *KINDS]
anything = st.one_of(st.floats(-600.0, 600.0), st.integers(-600, 600), st.floats(), st.sampled_from(ODDITIES), too_big, junk)
DROP = ...  # as a fault value: remove the key


@st.composite
def valid_policies(draw, sane: bool = False) -> SafetyPolicy:
    """A policy the gate accepts. sane keeps every limit between 0.01 and 500, otherwise any magnitude may appear."""
    size = st.floats(0.5, 500.0) if sane else st.one_of(st.floats(0.5, 500.0), st.floats(TINY, 1.7e308))
    lowest = 0.01 if sane else TINY
    max_alt, max_speed = draw(size), draw(size)
    return SafetyPolicy(
        max_radius_m=draw(size),
        min_alt_m=draw(st.floats(lowest, max_alt)),
        max_alt_m=max_alt,
        min_speed_mps=draw(st.floats(lowest, max_speed)),
        max_speed_mps=max_speed,
        max_step_m=draw(size),
        max_waypoints=draw(st.integers(1, 6)),
        min_battery_pct=draw(st.floats(0.0, 100.0)),
        min_gps_fix=draw(st.integers(0, 8)),
        max_telemetry_age_s=draw(size),
    )


sane_policies = valid_policies(sane=True)
# Fixed usable policies for the tests that do not need a new policy per example. Fields in order: max_radius_m,
# min_alt_m, max_alt_m, min_speed_mps, max_speed_mps, max_step_m, max_waypoints, min_battery_pct, min_gps_fix, max age.
MENU = (
    SafetyPolicy(),
    SafetyPolicy(max_radius_m=20.0, max_alt_m=15.0, max_speed_mps=1.0, min_battery_pct=50.0),
    SafetyPolicy(5, 1, 1, 2, 2, 3, 1, 100, 8, 1),  # whole numbers, every minimum equal to its maximum
    SafetyPolicy(TINY, TINY, TINY, TINY, TINY, TINY, 1, 0.0, 0, TINY),  # the smallest limits that are still above zero
    SafetyPolicy(1.7e308, 1e-300, 1.7e308, 1e-300, 1.7e308, 1.7e308, 6, 0.0, 0, 1.7e308),  # close to the largest float
    SafetyPolicy(max_radius_m=1e6, max_step_m=0.5),
)
menu_policies = st.sampled_from(MENU)


@st.composite
def doubtful_policies(draw):
    """A usable policy with up to two of its fields replaced by anything."""
    policy = draw(st.one_of(menu_policies, valid_policies()))
    for name, value in draw(st.lists(st.tuples(st.sampled_from(POLICY_FIELDS), anything), max_size=2)):
        policy = replace(policy, **{name: value})
    return policy


@st.composite
def valid_worlds(draw, policies=None, kinds=KINDS) -> tuple:
    """(cmd, state, policy) that the gate must allow: every point close enough to home and to every other point."""
    policy = draw(menu_policies if policies is None else policies)
    kind = draw(st.sampled_from(kinds))
    reach = min(policy.max_radius_m, policy.max_step_m / 3) / 2 * 0.7
    top = min(policy.max_alt_m, policy.min_alt_m + policy.max_step_m / 3)
    unit = st.floats(-1.0, 1.0)

    def point() -> dict:
        return {"north_m": draw(unit) * reach, "east_m": draw(unit) * reach, "alt_m": draw(st.floats(policy.min_alt_m, top))}

    state = {
        **point(),
        "battery_pct": draw(st.floats(policy.min_battery_pct, 100.0)),
        "ekf_ok": True,
        "gps_fix": draw(st.integers(policy.min_gps_fix, 8)),
        "armed": kind != "takeoff",
        "mode": "GUIDED",
        "age_s": draw(st.floats(0.0, policy.max_telemetry_age_s)),
    }
    cmd = {"type": kind}
    if kind == "takeoff":
        state.update(alt_m=0.0, mode=draw(st.sampled_from(["GUIDED", "STABILIZE", "LOITER"])))
        cmd["alt_m"] = draw(st.floats(policy.min_alt_m, policy.max_alt_m))
    elif kind == "goto_ned":
        cmd.update(point())
    elif kind == "inspection_grid":
        cmd["waypoints"] = [point() for _ in range(draw(st.integers(1, min(policy.max_waypoints, 4))))]
    if kind in ("goto_ned", "inspection_grid"):
        cmd["speed_mps"] = draw(st.floats(policy.min_speed_mps, policy.max_speed_mps))
    return cmd, state, policy


def faults(places):
    """One change to a world: (place, key, value)."""
    choices = {
        "cmd": st.tuples(st.just("cmd"), st.sampled_from(CMD_KEYS), st.one_of(anything, st.just(DROP))),
        "waypoint": st.tuples(st.just("waypoint"), st.sampled_from(POINT_KEYS), st.one_of(anything, st.just(DROP))),
        "state": st.tuples(st.just("state"), st.sampled_from(STATE_KEYS), st.one_of(anything, st.just(DROP))),
        "policy": st.tuples(st.just("policy"), st.sampled_from(POLICY_FIELDS), anything),
        "whole": st.tuples(st.just("whole"), st.sampled_from(["cmd", "state", "policy"]), junk),
    }
    return st.one_of([choices[place] for place in places])


@st.composite
def worlds(draw, policies=None, kinds=KINDS, places=("cmd", "waypoint", "state", "policy", "whole")) -> tuple:
    """A valid world with up to two faults: near the rules, where a wrong decision would hide."""
    cmd, state, policy = draw(valid_worlds(policies, kinds))
    for place, key, value in draw(st.lists(faults(places), max_size=2)):
        target = {"cmd": cmd, "state": state}.get(place)
        if place == "waypoint" and isinstance(cmd, dict) and isinstance(cmd.get("waypoints"), list):
            target = next((item for item in reversed(cmd["waypoints"]) if isinstance(item, dict)), None)
        if place == "whole":
            cmd, state, policy = (value if key == name else old for name, old in
                                  (("cmd", cmd), ("state", state), ("policy", policy)))
        elif place == "policy" and isinstance(policy, SafetyPolicy):
            policy = replace(policy, **{key: value})
        elif isinstance(target, dict) and value is DROP:
            target.pop(key, None)
        elif isinstance(target, dict):
            target[key] = value
    return cmd, state, policy


arbitrary_worlds = st.tuples(
    st.one_of(junk, st.dictionaries(st.sampled_from([*CMD_KEYS, "x"]), anything, max_size=6)),
    st.one_of(junk, st.dictionaries(st.sampled_from([*STATE_KEYS, "x"]), anything, max_size=9)),
    st.one_of(junk, valid_policies()),
)
unknown_keys = st.dictionaries(
    st.sampled_from(["frame", "disable_fence", "loiter_s", "override", "TYPE", "north", "alt", "speed", ""]), scalars, max_size=2,
)


def airborne(policy, north=0.0, east=0.0, alt=None, **changes) -> dict:
    """Healthy, armed and in GUIDED, at the lowest allowed height above home unless told otherwise."""
    state = {"north_m": north, "east_m": east, "alt_m": policy.min_alt_m if alt is None else alt, "battery_pct": 100.0,
             "ekf_ok": True, "gps_fix": 8, "armed": True, "mode": "GUIDED", "age_s": 0.0}
    return {**state, **changes}


def goto(north, east, alt, speed) -> dict:
    return {"type": "goto_ned", "north_m": north, "east_m": east, "alt_m": alt, "speed_mps": speed}


def grid(points, speed) -> dict:
    waypoints = [dict(zip(POINT_KEYS, point)) for point in points]
    return {"type": "inspection_grid", "waypoints": waypoints, "speed_mps": speed}


def stay(state, policy) -> dict:
    """A goto to where the vehicle already is: the step is zero, so only the limit under test can deny it."""
    return goto(state["north_m"], state["east_m"], state["alt_m"], policy.max_speed_mps)


def edges(low, high) -> tuple:
    """Both ends of [low, high] and the nearest float outside each end.

    The limit tests check all four in every example. Nothing about a limit is left to which values
    Hypothesis happens to draw: a fixed set of examples can miss one side of an edge.
    """
    return low, high, math.nextafter(low, -INF), math.nextafter(high, INF)


def around(low, high):
    """One more finite number for a limit test: an edge of [low, high], a value inside, or a value anywhere."""
    return st.one_of(st.sampled_from(edges(low, high)), st.floats(low, high), finite)


def allowed_calls(policy) -> list:
    """(cmd, state) for one command of each gated kind, every one of them allowed under this usable policy.

    A test that loops over these covers all four kinds in every example.
    """
    here, spot = airborne(policy), (0.0, 0.0, policy.min_alt_m)
    return [
        ({"type": "takeoff", "alt_m": policy.min_alt_m}, airborne(policy, alt=0.0, armed=False)),
        (stay(here, policy), here),
        (grid([spot, spot][:policy.max_waypoints], policy.max_speed_mps), here),
        ({"type": "continue_mission"}, here),
    ]


usable_policies = st.one_of(menu_policies, sane_policies)


# ---- safety gate: fail closed, for every input ----


@PURE
@given(worlds(policies=st.one_of(menu_policies, valid_policies())))
def test_gate_agrees_with_the_second_statement_of_the_rules_near_the_limits(world):
    decision, expected = evaluate(*world), expected_command(*world)
    assert_well_formed(decision)
    event("allowed" if expected else f"denied: {decision.rule}")
    assert decision.allowed is (expected is not None), f"{decision.rule}: {decision.reason}"
    assert freeze(decision.sanitized_cmd) == freeze(expected)


@PURE
@given(arbitrary_worlds)
def test_gate_agrees_with_the_second_statement_of_the_rules_on_arbitrary_values(world):
    decision, expected = evaluate(*world), expected_command(*world)
    assert_well_formed(decision)
    assert decision.allowed is (expected is not None), f"{decision.rule}: {decision.reason}"
    assert freeze(decision.sanitized_cmd) == freeze(expected)


@PURE
@given(st.one_of(worlds(), arbitrary_worlds))
def test_gate_never_changes_its_inputs_and_gives_the_same_answer_twice(world):
    before = freeze(world)
    first, second = evaluate(*world), evaluate(*world)
    assert freeze(world) == before
    assert first == second


@PURE
@given(valid_worlds(), st.data())
def test_an_allowed_command_is_rebuilt_from_known_keys_and_finite_floats_only(world, data):
    cmd, state, policy = world
    noisy = {**data.draw(unknown_keys), **cmd}
    if "waypoints" in cmd:
        noisy["waypoints"] = [{**data.draw(unknown_keys), **point} for point in cmd["waypoints"]]
    decision = evaluate(noisy, {**data.draw(unknown_keys), **state}, policy)
    assert_verdict(decision, True, "ok")
    clean = decision.sanitized_cmd
    assert freeze(clean) == freeze(expected_command(cmd, state, policy))  # each number is float(the proposed number)
    assert json.loads(json.dumps(clean, allow_nan=False)) == clean
    assert clean is not noisy
    if "waypoints" in clean:  # nothing is shared with the proposal, so a later edit of it cannot reach the adapter
        assert clean["waypoints"] is not noisy["waypoints"]
        assert all(mine is not theirs for mine, theirs in zip(clean["waypoints"], noisy["waypoints"]))
    assert evaluate(clean, state, policy) == replace(decision, sanitized_cmd=clean)  # sanitizing twice changes nothing


@PURE
@given(worlds(), st.data())
def test_unknown_keys_never_change_a_decision(world, data):
    cmd, state, policy = world
    noisy_cmd, noisy_state = cmd, state
    if type(cmd) is dict:
        noisy_cmd = {**data.draw(unknown_keys), **cmd}
        if type(cmd.get("waypoints")) is list:
            noisy_cmd["waypoints"] = [{**data.draw(unknown_keys), **item} if type(item) is dict else item
                                      for item in cmd["waypoints"]]
    if type(state) is dict:
        noisy_state = {**data.draw(unknown_keys), **state}
    assert evaluate(noisy_cmd, noisy_state, policy) == evaluate(cmd, state, policy)


@PURE
@example((goto(0.0, 0.0, 10.0, 2.0), airborne(SafetyPolicy(), gps_fix=3.0), SafetyPolicy()))
@given(worlds())
def test_a_whole_number_decides_the_same_as_an_integer_or_as_a_float(world):
    def as_integers(value):
        if type(value) is float and value.is_integer() and float(int(value)).hex() == value.hex():  # not -0.0
            return int(value)
        if type(value) is dict:
            return {key: as_integers(item) for key, item in value.items()}
        return [as_integers(item) for item in value] if type(value) is list else value

    cmd, state, policy = world
    respelled = policy
    if type(policy) is SafetyPolicy:
        respelled = replace(policy, **{name: as_integers(getattr(policy, name)) for name in FLOAT_LIMITS})
    numeric_state = state
    if type(state) is dict:
        numeric_state = {k: as_integers(v) if k in STATE_NUMBERS else v for k, v in state.items()}
    assert summary(evaluate(as_integers(cmd), numeric_state, respelled)) == summary(evaluate(cmd, state, policy))


BAD_NUMBERS = (*NOT_A_NUMBER, *TOO_BIG, DROP)  # DROP: the key is missing


def changed(holder: dict, key, value) -> dict:
    """A copy of holder with one key set to value, or without that key."""
    if value is DROP:
        return {name: item for name, item in holder.items() if name != key}
    return {**holder, key: value}


@TABLE
@given(valid_worlds(kinds=("takeoff",)), valid_worlds(kinds=("goto_ned",)), valid_worlds(kinds=("inspection_grid",)))
def test_one_bad_number_anywhere_in_a_command_denies_all_of_it(climb, leg, mission):
    for cmd, state, policy in (climb, leg, mission):
        assert_verdict(evaluate(cmd, state, policy), True, "ok")
        for bad in BAD_NUMBERS:  # every number of the command in turn, with every kind of bad value
            rule = "gate_error" if bad in TOO_BIG else "non_finite"
            for key in sorted(SHAPES[cmd["type"]] - {"waypoints"}):
                assert_verdict(evaluate(changed(cmd, key, bad), state, policy), False, rule)
            for index, point in enumerate(cmd.get("waypoints", [])):
                for key in POINT_KEYS:
                    waypoints = [*cmd["waypoints"]]
                    waypoints[index] = changed(point, key, bad)
                    assert_verdict(evaluate({**cmd, "waypoints": waypoints}, state, policy), False, rule)


@TABLE
@given(valid_worlds(usable_policies, GATED))
def test_one_bad_number_in_the_telemetry_denies_every_gated_command(world):
    drawn_cmd, drawn_state, policy = world
    for cmd, healthy in [(drawn_cmd, drawn_state), *allowed_calls(policy)]:
        for name in STATE_NUMBERS:
            for bad in BAD_NUMBERS:
                decision = evaluate(cmd, changed(healthy, name, bad), policy)
                assert_verdict(decision, False, "gate_error" if bad in TOO_BIG else "telemetry_missing")


FLAGS = ("ekf_ok", "armed", "gps_fix", "mode")
FLAG_VALUES = (True, False, None, 0, 1, 8, 9, 3.0, "GUIDED", "guided", " GUIDED", "GUIDED\n", "RTL", "", DROP)


@TABLE
@given(valid_worlds(usable_policies, GATED), anything)
def test_one_wrong_telemetry_flag_denies_with_its_own_rule(world, drawn):
    drawn_cmd, drawn_state, policy = world
    for cmd, healthy in [(drawn_cmd, drawn_state), *allowed_calls(policy)]:
        for name in FLAGS:
            for value in (*FLAG_VALUES, drawn):
                state = changed(healthy, name, value)
                value = None if value is DROP else value
                if name == "ekf_ok":
                    fine, rule = value is True, "ekf_unhealthy"
                elif name == "armed":
                    fine = value is (cmd["type"] != "takeoff")
                    rule = "armed_state" if type(value) is bool else "telemetry_missing"
                elif name == "gps_fix":
                    fine, rule = type(value) is int and policy.min_gps_fix <= value <= 8, "gps_fix"
                else:
                    fine, rule = cmd["type"] == "takeoff" or (type(value) is str and value == "GUIDED"), "flight_mode"
                decision = evaluate(cmd, state, policy)
                if not fine and decision.rule == "gate_error":  # a value the gate could not quote in its reason
                    assert not printable(value)
                    rule = "gate_error"
                assert_verdict(decision, fine, rule)


WRONG_TYPES = (None, True, 0, 1.5, "", "rtl", "takeoff", b"{}", [], (), set())


@TABLE
@given(usable_policies, junk)
def test_a_value_of_the_wrong_type_is_denied_by_the_rule_for_its_place_not_by_the_catch_all(policy, drawn):
    for cmd, state in allowed_calls(policy):
        for value in (*WRONG_TYPES, drawn):
            if type(value) is not dict:
                assert_verdict(evaluate(value, state, policy), False, "malformed_command")
                assert_verdict(evaluate(cmd, value, policy), False, "telemetry_missing")
            assert_verdict(evaluate(cmd, state, value), False, "invalid_policy")
            if not (type(value) is str and value in KINDS):  # the reason quotes the type, so it must be printable
                unknown = evaluate({**cmd, "type": value}, state, policy)
                assert_verdict(unknown, False, "malformed_command" if printable(value) else "gate_error")
            if cmd["type"] != "inspection_grid":
                continue
            if type(value) is not list or not value:
                assert_verdict(evaluate({**cmd, "waypoints": value}, state, policy), False, "empty_mission")
            if type(value) is not dict:
                for index in (0, len(cmd["waypoints"]) - 1):
                    waypoints = [*cmd["waypoints"]]
                    waypoints[index] = value
                    assert_verdict(evaluate({**cmd, "waypoints": waypoints}, state, policy), False, "malformed_command")
        if cmd["type"] == "inspection_grid":  # the right waypoints in the wrong container
            for container in (tuple(cmd["waypoints"]), dict(enumerate(cmd["waypoints"])), iter(cmd["waypoints"])):
                assert_verdict(evaluate({**cmd, "waypoints": container}, state, policy), False, "empty_mission")


@PURE
@given(st.one_of(junk, worlds(kinds=("rtl",)).map(lambda world: world[1])), st.one_of(junk, valid_policies()), unknown_keys)
def test_rtl_is_allowed_whatever_the_telemetry_and_the_policy_are(state, policy, extras):
    cmd = {**extras, "type": "rtl"}
    decision = evaluate(cmd, state, policy)
    assert_verdict(decision, True, "ok")
    assert decision.sanitized_cmd == {"type": "rtl"} and decision.sanitized_cmd is not cmd


# ---- safety gate: the policy ----

DEFAULT = SafetyPolicy()
DEFAULT_CALLS = [({"type": "takeoff", "alt_m": 10.0}, airborne(DEFAULT, alt=0.0, armed=False)),
                 (goto(10.0, 0.0, 10.0, 2.0), airborne(DEFAULT, alt=10.0)),
                 (grid([(10.0, 0.0, 10.0)], 2.0), airborne(DEFAULT, alt=10.0)),
                 ({"type": "continue_mission"}, airborne(DEFAULT, alt=10.0))]


@PURE
@example(replace(DEFAULT, max_radius_m=HUGE_INT))  # policy_problem() raised OverflowError here before the fix
@given(st.one_of(junk, doubtful_policies()))
def test_policy_problem_never_raises_and_an_unusable_policy_denies_every_gated_command(policy):
    problem = policy_problem(policy)
    usable = policy_is_usable(policy)
    assert (problem is None) is usable
    assert problem is None or (type(problem) is str and problem)
    for cmd, state in DEFAULT_CALLS:
        decision = evaluate(cmd, state, policy)
        assert_well_formed(decision)
        if usable:
            assert decision.rule not in ("invalid_policy", "gate_error")
        else:
            assert decision.allowed is False and decision.rule in ("invalid_policy", "gate_error")


def policy_faults(policy) -> list:
    """(field, value) pairs that each make this usable policy unusable: the README's list, one fault at a time.

    A limit that is not a finite number or is a bool, a maximum or a minimum speed or height that is
    not above zero, limits that contradict each other, and counts that are not plain integers in range.
    """
    def above(value):
        return math.nextafter(value, INF)

    def below(value):
        return math.nextafter(value, -INF)

    faults = [(name, bad) for name in FLOAT_LIMITS for bad in (NAN, INF, -INF, True, False, None, "1", HUGE_INT)]
    positive = ("max_radius_m", "max_alt_m", "max_step_m", "max_telemetry_age_s", "max_waypoints", "min_speed_mps", "min_alt_m")
    faults += [(name, bad) for name in positive for bad in (0, -1, -TINY)]
    faults += [
        ("min_speed_mps", above(policy.max_speed_mps)), ("max_speed_mps", below(policy.min_speed_mps)),
        ("min_alt_m", above(policy.max_alt_m)), ("max_alt_m", below(policy.min_alt_m)),
        ("min_battery_pct", -TINY), ("min_battery_pct", above(100.0)),
        ("min_gps_fix", -1), ("min_gps_fix", 9), ("min_gps_fix", True), ("min_gps_fix", 3.0), ("min_gps_fix", None),
        ("max_waypoints", True), ("max_waypoints", 2.0), ("max_waypoints", None), ("max_waypoints", "2"),
    ]  # fmt: skip
    return faults


@TABLE
@given(st.one_of(menu_policies, valid_policies()))
def test_one_unusable_limit_makes_the_policy_unusable_and_denies_every_gated_command(policy):
    assert policy_problem(policy) is None and policy_is_usable(policy)
    calls = allowed_calls(policy)
    for cmd, state in calls:
        assert_verdict(evaluate(cmd, state, policy), True, "ok")
    for name, bad in policy_faults(policy):
        faulty = replace(policy, **{name: bad})
        problem = policy_problem(faulty)
        assert type(problem) is str and problem, (name, bad)
        assert not policy_is_usable(faulty), (name, bad)  # the second statement of the rules says the same
        for cmd, state in calls:  # allowed under the policy without the fault
            assert_verdict(evaluate(cmd, state, faulty), False, "gate_error" if bad is HUGE_INT else "invalid_policy")
        assert_verdict(evaluate({"type": "rtl"}, calls[0][1], faulty), True, "ok")


@PURE
@given(worlds(policies=sane_policies, places=("cmd", "waypoint", "state")), st.data())
def test_a_looser_policy_never_denies_what_a_tighter_one_allows(world, data):
    cmd, state, tight = world
    more, less = st.floats(1.0, 4.0), st.floats(0.25, 1.0)
    loose = SafetyPolicy(
        max_radius_m=tight.max_radius_m * data.draw(more),
        min_alt_m=tight.min_alt_m * data.draw(less),
        max_alt_m=tight.max_alt_m * data.draw(more),
        min_speed_mps=tight.min_speed_mps * data.draw(less),
        max_speed_mps=tight.max_speed_mps * data.draw(more),
        max_step_m=tight.max_step_m * data.draw(more),
        max_waypoints=tight.max_waypoints + data.draw(st.integers(0, 3)),
        min_battery_pct=tight.min_battery_pct * data.draw(less),
        min_gps_fix=data.draw(st.integers(0, tight.min_gps_fix)),
        max_telemetry_age_s=tight.max_telemetry_age_s * data.draw(more),
    )
    strict = evaluate(cmd, state, tight)
    if strict.allowed:
        assert evaluate(cmd, state, loose) == strict


# ---- safety gate: every limit is exact, on both sides of its edge ----


@PURE
@given(sane_policies, st.data())
def test_the_altitude_band_is_exact_for_every_command(policy, data):
    for alt in (*edges(policy.min_alt_m, policy.max_alt_m), data.draw(around(policy.min_alt_m, policy.max_alt_m))):
        inside = policy.min_alt_m <= alt <= policy.max_alt_m
        here = airborne(policy, alt=alt)  # already at that height: the step is zero
        assert_verdict(evaluate(stay(here, policy), here, policy), inside, "altitude_bounds")
        assert_verdict(evaluate(grid([(0.0, 0.0, alt)], policy.max_speed_mps), here, policy), inside, "altitude_bounds")
        ground = airborne(policy, alt=0.0, armed=False)
        assert_verdict(evaluate({"type": "takeoff", "alt_m": alt}, ground, policy), inside, "altitude_bounds")


@PURE
@given(sane_policies, st.data())
def test_the_speed_window_is_exact(policy, data):
    here = airborne(policy)
    for speed in (*edges(policy.min_speed_mps, policy.max_speed_mps), data.draw(around(policy.min_speed_mps, policy.max_speed_mps))):
        inside = policy.min_speed_mps <= speed <= policy.max_speed_mps
        assert_verdict(evaluate({**stay(here, policy), "speed_mps": speed}, here, policy), inside, "speed_cap")
        assert_verdict(evaluate(grid([(0.0, 0.0, policy.min_alt_m)], speed), here, policy), inside, "speed_cap")


@PURE
@given(sane_policies, st.data())
def test_the_geofence_is_an_exact_circle_for_every_command(policy, data):
    radius = policy.max_radius_m
    distance, bearing = data.draw(around(-radius, radius)), data.draw(st.floats(0.0, 2 * math.pi))
    spots = [(distance * math.cos(bearing), distance * math.sin(bearing))]
    for edge in (*edges(-radius, radius), distance):  # on an axis hypot() is exact, so the edge itself is tested
        spots += [(edge, 0.0), (0.0, edge)]
    for north, east in spots:
        inside = math.hypot(north, east) <= radius
        here = airborne(policy, north, east)  # already there: the step is zero
        assert_verdict(evaluate(stay(here, policy), here, policy), inside, "geofence")
        assert_verdict(evaluate(grid([(north, east, policy.min_alt_m)], policy.max_speed_mps), here, policy), inside, "geofence")
        ground = airborne(policy, north, east, alt=0.0, armed=False)
        assert_verdict(evaluate({"type": "takeoff", "alt_m": policy.min_alt_m}, ground, policy), inside, "geofence")


@PURE
@given(sane_policies, st.data())
def test_the_step_limit_is_exact_and_counts_all_three_axes(policy, data):
    limit = policy.max_step_m
    offsets = [data.draw(st.tuples(st.floats(-limit, limit), st.floats(-limit, limit), st.floats(-limit, limit)))]
    for edge in (*edges(-limit, limit), data.draw(around(-limit, limit))):  # along one axis dist() is exact
        offsets += [(edge, 0.0, 0.0), (0.0, edge, 0.0), (0.0, 0.0, edge)]
    home = (0.0, 0.0, policy.min_alt_m)  # the target: inside the fence and the altitude band
    for offset in offsets:
        here = airborne(policy, offset[0], offset[1], policy.min_alt_m + offset[2])
        start = (here["north_m"], here["east_m"], here["alt_m"])
        near = math.dist(home, start) <= limit
        assert_verdict(evaluate(goto(*home, policy.max_speed_mps), here, policy), near, "step_distance")
        assert_verdict(evaluate(grid([home], policy.max_speed_mps), here, policy), near, "step_distance")
    # Two legs: each is measured from the waypoint before it, not from where the vehicle started.
    low, fast, here = policy.min_alt_m, policy.max_speed_mps, airborne(policy)
    short = replace(policy, max_step_m=min(limit, policy.max_radius_m), max_waypoints=max(policy.max_waypoints, 2))
    reach = short.max_step_m
    there_and_past_home = grid([(reach, 0.0, low), (-reach / 2, 0.0, low)], fast)  # the second leg is 1.5 limits long
    assert_verdict(evaluate(there_and_past_home, here, short), False, "step_distance")
    short = replace(short, max_step_m=min(limit, policy.max_radius_m / 2))
    reach = short.max_step_m
    twice_as_far = grid([(reach, 0.0, low), (2 * reach, 0.0, low)], fast)  # two legs of exactly one limit each
    assert_verdict(evaluate(twice_as_far, here, short), True, "ok")


@PURE
@given(sane_policies, st.data())
def test_the_telemetry_age_battery_and_gps_limits_are_exact(policy, data):
    oldest, floor = policy.max_telemetry_age_s, policy.min_battery_pct
    checks = [("age_s", age, 0 <= age <= oldest, "telemetry_stale") for age in (*edges(0.0, oldest), data.draw(around(0.0, oldest)))]
    checks += [("battery_pct", battery, floor <= battery <= 100, "battery_floor")
               for battery in (*edges(floor, 100.0), data.draw(around(floor, 100.0)))]
    checks += [("gps_fix", fix, policy.min_gps_fix <= fix <= 8, "gps_fix") for fix in range(-2, 12)]
    for name, value, fine, rule in checks:
        here = airborne(policy, **{name: value})
        assert_verdict(evaluate(stay(here, policy), here, policy), fine, rule)
        assert_verdict(evaluate({"type": "continue_mission"}, here, policy), fine, rule)
        ground = {**here, "armed": False}
        assert_verdict(evaluate({"type": "takeoff", "alt_m": policy.min_alt_m}, ground, policy), fine, rule)


@PURE
@given(sane_policies)
def test_the_mission_length_limit_is_exact(policy):
    here = airborne(policy)
    for count in range(policy.max_waypoints + 4):
        decision = evaluate(grid([(0.0, 0.0, policy.min_alt_m)] * count, policy.max_speed_mps), here, policy)
        assert_verdict(decision, 1 <= count <= policy.max_waypoints, "mission_too_long" if count else "empty_mission")


@PURE
@given(worlds(kinds=("inspection_grid",), places=("cmd", "waypoint", "state")))
def test_a_grid_is_allowed_exactly_when_each_leg_flown_in_order_would_be(world):
    cmd, state, policy = world
    assume(cmd.get("type") == "inspection_grid")
    waypoints = cmd.get("waypoints")
    listed = waypoints if type(waypoints) is list else []
    legs, position = [], state
    for raw in listed:
        leg_cmd = {**raw, "type": "goto_ned", "speed_mps": cmd.get("speed_mps")} if type(raw) is dict else raw
        legs.append(evaluate(leg_cmd, position, policy))
        if not legs[-1].allowed:
            break
        position = {**position, **{key: legs[-1].sanitized_cmd[key] for key in POINT_KEYS}}  # arrived at that waypoint
    well_shaped = type(waypoints) is list and 1 <= len(waypoints) <= policy.max_waypoints
    decision = evaluate(cmd, state, policy)
    assert decision.allowed is (well_shaped and all(leg.allowed for leg in legs))
    if decision.allowed:
        assert decision.sanitized_cmd["waypoints"] == [{key: leg.sanitized_cmd[key] for key in POINT_KEYS} for leg in legs]
    elif well_shaped:
        assert decision.rule == legs[-1].rule  # the grid is denied by the rule that stops the first bad leg


# ---- audit log and signed checkpoint ----

KEY = b"property test key"
CHAIN_FIELDS = ("seq", "ts", "prev_sha256")

json_scalars = st.one_of(st.none(), st.booleans(), st.integers(-10**9, 10**9), finite, st.text(max_size=6))
json_values = st.one_of(json_scalars, st.lists(json_scalars, max_size=2), st.dictionaries(st.text(max_size=3), json_scalars, max_size=2))
record_keys = st.one_of(st.sampled_from(["event", "verdict", "rule", "telemetry", *CHAIN_FIELDS]), st.text(max_size=4))
json_records = st.dictionaries(record_keys, json_values, max_size=2)


def logs(min_size: int = 1):
    return st.lists(json_records, min_size=min_size, max_size=3)


def stamp(tick: int) -> str:
    return f"2026-12-05T00:{tick // 60 % 60:02d}:{tick % 60:02d}.000+00:00"


def written(records) -> bytes:
    """The documented log format, built without the writer.

    One JSON object per line with sorted keys. Each line carries its position, a timestamp and
    the SHA-256 of the line before it, and those three replace same-named keys of the record.
    """
    head, lines = audit.GENESIS, []
    for seq, record in enumerate(records):
        entry = {**record, "seq": seq, "ts": stamp(seq + 1), "prev_sha256": head}
        lines.append(json.dumps(entry, sort_keys=True, allow_nan=False).encode("ascii"))
        head = hashlib.sha256(lines[-1]).hexdigest()
    return b"".join(line + b"\n" for line in lines)


def signature(data: bytes, key=KEY, ts: str = stamp(0)) -> bytes:
    """The documented checkpoint file for a log with these bytes, built without the signer."""
    key = key.encode("utf-8") if isinstance(key, str) else key
    count, head = data.count(b"\n"), head_of(data)
    payload = f"sitl-mcp-guard:audit-checkpoint:v1\n{count}\n{head}\n{ts}".encode()  # UTF-8
    fields_signed = {"version": 1, "record_count": count, "tail_sha256": head, "ts": ts,
                     "hmac_sha256": hmac.new(key, payload, hashlib.sha256).hexdigest()}
    return json.dumps(fields_signed, sort_keys=True).encode("ascii") + b"\n"


def lines_of(data: bytes) -> list[bytes]:
    return data.split(b"\n")[:-1]


def joined(lines) -> bytes:
    return b"".join(line + b"\n" for line in lines)


def head_of(data: bytes) -> str:
    lines = lines_of(data)
    return hashlib.sha256(lines[-1]).hexdigest() if lines else audit.GENESIS


def reported_line(message: str) -> int:
    return int(re.search(r"line (\d+)", message).group(1))


def broken(outcome) -> bool:
    return isinstance(outcome, str)


def answer(call, *arguments):
    """What the verifier returned, or the text of the ValueError it raised.

    Any other exception passes through and fails the test: that is itself a property.
    """
    try:
        return call(*arguments)
    except ValueError as exc:
        return str(exc)


class InMemory:
    """Stands in for a file path. The verifier reads a log or a checkpoint with one read_bytes() call."""

    data: bytes | None = None

    def read_bytes(self) -> bytes:
        if self.data is None:
            raise FileNotFoundError("no such file")
        return self.data


class Bench:
    """One audit log and its checkpoint, new for every example.

    The tampering tests give the verifier bytes in memory (chain, signed, sign, checkpoint): no
    disk access, so they do not depend on its speed. The tests of the writer, the command line
    and the guard use the real files log and sidecar (build, on_disk).
    """

    def __init__(self, folder):
        self.log = folder / "audit.jsonl"
        self.sidecar = audit.default_checkpoint_path(self.log)
        self.memory_log, self.memory_sidecar = InMemory(), InMemory()
        self.ticks = 0

    def now(self) -> str:
        self.ticks += 1
        return stamp(self.ticks)

    def sign(self, data: bytes, key=KEY) -> bytes:
        """Hold the checkpoint for these log bytes, as the real signer writes it."""
        self.memory_sidecar.data = signature(data, key)
        return data

    def checkpoint(self, data: bytes) -> None:
        self.memory_sidecar.data = data

    def chain(self, data: bytes):
        self.memory_log.data = data
        return answer(audit.scan, self.memory_log)

    def signed(self, data: bytes | None = None, key=KEY):
        if data is not None:
            self.memory_log.data = data
        return answer(audit.verify_checkpoint, self.memory_log, key, self.memory_sidecar)

    def empty(self) -> None:
        self.log.unlink(missing_ok=True)
        self.sidecar.unlink(missing_ok=True)
        self.ticks = 0

    def build(self, records, key=None) -> bytes:
        """Write records with the real writer into an empty log file. With a key every append is signed."""
        self.empty()
        with audit.AuditLog(self.log, checkpoint_key=key) as writer:  # one writer at a time: release the lock
            for record in records:
                writer.append(record)
        return self.log.read_bytes() if records else b""

    def on_disk(self, key=None):
        return answer(audit.scan, self.log) if key is None else answer(audit.verify_checkpoint, self.log, key)

    def cli(self) -> int:
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            return audit.main(["verify", str(self.log)])


@pytest.fixture(scope="module")
def bench(tmp_path_factory):
    """The audit module with its three ways out replaced: disk sync, the clock, and reading a file that is in memory.

    fsync is skipped because durability is not under test. The clock is a counter, so the bytes
    of a log depend only on its records.
    """
    workbench = Bench(tmp_path_factory.mktemp("properties"))
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(audit.os, "fsync", lambda descriptor: None)
        patch.setattr(audit, "_now", workbench.now)
        patch.setattr(audit, "Path", lambda path: path if isinstance(path, InMemory) else Path(path))
        yield workbench


@DISK
@given(logs(min_size=0))
def test_the_writer_and_the_signer_produce_exactly_the_documented_bytes(bench, records):
    data = bench.build(records)
    assert data == written(records)  # so the tampering tests below may start from written() and signature()
    if records:
        audit.write_checkpoint(bench.log, KEY)
        assert bench.sidecar.read_bytes() == signature(data, KEY, stamp(len(records) + 1))
        assert bench.on_disk() == bench.on_disk(KEY) == (len(records), head_of(data))


@DISK
@given(logs(min_size=2))
def test_a_keyed_writer_signs_every_append_and_a_checkpoint_verifies_only_the_length_it_signed(bench, records):
    bench.empty()
    writer, states = audit.AuditLog(bench.log, checkpoint_key=KEY), []
    for record in records:
        writer.append(record)
        states.append((bench.log.read_bytes(), bench.sidecar.read_bytes()))
    assert bench.on_disk(KEY) == (len(records), head_of(states[-1][0]))
    writer.close()  # one writer per log: the first one must let go before the next one opens
    with audit.AuditLog(bench.log, checkpoint_key=KEY) as resumed:  # a new writer picks the chain up
        resumed.append({"event": "resumed"})
    assert bench.on_disk(KEY)[0] == len(records) + 1
    lengths = range(1, len(states) + 1)
    for have, signed in ((have, signed) for have in lengths for signed in lengths):  # every log length with every checkpoint
        bench.checkpoint(states[signed - 1][1])
        outcome = bench.signed(states[have - 1][0])
        if have == signed:  # also true for an older pair put back together: the documented rollback limit
            assert outcome == (have, head_of(states[have - 1][0]))
        elif have < signed:
            assert outcome == f"audit log truncated: checkpoint expects {signed} records, log has {have}"
        else:
            assert f"log has {have} records, checkpoint covers {signed}" in outcome


def nested(depth: int) -> list:
    value: list = []
    for _ in range(depth):
        value = [value]
    return value


def cycle() -> list:
    loop: list = []
    loop.append(loop)
    return loop


# Values no JSON encoder takes as they are. Hypothesis cannot print some of them, so a record names them and the
# test builds them.
HOSTILE = {
    "@unprintable int": lambda: UNPRINTABLE_INT,
    "@unprintable int in a set": lambda: {UNPRINTABLE_INT},
    "@unprintable int as a key": lambda: {UNPRINTABLE_INT: 1, 2.5: [NAN], None: (INF, b"\xff")},
    "@not a number": lambda: [NAN, INF, -INF, {"inside": (NAN,)}],
    "@nested 70 deep": lambda: nested(70),
    "@nested 2000 deep": lambda: {"deep": nested(2000)},
    "@contains itself": cycle,
}
hostile_records = st.dictionaries(record_keys, st.one_of(junk, st.sampled_from(sorted(HOSTILE))), max_size=3)


def with_hostile_values(record: dict) -> dict:
    return {key: HOSTILE[item]() if isinstance(item, str) and item in HOSTILE else item for key, item in record.items()}


@DISK
@example([{"proposal": "@unprintable int"}])  # json.dumps() refused this integer before the fix, so nothing was logged
@example([{"proposal": "@nested 2000 deep"}])  # and this ended in a RecursionError
@example([{"proposal": "@contains itself"}])
@example([{"proposal": "@not a number"}, {"proposal": "@unprintable int as a key"}, {"proposal": "@nested 70 deep"}])
@given(st.lists(hostile_records, min_size=1, max_size=3))
def test_any_record_at_all_can_be_appended_and_read_back(bench, records):
    data = bench.build([with_hostile_values(record) for record in records], key=KEY)
    assert bench.on_disk() == bench.on_disk(KEY) == (len(records), head_of(data))
    for line in lines_of(data):  # every line is strict JSON in its one canonical spelling
        entry = json.loads(line.decode("ascii"), parse_constant=pytest.fail)
        assert json.dumps(entry, sort_keys=True, allow_nan=False).encode("ascii") == line


@MEMORY
@given(logs(), st.data())
def test_editing_one_field_of_a_record_is_detected(bench, records, data):
    lines = lines_of(bench.sign(written(records)))
    index = data.draw(st.integers(0, len(lines) - 1))
    entry = json.loads(lines[index])
    field = data.draw(st.sampled_from(sorted(entry)))
    entry[field] = data.draw(json_values.filter(lambda value: freeze(value) != freeze(entry[field])))
    lines[index] = json.dumps(entry, sort_keys=True).encode("ascii")
    tampered = joined(lines)
    chain, last = bench.chain(tampered), len(lines) - 1
    assert broken(bench.signed())  # with the checkpoint, every edit is caught
    if index < last or field in ("seq", "prev_sha256"):
        assert broken(chain) and reported_line(chain) in (index + 1, index + 2)
    else:  # the documented limit of the chain alone: nothing follows the last record
        assert chain == (len(lines), head_of(tampered))
        assert "the last record differs" in bench.signed()
    intact = lines_of(written(records))
    for index in range(len(intact)):  # in every example: each chain field of each line in turn
        entry = json.loads(intact[index])
        for field, value in (("seq", index + 1), ("seq", -1), ("prev_sha256", "f" * 64), ("ts", stamp(3599))):
            lines = [*intact]
            lines[index] = json.dumps({**entry, field: value}, sort_keys=True).encode("ascii")
            chain = bench.chain(joined(lines))
            assert broken(bench.signed()), (index, field)
            assert broken(chain) or (field == "ts" and index == last), (index, field)


@MEMORY
@given(logs(), st.sampled_from(["replace", "insert", "delete"]), st.binary(min_size=1, max_size=1), st.data())
def test_any_single_byte_change_is_detected(bench, records, change, byte, data):
    original = bench.sign(written(records))
    at = data.draw(st.integers(0, len(original) - 1))
    keep_from = at if change == "insert" else at + 1
    tampered = original[:at] + (b"" if change == "delete" else byte) + original[keep_from:]
    assume(tampered != original)
    chain, count = bench.chain(tampered), len(lines_of(original))
    assert broken(bench.signed())
    if original[:at].count(b"\n") < count - 1:  # the change is in a record that has a successor
        assert broken(chain)
    else:
        assert broken(chain) or chain == (count, head_of(tampered))


@MEMORY
@given(logs(min_size=2))
def test_removing_a_line_is_detected(bench, records):
    lines = lines_of(bench.sign(written(records)))
    for index in range(len(lines)):  # each line in turn
        shorter = joined(line for position, line in enumerate(lines) if position != index)
        chain = bench.chain(shorter)
        if index < len(lines) - 1:
            assert broken(chain) and reported_line(chain) == index + 1
            assert broken(bench.signed())
        else:  # complete records cut off the end: only the checkpoint sees it
            assert chain == (len(lines) - 1, head_of(shorter))
            assert bench.signed() == f"audit log truncated: checkpoint expects {len(lines)} records, log has {len(lines) - 1}"


@MEMORY
@given(logs(min_size=2))
def test_swapping_or_repeating_lines_is_detected(bench, records):
    intact = lines_of(bench.sign(written(records)))
    count = len(intact)
    for first in range(count):
        for second in range(first + 1, count):  # every pair of lines swapped
            lines = [*intact]
            lines[first], lines[second] = lines[second], lines[first]
            assert broken(bench.chain(joined(lines))) and broken(bench.signed()), (first, second)
        for position in range(count + 1):  # every line repeated at every position
            lines = [*intact]
            lines.insert(position, intact[first])
            assert broken(bench.chain(joined(lines))) and broken(bench.signed()), (first, position)


@MEMORY
@given(logs(), st.data())
def test_cutting_the_log_at_any_byte_is_detected(bench, records, data):
    original = bench.sign(written(records))
    count, cuts = len(lines_of(original)), {0, data.draw(st.integers(0, len(original) - 1))}
    end = 0
    for line in lines_of(original):  # in every example: at the end of each line, and one byte before and after it
        end += len(line) + 1
        cuts.update({end - 2, end - 1, end, end + 1})
    for cut in sorted(cut for cut in cuts if 0 <= cut < len(original)):
        prefix = original[:cut]
        kept = prefix.count(b"\n")
        if cut == 0 or prefix.endswith(b"\n"):  # whole records removed from the end: the chain alone still verifies
            assert bench.chain(prefix) == (kept, head_of(prefix))
            assert bench.signed() == f"audit log truncated: checkpoint expects {count} records, log has {kept}"
        else:
            assert "does not end with a newline" in bench.chain(prefix)
            assert "does not end with a newline" in bench.signed()


TAILS = [b"\n", b" ", b"\r\n", b"\x00", b"\xef\xbb\xbf", b"{}\n", b"null\n", b" \n", b'{"seq": 0}\n', b"\n\n", b"\x1a"]


@MEMORY
@given(logs(), st.binary(min_size=1, max_size=40))
def test_bytes_added_after_the_last_record_are_detected(bench, records, drawn):
    original = bench.sign(written(records))
    for tail in (*TAILS, drawn):
        assert broken(bench.chain(original + tail)), tail
        assert broken(bench.signed()), tail


@DISK
@given(logs(), json_records)
def test_a_record_chained_on_without_the_key_passes_the_chain_and_fails_the_checkpoint(bench, records, extra):
    count = len(records)
    bench.log.write_bytes(bench.sign(written(records)))
    with audit.AuditLog(bench.log) as writer:  # the real writer, opened without the key
        writer.append(extra)
    longer = bench.log.read_bytes()
    assert bench.chain(longer) == (count + 1, head_of(longer))
    assert f"log has {count + 1} records, checkpoint covers {count}" in bench.signed()


def odd_spellings(value: int) -> list[str]:
    """Texts that are not the plain JSON integer: other JSON types, floats, and numbers JSON does not have."""
    return [f"{value}.0", f"{value}e0", f"{value}E0", f"{value}.", f"+{value}", f"0{value}", f"0x{value:x}", f'"{value}"',
            f"[{value}]", "true", "false", "null", "NaN", "Infinity", "-Infinity", "nan", ""]


def with_raw_field(entry: dict, name: str, text: str) -> bytes:
    """entry as one JSON line in which name is spelled exactly as text."""
    rest = json.dumps({key: item for key, item in entry.items() if key != name}, sort_keys=True)
    return f'{rest[:-1]}, "{name}": {text}}}'.encode("ascii")


@MEMORY
@given(logs())
def test_a_number_that_is_not_a_plain_json_integer_is_never_a_sequence_number(bench, records):
    lines = lines_of(written(records))
    last = len(lines) - 1
    entry = json.loads(lines[last])  # the last line: no later hash covers it, so only this check protects it
    lines[last] = with_raw_field(entry, "seq", str(last))
    assert bench.chain(joined(lines))[0] == len(lines)  # spelled plainly, it verifies
    for spelling in (*odd_spellings(last), str(last + 1), str(last - 1), "-1"):  # and the plain integer must be the right one
        lines[last] = with_raw_field(entry, "seq", spelling)
        assert broken(bench.chain(joined(lines))), spelling
    for constant in ("NaN", "Infinity", "-Infinity"):
        lines[last] = with_raw_field({**entry, "seq": last}, "extra", constant)
        assert "is not standard JSON" in bench.chain(joined(lines))


@MEMORY
@given(logs())
def test_a_checkpoint_number_that_is_not_a_plain_json_integer_is_refused(bench, records):
    original = written(records)
    checkpoint = json.loads(signature(original))
    for name in ("version", "record_count"):
        bench.checkpoint(with_raw_field(checkpoint, name, str(checkpoint[name])))
        assert bench.signed(original) == (len(records), checkpoint["tail_sha256"])  # spelled plainly, it verifies
        for spelling in odd_spellings(checkpoint[name]):
            bench.checkpoint(with_raw_field(checkpoint, name, spelling))
            assert broken(bench.signed()), (name, spelling)


hex64 = st.text("0123456789abcdef", min_size=64, max_size=64)
MALFORMED_HASHES = [
    lambda digest: digest[:-1], lambda digest: digest + "0", lambda digest: " " + digest[1:], lambda digest: digest + "\n",
    lambda digest: "g" + digest[1:], lambda digest: digest[:-1] + "F", lambda digest: "0x" + digest[2:],
    lambda digest: chr(0xE9) + digest[1:],  # not ASCII: hmac.compare_digest() raises TypeError on such text
    lambda digest: "", lambda digest: None, lambda digest: 0, lambda digest: [digest], lambda digest: digest.encode().hex(),
]  # fmt: skip


@MEMORY
@given(logs(), st.sampled_from(sorted(audit._CHECKPOINT_FIELDS)), st.one_of(json_values, st.integers(0, 9), hex64), st.data())
def test_changing_removing_or_adding_a_checkpoint_field_is_detected(bench, records, name, value, data):
    original = written(records)
    checkpoint = json.loads(signature(original))
    change = data.draw(st.sampled_from(["change", "remove", "add"]))
    if change == "change":
        assume(freeze(value) != freeze(checkpoint[name]))
        checkpoint[name] = value
    elif change == "remove":
        del checkpoint[name]
    else:
        checkpoint[data.draw(st.text(max_size=6).filter(lambda key: key not in checkpoint))] = value
    bench.checkpoint(json.dumps(checkpoint).encode("utf-8"))
    assert broken(bench.signed(original))
    intact = json.loads(signature(original))
    for field in sorted(intact):  # in every example: each field missing in turn
        bench.checkpoint(json.dumps({key: item for key, item in intact.items() if key != field}).encode("ascii"))
        assert broken(bench.signed(original)), field
    for field in ("tail_sha256", "hmac_sha256"):  # a hash is 64 lower-case hex digits and nothing else
        for shape in MALFORMED_HASHES:
            bench.checkpoint(json.dumps({**intact, field: shape(intact[field])}).encode("ascii"))
            assert broken(bench.signed(original)), (field, shape(intact[field]))


@MEMORY
@given(logs(), st.sampled_from(["replace", "insert", "delete", "cut", "append"]), st.binary(min_size=1, max_size=8), st.data())
def test_a_changed_checkpoint_file_never_verifies_unless_it_still_says_the_same(bench, records, change, noise, data):
    original = written(records)
    intact = signature(original)
    at = data.draw(st.integers(0, len(intact) - 1))
    tampered = {
        "replace": intact[:at] + noise[:1] + intact[at + 1:],
        "insert": intact[:at] + noise + intact[at:],
        "delete": intact[:at] + intact[at + 1:],
        "cut": intact[:at],
        "append": intact + noise,
    }[change]
    assume(tampered != intact)
    bench.checkpoint(tampered)
    outcome = bench.signed(original)
    if not broken(outcome):  # only white space may differ
        assert outcome == (len(records), head_of(original)) and json.loads(tampered) == json.loads(intact)


def hmac_form(key) -> bytes:
    """HMAC-SHA256 hashes a key longer than 64 bytes and pads a shorter one with zero bytes.

    Keys that are equal after that are one key to HMAC: b"k" and b"k" plus a zero byte sign alike.
    """
    key = key.encode("utf-8") if isinstance(key, str) else key
    return (hashlib.sha256(key).digest() if len(key) > 64 else key).ljust(64, b"\x00")


keys = st.one_of(st.binary(min_size=1, max_size=80), st.text(min_size=1, max_size=20))


@MEMORY
@example([{}], b"k", b"k\x00")  # equal to HMAC by design, see hmac_form()
@given(logs(), keys, keys)
def test_only_the_signing_key_verifies(bench, records, key, other):
    original = bench.sign(written(records), key)
    verified = (len(records), head_of(original))
    assert bench.signed(original, key=key) == verified
    if isinstance(key, str):
        assert bench.signed(key=key.encode("utf-8")) == verified
    if hmac_form(other) == hmac_form(key):
        assert bench.signed(key=other) == verified
    else:
        assert "HMAC does not match" in bench.signed(key=other)


@MEMORY
@given(logs(), logs())
def test_another_log_with_a_valid_chain_fails_the_signed_checkpoint(bench, records, forged):
    original, other = bench.sign(written(records)), written(forged)
    assert bench.chain(other) == (len(forged), head_of(other))
    if other == original:
        assert bench.signed() == (len(records), head_of(original))
    else:
        assert broken(bench.signed())


HOSTILE_FILES = [
    b"[" * 100_000 + b"\n",  # RecursionError inside json.loads() before the fix
    b'{"a":' * 50_000 + b"\n",
    b'{"seq": 0, "prev_sha256": "' + audit.GENESIS.encode() + b'", "x": ' + b"[" * 5000 + b"]" * 5000 + b"}\n",
    b'{"seq": ' + b"9" * 5000 + b"}\n",
    b"\xef\xbb\xbf{}\n", "{}".encode("utf-16") + b"\n", b"\x00\n", b"\n", b"{}\n", b"[]\n", b"nan\n", b"",
]  # fmt: skip
first_lines = st.builds(
    lambda seq, prev, tail: f'{{"prev_sha256": {json.dumps(prev)}, "seq": {seq}}}'.encode("ascii") + tail,
    st.sampled_from(["0", "1", "0.0", "true", "-0", "NaN", '"0"']),
    st.sampled_from([audit.GENESIS, "0" * 63, "f" * 64, None]),
    st.sampled_from([b"\n", b"", b"\r\n", b"\n\n"]),
)
ONE_RECORD = written([{"event": "observation"}])


def each_hostile_file(test):
    """Add every file in HOSTILE_FILES, and one log that verifies, as explicit examples: all are tried on every run."""
    for data in reversed([*HOSTILE_FILES, ONE_RECORD]):
        test = example(data)(test)
    return test


@DISK
@each_hostile_file
@given(st.one_of(st.binary(max_size=200), first_lines))
def test_the_verifier_answers_any_file_with_a_result_or_a_valueerror_and_nothing_else(bench, data):
    bench.empty()
    bench.log.write_bytes(data)
    chain = bench.on_disk()
    event("verified" if not broken(chain) else "refused")
    if not broken(chain):
        assert chain == (data.count(b"\n"), head_of(data))
    assert bench.chain(data) == chain  # the file in memory gets the same answer as the file on disk
    assert bench.cli() == (1 if broken(chain) else 0)
    if broken(chain) or chain[0]:  # a writer runs the same checks: it refuses a broken log and an unsigned one
        with pytest.raises(ValueError):
            audit.AuditLog(bench.log, checkpoint_key=KEY)
    bench.checkpoint(data)  # the same bytes as a checkpoint: never a valid signature
    assert broken(bench.signed(ONE_RECORD))


# ---- guard: what reaches the vehicle and the log ----

plausible = st.one_of(
    st.just({"type": "rtl"}),
    st.just({"type": "continue_mission"}),
    st.builds(lambda alt: {"type": "takeoff", "alt_m": alt}, st.floats(0.0, 40.0)),
    st.builds(goto, st.floats(-60.0, 60.0), st.floats(-60.0, 60.0), st.floats(0.0, 35.0), st.floats(0.0, 6.0)),
    st.builds(grid, st.lists(st.tuples(st.floats(-30.0, 30.0), st.floats(-30.0, 30.0), st.floats(1.0, 31.0)), max_size=3),
              st.floats(0.05, 5.5)),
)
proposals = st.one_of(
    plausible, plausible, st.just("land"), st.dictionaries(st.sampled_from(CMD_KEYS), anything, max_size=4),
    too_big.map(lambda north: goto(north, 0.0, 10.0, 2.0)),
)


@DISK
@example([{"type": "takeoff", "alt_m": 10.0}, goto(UNPRINTABLE_INT, 0.0, 10.0, 2.0)])  # denied, but not logged before the fix
@given(st.lists(proposals, min_size=1, max_size=6))
def test_the_guard_sends_only_what_the_gate_allowed_and_logs_every_proposal(bench, steps):
    bench.empty()
    vehicle, policy = FakeVehicle(), SafetyPolicy()
    with audit.AuditLog(bench.log, checkpoint_key=KEY) as log:
        verdicts = _run_guard_steps(Guard(vehicle, policy, log), vehicle, policy, steps)
    if verdicts:
        assert audit.verify_checkpoint(bench.log, KEY)[0] >= len(verdicts)
        logged = [record["verdict"] for record in audit.read(bench.log) if record["event"] == "proposal"]
        assert logged == verdicts


def _run_guard_steps(guard, vehicle, policy, steps) -> list[str]:
    verdicts = []
    for cmd in steps:
        if cmd == "land":  # let an RTL finish, so a later takeoff can be allowed again
            vehicle.complete_rtl()
            continue
        sent = len(vehicle.calls)
        decision = evaluate(cmd, vehicle.telemetry(), policy)
        result = guard.propose("fuzz", cmd)
        verdicts.append(result["verdict"])
        assert (result["verdict"], result["rule"]) == ("ALLOW" if decision.allowed else "DENY", decision.rule)
        clean = decision.sanitized_cmd or {}
        approved = {
            "takeoff": [("takeoff", clean.get("alt_m"))],
            "goto_ned": [("goto_ned", *(clean.get(key) for key in (*POINT_KEYS, "speed_mps")))],
            "inspection_grid": [("goto_ned", *point.values(), clean.get("speed_mps")) for point in clean.get("waypoints", [])],
        }.get(clean.get("type"), [])
        moves = [call for call in vehicle.calls[sent:] if call != ("rtl",)]  # an RTL may be sent, to end or abort a command
        assert moves == approved[:len(moves)]
        assert decision.allowed or vehicle.calls[sent:] == []
        assert all(type(item) is float and math.isfinite(item) for call in moves for item in call[1:])
    return verdicts
