"""Deterministic safety gate for agent flight commands.

Every command an agent proposes goes through evaluate() before any vehicle adapter
sees it. evaluate() is a pure function of (command, telemetry, policy): no I/O, no
clock, no hidden state. Anything it cannot prove safe is denied (fail closed).

Frame: position is relative to home, in metres. north_m and east_m are horizontal,
alt_m is height above home (positive up).
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class SafetyPolicy:
    max_radius_m: float = 50.0  # geofence: horizontal distance from home
    min_alt_m: float = 2.0  # lowest height an agent may command
    max_alt_m: float = 30.0
    min_speed_mps: float = 0.1  # slower than this is refused: a move must finish in bounded time
    max_speed_mps: float = 5.0
    max_step_m: float = 40.0  # longest single leg, measured from the previous point
    max_waypoints: int = 20
    min_battery_pct: float = 25.0
    min_gps_fix: int = 3  # MAVLink GPS_FIX_TYPE_3D_FIX
    max_telemetry_age_s: float = 2.0


@dataclass(frozen=True)
class GateDecision:
    allowed: bool = False  # a decision nobody filled in is a denial
    rule: str = "no_decision"  # "ok", or the name of the rule that denied the command
    reason: str = "no decision was made"
    sanitized_cmd: dict | None = None  # the only thing an adapter may execute


_COMMAND_TYPES = ("rtl", "takeoff", "goto_ned", "inspection_grid", "continue_mission")
_MAX_GPS_FIX = 8  # highest MAVLink GPS_FIX_TYPE (PPP)
_POLICY_FLOATS = (
    "max_radius_m", "min_alt_m", "max_alt_m", "min_speed_mps", "max_speed_mps", "max_step_m",
    "min_battery_pct", "max_telemetry_age_s",
)  # fmt: skip


class _Denied(Exception):
    def __init__(self, rule: str, reason: str):
        super().__init__(reason)
        self.rule, self.reason = rule, reason


def evaluate(cmd, telemetry, policy: SafetyPolicy = SafetyPolicy()) -> GateDecision:
    """Decide whether cmd may run. The last line is the only place an allow is built."""
    try:
        sanitized = _check(cmd, telemetry, policy)
    except _Denied as denied:
        return GateDecision(False, denied.rule, denied.reason)
    except Exception as exc:  # a bug in the gate must never become an allow
        return GateDecision(False, "gate_error", f"{type(exc).__name__}: {exc}")
    return GateDecision(True, "ok", "all checks passed", sanitized)


def _check(cmd, telemetry, policy: SafetyPolicy) -> dict:
    """Return a rebuilt, sanitized command, or raise _Denied. Checks run in a fixed order."""
    _require(isinstance(cmd, dict), "malformed_command", "command must be an object")
    kind = cmd.get("type")
    _require(kind in _COMMAND_TYPES, "malformed_command", f"unknown command type {kind!r}")
    if kind == "rtl":
        return {"type": "rtl"}  # escape hatch: allowed with any telemetry and any policy

    _check_policy(policy)
    here = _check_health(telemetry, policy)
    if kind == "takeoff":
        _require(telemetry["armed"] is False, "armed_state", "takeoff is only allowed while disarmed")
        _require(math.hypot(here[0], here[1]) <= policy.max_radius_m, "geofence", "vehicle is outside the fence")
        alt = _finite(cmd.get("alt_m"), "alt_m")
        _check_altitude(alt, policy, "takeoff")
        return {"type": "takeoff", "alt_m": alt}

    _require(telemetry["armed"] is True, "armed_state", f"{kind} needs an armed vehicle")
    mode = telemetry.get("mode")
    _require(mode == "GUIDED", "flight_mode", f"{kind} needs GUIDED mode, vehicle is in {mode!r}")
    if kind == "continue_mission":  # asked by the executor between legs: health, armed and mode only
        return {"type": "continue_mission"}
    if kind == "goto_ned":
        speed = _check_speed(cmd.get("speed_mps"), policy)
        point = _check_point(cmd, here, policy, "target")
        return {"type": "goto_ned", **point, "speed_mps": speed}
    if kind == "inspection_grid":
        speed = _check_speed(cmd.get("speed_mps"), policy)
        waypoints = cmd.get("waypoints")
        _require(isinstance(waypoints, list) and len(waypoints) > 0, "empty_mission", "waypoints must be a list")
        _require(len(waypoints) <= policy.max_waypoints, "mission_too_long", "too many waypoints")
        clean, previous = [], here
        for index, raw in enumerate(waypoints):  # every waypoint is checked before any is flown
            point = _check_point(raw, previous, policy, f"waypoint {index}")
            clean.append(point)
            previous = (point["north_m"], point["east_m"], point["alt_m"])
        return {"type": "inspection_grid", "waypoints": clean, "speed_mps": speed}
    raise _Denied("gate_error", f"no handler for command type {kind!r}")  # never fall through to an allow


def _require(ok, rule: str, reason: str) -> None:
    """Deny unless ok is exactly True. A comparison with NaN is False, so it denies."""
    if ok is not True:
        raise _Denied(rule, reason)


def _finite(value, name: str, rule: str = "non_finite") -> float:
    """Return value as a float only if it is a real, finite number. bool, str and None are denied."""
    is_number = isinstance(value, (int, float)) and not isinstance(value, bool)
    _require(is_number and math.isfinite(value), rule, f"{name} must be a finite number, got {value!r}")
    return float(value)


def policy_problem(policy) -> str | None:
    """Return why a policy is unusable, or None. For callers that want to fail fast at startup."""
    try:
        _check_policy(policy)
    except _Denied as denied:
        return denied.reason
    except Exception as exc:  # the same catch-all as evaluate(): a policy the check cannot process is unusable
        return f"{type(exc).__name__}: {exc}"
    return None


def _check_policy(policy) -> None:
    """Fail closed on a policy that is not finite, positive where it must be, and self-consistent."""
    _require(isinstance(policy, SafetyPolicy), "invalid_policy", "policy must be a SafetyPolicy")
    for name in _POLICY_FLOATS:
        _finite(getattr(policy, name), f"policy {name}", "invalid_policy")
    whole = type(policy.max_waypoints) is int and type(policy.min_gps_fix) is int  # bool is not accepted
    _require(whole, "invalid_policy", "policy max_waypoints and min_gps_fix must be integers")
    maxima = (policy.max_radius_m, policy.max_alt_m, policy.max_step_m, policy.max_telemetry_age_s, policy.max_waypoints)
    _require(min(maxima) > 0, "invalid_policy", "policy maxima must be greater than zero")
    _require(0 < policy.min_speed_mps <= policy.max_speed_mps, "invalid_policy", "policy speed range is not valid")
    in_order = 0 < policy.min_alt_m <= policy.max_alt_m
    _require(in_order, "invalid_policy", "policy min_alt_m must be above zero and not above max_alt_m")
    _require(0 <= policy.min_battery_pct <= 100, "invalid_policy", "policy min_battery_pct is not in [0, 100]")
    _require(0 <= policy.min_gps_fix <= _MAX_GPS_FIX, "invalid_policy", "policy min_gps_fix is not in [0, 8]")


def _check_health(telemetry, policy: SafetyPolicy) -> tuple[float, float, float]:
    """Fail closed on telemetry: every field must be present, well typed, fresh and healthy."""
    _require(isinstance(telemetry, dict), "telemetry_missing", "no telemetry")
    names = ("north_m", "east_m", "alt_m", "battery_pct", "age_s")
    north, east, alt, battery, age = (
        _finite(telemetry.get(name), f"telemetry {name}", "telemetry_missing") for name in names
    )
    _require(isinstance(telemetry.get("armed"), bool), "telemetry_missing", "telemetry armed must be true or false")
    _require(0 <= age <= policy.max_telemetry_age_s, "telemetry_stale", f"telemetry is {age} s old")
    _require(telemetry.get("ekf_ok") is True, "ekf_unhealthy", "EKF does not report a healthy position estimate")
    fix = telemetry.get("gps_fix")
    is_fix = isinstance(fix, int) and not isinstance(fix, bool)
    in_range = is_fix and policy.min_gps_fix <= fix <= _MAX_GPS_FIX
    _require(in_range, "gps_fix", f"GPS fix type {fix!r} is not in [{policy.min_gps_fix}, {_MAX_GPS_FIX}]")
    charged = policy.min_battery_pct <= battery <= 100.0
    _require(charged, "battery_floor", f"battery {battery}% is not in [{policy.min_battery_pct}, 100]")
    return north, east, alt


def _check_altitude(alt: float, policy: SafetyPolicy, label: str) -> None:
    in_bounds = policy.min_alt_m <= alt <= policy.max_alt_m
    _require(in_bounds, "altitude_bounds", f"{label} alt {alt} m is outside [{policy.min_alt_m}, {policy.max_alt_m}] m")


def _check_speed(value, policy: SafetyPolicy) -> float:
    speed = _finite(value, "speed_mps")
    in_range = policy.min_speed_mps <= speed <= policy.max_speed_mps
    _require(in_range, "speed_cap", f"speed {speed} m/s is not in [{policy.min_speed_mps}, {policy.max_speed_mps}]")
    return speed


def _check_point(raw, previous: tuple[float, float, float], policy: SafetyPolicy, label: str) -> dict:
    """Validate one target position against the fence, the altitude band and the step limit."""
    _require(isinstance(raw, dict), "malformed_command", f"{label} must be an object")
    north, east, alt = (_finite(raw.get(key), f"{label} {key}") for key in ("north_m", "east_m", "alt_m"))
    _check_altitude(alt, policy, label)
    radius = math.hypot(north, east)
    _require(radius <= policy.max_radius_m, "geofence", f"{label} is {radius:.1f} m from home, outside the fence")
    step = math.dist((north, east, alt), previous)
    _require(step <= policy.max_step_m, "step_distance", f"{label} is a {step:.1f} m step, over the limit")
    return {"north_m": north, "east_m": east, "alt_m": alt}
