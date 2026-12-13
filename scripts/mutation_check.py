"""Mutation check for the safety gate.

For each mutant below, one safety check in safety_gate.py is weakened or removed
in a temporary copy of the repository, and the gate's unit tests are run against
that copy. A mutant is "caught" when pytest reports failing tests. A mutant that
passes the tests is a hole in the test suite and makes this script exit 1.

Usage:  python scripts/mutation_check.py [--all-tests]
"""

from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
GATE = Path("src") / "sitl_mcp_guard" / "safety_gate.py"

# (name, exact source text, replacement). Each source text must occur exactly once in the gate.
MUTANTS = [
    # numbers
    ("nan-and-inf-accepted", "_require(is_number and math.isfinite(value), rule,", "_require(is_number, rule,"),
    ("bool-accepted-as-number",
     "is_number = isinstance(value, (int, float)) and not isinstance(value, bool)",
     "is_number = isinstance(value, (int, float))"),
    # altitude
    ("altitude-floor-off", "in_bounds = policy.min_alt_m <= alt <= policy.max_alt_m", "in_bounds = alt <= policy.max_alt_m"),
    ("altitude-ceiling-off", "in_bounds = policy.min_alt_m <= alt <= policy.max_alt_m", "in_bounds = policy.min_alt_m <= alt"),
    ("altitude-floor-loosened", "in_bounds = policy.min_alt_m <= alt", "in_bounds = policy.min_alt_m - 0.5 <= alt"),
    ("altitude-ceiling-loosened", "alt <= policy.max_alt_m\n", "alt <= policy.max_alt_m + 0.5\n"),
    ("takeoff-altitude-unchecked", '_check_altitude(alt, policy, "takeoff")', "pass"),
    ("waypoint-altitude-unchecked", "_check_altitude(alt, policy, label)", "pass"),
    # geofence
    ("geofence-off", '_require(radius <= policy.max_radius_m, "geofence",', '_require(True, "geofence",'),
    ("geofence-loosened", "_require(radius <= policy.max_radius_m,", "_require(radius <= policy.max_radius_m + 0.5,"),
    ("geofence-box-instead-of-circle", "radius = math.hypot(north, east)", "radius = max(abs(north), abs(east))"),
    ("geofence-ignores-east", "radius = math.hypot(north, east)", "radius = abs(north)"),
    # step distance
    ("step-limit-off", '_require(step <= policy.max_step_m, "step_distance",', '_require(True, "step_distance",'),
    ("step-limit-loosened", "_require(step <= policy.max_step_m,", "_require(step <= policy.max_step_m + 0.5,"),
    ("step-ignores-altitude", "math.dist((north, east, alt), previous)", "math.dist((north, east), previous[:2])"),
    ("step-always-measured-from-start",
     'previous = (point["north_m"], point["east_m"], point["alt_m"])', "previous = here"),
    # speed
    ("speed-cap-off", "in_range = policy.min_speed_mps <= speed <= policy.max_speed_mps", "in_range = policy.min_speed_mps <= speed"),
    ("speed-cap-loosened", "speed <= policy.max_speed_mps\n", "speed <= policy.max_speed_mps + 0.5\n"),
    ("speed-floor-off", "in_range = policy.min_speed_mps <= speed <= policy.max_speed_mps", "in_range = speed <= policy.max_speed_mps"),
    ("speed-floor-is-only-positive", "in_range = policy.min_speed_mps <= speed", "in_range = 0 < speed"),
    ("speed-floor-loosened", "in_range = policy.min_speed_mps <= speed", "in_range = policy.min_speed_mps - 0.05 <= speed"),
    ("goto-speed-unchecked",
     'speed = _check_speed(cmd.get("speed_mps"), policy)\n        point',
     'speed = _finite(cmd.get("speed_mps"), "speed_mps")\n        point'),
    ("grid-speed-unchecked",
     'speed = _check_speed(cmd.get("speed_mps"), policy)\n        waypoints',
     'speed = _finite(cmd.get("speed_mps"), "speed_mps")\n        waypoints'),
    # vehicle health
    ("battery-floor-off", "charged = policy.min_battery_pct <= battery <= 100.0", "charged = battery <= 100.0"),
    ("battery-floor-loosened", "charged = policy.min_battery_pct <= battery", "charged = policy.min_battery_pct - 0.5 <= battery"),
    ("battery-above-100-accepted", "charged = policy.min_battery_pct <= battery <= 100.0", "charged = policy.min_battery_pct <= battery"),
    ("battery-ceiling-loosened", "battery <= 100.0", "battery <= 100.5"),
    ("ekf-check-off", '_require(telemetry.get("ekf_ok") is True,', "_require(True,"),
    ("ekf-truthy-value-accepted", 'telemetry.get("ekf_ok") is True', 'bool(telemetry.get("ekf_ok")) is True'),
    ("gps-check-off", "in_range = is_fix and policy.min_gps_fix <= fix <= _MAX_GPS_FIX", "in_range = True"),
    ("gps-2d-fix-accepted", "is_fix and policy.min_gps_fix <= fix", "is_fix and policy.min_gps_fix - 1 <= fix"),
    ("gps-fix-above-8-accepted", "policy.min_gps_fix <= fix <= _MAX_GPS_FIX", "policy.min_gps_fix <= fix"),
    ("gps-type-unchecked", "is_fix = isinstance(fix, int) and not isinstance(fix, bool)", "is_fix = True"),
    ("stale-telemetry-accepted", "_require(0 <= age <= policy.max_telemetry_age_s,", "_require(True,"),
    ("negative-telemetry-age-accepted", "_require(0 <= age <= policy.max_telemetry_age_s,", "_require(age <= policy.max_telemetry_age_s,"),
    # fail closed on telemetry
    ("missing-telemetry-not-rejected", '_require(isinstance(telemetry, dict), "telemetry_missing",', '_require(True, "telemetry_missing",'),
    ("missing-telemetry-field-defaults-to-zero",
     '_finite(telemetry.get(name), f"telemetry {name}", "telemetry_missing")', "telemetry.get(name, 0.0)"),
    ("armed-flag-type-unchecked", '_require(isinstance(telemetry.get("armed"), bool),', "_require(True,"),
    # armed state
    ("takeoff-allowed-while-armed", '_require(telemetry["armed"] is False,', "_require(True,"),
    ("goto-and-grid-allowed-while-disarmed", '_require(telemetry["armed"] is True,', "_require(True,"),
    # flight mode
    ("flight-mode-unchecked", '_require(mode == "GUIDED", "flight_mode",', '_require(True, "flight_mode",'),
    ("flight-mode-any-string-accepted", '_require(mode == "GUIDED",', "_require(isinstance(mode, str),"),
    ("flight-mode-compared-loosely", '_require(mode == "GUIDED",', '_require(str(mode).strip().upper() == "GUIDED",'),
    # takeoff position
    ("takeoff-fence-off",
     '_require(math.hypot(here[0], here[1]) <= policy.max_radius_m, "geofence",', '_require(True, "geofence",'),
    ("takeoff-fence-loosened", "math.hypot(here[0], here[1]) <= policy.max_radius_m,", "math.hypot(here[0], here[1]) <= policy.max_radius_m + 0.5,"),
    ("takeoff-fence-ignores-east", "math.hypot(here[0], here[1])", "abs(here[0])"),
    # the policy itself
    ("policy-never-checked", "    _check_policy(policy)\n    here", "    here"),
    ("policy-type-unchecked", '_require(isinstance(policy, SafetyPolicy), "invalid_policy",', '_require(True, "invalid_policy",'),
    ("policy-infinity-and-bool-accepted", '_finite(getattr(policy, name), f"policy {name}", "invalid_policy")', "getattr(policy, name)"),
    ("policy-counts-type-unchecked", "whole = type(policy.max_waypoints) is int and type(policy.min_gps_fix) is int", "whole = True"),
    ("policy-max-waypoints-type-unchecked", "whole = type(policy.max_waypoints) is int and ", "whole = "),
    ("policy-min-gps-fix-type-unchecked", " and type(policy.min_gps_fix) is int", ""),
    ("policy-maxima-sign-unchecked", "_require(min(maxima) > 0,", "_require(True,"),
    ("policy-zero-maximum-accepted", "_require(min(maxima) > 0,", "_require(min(maxima) >= 0,"),
    ("policy-speed-range-unchecked", "_require(0 < policy.min_speed_mps <= policy.max_speed_mps,", "_require(True,"),
    ("policy-zero-min-speed-accepted", "_require(0 < policy.min_speed_mps <=", "_require(0 <= policy.min_speed_mps <="),
    ("policy-min-speed-above-max-accepted", "_require(0 < policy.min_speed_mps <= policy.max_speed_mps,", "_require(0 < policy.min_speed_mps,"),
    ("policy-altitude-band-unchecked", "in_order = 0 < policy.min_alt_m <= policy.max_alt_m", "in_order = True"),
    ("policy-altitude-order-unchecked", "in_order = 0 < policy.min_alt_m <= policy.max_alt_m", "in_order = 0 < policy.min_alt_m"),
    ("policy-zero-min-altitude-accepted", "in_order = 0 < policy.min_alt_m", "in_order = 0 <= policy.min_alt_m"),
    ("policy-negative-min-altitude-accepted", "in_order = 0 < policy.min_alt_m <= policy.max_alt_m", "in_order = policy.min_alt_m <= policy.max_alt_m"),
    ("policy-negative-battery-floor-accepted", "_require(0 <= policy.min_battery_pct <= 100,", "_require(policy.min_battery_pct <= 100,"),
    ("policy-battery-floor-above-100-accepted", "_require(0 <= policy.min_battery_pct <= 100,", "_require(0 <= policy.min_battery_pct,"),
    ("policy-negative-gps-fix-accepted", "_require(0 <= policy.min_gps_fix <= _MAX_GPS_FIX,", "_require(policy.min_gps_fix <= _MAX_GPS_FIX,"),
    ("policy-gps-fix-above-8-accepted", "_require(0 <= policy.min_gps_fix <= _MAX_GPS_FIX,", "_require(0 <= policy.min_gps_fix,"),
    # mission shape
    ("empty-mission-accepted",
     "_require(isinstance(waypoints, list) and len(waypoints) > 0,", "_require(isinstance(waypoints, list),"),
    ("waypoints-type-unchecked",
     "_require(isinstance(waypoints, list) and len(waypoints) > 0,", "_require(len(waypoints) > 0,"),
    ("mission-length-unchecked", "_require(len(waypoints) <= policy.max_waypoints,", "_require(True,"),
    ("grid-checks-first-waypoint-only", "enumerate(waypoints):", "enumerate(waypoints[:1]):"),
    ("grid-skips-last-waypoint", "enumerate(waypoints):", "enumerate(waypoints[:-1]):"),
    ("waypoint-type-unchecked", '_require(isinstance(raw, dict), "malformed_command",', '_require(True, "malformed_command",'),
    # command shape and sanitizing
    ("command-type-unchecked", '_require(isinstance(cmd, dict), "malformed_command",', '_require(True, "malformed_command",'),
    ("unknown-command-not-rejected", "_require(kind in _COMMAND_TYPES,", "_require(True,"),
    ("goto-passes-raw-keys-through", 'return {"type": "goto_ned", **point,', "return {**cmd, **point,"),
    ("grid-passes-raw-waypoints-through", '"waypoints": clean,', '"waypoints": waypoints,'),
    # escape hatch and fail-closed structure
    ("rtl-needs-telemetry", 'if kind == "rtl":', 'if kind == "rtl" and isinstance(telemetry, dict):'),
    ("rtl-needs-healthy-vehicle",
     'if kind == "rtl":\n        return {"type": "rtl"}  # escape hatch: allowed with any telemetry and any policy\n\n'
     "    _check_policy(policy)\n    here = _check_health(telemetry, policy)",
     '_check_policy(policy)\n    here = _check_health(telemetry, policy)\n    if kind == "rtl":\n        return {"type": "rtl"}'),
    ("rtl-needs-a-valid-policy",
     'if kind == "rtl":\n        return {"type": "rtl"}  # escape hatch: allowed with any telemetry and any policy\n\n'
     "    _check_policy(policy)\n",
     '_check_policy(policy)\n    if kind == "rtl":\n        return {"type": "rtl"}\n\n'),
    ("gate-crash-becomes-allow",
     'return GateDecision(False, "gate_error", f"{type(exc).__name__}: {exc}")',
     'return GateDecision(True, "ok", "ignored", cmd)'),
    ("gate-crash-is-not-caught", "except Exception as exc:  # a bug in the gate", "except ZeroDivisionError as exc:  # a bug in the gate"),
    ("policy-check-crash-is-not-caught",
     "except Exception as exc:  # the same catch-all as evaluate()", "except ZeroDivisionError as exc:  # the same catch-all"),
]


def run_tests(workdir: Path, all_tests: bool) -> subprocess.CompletedProcess:
    target = "tests" if all_tests else "tests/test_safety_gate.py"
    command = [sys.executable, "-m", "pytest", "-q", "-x", "-p", "no:cacheprovider", target]
    env = {**os.environ, "PYTHONDONTWRITEBYTECODE": "1"}  # a stale .pyc must never hide a mutant
    return subprocess.run(command, cwd=workdir, env=env, capture_output=True, text=True)


def first_failure(output: str) -> str:
    for line in output.splitlines():
        if line.startswith("FAILED "):
            return line.split(" - ")[0].removeprefix("FAILED ").split("::", 1)[-1]
    return "?"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--all-tests", action="store_true", help="run the whole suite, not only the gate unit tests")
    args = parser.parse_args()

    original = (REPO / GATE).read_text(encoding="utf-8")
    for name, old, _new in MUTANTS:
        if original.count(old) != 1:
            print(f"ERROR: mutant {name!r}: source text occurs {original.count(old)} times, expected 1")
            return 2

    with tempfile.TemporaryDirectory(prefix="sitl-mcp-guard-mutants-") as tmp:
        work = Path(tmp)
        ignore = shutil.ignore_patterns("__pycache__", "*.pyc")
        shutil.copytree(REPO / "src", work / "src", ignore=ignore)
        shutil.copytree(REPO / "tests", work / "tests", ignore=ignore)
        shutil.copy(REPO / "pyproject.toml", work / "pyproject.toml")
        if args.all_tests:
            # Flight replay tests load the runner and the recorded flights from the checkout.
            (work / "scripts").mkdir()
            shutil.copy(REPO / "scripts/run_sitl_fault_scenarios.py", work / "scripts")
            shutil.copytree(REPO / "evidence", work / "evidence")
            (work / "examples").mkdir()
            shutil.copy(REPO / "examples/policy-tight.json", work / "examples")

        baseline = run_tests(work, args.all_tests)
        if baseline.returncode != 0:
            print("ERROR: the tests fail on the unmodified gate, so a mutation score would mean nothing")
            print(baseline.stdout[-2000:])
            return 2
        print(f"baseline (no mutation): {baseline.stdout.strip().splitlines()[-1]}")

        caught = 0
        for name, old, new in MUTANTS:
            (work / GATE).write_text(original.replace(old, new), encoding="utf-8", newline="\n")
            result = run_tests(work, args.all_tests)
            if result.returncode == 1:  # pytest: tests ran and at least one failed
                caught += 1
                print(f"  caught    {name:<42} by {first_failure(result.stdout)}")
            elif result.returncode == 0:
                print(f"  SURVIVED  {name}")
            else:
                print(f"ERROR: mutant {name!r} did not run (pytest exit {result.returncode})")
                print(result.stdout[-2000:], result.stderr[-2000:])
                return 2

    print(f"mutation score: {caught}/{len(MUTANTS)} caught")
    return 0 if caught == len(MUTANTS) else 1


if __name__ == "__main__":
    sys.exit(main())
