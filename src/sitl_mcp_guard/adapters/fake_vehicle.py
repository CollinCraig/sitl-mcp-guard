"""Deterministic offline stand-in for an ArduPilot copter. No clock, no randomness, no I/O.

takeoff and goto_ned finish at once and move a simulated clock forward by the time the
move would take, which drains the battery. rtl only switches the mode, like the SITL
adapter: call complete_rtl() to simulate the flight home and the landing. Faults can be
injected now or at a later simulated time, so a test can make one appear mid-mission.
"""

from __future__ import annotations

import math

from sitl_mcp_guard.adapters import FALLBACK_MODES


class FakeVehicle:
    CLIMB_MPS = 2.5
    RTL_SPEED_MPS = 5.0
    DRAIN_PCT_PER_S = 0.05

    def __init__(self, battery_pct: float = 100.0):
        self.north_m = self.east_m = self.alt_m = 0.0
        self.battery_pct = battery_pct
        self.armed = False
        self.mode = "STABILIZE"
        self.gps_fix = 3
        self.age_s = 0.0
        self.clock_s = 0.0
        self.arrival_shortfall_m = 0.0  # a goto stops this far before its target, like a real arrival tolerance
        self.calls: list[tuple] = []  # every command the adapter was asked to run
        self._ekf_fails_at_s: float | None = None
        self._telemetry_lost = False
        self._refused_modes: set[str] = set()

    def telemetry(self) -> dict:
        if self._telemetry_lost:
            raise ConnectionError("fake telemetry link is down")
        return {
            "north_m": self.north_m,
            "east_m": self.east_m,
            "alt_m": self.alt_m,
            "battery_pct": self.battery_pct,
            "ekf_ok": self._ekf_fails_at_s is None or self.clock_s < self._ekf_fails_at_s,
            "gps_fix": self.gps_fix,
            "armed": self.armed,
            "mode": self.mode,
            "age_s": self.age_s,
        }

    def takeoff(self, alt_m: float) -> None:
        self.calls.append(("takeoff", alt_m))
        self.armed, self.mode = True, "GUIDED"
        self._advance(alt_m / self.CLIMB_MPS)
        self.alt_m = alt_m

    def goto_ned(self, north_m: float, east_m: float, alt_m: float, speed_mps: float) -> None:
        self.calls.append(("goto_ned", north_m, east_m, alt_m, speed_mps))
        if self.mode != "GUIDED":
            raise RuntimeError("vehicle is not in GUIDED mode")
        here = (self.north_m, self.east_m, self.alt_m)
        distance = math.dist((north_m, east_m, alt_m), here)
        flown = max(0.0, distance - self.arrival_shortfall_m)
        self._advance(flown / speed_mps)
        if flown == distance:
            self.north_m, self.east_m, self.alt_m = north_m, east_m, alt_m
        else:
            fraction = flown / distance
            self.north_m, self.east_m, self.alt_m = (
                start + fraction * (end - start) for start, end in zip(here, (north_m, east_m, alt_m))
            )

    def rtl(self) -> str:
        self.calls.append(("rtl",))
        self._switch_mode("RTL")
        return "rtl_mode_confirmed"

    def fallback_mode(self, name: str) -> str:
        self.calls.append(("fallback_mode", name))
        if name not in FALLBACK_MODES:
            raise ValueError(f"{name!r} is not a fallback mode")
        self._switch_mode(name)
        return f"{name.lower()}_mode_confirmed"

    def complete_rtl(self) -> None:
        """Simulate what the autopilot does after the mode switch: fly home, land, disarm."""
        self._advance(math.hypot(self.north_m, self.east_m) / self.RTL_SPEED_MPS + self.alt_m / self.CLIMB_MPS)
        self.north_m = self.east_m = self.alt_m = 0.0
        self.armed = False

    # Fault injection.
    def inject_low_battery(self, pct: float = 10.0) -> None:
        self.battery_pct = pct

    def inject_ekf_failure(self, at_clock_s: float = 0.0) -> None:
        self._ekf_fails_at_s = at_clock_s

    def inject_gps_loss(self) -> None:
        self.gps_fix = 0

    def inject_stale_telemetry(self, age_s: float = 30.0) -> None:
        self.age_s = age_s

    def inject_telemetry_loss(self) -> None:
        self._telemetry_lost = True

    def inject_mode_change(self, mode: str) -> None:
        """A failsafe or a pilot took over: the vehicle is now in another flight mode."""
        self.mode = mode

    def inject_mode_refusal(self, *modes: str) -> None:
        """The autopilot refuses these mode changes from now on, like Copter refuses RTL without a position."""
        self._refused_modes.update(modes)

    def _switch_mode(self, name: str) -> None:
        if name in self._refused_modes:
            raise RuntimeError(f"vehicle refused mode {name}")
        self.mode = name

    def _advance(self, seconds: float) -> None:
        self.clock_s += seconds
        self.battery_pct = max(0.0, self.battery_pct - seconds * self.DRAIN_PCT_PER_S)
