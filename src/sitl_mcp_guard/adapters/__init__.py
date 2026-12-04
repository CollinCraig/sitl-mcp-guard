"""Vehicle backends. Both implement the same four-method protocol."""

from __future__ import annotations

from typing import Protocol


class Vehicle(Protocol):
    """What the guard needs from a vehicle. Commands block until done or raise.

    telemetry() returns a dict with these keys (None when unknown):
    north_m, east_m, alt_m (metres from home, alt positive up), battery_pct,
    ekf_ok, gps_fix, armed, mode, age_s (seconds since the oldest reading).
    """

    def telemetry(self) -> dict: ...

    def takeoff(self, alt_m: float) -> None: ...

    def goto_ned(self, north_m: float, east_m: float, alt_m: float, speed_mps: float) -> None: ...

    def rtl(self) -> None: ...
