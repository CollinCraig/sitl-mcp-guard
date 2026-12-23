"""Vehicle backends. Both implement the same five-method protocol."""

from __future__ import annotations

import re
from typing import Protocol

_LOOPBACK_URL = re.compile(r"(tcp|tcpin|udp|udpin):(127\.0\.0\.1|localhost):([0-9]{1,5})")

# What the guard tries, in this order and once each, when the vehicle does not confirm RTL.
# LAND needs no position estimate, so it still works in the cases where Copter refuses RTL.
# BRAKE and LOITER only hold position: they are the last resort when LAND is not confirmed either.
FALLBACK_MODES = ("LAND", "BRAKE", "LOITER")


class FlightStateChanged(RuntimeError):
    """The adapter itself observed that the vehicle is no longer armed in GUIDED.

    telemetry holds what was observed: at least mode and armed, plus north_m, east_m,
    alt_m and boot_ms (None when no position arrived with that heartbeat). The guard
    decides from this observation alone, so a failed follow-up read cannot turn it
    into an RTL command. rule is the gate rule name the guard reports as abort_rule.
    """

    rule = "flight_state"

    def __init__(self, message: str, telemetry: dict):
        super().__init__(message)
        self.telemetry = telemetry


class FlightModeChanged(FlightStateChanged):
    """An armed vehicle reported a mode other than GUIDED: a failsafe or a pilot took over."""

    rule = "flight_mode"


class VehicleDisarmed(FlightStateChanged):
    """The vehicle reported that it is disarmed."""

    rule = "armed_state"


class CommandNotSent(RuntimeError):
    """The adapter refused a takeoff or a move before it transmitted anything.

    telemetry is what it saw at that moment, or None when it could not read the vehicle. The guard
    has then not flown the vehicle with this command, so it does not become the guard's to send home.
    """

    def __init__(self, message: str, telemetry: dict | None):
        super().__init__(message)
        self.telemetry = telemetry


class Vehicle(Protocol):
    """What the guard needs from a vehicle. takeoff and goto_ned block until done or raise.

    They raise FlightStateChanged when they see for themselves that a failsafe or a pilot
    changed the mode, or that the vehicle disarmed, and CommandNotSent when they refuse before
    anything was transmitted. Any other exception is an adapter error.

    telemetry() returns a dict with these keys (None when unknown):
    north_m, east_m, alt_m (metres from home, alt positive up), battery_pct,
    ekf_ok, gps_fix, armed, mode, age_s (seconds since the oldest reading was received).

    rtl() returns "rtl_mode_confirmed" once the vehicle reports RTL mode. It does not
    wait for the landing.

    fallback_mode(name) switches to one of FALLBACK_MODES and returns "<name>_mode_confirmed"
    (lower case) once the vehicle reports that mode. It raises when the vehicle refuses or
    does not confirm. The guard calls it only after rtl() has failed.
    """

    def telemetry(self) -> dict: ...

    def takeoff(self, alt_m: float) -> None: ...

    def goto_ned(self, north_m: float, east_m: float, alt_m: float, speed_mps: float) -> None: ...

    def rtl(self) -> str: ...

    def fallback_mode(self, name: str) -> str: ...


def require_loopback_url(url) -> str:
    """Return url if it is a TCP or UDP MAVLink endpoint on this machine's loopback, else raise ValueError.

    This prototype is for a simulator on the same machine. Serial ports and remote hosts are
    refused so it cannot be pointed at real hardware by a wrong connection string.
    """
    match = _LOOPBACK_URL.fullmatch(url) if isinstance(url, str) else None
    if match is None or not 1 <= int(match.group(3)) <= 65535:
        raise ValueError(
            f"refusing MAVLink endpoint {url!r}: only tcp, tcpin, udp or udpin on 127.0.0.1 or localhost "
            "is allowed (simulator on this machine only)"
        )
    return url
