"""Vehicle backends. Both implement the same four-method protocol."""

from __future__ import annotations

import re
from typing import Protocol

_LOOPBACK_URL = re.compile(r"(tcp|tcpin|udp|udpin|udpout):(127\.0\.0\.1|localhost):([0-9]{1,5})")


class FlightModeChanged(RuntimeError):
    """The move loop received an armed heartbeat outside GUIDED."""

    def __init__(self, mode: str, telemetry: dict):
        super().__init__(f"vehicle left GUIDED during the move, now in {mode}")
        self.telemetry = telemetry


class Vehicle(Protocol):
    """What the guard needs from a vehicle. takeoff and goto_ned block until done or raise.

    telemetry() returns a dict with these keys (None when unknown):
    north_m, east_m, alt_m (metres from home, alt positive up), battery_pct,
    ekf_ok, gps_fix, armed, mode, age_s (seconds since the oldest reading was received).

    rtl() returns "rtl_mode_confirmed" once the vehicle reports RTL mode. It does not
    wait for the landing.
    """

    def telemetry(self) -> dict: ...

    def takeoff(self, alt_m: float) -> None: ...

    def goto_ned(self, north_m: float, east_m: float, alt_m: float, speed_mps: float) -> None: ...

    def rtl(self) -> str: ...


def require_loopback_url(url) -> str:
    """Return url if it is a TCP or UDP MAVLink endpoint on this machine's loopback, else raise ValueError.

    This prototype is for a simulator on the same machine. Serial ports and remote hosts are
    refused so it cannot be pointed at real hardware by a wrong connection string.
    """
    match = _LOOPBACK_URL.fullmatch(url) if isinstance(url, str) else None
    if match is None or not 1 <= int(match.group(3)) <= 65535:
        raise ValueError(
            f"refusing MAVLink endpoint {url!r}: only tcp, tcpin, udp, udpin or udpout on 127.0.0.1 or localhost "
            "is allowed (simulator on this machine only)"
        )
    return url
