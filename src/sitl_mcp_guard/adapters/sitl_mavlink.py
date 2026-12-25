"""pymavlink adapter for ArduPilot Copter SITL. Simulator only: never tested on hardware.

It executes commands the safety gate already approved and reads telemetry from
HEARTBEAT, GLOBAL_POSITION_INT, SYS_STATUS, EKF_STATUS_REPORT, GPS_RAW_INT and
HOME_POSITION. No background thread: each read drops whatever is queued on the
socket and waits for new messages, so a reading is never older than the wait.
The connection string must point at this machine's loopback.
"""

from __future__ import annotations

import contextlib
import math
import os
import sys
import time

os.environ.setdefault("MAVLINK20", "1")  # must be set before pymavlink is imported

from pymavlink import mavutil  # noqa: E402

from sitl_mcp_guard.adapters import (  # noqa: E402
    FALLBACK_MODES,
    CommandNotSent,
    FlightModeChanged,
    VehicleDisarmed,
    require_loopback_url,
)
from sitl_mcp_guard.safety_gate import SafetyPolicy, evaluate  # noqa: E402

mavlink = mavutil.mavlink

GUARD_SYSTEM, GUARD_COMPONENT = 255, 0  # MAVLink source ids of this adapter
M_PER_E7_DEG = 0.011131884502145034  # metres per 1e-7 degree of latitude (ArduPilot LOCATION_SCALING_FACTOR)
STATE_MESSAGES = ("HEARTBEAT", "GLOBAL_POSITION_INT", "SYS_STATUS", "EKF_STATUS_REPORT", "GPS_RAW_INT", "HOME_POSITION")
EKF_REQUIRED = (
    mavlink.EKF_ATTITUDE | mavlink.EKF_VELOCITY_HORIZ | mavlink.EKF_POS_HORIZ_ABS | mavlink.EKF_POS_VERT_ABS
)
EKF_BAD = mavlink.EKF_CONST_POS_MODE | mavlink.EKF_UNINITIALIZED
POSITION_ONLY = (
    mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE
    | mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE
    | mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE
    | mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE
    | mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
    | mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)


class SitlMavlinkVehicle:
    ARRIVE_M = 0.5  # a move is done when the vehicle is this close to its target
    max_move_timeout_s = 120.0  # hard ceiling on the wait for one goto, whatever the distance and speed

    def __init__(
        self,
        url: str = "udpin:127.0.0.1:14550",
        policy: SafetyPolicy | None = None,
        connect_timeout_s: float = 60.0,
        rate_hz: float = 5.0,
    ):
        require_loopback_url(url)
        self.policy = policy or SafetyPolicy()
        with contextlib.redirect_stdout(sys.stderr):  # pymavlink prints its retries, and stdout belongs to MCP
            self.master = mavutil.mavlink_connection(
                url, source_system=GUARD_SYSTEM, source_component=GUARD_COMPONENT
            )
        self._handle_lost_links()
        self._find_autopilot(url, connect_timeout_s)
        for name in STATE_MESSAGES[1:]:  # HEARTBEAT is always sent at 1 Hz
            message_id = getattr(mavlink, f"MAVLINK_MSG_ID_{name}")
            self._command(mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, message_id, 1e6 / rate_hz)
        self.firmware = self._firmware()
        self._home: tuple[int, int] | None = None  # latitude, longitude in 1e-7 degrees
        self.max_goto_ground_speed_mps = 0.0  # highest ground speed seen while flying a goto

    # ---- Vehicle protocol ----

    def telemetry(self) -> dict:
        got = self._fresh(STATE_MESSAGES)
        heartbeat, position, status, ekf, gps, home = (got.get(name, (0.0, None))[1] for name in STATE_MESSAGES)
        if home is not None:
            self._home = (home.latitude, home.longitude)
        north = east = None
        if position is not None and home is not None:
            north, east = self._north_east(position.lat, position.lon)
        complete = len(got) == len(STATE_MESSAGES)
        return {
            "north_m": north,
            "east_m": east,
            "alt_m": position.relative_alt / 1000.0 if position else None,
            "boot_ms": position.time_boot_ms if position else None,
            "voltage_v": status.voltage_battery / 1000.0 if status and status.voltage_battery != 65535 else None,
            "battery_pct": float(status.battery_remaining) if status and status.battery_remaining >= 0 else None,
            # None when no EKF report arrived: unknown, not unhealthy. The gate denies both.
            "ekf_ok": bool(ekf.flags & EKF_REQUIRED == EKF_REQUIRED and not ekf.flags & EKF_BAD) if ekf else None,
            "gps_fix": gps.fix_type if gps else None,
            "armed": bool(heartbeat.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED) if heartbeat else None,
            "mode": mavutil.mode_string_v10(heartbeat) if heartbeat else None,
            "firmware": self.firmware,
            "max_goto_ground_speed_mps": round(self.max_goto_ground_speed_mps, 2),
            # Seconds since the oldest reading arrived here (local receipt time, not a vehicle
            # timestamp). None when any message is missing, which the gate denies.
            "age_s": round(time.monotonic() - min(stamp for stamp, _ in got.values()), 3) if complete else None,
        }

    def takeoff(self, alt_m: float) -> None:
        # Last look before transmitting, as in goto_ned: a pilot who armed since the gate decided keeps the vehicle.
        state, check = self._last_look({"type": "takeoff", "alt_m": alt_m})
        if not check.allowed:
            problem = f"takeoff stopped before sending, nothing transmitted: {check.rule}: {check.reason}"
            self._check_observed_state(state, problem)
            raise CommandNotSent(problem, state)
        self._transmitted = False
        try:
            self._set_mode("GUIDED")
        except Exception as exc:
            if self._transmitted:
                raise
            problem = f"takeoff stopped before sending, nothing transmitted: {type(exc).__name__}: {exc}"
            raise CommandNotSent(problem, state) from exc
        self._arm()
        # Mode switch and arming took time. Check the vehicle again before it leaves the ground:
        # health, armed state and mode through the gate, then the takeoff fence on the same snapshot.
        state = self.telemetry()
        ready = evaluate({"type": "continue_mission"}, state, self.policy)
        problem = None if ready.allowed else f"{ready.rule}: {ready.reason}"
        if problem is None and not math.hypot(state["north_m"], state["east_m"]) <= self.policy.max_radius_m:
            problem = "geofence: vehicle is outside the fence"
        if problem is not None:
            self._check_observed_state(state, f"takeoff stopped after arming, no climb commanded: {problem}")
            disarmed = self._disarm_quietly()
            problem = f"takeoff stopped after arming, no climb commanded: {problem}"
            if disarmed is not None:  # the guard must not forget this when its own next read fails
                raise VehicleDisarmed(problem, disarmed)
            raise RuntimeError(problem)
        self._command(mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt_m)
        climbed = lambda: self._guided_position("takeoff")[2] >= alt_m - self.ARRIVE_M  # noqa: E731
        self._wait_for(f"climb to {alt_m} m", climbed, 30 + 4 * alt_m)

    def _last_look(self, cmd: dict):
        """Read the vehicle right before transmitting and ask the gate again. Return (telemetry, decision)."""
        try:
            state = self.telemetry()
        except Exception as exc:
            problem = f"{cmd['type']} stopped before sending, nothing transmitted: {type(exc).__name__}: {exc}"
            raise CommandNotSent(problem, None) from exc
        return state, evaluate(cmd, state, self.policy)

    @staticmethod
    def _check_observed_state(state: dict, reason: str) -> None:
        if state.get("armed") is False:
            raise VehicleDisarmed(reason, state)
        mode = state.get("mode")
        if state.get("armed") is True and isinstance(mode, str) and mode != "GUIDED":
            raise FlightModeChanged(reason, state)

    def goto_ned(self, north_m: float, east_m: float, alt_m: float, speed_mps: float) -> None:
        # Last look before transmitting: the same gate, on telemetry read right now. It covers the
        # measured step length, the fence, armed state, GUIDED mode, health and freshness.
        cmd = {"type": "goto_ned", "north_m": north_m, "east_m": east_m, "alt_m": alt_m, "speed_mps": speed_mps}
        state, check = self._last_look(cmd)
        if not check.allowed:
            # A takeover or a disarm seen here is reported with the snapshot that showed it. The guard
            # then leaves the vehicle alone even when its own follow-up read fails.
            change = "disarmed" if state.get("armed") is False else "left GUIDED"
            self._check_observed_state(state, f"vehicle {change} before goto_ned ({check.reason})")
            problem = f"goto stopped before sending, nothing transmitted: {check.rule}: {check.reason}"
            raise CommandNotSent(problem, state)
        target = (north_m, east_m, alt_m)
        distance = math.dist((state["north_m"], state["east_m"], state["alt_m"]), target)
        try:
            lat, lon = self._lat_lon(north_m, east_m)
        except ValueError as exc:
            raise CommandNotSent(f"goto stopped before sending, nothing transmitted: {exc}", state) from exc
        self.master.mav.set_position_target_global_int_send(
            0, self.master.target_system, self.master.target_component,
            mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, POSITION_ONLY,
            lat, lon, alt_m, 0, 0, 0, 0, 0, 0, 0, 0,
        )  # fmt: skip
        # The speed goes after the target on purpose. The first position target after a takeoff
        # restarts Copter's guided position controller, which resets its speed limit to the
        # WPNAV default and discards a speed set earlier (found by the SITL smoke test).
        self._command(mavlink.MAV_CMD_DO_CHANGE_SPEED, 1, speed_mps, -1)  # 1 = ground speed, -1 = keep throttle
        timeout_s = min(max(distance / speed_mps * 2.5 + 15.0, 15.0), self.max_move_timeout_s)
        arrived = lambda: math.dist(self._guided_position("goto_ned", track_speed=True), target) <= self.ARRIVE_M  # noqa: E731
        self._wait_for(f"arrival at {target}", arrived, timeout_s)

    def rtl(self) -> str:
        """Switch to RTL and return once the vehicle reports that mode. Does not wait for the landing."""
        self._set_mode("RTL")
        return "rtl_mode_confirmed"

    def fallback_mode(self, name: str) -> str:
        """Switch to LAND, BRAKE or LOITER and return once the vehicle reports that mode.

        For the guard's use after a failed RTL. Any other mode name is refused before anything is sent.
        """
        if name not in FALLBACK_MODES:
            raise ValueError(f"{name!r} is not a fallback mode")
        self._set_mode(name)
        return f"{name.lower()}_mode_confirmed"

    # ---- MAVLink plumbing ----

    def _handle_lost_links(self) -> None:
        """Turn the ways pymavlink reports a lost peer into errors or silence that the callers already handle.

        A closed TCP socket always reads as ready, and pymavlink prints a line for every such read.
        Left alone, one read of a closed link spins until its deadline and prints without end.
        """
        link = self.master

        def closed():
            raise ConnectionError("the simulator closed the MAVLink connection")

        link.handle_eof = link.handle_disconnect = closed  # only TCP clients call these
        receive = getattr(link, "recv", None)
        if isinstance(link, mavutil.mavudp):

            def recv(n=None):
                try:
                    return receive(n)
                except ConnectionResetError:  # Windows: an earlier datagram went to a port that is now closed
                    return b""

            link.recv = recv
        elif isinstance(link, mavutil.mavtcpin):

            def recv(n=None):
                data = receive(n)
                if link.port is not None and data == b"":  # end of file. Nothing to read is "" here.
                    link.port.close()
                    link.port, link.fd = None, link.listen.fileno()  # wait for the simulator to connect again
                return data

            link.recv = recv

    def _find_autopilot(self, url: str, timeout_s: float) -> None:
        """Wait for an ArduPilot Copter heartbeat and talk to that system and component only.

        Ground stations, companion computers and gimbals send heartbeats on the same link, and some of
        them name ArduPilot as their autopilot. An antenna tracker even runs it. So the vehicle type has
        to be one that pymavlink maps to Copter's flight modes. pymavlink itself returns whichever
        heartbeat comes first, and it never sets target_component.
        """
        deadline = time.monotonic() + timeout_s
        while (left := deadline - time.monotonic()) > 0:
            heartbeat = self.master.wait_heartbeat(timeout=left)
            if heartbeat is None or heartbeat.autopilot != mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
                continue
            if mavutil.mode_mapping_bynumber(heartbeat.type) == mavutil.mode_mapping_acm:
                # Kept here: pymavlink's own mode_mapping() follows the last heartbeat with this system id.
                self._modes = mavutil.mode_mapping_byname(heartbeat.type)
                self.master.target_system = heartbeat.get_srcSystem()
                self.master.target_component = heartbeat.get_srcComponent()
                return
        raise ConnectionError(f"no ArduPilot Copter heartbeat on {url} within {timeout_s:.0f} s")

    def _from_vehicle(self, message) -> bool:
        """True for a message sent by the autopilot this adapter is connected to."""
        source = (message.get_srcSystem(), message.get_srcComponent())
        return source == (self.master.target_system, self.master.target_component)

    @staticmethod
    def _for_us(ack) -> bool:
        """False for the answer to another program on the link, even one that shares this adapter's system id.

        0 is a broadcast, or a vehicle that did not say whom it answers. MAVLink 1 has no such fields.
        """
        system, component = getattr(ack, "target_system", 0), getattr(ack, "target_component", 0)
        return system in (0, GUARD_SYSTEM) and component in (0, GUARD_COMPONENT)

    def _drain(self, deadline: float) -> None:
        """Drop everything already queued on the link, so later reads only see new messages.

        recv_match also returns None for a datagram that completes no message (empty or cut off),
        with older messages still queued behind it. Only a socket with nothing to read is drained.
        """
        while time.monotonic() < deadline:
            if self.master.recv_match(blocking=False) is None and not self.master.select(0):
                return

    def _fresh(self, names, timeout_s: float = 3.0, track_speed: bool = False) -> dict:
        """Drop everything already queued, then wait for one new message of each named type."""
        deadline = time.monotonic() + timeout_s  # the drain counts against the same deadline
        self._drain(deadline)
        got: dict = {}
        while len(got) < len(names) and time.monotonic() < deadline:
            message = self.master.recv_match(type=list(names), blocking=True, timeout=0.2)
            if message is not None and self._from_vehicle(message):
                got[message.get_type()] = (time.monotonic(), message)
                if track_speed and message.get_type() == "GLOBAL_POSITION_INT":
                    ground_speed = math.hypot(message.vx, message.vy) / 100.0
                    self.max_goto_ground_speed_mps = max(self.max_goto_ground_speed_mps, ground_speed)
        return got

    def _firmware(self) -> str | None:
        """Version and git hash the vehicle reports about itself, for the audit log. None if it does not say."""
        deadline = time.monotonic() + 3.0
        self._drain(deadline)
        if time.monotonic() >= deadline:
            return None  # the link never went quiet: do not send a request nobody will wait for
        # Sent without waiting for the ACK: the reply may arrive before or after it.
        self.master.mav.command_long_send(
            self.master.target_system, self.master.target_component, mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
            mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0,
        )  # fmt: skip
        while time.monotonic() < deadline:
            version = self.master.recv_match(type="AUTOPILOT_VERSION", blocking=True, timeout=0.5)
            if version is not None and self._from_vehicle(version):
                number = version.flight_sw_version
                git_hash = bytes(version.flight_custom_version).rstrip(b"\0").decode("ascii", "replace")
                return f"ArduPilot {number >> 24 & 255}.{number >> 16 & 255}.{number >> 8 & 255} ({git_hash})"
        return None

    def _heartbeat(self):
        got = self._fresh(("HEARTBEAT",))
        if "HEARTBEAT" not in got:
            raise TimeoutError("no heartbeat from the vehicle")
        return got["HEARTBEAT"][1]

    def _guided_position(self, during: str, track_speed: bool = False) -> tuple[float, float, float]:
        """Position for a wait loop, read together with a heartbeat.

        Raises VehicleDisarmed or FlightModeChanged (both RuntimeError) as soon as a heartbeat
        shows the vehicle disarmed or no longer in GUIDED. A failsafe or a pilot took over, so
        the move is over: it must not be waited out or reported as done. The heartbeat is judged
        first, so a takeover is still reported when no position arrived in the same window.
        """
        got = self._fresh(("HEARTBEAT", "GLOBAL_POSITION_INT"), track_speed=track_speed)
        heartbeat = got["HEARTBEAT"][1] if "HEARTBEAT" in got else None
        position = got["GLOBAL_POSITION_INT"][1] if "GLOBAL_POSITION_INT" in got else None
        if heartbeat is not None:
            armed = bool(heartbeat.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            if not armed or heartbeat.custom_mode != self._modes["GUIDED"]:
                mode = mavutil.mode_string_v10(heartbeat)
                known = position is not None and self._home is not None
                north, east = self._north_east(position.lat, position.lon) if known else (None, None)
                observed = {
                    "mode": mode, "armed": armed, "north_m": north, "east_m": east,
                    "alt_m": position.relative_alt / 1000.0 if position is not None else None,
                    "boot_ms": position.time_boot_ms if position is not None else None,
                }
                if not armed:
                    raise VehicleDisarmed(f"vehicle disarmed during {during}", observed)
                raise FlightModeChanged(f"vehicle left GUIDED during {during} (now {mode})", observed)
        if heartbeat is None or position is None or self._home is None:
            raise TimeoutError("no heartbeat or position from the vehicle")
        return (*self._north_east(position.lat, position.lon), position.relative_alt / 1000.0)

    def _north_east(self, lat: int, lon: int) -> tuple[float, float]:
        home_lat, home_lon = self._home
        east_scale = M_PER_E7_DEG * math.cos(math.radians(home_lat * 1e-7))
        return (lat - home_lat) * M_PER_E7_DEG, self._short_way(lon - home_lon, lon, home_lon) * east_scale

    def _lat_lon(self, north_m: float, east_m: float) -> tuple[int, int]:
        home_lat, home_lon = self._home
        east_scale = M_PER_E7_DEG * math.cos(math.radians(home_lat * 1e-7))
        lat = home_lat + round(north_m / M_PER_E7_DEG)
        delta_lon = round(east_m / east_scale)
        # Only wrap the destination. A displacement beyond half a turn would decode in the wrong direction.
        if abs(lat) > 900_000_000 or abs(delta_lon) >= 1_800_000_000:
            raise ValueError("unrepresentable offset from home")
        return lat, self._short_way(home_lon + delta_lon, home_lon)

    @staticmethod
    def _short_way(lon: int, *measured: int) -> int:
        """A longitude, or a difference of two, brought into [-180, 180) degrees (in 1e-7 degrees).

        The antimeridian may lie between home and the vehicle: from 179.9999 to -179.9999 degrees is metres.
        measured are the longitudes it was computed from. When one is not in [-180, 180] degrees, nothing is
        changed: a corrupt value stays far away, where the gate denies it, and is never folded onto a place near home.
        """
        half_turn = 1_800_000_000
        if any(abs(value) > half_turn for value in measured):
            return lon
        return (lon + half_turn) % (2 * half_turn) - half_turn

    def _command(self, command: int, *params: float, timeout_s: float = 3.0) -> None:
        """Send one COMMAND_LONG and require this vehicle to answer MAV_RESULT_ACCEPTED."""
        deadline = time.monotonic() + timeout_s
        self._drain(deadline)  # an ACK left over from an earlier command must not answer this one
        if time.monotonic() >= deadline:
            raise TimeoutError(f"link too busy to send command {command}: nothing transmitted")
        padded = [*params, *([0] * (7 - len(params)))]
        self._transmitted = True  # from here on a failure may leave a command on its way
        self.master.mav.command_long_send(
            self.master.target_system, self.master.target_component, command, 0, *padded
        )
        while time.monotonic() < deadline:
            ack = self.master.recv_match(type="COMMAND_ACK", blocking=True, timeout=0.5)
            if ack is not None and self._for_us(ack) and self._from_vehicle(ack) and ack.command == command:
                if ack.result != mavlink.MAV_RESULT_ACCEPTED:
                    raise RuntimeError(f"vehicle refused command {command}: MAV_RESULT {ack.result}")
                return
        raise TimeoutError(f"no COMMAND_ACK for command {command}")

    def _set_mode(self, name: str) -> None:
        mode_id = self._modes[name]
        self._command(mavlink.MAV_CMD_DO_SET_MODE, mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id)
        self._wait_for(f"mode {name}", lambda: self._heartbeat().custom_mode == mode_id, 5)

    def _arm(self, timeout_s: float = 30.0) -> None:
        """Arm. Pre-arm checks can still be settling, so a refusal is retried until the timeout."""
        deadline = time.monotonic() + timeout_s
        while True:
            try:
                self._command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
                break
            except RuntimeError:
                if time.monotonic() >= deadline:
                    raise
                time.sleep(2.0)
        armed = lambda: bool(self._heartbeat().base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)  # noqa: E731
        self._wait_for("armed state", armed, 5)

    def _disarm_quietly(self) -> dict | None:
        """Best effort: the vehicle is on the ground and must not stay armed after a stopped takeoff.

        Returns what the heartbeat that confirmed the disarm showed, or None when it stayed unconfirmed.
        """
        seen: list = []

        def disarmed() -> bool:
            seen.append(self._heartbeat())
            return not seen[-1].base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED

        try:
            self._command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)
            # Wait briefly for a heartbeat that shows it, so the caller does not read a stale "armed".
            self._wait_for("disarmed state", disarmed, 2.0)
        except (RuntimeError, OSError):  # OSError covers a timeout and a lost link
            return None
        position = dict.fromkeys(("north_m", "east_m", "alt_m", "boot_ms"))  # not read together with the heartbeat
        return {"mode": mavutil.mode_string_v10(seen[-1]), "armed": False, **position}

    @staticmethod
    def _wait_for(what: str, condition, timeout_s: float) -> None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if condition():
                return
        raise TimeoutError(f"timed out after {timeout_s:.0f} s waiting for {what}")
