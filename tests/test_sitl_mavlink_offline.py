"""SitlMavlinkVehicle against a fake MAVLink link: no simulator, no sockets, no real time.

The real pymavlink constants and mode tables are used. Only the connection object and
the clock are replaced, so these tests pin down what the adapter sends and how it
reads what comes back.
"""

from __future__ import annotations

import math
import sys
from collections import deque

import pytest

from sitl_mcp_guard import audit
from sitl_mcp_guard.adapters import CommandNotSent, FlightModeChanged, VehicleDisarmed, sitl_mavlink
from sitl_mcp_guard.adapters.sitl_mavlink import EKF_REQUIRED, M_PER_E7_DEG, SitlMavlinkVehicle
from sitl_mcp_guard.guard import Guard
from sitl_mcp_guard.safety_gate import SafetyPolicy, evaluate

mavlink = sitl_mavlink.mavlink
HOME_LAT, HOME_LON = -353632610, 1491652300
HEALTHY_EKF = 831
MODES = {"STABILIZE": 0, "GUIDED": 4, "LOITER": 5, "RTL": 6, "LAND": 9, "BRAKE": 17}
ACCEPTED, FAILED = mavlink.MAV_RESULT_ACCEPTED, mavlink.MAV_RESULT_FAILED
ARM, SET_MODE = mavlink.MAV_CMD_COMPONENT_ARM_DISARM, mavlink.MAV_CMD_DO_SET_MODE
TAKEOFF, SPEED = mavlink.MAV_CMD_NAV_TAKEOFF, mavlink.MAV_CMD_DO_CHANGE_SPEED


class Message:
    def __init__(self, kind: str, system: int = 1, component: int = 1, **fields):
        self._kind, self._system, self._component = kind, system, component
        self.__dict__.update(fields)

    def get_type(self):
        return self._kind

    def get_srcSystem(self):
        return self._system

    def get_srcComponent(self):
        return self._component


class Clock:
    """Replaces the time module inside the adapter. Time only moves when the fake link is read."""

    def __init__(self):
        self.now = 1000.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class FakeLink:
    """Stands in for the pymavlink connection and for a simple, obedient autopilot behind it."""

    target_system, target_component = 0, 0  # what a new pymavlink connection holds, until the adapter sets them

    def __init__(self, clock: Clock):
        self.earlier: list[Message] = []  # heartbeats from others, heard before the vehicle's
        self.clock = clock
        self.mav = self
        self.inbox: deque = deque()
        self.sent: list[tuple] = []
        self.armed, self.custom_mode = False, MODES["STABILIZE"]
        self.lat, self.lon, self.relative_alt_mm = HOME_LAT, HOME_LON, 0
        self.battery, self.ekf_flags, self.fix_type, self.voltage_mv = 100, HEALTHY_EKF, 6, 12400
        self.send_home = True
        self.omit: set[str] = set()  # message types the vehicle stops sending
        self.obeys_targets = True
        self.results: dict[int, list[int]] = {}  # command id -> results for the next ACKs (default: accepted)
        self.silent: set[int] = set()  # command ids that never get an ACK
        self.before_ack: dict[int, list[Message]] = {}  # extra messages queued ahead of a command's ACK
        self.after: dict[int, object] = {}  # command id -> callable run once the command took effect
        self.extra_state: list[Message] = []  # extra messages mixed into every telemetry round
        self.before_version: list[Message] = []  # extra messages queued ahead of the AUTOPILOT_VERSION reply
        self.flood = False  # True: there is always one more stale message waiting
        self.disarm_lag = 0  # this many more heartbeats still say "armed" after a disarm

    # -- what the adapter calls --

    def wait_heartbeat(self, timeout=None):
        self.clock.now += 0.5
        return self.earlier.pop(0) if self.earlier else self._heartbeat()

    def recv_match(self, type=None, blocking=False, timeout=None):
        self.clock.now += 0.001
        if self.flood and not blocking:
            self.clock.now += 0.01
            return Message("STATUSTEXT", text="stale")
        wanted = None if type is None else ([type] if isinstance(type, str) else list(type))
        if blocking and not self.inbox:
            self.inbox.extend(self._state())
        while self.inbox:
            message = self.inbox.popleft()
            if message is None:  # a datagram without a complete message, as pymavlink reports it
                return None
            if wanted is None or message.get_type() in wanted:
                return message
        if blocking:
            self.clock.now += timeout or 0.0
        return None

    def select(self, timeout):
        return bool(self.inbox)

    def command_long_send(self, system, component, command, confirmation, *params):
        self.sent.append(("command", command, params))
        result = self.results.get(command, []).pop(0) if self.results.get(command) else ACCEPTED
        if result == ACCEPTED:
            if command == SET_MODE:
                self.custom_mode = int(params[1])
            elif command == ARM:
                self.armed = params[0] == 1
            elif command == TAKEOFF:
                self.relative_alt_mm = int(params[6] * 1000)
            elif command == mavlink.MAV_CMD_REQUEST_MESSAGE:
                version = (4 << 24) | (7 << 16) | (2 << 8)
                git_hash = [ord(c) for c in "fb773567"]
                self.inbox.extend(self.before_version)
                self.inbox.append(Message("AUTOPILOT_VERSION", flight_sw_version=version, flight_custom_version=git_hash))
            if command in self.after:
                self.after.pop(command)()
        self.inbox.extend(self.before_ack.pop(command, []))
        if command not in self.silent:
            self.inbox.append(Message("COMMAND_ACK", command=command, result=result))

    def set_position_target_global_int_send(self, time_ms, system, component, frame, mask, lat, lon, alt, *rest):
        self.sent.append(("target", lat, lon, alt, frame, mask))
        if self.obeys_targets:
            self.lat, self.lon, self.relative_alt_mm = lat, lon, int(alt * 1000)

    # -- the simulated vehicle --

    def _heartbeat(self, **source):
        reports_armed = self.armed or self.disarm_lag > 0
        self.disarm_lag = max(0, self.disarm_lag - 1)
        base_mode = mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mavlink.MAV_MODE_FLAG_SAFETY_ARMED if reports_armed else 0)
        return Message("HEARTBEAT", type=mavlink.MAV_TYPE_QUADROTOR, autopilot=mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                       base_mode=base_mode, custom_mode=self.custom_mode, **source)

    def _state(self):
        messages = [
            self._heartbeat(),
            Message("GLOBAL_POSITION_INT", time_boot_ms=12345, lat=self.lat, lon=self.lon, relative_alt=self.relative_alt_mm, vx=300, vy=0),
            Message("SYS_STATUS", battery_remaining=self.battery, voltage_battery=self.voltage_mv),
            Message("EKF_STATUS_REPORT", flags=self.ekf_flags),
            Message("GPS_RAW_INT", fix_type=self.fix_type),
        ]
        if self.send_home:
            messages.append(Message("HOME_POSITION", latitude=HOME_LAT, longitude=HOME_LON))
        return [message for message in messages if message.get_type() not in self.omit] + self.extra_state

    def commands(self) -> list[int]:
        return [entry[1] for entry in self.sent if entry[0] == "command"]


@pytest.fixture
def clock(monkeypatch) -> Clock:
    clock = Clock()
    monkeypatch.setattr(sitl_mavlink, "time", clock)
    return clock


@pytest.fixture
def link(clock, monkeypatch) -> FakeLink:
    link = FakeLink(clock)
    monkeypatch.setattr(sitl_mavlink.mavutil, "mavlink_connection", lambda url, **source: link)
    return link


@pytest.fixture
def vehicle(link) -> SitlMavlinkVehicle:
    return SitlMavlinkVehicle("udpin:127.0.0.1:14550")


@pytest.fixture
def flying(vehicle, link) -> SitlMavlinkVehicle:
    vehicle.telemetry()  # learns the home position, as the guard always does before a command
    vehicle.takeoff(10.0)
    link.sent.clear()
    return vehicle


# ---- connection ----


@pytest.mark.parametrize("url", ["/dev/ttyUSB0", "COM3", "udpin:0.0.0.0:14550", "tcp:192.168.1.20:5760", "udpout:example.com:14550"])
def test_a_serial_port_or_remote_host_is_refused_before_any_connection(url, monkeypatch):
    opened = []
    monkeypatch.setattr(sitl_mavlink.mavutil, "mavlink_connection", lambda *args, **kwargs: opened.append(args))
    with pytest.raises(ValueError, match="refusing MAVLink endpoint"):
        SitlMavlinkVehicle(url)
    assert opened == []


def test_connect_requests_the_telemetry_streams_and_reads_the_firmware(vehicle, link):
    intervals = [entry[2][0] for entry in link.sent if entry[1] == mavlink.MAV_CMD_SET_MESSAGE_INTERVAL]
    assert intervals == [mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, mavlink.MAVLINK_MSG_ID_SYS_STATUS,
                         mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT, mavlink.MAVLINK_MSG_ID_GPS_RAW_INT,
                         mavlink.MAVLINK_MSG_ID_HOME_POSITION]
    assert vehicle.firmware == "ArduPilot 4.7.2 (fb773567)"


def other_heartbeat(system: int, component: int, kind: int, autopilot: int = mavlink.MAV_AUTOPILOT_INVALID) -> Message:
    return Message("HEARTBEAT", system, component, type=kind, autopilot=autopilot, base_mode=0, custom_mode=0)


def test_connect_waits_for_the_autopilot_behind_other_heartbeats(link):
    link.earlier = [other_heartbeat(254, 190, mavlink.MAV_TYPE_GCS), other_heartbeat(1, 191, mavlink.MAV_TYPE_ONBOARD_CONTROLLER)]
    vehicle = SitlMavlinkVehicle("udpin:127.0.0.1:14550")
    assert (vehicle.master.target_system, vehicle.master.target_component) == (1, 1)


@pytest.mark.parametrize("kind", ["GCS", "ONBOARD_CONTROLLER", "GIMBAL", "ANTENNA_TRACKER", "FIXED_WING"])
def test_connect_skips_a_heartbeat_that_names_ardupilot_but_is_no_copter(link, kind):
    link.earlier = [other_heartbeat(7, 42, getattr(mavlink, f"MAV_TYPE_{kind}"), mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)]
    vehicle = SitlMavlinkVehicle("udpin:127.0.0.1:14550")
    assert link.earlier == [] and (vehicle.master.target_system, vehicle.master.target_component) == (1, 1)


@pytest.mark.parametrize("kind", ["QUADROTOR", "HEXAROTOR", "OCTOROTOR", "TRICOPTER", "HELICOPTER", "COAXIAL", "DODECAROTOR"])
def test_connect_accepts_every_copter_frame(link, kind):
    link.earlier = [other_heartbeat(3, 1, getattr(mavlink, f"MAV_TYPE_{kind}"), mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA)]
    vehicle = SitlMavlinkVehicle.__new__(SitlMavlinkVehicle)
    vehicle.master = link
    vehicle._find_autopilot("test", 10)
    assert link.target_system == 3 and vehicle._modes == {name: number for number, name in sitl_mavlink.mavutil.mode_mapping_acm.items()}


def test_connect_gives_up_when_only_a_ground_station_is_heard(link):
    link.earlier = [other_heartbeat(254, 190, mavlink.MAV_TYPE_GCS)] * 100
    with pytest.raises(ConnectionError, match="no ArduPilot Copter heartbeat on udpin:127.0.0.1:14550 within 10 s"):
        SitlMavlinkVehicle("udpin:127.0.0.1:14550", connect_timeout_s=10)
    assert link.sent == []


def test_firmware_from_another_system_is_ignored(link):
    foreign = [ord("x")] * 8
    link.before_version = [
        Message("AUTOPILOT_VERSION", system=42, flight_sw_version=(9 << 24), flight_custom_version=foreign),
        Message("AUTOPILOT_VERSION", component=191, flight_sw_version=(8 << 24), flight_custom_version=foreign),
    ]
    assert SitlMavlinkVehicle("udpin:127.0.0.1:14550").firmware == "ArduPilot 4.7.2 (fb773567)"


def test_firmware_is_none_when_the_vehicle_does_not_answer(link):
    link.before_version = [Message("AUTOPILOT_VERSION", system=42, flight_sw_version=(9 << 24), flight_custom_version=[0] * 8)]
    link.results[mavlink.MAV_CMD_REQUEST_MESSAGE] = [FAILED]  # refused: no reply from this vehicle at all
    assert SitlMavlinkVehicle("udpin:127.0.0.1:14550").firmware is None


# ---- telemetry decoding ----


def test_healthy_telemetry_passes_the_gate(vehicle):
    state = vehicle.telemetry()
    assert state == {
        "north_m": 0.0, "east_m": 0.0, "alt_m": 0.0, "battery_pct": 100.0, "ekf_ok": True, "gps_fix": 6,
        "armed": False, "mode": "STABILIZE", "firmware": "ArduPilot 4.7.2 (fb773567)",
        "max_goto_ground_speed_mps": 0.0, "age_s": state["age_s"], "boot_ms": 12345, "voltage_v": 12.4,
    }
    assert 0 <= state["age_s"] < 0.1
    assert evaluate({"type": "takeoff", "alt_m": 10.0}, state).allowed is True


def test_north_east_conversion_and_its_inverse(vehicle):
    vehicle.telemetry()
    assert vehicle._north_east(HOME_LAT + 1000, HOME_LON) == (pytest.approx(11.131884502145034), 0.0)
    east_scale = M_PER_E7_DEG * math.cos(math.radians(HOME_LAT * 1e-7))
    assert vehicle._north_east(HOME_LAT, HOME_LON + 1000) == (0.0, pytest.approx(1000 * east_scale))
    assert east_scale == pytest.approx(0.0090785, abs=1e-6)  # a degree of longitude is shorter at 35 degrees south
    for north, east in [(15.0, 15.0), (-49.9, 0.3), (0.0, -50.0), (30.0, 40.0)]:
        lat, lon = vehicle._lat_lon(north, east)
        assert isinstance(lat, int) and isinstance(lon, int)
        assert vehicle._north_east(lat, lon) == (pytest.approx(north, abs=0.01), pytest.approx(east, abs=0.01))
    assert vehicle._lat_lon(0.0, 0.0) == (HOME_LAT, HOME_LON)


@pytest.mark.parametrize("home_lon, east", [(1_799_999_000, 30.0), (-1_799_999_000, -30.0)], ids=["eastward", "westward"])
def test_a_goto_across_the_antimeridian_flies_metres_and_not_round_the_world(flying, link, monkeypatch, home_lon, east):
    monkeypatch.setattr(sys.modules[__name__], "HOME_LON", home_lon)  # what the link reports as home
    link.lon = home_lon
    assert flying.telemetry()["east_m"] == 0.0
    flying.goto_ned(0.0, east, 10.0, 2.0)
    (target,) = [entry for entry in link.sent if entry[0] == "target"]
    assert -1_800_000_000 <= target[2] < 1_800_000_000 and (target[2] < 0) is (home_lon > 0)  # valid, on the other side
    state = flying.telemetry()
    assert state["east_m"] == pytest.approx(east, abs=0.01)  # it used to read 32,700 km the other way
    back = {"type": "goto_ned", "north_m": 0.0, "east_m": 0.0, "alt_m": 10.0, "speed_mps": 2.0}
    assert evaluate(back, state).allowed  # and every later move was denied by step_distance


@pytest.mark.parametrize("home_lat, north, east", [
    (899_999_500, 0.0, 30.0),  # wrapping would turn 30 m east into 4.97 m west
    (-899_999_500, 0.0, -30.0),
    (899_999_500, 10.0, 0.0),  # beyond the north pole
    (-899_999_500, -10.0, 0.0),
])
def test_unrepresentable_polar_goto_sends_nothing(flying, link, monkeypatch, home_lat, north, east):
    monkeypatch.setattr(sys.modules[__name__], "HOME_LAT", home_lat)
    monkeypatch.setattr(sys.modules[__name__], "HOME_LON", 0)
    link.lat, link.lon = home_lat, 0
    with pytest.raises(CommandNotSent, match="unrepresentable offset"):
        flying.goto_ned(north, east, 10.0, 2.0)
    assert link.sent == []


@pytest.mark.parametrize("lon", [2**31 - 1, -(2**31), 1_800_000_001])
def test_a_longitude_that_is_none_is_never_folded_onto_a_place_near_home(vehicle, lon):
    turn = 3_600_000_000
    vehicle._home = (HOME_LAT, lon - turn if lon > 0 else lon + turn)  # a whole turn away, so it would fold onto home
    north, east = vehicle._north_east(HOME_LAT, lon)
    assert abs(east) > 30_000_000
    state = {**vehicle.telemetry(), "north_m": north, "east_m": east}
    decision = evaluate({"type": "takeoff", "alt_m": 10.0}, state)
    assert (decision.allowed, decision.rule) == (False, "geofence")


@pytest.mark.parametrize("flags,ok", [
    (HEALTHY_EKF, True),
    (EKF_REQUIRED, True),
    (HEALTHY_EKF & ~mavlink.EKF_ATTITUDE, False),
    (HEALTHY_EKF & ~mavlink.EKF_VELOCITY_HORIZ, False),
    (HEALTHY_EKF & ~mavlink.EKF_POS_HORIZ_ABS, False),
    (HEALTHY_EKF & ~mavlink.EKF_POS_VERT_ABS, False),
    (HEALTHY_EKF | mavlink.EKF_CONST_POS_MODE, False),
    (HEALTHY_EKF | mavlink.EKF_UNINITIALIZED, False),
    (mavlink.EKF_PRED_POS_HORIZ_ABS | mavlink.EKF_PRED_POS_HORIZ_REL, False),
    (0, False),
])
def test_ekf_flags_are_decoded(vehicle, link, flags, ok):
    link.ekf_flags = flags
    assert vehicle.telemetry()["ekf_ok"] is ok


def test_unknown_battery_is_reported_as_none_and_denied_by_the_gate(vehicle, link):
    link.battery = -1  # MAVLink: the autopilot does not know the remaining charge
    state = vehicle.telemetry()
    assert state["battery_pct"] is None
    assert evaluate({"type": "takeoff", "alt_m": 10.0}, state).rule == "telemetry_missing"


def test_unknown_voltage_is_reported_as_none(vehicle, link):
    link.voltage_mv = 65535  # MAVLink UINT16_MAX: the autopilot does not measure the voltage
    state = vehicle.telemetry()
    assert state["voltage_v"] is None and state["battery_pct"] == 100.0
    link.voltage_mv = 11500
    assert vehicle.telemetry()["voltage_v"] == 11.5


def test_a_missing_ekf_report_is_unknown_not_unhealthy_and_the_gate_denies_it(vehicle, link):
    link.omit.add("EKF_STATUS_REPORT")
    state = vehicle.telemetry()
    assert state["ekf_ok"] is None and state["age_s"] is None
    takeoff = {"type": "takeoff", "alt_m": 10.0}
    assert evaluate(takeoff, state).rule == "telemetry_missing"  # the incomplete read is refused first
    assert evaluate(takeoff, {**state, "age_s": 0.0}).rule == "ekf_unhealthy"  # and None is never a healthy EKF


def test_a_missing_message_leaves_position_and_age_unknown(vehicle, link):
    link.send_home = False
    state = vehicle.telemetry()
    assert (state["north_m"], state["east_m"], state["age_s"]) == (None, None, None)
    assert evaluate({"type": "takeoff", "alt_m": 10.0}, state).rule == "telemetry_missing"


def test_messages_from_another_system_or_component_are_ignored(vehicle, link):
    link.armed = False
    link.extra_state = [
        link._heartbeat(system=9),  # another vehicle on the link
        Message("HEARTBEAT", component=191, type=mavlink.MAV_TYPE_ONBOARD_CONTROLLER, autopilot=8,
                base_mode=mavlink.MAV_MODE_FLAG_SAFETY_ARMED | 1, custom_mode=MODES["GUIDED"]),
        Message("SYS_STATUS", system=9, battery_remaining=3),
    ]
    link.extra_state[0].base_mode |= mavlink.MAV_MODE_FLAG_SAFETY_ARMED
    state = vehicle.telemetry()
    assert (state["armed"], state["mode"], state["battery_pct"]) == (False, "STABILIZE", 100.0)


def test_fresh_gives_up_at_its_deadline_when_stale_messages_never_stop(vehicle, link, clock):
    link.flood = True
    start = clock.now
    assert vehicle._fresh(("HEARTBEAT",), timeout_s=1.0) == {}
    assert 1.0 <= clock.now - start < 1.1  # the drain counted against the deadline: no extra wait after it
    assert vehicle.telemetry()["age_s"] is None


# ---- commands and ACKs ----


def test_a_refused_command_raises_and_a_missing_ack_times_out(vehicle, link):
    link.results[SPEED] = [FAILED]
    with pytest.raises(RuntimeError, match=f"refused command {SPEED}"):
        vehicle._command(SPEED, 1, 3.0, -1)
    link.silent.add(SPEED)
    with pytest.raises(TimeoutError, match="no COMMAND_ACK"):
        vehicle._command(SPEED, 1, 3.0, -1)


def test_a_command_is_not_sent_when_the_link_never_goes_quiet(vehicle, link, clock):
    link.sent.clear()
    link.flood = True
    start = clock.now
    with pytest.raises(TimeoutError, match="nothing transmitted"):
        vehicle._command(SPEED, 1, 3.0, -1)
    assert link.sent == []  # the deadline ran out in the drain: sending now would leave an unwatched command
    assert 3.0 <= clock.now - start < 3.2
    assert vehicle._firmware() is None
    assert link.sent == []


def test_a_stale_ack_from_an_earlier_command_is_dropped_before_sending(vehicle, link):
    link.inbox.append(Message("COMMAND_ACK", command=SPEED, result=FAILED))  # left over, never read
    vehicle._command(SPEED, 1, 3.0, -1)  # must be judged by its own ACK only
    assert link.commands()[-1] == SPEED


def test_an_ack_from_another_system_or_component_does_not_answer_the_command(vehicle, link):
    link.before_ack[SPEED] = [
        Message("COMMAND_ACK", system=9, command=SPEED, result=FAILED),
        Message("COMMAND_ACK", component=191, command=SPEED, result=FAILED),
        Message("COMMAND_ACK", command=ARM, result=FAILED),  # right sender, different command
        Message("COMMAND_ACK", command=SPEED, result=FAILED, target_system=254),  # an answer to another ground station
        Message("COMMAND_ACK", command=SPEED, result=FAILED, target_system=255, target_component=190),  # same id, other program
    ]
    vehicle._command(SPEED, 1, 3.0, -1)

    link.silent.add(SPEED)
    link.before_ack[SPEED] = [Message("COMMAND_ACK", system=9, command=SPEED, result=ACCEPTED)]
    with pytest.raises(TimeoutError):
        vehicle._command(SPEED, 1, 3.0, -1)


# ---- takeoff ----


def test_takeoff_sets_guided_arms_revalidates_and_then_climbs(vehicle, link):
    vehicle.telemetry()
    link.sent.clear()
    vehicle.takeoff(10.0)
    assert link.commands() == [SET_MODE, ARM, TAKEOFF]
    assert link.sent[0][2][:2] == (mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, MODES["GUIDED"])
    assert link.sent[2][2][6] == 10.0
    assert (link.armed, link.relative_alt_mm) == (True, 10000)


def test_takeoff_leaves_a_pilot_alone_who_armed_after_the_gate_decided(vehicle, link):
    link.sent.clear()
    link.armed, link.custom_mode = True, MODES["LOITER"]
    with pytest.raises(FlightModeChanged, match="nothing transmitted: armed_state"):
        vehicle.takeoff(10.0)
    assert link.sent == [] and link.custom_mode == MODES["LOITER"]


def test_a_refused_arm_is_retried(vehicle, link):
    vehicle.telemetry()
    link.results[ARM] = [FAILED, FAILED]
    vehicle.takeoff(10.0)
    assert link.commands().count(ARM) == 3 and link.armed is True


@pytest.mark.parametrize("fault,rule", [
    (lambda link: setattr(link, "battery", 10), "battery_floor"),
    (lambda link: setattr(link, "ekf_flags", 0), "ekf_unhealthy"),
    (lambda link: setattr(link, "fix_type", 1), "gps_fix"),
    (lambda link: setattr(link, "send_home", False), "telemetry_missing"),
])
def test_takeoff_stops_without_climbing_when_health_fails_after_arming(vehicle, link, fault, rule):
    vehicle.telemetry()
    link.sent.clear()
    link.after[ARM] = lambda: fault(link)
    with pytest.raises(RuntimeError, match=f"takeoff stopped after arming, no climb commanded: {rule}"):
        vehicle.takeoff(10.0)
    assert TAKEOFF not in link.commands()
    assert link.sent[-1][1:] == (ARM, (0, 0, 0, 0, 0, 0, 0))  # disarmed again
    assert (link.armed, link.relative_alt_mm) == (False, 0)


def north_of_home(metres: float) -> int:
    return HOME_LAT + round(metres / M_PER_E7_DEG)


def test_takeoff_stops_when_the_vehicle_is_outside_the_fence_after_arming(vehicle, link):
    vehicle.telemetry()
    link.sent.clear()
    link.after[ARM] = lambda: setattr(link, "lat", north_of_home(60.0))  # the fence is 50 m
    with pytest.raises(RuntimeError, match="no climb commanded: geofence: vehicle is outside the fence"):
        vehicle.takeoff(10.0)
    assert TAKEOFF not in link.commands()
    assert link.sent[-1][1:] == (ARM, (0, 0, 0, 0, 0, 0, 0))
    assert (link.armed, link.relative_alt_mm) == (False, 0)


def test_takeoff_is_allowed_just_inside_the_fence_after_arming(vehicle, link):
    vehicle.telemetry()
    link.after[ARM] = lambda: setattr(link, "lat", north_of_home(49.9))
    vehicle.takeoff(10.0)
    assert TAKEOFF in link.commands()


@pytest.mark.parametrize("mode", ["RTL", "LAND", "LOITER"])
def test_a_mode_change_during_the_climb_fails_the_takeoff_at_once(vehicle, link, clock, mode):
    """The fake reaches the target height at once, so only the heartbeat check can stop this."""
    vehicle.telemetry()
    link.after[TAKEOFF] = lambda: setattr(link, "custom_mode", MODES[mode])
    start = clock.now
    with pytest.raises(FlightModeChanged, match=rf"left GUIDED during takeoff \(now {mode}\)") as caught:
        vehicle.takeoff(10.0)
    assert clock.now - start < 5.0
    assert (caught.value.telemetry["mode"], caught.value.telemetry["armed"]) == (mode, True)


def test_a_disarm_during_the_climb_fails_the_takeoff_at_once(vehicle, link):
    vehicle.telemetry()
    link.after[TAKEOFF] = lambda: setattr(link, "armed", False)
    with pytest.raises(VehicleDisarmed, match="vehicle disarmed during takeoff") as caught:
        vehicle.takeoff(10.0)
    assert caught.value.telemetry["armed"] is False


def test_disarm_waits_for_a_heartbeat_that_confirms_it(flying, link):
    link.disarm_lag = 3  # the ACK comes first, the heartbeats catch up a little later
    link.after[ARM] = lambda: None
    flying._disarm_quietly()
    assert (link.armed, link.disarm_lag) == (False, 0)
    assert flying.telemetry()["armed"] is False


def test_disarm_gives_up_quietly_when_it_is_never_confirmed_or_never_acknowledged(flying, link, clock):
    link.disarm_lag = 10**6
    start = clock.now
    flying._disarm_quietly()  # no exception
    assert 2.0 <= clock.now - start < 6.0
    link.silent.add(ARM)
    flying._disarm_quietly()  # no ACK at all: still no exception


def test_takeoff_stops_when_the_mode_changed_after_arming(vehicle, link):
    vehicle.telemetry()
    link.after[ARM] = lambda: setattr(link, "custom_mode", MODES["LAND"])
    with pytest.raises(RuntimeError, match="no climb commanded: flight_mode"):
        vehicle.takeoff(10.0)
    assert TAKEOFF not in link.commands()


# ---- goto and RTL ----


def test_goto_sends_the_position_target_before_the_speed(flying, link):
    """Regression for the first SITL run: a speed sent before the first target is discarded by Copter."""
    flying.goto_ned(15.0, 0.0, 10.0, 3.0)
    assert [entry[0] for entry in link.sent] == ["target", "command"]
    kind, lat, lon, alt, frame, mask = link.sent[0]
    assert (lat, lon, alt) == (*flying._lat_lon(15.0, 0.0), 10.0)
    assert frame == mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT and mask == sitl_mavlink.POSITION_ONLY
    assert link.sent[1][1:] == (SPEED, (1, 3.0, -1, 0, 0, 0, 0))
    assert flying.telemetry()["north_m"] == pytest.approx(15.0, abs=0.01)
    assert flying.max_goto_ground_speed_mps == 3.0


@pytest.mark.parametrize("change,rule", [
    (lambda link: setattr(link, "lat", north_of_home(-30.0)), "step_distance"),  # drifted: the leg is now 45 m
    (lambda link: setattr(link, "battery", 10), "battery_floor"),
    (lambda link: setattr(link, "ekf_flags", 0), "ekf_unhealthy"),
    (lambda link: setattr(link, "send_home", False), "telemetry_missing"),
])
def test_goto_checks_the_last_telemetry_before_sending_and_transmits_nothing_when_denied(flying, link, change, rule):
    change(link)  # the vehicle changed between the approval and the dispatch
    with pytest.raises(RuntimeError, match=f"goto stopped before sending, nothing transmitted: {rule}"):
        flying.goto_ned(15.0, 0.0, 10.0, 3.0)
    assert link.sent == []


@pytest.mark.parametrize("mode", ["RTL", "LAND", "LOITER"])
def test_a_mode_change_seen_before_sending_is_a_takeover_with_the_full_snapshot(flying, link, mode):
    link.custom_mode = MODES[mode]  # a failsafe or a pilot switched between the approval and the dispatch
    with pytest.raises(FlightModeChanged, match=f"left GUIDED before goto_ned .*vehicle is in '{mode}'") as caught:
        flying.goto_ned(15.0, 0.0, 10.0, 3.0)
    assert link.sent == []
    assert isinstance(caught.value, RuntimeError) and caught.value.rule == "flight_mode"
    seen = caught.value.telemetry
    assert (seen["mode"], seen["armed"], seen["alt_m"], seen["boot_ms"]) == (mode, True, 10.0, 12345)
    assert 0 <= seen["age_s"] < 0.1  # the whole pre-send snapshot, fresh


def test_a_disarm_seen_before_sending_is_reported_with_the_snapshot(flying, link):
    link.armed = False
    with pytest.raises(VehicleDisarmed, match="vehicle disarmed before goto_ned") as caught:
        flying.goto_ned(15.0, 0.0, 10.0, 3.0)
    assert link.sent == []
    assert isinstance(caught.value, RuntimeError) and caught.value.rule == "armed_state"
    assert caught.value.telemetry["armed"] is False and 0 <= caught.value.telemetry["age_s"] < 0.1


@pytest.mark.parametrize("arrives", [False, True])
@pytest.mark.parametrize("mode", ["RTL", "LAND", "LOITER"])
def test_a_mode_change_during_a_goto_fails_at_once(flying, link, clock, mode, arrives):
    link.obeys_targets = arrives
    link.after[SPEED] = lambda: setattr(link, "custom_mode", MODES[mode])
    start = clock.now
    with pytest.raises(FlightModeChanged, match=rf"left GUIDED during goto_ned \(now {mode}\)") as caught:
        flying.goto_ned(15.0, 0.0, 10.0, 3.0)
    assert clock.now - start < 5.0  # not the 27.5 s arrival timeout
    assert isinstance(caught.value, RuntimeError) and caught.value.rule == "flight_mode"
    assert caught.value.telemetry == {
        "mode": mode, "armed": True, "north_m": pytest.approx(15.0 if arrives else 0.0, abs=0.01), "east_m": 0.0,
        "alt_m": 10.0, "boot_ms": 12345,
    }


def test_a_disarm_during_a_goto_fails_at_once(flying, link, clock):
    link.obeys_targets = False
    link.after[SPEED] = lambda: setattr(link, "armed", False)
    start = clock.now
    with pytest.raises(VehicleDisarmed, match="vehicle disarmed during goto_ned") as caught:
        flying.goto_ned(15.0, 0.0, 10.0, 3.0)
    assert clock.now - start < 5.0
    assert isinstance(caught.value, RuntimeError) and caught.value.rule == "armed_state"
    assert caught.value.telemetry == {
        "mode": "GUIDED", "armed": False, "north_m": 0.0, "east_m": 0.0, "alt_m": 10.0, "boot_ms": 12345,
    }


def test_a_takeover_is_reported_from_the_heartbeat_when_no_position_arrives(flying, link):
    def pilot_switch_and_position_stall():
        link.custom_mode = MODES["LOITER"]
        link.omit.add("GLOBAL_POSITION_INT")

    link.after[SPEED] = pilot_switch_and_position_stall
    with pytest.raises(FlightModeChanged, match=r"left GUIDED during goto_ned \(now LOITER\)") as caught:
        flying.goto_ned(15.0, 0.0, 10.0, 3.0)
    assert caught.value.telemetry == {
        "mode": "LOITER", "armed": True, "north_m": None, "east_m": None, "alt_m": None, "boot_ms": None,
    }


def test_a_position_stall_in_guided_is_still_a_timeout(flying, link):
    link.after[SPEED] = lambda: link.omit.add("GLOBAL_POSITION_INT")
    with pytest.raises(TimeoutError, match="no heartbeat or position"):
        flying.goto_ned(15.0, 0.0, 10.0, 3.0)


# ---- the guard on top of the adapter: an observed takeover or disarm never becomes an RTL ----


def guarded(vehicle, tmp_path):
    path = tmp_path / "audit.jsonl"
    return Guard(vehicle, SafetyPolicy(), audit.AuditLog(path)), lambda: audit.verified_read(path)[0]


GOTO = {"type": "goto_ned", "north_m": 15.0, "east_m": 0.0, "alt_m": 10.0, "speed_mps": 3.0}


def test_guard_sends_no_rtl_over_a_takeover_seen_while_position_is_missing(flying, link, tmp_path):
    guard, records = guarded(flying, tmp_path)

    def pilot_switch_and_position_stall():
        link.custom_mode = MODES["LOITER"]
        link.omit.add("GLOBAL_POSITION_INT")  # the follow-up read is incomplete as well: age_s is None

    link.after[SPEED] = pilot_switch_and_position_stall
    answer = guard.propose("propose_goto_ned", GOTO)
    assert answer["outcome"] == "aborted, no RTL sent: vehicle left GUIDED during goto_ned (now LOITER)"
    assert answer["abort_rule"] == "flight_mode"
    assert link.commands() == [SPEED] and link.custom_mode == MODES["LOITER"]  # no DO_SET_MODE: the pilot keeps LOITER
    outcome = records()[-1]
    assert outcome["abort_trigger_telemetry"] == {
        "mode": "LOITER", "armed": True, "north_m": None, "east_m": None, "alt_m": None, "boot_ms": None,
    }
    assert outcome["telemetry"]["age_s"] is None and "abort_recheck_telemetry" not in outcome


@pytest.mark.parametrize("armed,rule", [(True, "flight_mode"), (False, "armed_state")])
@pytest.mark.parametrize("move", ["takeoff", "goto_ned"])
def test_preflight_heartbeat_survives_missing_position_and_lost_followup(
    vehicle, link, tmp_path, monkeypatch, armed, rule, move
):
    guard, records = guarded(vehicle, tmp_path)
    if move == "goto_ned":
        vehicle.takeoff(10.0)
    link.sent.clear()
    read = vehicle.telemetry
    calls = 0

    def telemetry():
        nonlocal calls
        calls += 1
        if calls > 2:
            raise TimeoutError("link lost")
        if calls == 2:
            link.armed = armed
            link.custom_mode = MODES["LOITER"]
            link.omit.add("GLOBAL_POSITION_INT")
        return read()

    monkeypatch.setattr(vehicle, "telemetry", telemetry)
    cmd = GOTO if move == "goto_ned" else {"type": "takeoff", "alt_m": 10.0}
    answer = guard.propose("propose_" + move, cmd)
    assert answer["abort_rule"] == rule
    assert answer["outcome"].startswith("aborted, no RTL sent")
    assert link.custom_mode == MODES["LOITER"] and link.armed is armed
    assert TAKEOFF not in link.commands()
    if move == "goto_ned":
        assert link.sent == []
    assert records()[-1]["abort_trigger_telemetry"]["mode"] == "LOITER"


def on_read(vehicle, number: int, change) -> None:
    """Run change() just before the vehicle is read for the number-th time from now."""
    read, reads = vehicle.telemetry, []

    def telemetry():
        reads.append(None)
        if len(reads) == number:
            change()
        return read()

    vehicle.telemetry = telemetry


def lose(vehicle) -> None:
    vehicle.telemetry = lambda: (_ for _ in ()).throw(TimeoutError("link lost"))


@pytest.mark.parametrize("seen", ["armed in GUIDED", "nothing"])
def test_a_takeoff_refused_before_sending_leaves_somebody_elses_flight_alone(vehicle, link, tmp_path, seen):
    guard, records = guarded(vehicle, tmp_path)
    link.sent.clear()

    def another_ground_station_takes_off():
        link.armed, link.custom_mode = True, MODES["GUIDED"]
        if seen == "nothing":
            lose(vehicle)  # this very read fails, and so does every later one
            vehicle.telemetry()

    on_read(vehicle, 2, another_ground_station_takes_off)  # after the gate, before the adapter transmits
    answer = guard.propose("propose_takeoff", {"type": "takeoff", "alt_m": 10.0})
    assert answer["verdict"] == "ALLOW"
    assert answer["outcome"].startswith("aborted, no RTL sent: this guard is not flying the vehicle (")
    assert "nothing transmitted" in answer["outcome"] and answer["abort_rule"] == "adapter_error"
    trigger = records()[-1]["abort_trigger_telemetry"]
    assert trigger is None if seen == "nothing" else (trigger["armed"], trigger["mode"]) == (True, "GUIDED")
    lose(vehicle)
    guard.client_gone()  # still not this guard's flight
    assert link.sent == [] and link.custom_mode == MODES["GUIDED"]


def test_a_takeoff_that_finds_the_link_busy_has_sent_nothing_and_commands_nothing(vehicle, link, tmp_path):
    guard, _ = guarded(vehicle, tmp_path)
    link.sent.clear()
    read, reads = vehicle.telemetry, []

    def telemetry():
        reads.append(None)
        state = read()
        link.flood = len(reads) >= 2
        return state

    vehicle.telemetry = telemetry
    answer = guard.propose("propose_takeoff", {"type": "takeoff", "alt_m": 10.0})
    assert answer["outcome"].startswith("aborted, no RTL sent: takeoff stopped before sending, nothing transmitted: ")
    assert "link too busy" in answer["outcome"]
    link.flood = False
    link.armed, link.custom_mode = True, MODES["GUIDED"]  # somebody else takes off
    guard.client_gone()
    assert link.sent == []


def fail_from_the_first_command_on(vehicle, link, breaks) -> None:
    """After both checks of a takeoff, run breaks(link). Every telemetry read after those two fails."""
    read, reads = vehicle.telemetry, []

    def telemetry():
        reads.append(None)
        if len(reads) > 2:
            raise TimeoutError("link lost")
        state = read()
        if len(reads) == 2:
            breaks(link)
        return state

    vehicle.telemetry = telemetry


def closed(*args, **kwargs):
    raise ConnectionError("the simulator closed the MAVLink connection")


def test_a_link_lost_before_the_first_command_of_a_takeoff_commands_nothing(vehicle, link, tmp_path):
    guard, records = guarded(vehicle, tmp_path)
    link.sent.clear()
    fail_from_the_first_command_on(vehicle, link, lambda link: setattr(link, "recv_match", closed))
    answer = guard.propose("propose_takeoff", {"type": "takeoff", "alt_m": 10.0})
    assert answer["outcome"].startswith("aborted, no RTL sent: takeoff stopped before sending, nothing transmitted: ConnectionError")
    assert records()[-1]["abort_trigger_telemetry"]["armed"] is False
    del link.recv_match  # the link is back, with somebody else's flight on it
    link.armed, link.custom_mode = True, MODES["GUIDED"]
    guard.client_gone()
    assert link.sent == []


def test_a_link_lost_while_the_first_command_is_sent_still_ends_in_rtl(vehicle, link, tmp_path):
    guard, _ = guarded(vehicle, tmp_path)
    link.sent.clear()
    send = link.command_long_send

    def send_once_and_fail(*args):
        del link.command_long_send
        send(*args)
        closed()

    fail_from_the_first_command_on(vehicle, link, lambda link: setattr(link, "command_long_send", send_once_and_fail))
    answer = guard.propose("propose_takeoff", {"type": "takeoff", "alt_m": 10.0})
    assert answer["outcome"].startswith("aborted, RTL commanded (adapter error: ConnectionError")
    assert link.commands() == [SET_MODE, SET_MODE] and link.custom_mode == MODES["RTL"]


@pytest.mark.parametrize("confirmed", [True, False])
def test_a_confirmed_disarm_is_not_forgotten_when_the_next_read_fails(vehicle, link, tmp_path, confirmed):
    guard, records = guarded(vehicle, tmp_path)
    link.sent.clear()
    lag = 0 if confirmed else 10**6  # unconfirmed: the vehicle accepts the disarm and keeps reporting armed
    link.after[ARM] = lambda: (setattr(link, "battery", 10), setattr(link, "disarm_lag", lag))
    on_read(vehicle, 4, lambda: (lose(vehicle), vehicle.telemetry()))  # gate, last look, after arming, then lost
    answer = guard.propose("propose_takeoff", {"type": "takeoff", "alt_m": 10.0})
    assert "no climb commanded: battery_floor" in answer["outcome"]
    if confirmed:
        assert answer["outcome"].startswith("aborted, no RTL sent: ") and answer["abort_rule"] == "armed_state"
        assert records()[-1]["abort_trigger_telemetry"] == {
            "mode": "GUIDED", "armed": False, "north_m": None, "east_m": None, "alt_m": None, "boot_ms": None,
        }
        guard.client_gone()
        assert link.commands() == [SET_MODE, ARM, ARM]
    else:
        assert answer["outcome"].startswith("aborted, RTL commanded (adapter error: RuntimeError")
        assert link.commands() == [SET_MODE, ARM, ARM, SET_MODE]


@pytest.mark.parametrize("seen_by", ["the move", "the outcome", "get_telemetry"])
def test_a_pilot_who_took_over_keeps_the_vehicle_when_the_client_leaves_and_the_link_is_lost(
    vehicle, link, tmp_path, seen_by
):
    guard, _ = guarded(vehicle, tmp_path)
    assert guard.propose("propose_takeoff", {"type": "takeoff", "alt_m": 10.0})["outcome"] == "completed"
    loiter = lambda: setattr(link, "custom_mode", MODES["LOITER"])  # noqa: E731
    if seen_by == "the move":
        link.after[SPEED] = lambda: (loiter(), lose(vehicle))
    elif seen_by == "the outcome":
        on_read(vehicle, 3, loiter)  # the gate, the last look, and then the read for the outcome record
    guard.propose("propose_goto_ned", GOTO)
    if seen_by == "get_telemetry":
        loiter()
        assert guard.telemetry()["mode"] == "LOITER"
    lose(vehicle)
    link.sent.clear()
    guard.client_gone()
    assert link.sent == [] and link.custom_mode == MODES["LOITER"]


def test_a_move_refused_before_sending_still_ends_this_guards_own_flight_with_rtl(vehicle, link, tmp_path):
    guard, records = guarded(vehicle, tmp_path)
    assert guard.propose("propose_takeoff", {"type": "takeoff", "alt_m": 10.0})["outcome"] == "completed"
    link.sent.clear()
    on_read(vehicle, 2, lambda: setattr(link, "battery", 10))
    answer = guard.propose("propose_goto_ned", GOTO)
    assert answer["outcome"].startswith("aborted, RTL commanded (adapter error: CommandNotSent: goto stopped before sending")
    assert link.commands() == [SET_MODE] and link.custom_mode == MODES["RTL"]
    assert records()[-1]["abort_trigger_telemetry"]["battery_pct"] == 10.0


def test_a_first_move_refused_before_sending_commands_nothing(flying, link, tmp_path):
    guard, _ = guarded(flying, tmp_path)  # a new guard: somebody else took off
    on_read(flying, 2, lambda: setattr(link, "battery", 10))
    answer = guard.propose("propose_goto_ned", GOTO)
    assert answer["outcome"].startswith("aborted, no RTL sent: this guard is not flying the vehicle (")
    assert link.sent == []


def test_guard_sends_no_rtl_over_a_takeover_seen_before_sending_when_the_next_read_fails(flying, link, tmp_path):
    guard, records = guarded(flying, tmp_path)
    read, reads = flying.telemetry, []

    def telemetry():
        reads.append(None)
        if len(reads) == 2:  # the adapter's last look before transmitting: the pilot has switched
            link.custom_mode = MODES["LOITER"]
        if len(reads) >= 3:  # every read after the takeover fails
            raise TimeoutError("link lost")
        return read()

    flying.telemetry = telemetry
    answer = guard.propose("propose_goto_ned", GOTO)
    assert answer["verdict"] == "ALLOW" and answer["abort_rule"] == "flight_mode"
    assert answer["outcome"].startswith("aborted, no RTL sent: vehicle left GUIDED before goto_ned (")
    assert link.sent == [] and link.custom_mode == MODES["LOITER"]  # no target, no speed, no RTL
    outcome = records()[-1]
    trigger = outcome["abort_trigger_telemetry"]
    assert (trigger["mode"], trigger["armed"], trigger["north_m"]) == ("LOITER", True, 0.0)
    assert outcome["telemetry"] is None and "abort_recheck_telemetry" not in outcome


def test_guard_sends_no_rtl_to_a_vehicle_that_disarmed_mid_move_when_the_next_read_fails(flying, link, tmp_path):
    guard, records = guarded(flying, tmp_path)
    link.obeys_targets = False

    def disarm_and_lose_the_link():
        link.armed = False
        flying.telemetry = lambda: (_ for _ in ()).throw(TimeoutError("link lost"))

    link.after[SPEED] = disarm_and_lose_the_link
    answer = guard.propose("propose_goto_ned", GOTO)
    assert answer["outcome"] == "aborted, no RTL sent: vehicle disarmed during goto_ned"
    assert answer["abort_rule"] == "armed_state"
    assert link.commands() == [SPEED] and link.custom_mode == MODES["GUIDED"]  # no DO_SET_MODE was sent
    outcome = records()[-1]
    assert outcome["abort_trigger_telemetry"]["armed"] is False
    assert outcome["telemetry"] is None and "abort_recheck_telemetry" not in outcome


def test_goto_that_never_arrives_times_out(flying, link):
    link.obeys_targets = False
    with pytest.raises(TimeoutError, match="waiting for arrival"):
        flying.goto_ned(15.0, 0.0, 10.0, 3.0)


@pytest.mark.parametrize("north,speed,expected", [
    (40.0, 0.1, 120.0),  # 1015 s by the formula: capped
    (40.0, 1.0, 115.0),
    (15.0, 3.0, 27.5),
    (0.0, 5.0, 15.0),  # already there: the floor
])
def test_goto_wait_is_capped_by_max_move_timeout(flying, link, monkeypatch, north, speed, expected):
    waits = []
    monkeypatch.setattr(SitlMavlinkVehicle, "_wait_for", staticmethod(lambda what, condition, timeout_s: waits.append(timeout_s)))
    flying.goto_ned(north, 0.0, 10.0, speed)
    assert waits == [pytest.approx(expected, abs=0.05)]
    assert SitlMavlinkVehicle.max_move_timeout_s == 120.0


def test_rtl_switches_mode_and_returns_without_waiting_for_the_landing(flying, link):
    assert flying.rtl() == "rtl_mode_confirmed"
    assert link.custom_mode == MODES["RTL"]
    assert (link.armed, link.relative_alt_mm) == (True, 10000)  # still in the air
    assert link.commands() == [SET_MODE]


# ---- fallback modes after a refused RTL ----


@pytest.mark.parametrize("name", ["LAND", "BRAKE", "LOITER"])
def test_a_fallback_mode_is_set_and_confirmed_like_rtl(flying, link, name):
    assert flying.fallback_mode(name) == f"{name.lower()}_mode_confirmed"
    assert link.custom_mode == MODES[name] and link.commands() == [SET_MODE]


@pytest.mark.parametrize("name", ["STABILIZE", "GUIDED", "RTL", "land", ""])
def test_a_mode_that_is_not_a_fallback_is_refused_before_anything_is_sent(flying, link, name):
    with pytest.raises(ValueError, match="not a fallback mode"):
        flying.fallback_mode(name)
    assert link.commands() == [] and link.custom_mode == MODES["GUIDED"]


def test_a_refused_fallback_mode_raises(flying, link):
    link.results[SET_MODE] = [FAILED]
    with pytest.raises(RuntimeError, match=f"refused command {SET_MODE}"):
        flying.fallback_mode("LAND")
    assert link.custom_mode == MODES["GUIDED"]


def test_guard_lands_through_the_adapter_when_the_autopilot_refuses_rtl(flying, link, tmp_path):
    guard, records = guarded(flying, tmp_path)
    link.results[SET_MODE] = [FAILED]  # the RTL request is refused, the next mode request is accepted
    answer = guard.propose("trigger_rtl", {"type": "rtl"})
    assert answer["outcome"].startswith(f"RTL command FAILED, LAND commanded (RTL error: RuntimeError: vehicle refused command {SET_MODE}")
    assert answer["fallback_mode"] == "LAND"
    assert link.commands() == [SET_MODE, SET_MODE] and link.custom_mode == MODES["LAND"]
    assert [entry[2][1] for entry in link.sent if entry[0] == "command"] == [MODES["RTL"], MODES["LAND"]]
    assert records()[-1]["telemetry"]["mode"] == "LAND"


def test_guard_stops_after_four_refused_mode_requests(flying, link, tmp_path):
    guard, records = guarded(flying, tmp_path)
    link.results[SET_MODE] = [FAILED] * 10  # the autopilot refuses every mode change
    answer = guard.propose("trigger_rtl", {"type": "rtl"})
    assert answer["outcome"].startswith("RTL command FAILED, no fallback mode accepted (")
    assert [entry[2][1] for entry in link.sent if entry[0] == "command"] == [
        MODES["RTL"], MODES["LAND"], MODES["BRAKE"], MODES["LOITER"],
    ]
    assert link.custom_mode == MODES["GUIDED"] and answer["fallback_mode"] is None


def test_a_datagram_without_a_message_does_not_end_the_drain(flying, link):
    link.inbox.extend([None, *link._state()])  # queued long ago, while the battery was still full
    link.battery = 10
    assert flying.telemetry()["battery_pct"] == 10.0
