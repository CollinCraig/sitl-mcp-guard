"""SitlMavlinkVehicle over real loopback sockets, against a small simulator that speaks real MAVLink.

tests/test_sitl_mavlink_offline.py replaces the pymavlink connection. These tests keep it, because
the behaviour they pin down lives there: which heartbeat it reports first, what it leaves unset, and
what it does when the other end closes. No ArduPilot is started and only 127.0.0.1 is used.
"""

from __future__ import annotations

import random
import socket
import threading
import time

import pytest

from sitl_mcp_guard.adapters.sitl_mavlink import EKF_REQUIRED, SitlMavlinkVehicle

mavlink = pytest.importorskip("pymavlink.mavutil").mavlink
HOME = (-353632610, 1491652300)
GUIDED, LOITER, RTL = 4, 5, 6
NOT_ARDUPILOT, ARDUPILOT = mavlink.MAV_AUTOPILOT_INVALID, mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA


class Simulator(threading.Thread):
    """Sends state at 20 Hz and accepts every command. kind says who opens the connection.

    others is the (component type, autopilot) a companion computer reports, with a ground station beside it.
    refuses is a command this vehicle refuses, right after it accepted the same one from another program.
    """

    def __init__(self, kind: str, port: int, others=None, silent_s: float = 0.0, refuses: int | None = None):
        super().__init__(daemon=True)
        self.kind, self.port, self.others, self.refuses = kind, port, others, refuses
        self.speaks_at = time.monotonic() + silent_s
        self.armed, self.mode = False, 0
        self.commands: list[int] = []
        self.targets: set[tuple[int, int]] = set()
        self.running = True
        self.peer: socket.socket | None = None
        self.vehicle = mavlink.MAVLink(self, srcSystem=1, srcComponent=1)
        self.companion = mavlink.MAVLink(self, srcSystem=1, srcComponent=191)
        self.station = mavlink.MAVLink(self, srcSystem=254, srcComponent=190)
        self.listener = None
        if kind == "tcp":  # the simulator listens, like ArduPilot SITL on 5760. Port 0: the system picks a free one.
            self.listener = socket.create_server(("127.0.0.1", port))
            self.listener.settimeout(5)
            self.port = self.listener.getsockname()[1]
        self.start()

    def connect(self) -> socket.socket:
        if self.kind == "udpin":
            peer = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            peer.connect(("127.0.0.1", self.port))
            return peer
        if self.listener is not None:
            return self.listener.accept()[0]
        deadline = time.monotonic() + 5
        while True:  # tcpin: the adapter listens, and may not be up yet
            try:
                return socket.create_connection(("127.0.0.1", self.port), timeout=1)
            except OSError:
                if time.monotonic() > deadline:
                    raise
                time.sleep(0.05)

    def write(self, data: bytes) -> None:
        try:
            self.peer.send(data)
        except OSError:
            pass  # the adapter is not listening yet, or has gone

    def run(self) -> None:
        try:
            self.peer = self.connect()
            self.peer.settimeout(0.05)
            self.serve()
        finally:
            for end in (self.peer, self.listener):
                if end is not None:
                    end.close()

    def serve(self) -> None:
        while self.running:
            if self.others is not None:
                kind, autopilot = self.others
                self.station.heartbeat_send(mavlink.MAV_TYPE_GCS, autopilot, 0, 0, 4)
                self.companion.heartbeat_send(kind, autopilot, 0, 0, 4)
            if time.monotonic() >= self.speaks_at:
                self.send_state()
            try:
                received = self.peer.recv(4096)
            except OSError:
                continue
            for message in self.vehicle.parse_buffer(received) or []:
                if message.get_type() == "COMMAND_LONG":
                    self.obey(message)

    def send_state(self) -> None:
        base_mode = mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mavlink.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
        self.vehicle.heartbeat_send(mavlink.MAV_TYPE_QUADROTOR, ARDUPILOT, base_mode, self.mode, 4)
        self.vehicle.global_position_int_send(1, *HOME, 0, 0, 0, 0, 0, 0)
        self.vehicle.sys_status_send(0, 0, 0, 0, 12400, 0, 90, 0, 0, 0, 0, 0, 0)
        self.vehicle.ekf_status_report_send(EKF_REQUIRED, 0, 0, 0, 0, 0)
        self.vehicle.gps_raw_int_send(0, 6, *HOME, 0, 0, 0, 0, 0, 10)
        self.vehicle.home_position_send(*HOME, 0, 0, 0, 0, [1, 0, 0, 0], 0, 0, 0)

    def obey(self, message) -> None:
        self.commands.append(message.command)
        self.targets.add((message.target_system, message.target_component))
        asked_by = (message.get_srcSystem(), message.get_srcComponent())
        if message.command == self.refuses:
            other_program = (asked_by[0], 190)  # a ground station with the adapter's own system id
            self.vehicle.command_ack_send(message.command, mavlink.MAV_RESULT_ACCEPTED, 0, 0, *other_program)
            self.vehicle.command_ack_send(message.command, mavlink.MAV_RESULT_DENIED, 0, 0, *asked_by)
            return
        if message.command == mavlink.MAV_CMD_DO_SET_MODE:
            self.mode = int(message.param2)
        self.vehicle.command_ack_send(message.command, mavlink.MAV_RESULT_ACCEPTED, 0, 0, *asked_by)
        if message.command == mavlink.MAV_CMD_REQUEST_MESSAGE:
            self.vehicle.autopilot_version_send(0, 4 << 24, 0, 0, 0, [0] * 8, [0] * 8, [0] * 8, 0, 0, 0)

    def stop(self) -> None:
        self.running = False
        self.join(10)  # longer than any wait in connect()
        assert not self.is_alive(), "the simulator thread did not end"


@pytest.fixture
def world():
    """start(kind, ...) runs a simulator. adapter(kind) connects to it. Everything is closed afterwards."""

    class World:
        def __init__(self):
            self.open = []
            self.ports = {}

        def port(self, kind: str) -> int:
            """The port of this kind of link. 0 for a tcp simulator that has not started: it binds its own.

            The adapter itself binds the other two, by number, so the probe has to let go of the port first.
            The number is from below the range systems give out for port 0, so no other program is handed it.
            """
            if kind not in self.ports:
                if kind == "tcp":
                    return 0
                family = socket.SOCK_DGRAM if kind == "udpin" else socket.SOCK_STREAM
                for _ in range(100):
                    port = random.randrange(20000, 32000)
                    with socket.socket(socket.AF_INET, family) as probe:
                        try:
                            probe.bind(("127.0.0.1", port))
                        except OSError:
                            continue  # in use, or reserved by the system
                    self.ports[kind] = port
                    break
            return self.ports[kind]

        def start(self, kind: str, **options) -> Simulator:
            simulator = Simulator(kind, self.port(kind), **options)
            self.open.append(simulator.stop)
            self.ports[kind] = simulator.port
            return simulator

        def adapter(self, kind: str) -> SitlMavlinkVehicle:
            vehicle = SitlMavlinkVehicle(f"{kind}:127.0.0.1:{self.ports[kind]}", connect_timeout_s=10)
            self.open.append(vehicle.master.close)
            return vehicle

    world = World()
    yield world
    failures = []
    for close in reversed(world.open):  # every one of them, also when one fails
        try:
            close()
        except Exception as exc:
            failures.append(exc)
    assert failures == []


@pytest.mark.parametrize("kind, others", [
    ("udpin", (mavlink.MAV_TYPE_ONBOARD_CONTROLLER, NOT_ARDUPILOT)),
    ("tcp", (mavlink.MAV_TYPE_ONBOARD_CONTROLLER, NOT_ARDUPILOT)),
    ("tcpin", (mavlink.MAV_TYPE_ONBOARD_CONTROLLER, NOT_ARDUPILOT)),
    ("udpin", (mavlink.MAV_TYPE_ONBOARD_CONTROLLER, ARDUPILOT)),  # some programs name the autopilot they talk to
    ("udpin", (mavlink.MAV_TYPE_CAMERA, ARDUPILOT)),  # pymavlink takes this one for the vehicle, modes and all
], ids=["udpin", "tcp", "tcpin", "says-ardupilot", "camera-says-ardupilot"])
def test_the_adapter_talks_to_the_autopilot_and_not_to_the_other_heartbeats(world, kind, others):
    # A ground station and a companion computer (same system id as the vehicle) are heard first.
    simulator = world.start(kind, others=others, silent_s=0.3)
    vehicle = world.adapter(kind)
    simulator.armed, simulator.mode = True, LOITER
    time.sleep(0.1)  # the heartbeats sent before the change are on their way
    # The companion's heartbeat says disarmed. Read as the vehicle's, it would allow a takeoff over a flying pilot.
    assert {(state["armed"], state["mode"]) for state in (vehicle.telemetry() for _ in range(10))} == {(True, "LOITER")}
    assert vehicle.rtl() == "rtl_mode_confirmed" and simulator.mode == RTL
    assert simulator.targets == {(1, 1)}  # nothing was sent to system 0 or to any component


def test_flight_modes_do_not_follow_the_last_heartbeat_of_the_system(world):
    simulator = world.start("tcp")
    vehicle = world.adapter("tcp")
    # What pymavlink stores when a camera with the vehicle's system id names ArduPilot as its autopilot.
    vehicle.master.sysid_state[1].mav_type = mavlink.MAV_TYPE_CAMERA
    assert vehicle.master.mode_mapping() is None
    assert vehicle.rtl() == "rtl_mode_confirmed" and simulator.mode == RTL


def test_an_answer_to_another_program_with_the_same_system_id_does_not_count(world):
    # The vehicle accepts the speed another ground station (255, 190) asked for, and refuses this adapter's (255, 0).
    speed = mavlink.MAV_CMD_DO_CHANGE_SPEED
    world.start("tcp", refuses=speed)
    vehicle = world.adapter("tcp")
    with pytest.raises(RuntimeError, match=f"vehicle refused command {speed}: MAV_RESULT {mavlink.MAV_RESULT_DENIED}"):
        vehicle._command(speed, 1, 3.0, -1)
    assert vehicle.rtl() == "rtl_mode_confirmed"


def test_a_tcp_simulator_that_closes_is_an_error_at_once_and_prints_nothing(world, capfd):
    simulator = world.start("tcp")
    vehicle = world.adapter("tcp")
    simulator.stop()
    started = time.monotonic()
    for call in (vehicle.telemetry, vehicle.rtl, lambda: vehicle.fallback_mode("LAND")):
        with pytest.raises(ConnectionError):
            call()
    vehicle._disarm_quietly()  # best effort: a lost link must not replace the reason the takeoff was stopped
    assert time.monotonic() - started < 2.0  # each of these used to spin until its deadline of 3 s or more
    assert capfd.readouterr().out == ""


def test_a_tcpin_link_accepts_the_simulator_again_after_it_closed(world):
    first = world.start("tcpin")
    vehicle = world.adapter("tcpin")
    first.stop()
    second = world.start("tcpin")
    assert vehicle.telemetry()["mode"] == "STABILIZE"
    vehicle._set_mode("GUIDED")
    assert second.mode == GUIDED


def test_a_udp_simulator_can_restart_on_another_port(world):
    # pymavlink keeps sending to the old address as well. Windows reports that as a reset on the next read.
    first = world.start("udpin")
    vehicle = world.adapter("udpin")
    first.stop()
    second = world.start("udpin")
    assert vehicle.telemetry()["mode"] == "STABILIZE"  # heard again
    vehicle._set_mode("GUIDED")
    assert vehicle.rtl() == "rtl_mode_confirmed" and second.mode == RTL
