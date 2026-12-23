"""SitlMavlinkVehicle over real loopback sockets, against a small simulator that speaks real MAVLink.

tests/test_sitl_mavlink_offline.py replaces the pymavlink connection. These tests keep it, because
the behaviour they pin down lives there: which heartbeat it reports first, what it leaves unset, and
what it does when the other end closes. No ArduPilot is started and only 127.0.0.1 is used.
"""

from __future__ import annotations

import socket
import threading
import time

import pytest

from sitl_mcp_guard.adapters.sitl_mavlink import EKF_REQUIRED, SitlMavlinkVehicle

mavlink = pytest.importorskip("pymavlink.mavutil").mavlink
HOME = (-353632610, 1491652300)
GUIDED, LOITER, RTL = 4, 5, 6


class Simulator(threading.Thread):
    """Sends state at 20 Hz and accepts every command. kind says who opens the connection."""

    def __init__(self, kind: str, port: int, others: bool = False, silent_s: float = 0.0):
        super().__init__(daemon=True)
        self.kind, self.port, self.others = kind, port, others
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
        if kind == "tcp":  # the simulator listens, like ArduPilot SITL on 5760
            self.listener = socket.create_server(("127.0.0.1", port))
            self.listener.settimeout(5)
        self.start()

    def connect(self) -> socket.socket:
        if self.kind == "udpin":
            peer = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            peer.bind(("127.0.0.1", 0))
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
        self.peer = self.connect()
        self.peer.settimeout(0.05)
        while self.running:
            if self.others:
                for sender, kind in ((self.station, mavlink.MAV_TYPE_GCS),
                                     (self.companion, mavlink.MAV_TYPE_ONBOARD_CONTROLLER)):
                    sender.heartbeat_send(kind, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 4)
            if time.monotonic() >= self.speaks_at:
                self.send_state()
            try:
                received = self.peer.recv(4096)
            except OSError:
                continue
            for message in self.vehicle.parse_buffer(received) or []:
                if message.get_type() == "COMMAND_LONG":
                    self.obey(message)
        for end in (self.peer, self.listener):
            if end is not None:
                end.close()

    def send_state(self) -> None:
        base_mode = mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mavlink.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
        self.vehicle.heartbeat_send(mavlink.MAV_TYPE_QUADROTOR, mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, base_mode, self.mode, 4)
        self.vehicle.global_position_int_send(1, *HOME, 0, 0, 0, 0, 0, 0)
        self.vehicle.sys_status_send(0, 0, 0, 0, 12400, 0, 90, 0, 0, 0, 0, 0, 0)
        self.vehicle.ekf_status_report_send(EKF_REQUIRED, 0, 0, 0, 0, 0)
        self.vehicle.gps_raw_int_send(0, 6, *HOME, 0, 0, 0, 0, 0, 10)
        self.vehicle.home_position_send(*HOME, 0, 0, 0, 0, [1, 0, 0, 0], 0, 0, 0)

    def obey(self, message) -> None:
        self.commands.append(message.command)
        self.targets.add((message.target_system, message.target_component))
        if message.command == mavlink.MAV_CMD_DO_SET_MODE:
            self.mode = int(message.param2)
        self.vehicle.command_ack_send(message.command, mavlink.MAV_RESULT_ACCEPTED)
        if message.command == mavlink.MAV_CMD_REQUEST_MESSAGE:
            self.vehicle.autopilot_version_send(0, 4 << 24, 0, 0, 0, [0] * 8, [0] * 8, [0] * 8, 0, 0, 0)

    def stop(self) -> None:
        self.running = False
        self.join(5)


@pytest.fixture
def world():
    """start(kind, ...) runs a simulator. adapter(kind) connects to it. Everything is closed afterwards."""

    class World:
        def __init__(self):
            self.open = []
            self.ports = {}

        def port(self, kind: str) -> int:
            if kind not in self.ports:
                family = socket.SOCK_DGRAM if kind == "udpin" else socket.SOCK_STREAM
                with socket.socket(socket.AF_INET, family) as probe:
                    probe.bind(("127.0.0.1", 0))
                    self.ports[kind] = probe.getsockname()[1]
            return self.ports[kind]

        def start(self, kind: str, **options) -> Simulator:
            simulator = Simulator(kind, self.port(kind), **options)
            self.open.append(simulator.stop)
            return simulator

        def adapter(self, kind: str) -> SitlMavlinkVehicle:
            vehicle = SitlMavlinkVehicle(f"{kind}:127.0.0.1:{self.port(kind)}", connect_timeout_s=10)
            self.open.append(vehicle.master.close)
            return vehicle

    world = World()
    yield world
    for close in reversed(world.open):
        close()


@pytest.mark.parametrize("kind", ["udpin", "tcp", "tcpin"])
def test_the_adapter_talks_to_the_autopilot_and_not_to_the_other_heartbeats(world, kind):
    # A ground station and a companion computer (same system id as the vehicle) are heard first.
    simulator = world.start(kind, others=True, silent_s=0.3)
    vehicle = world.adapter(kind)
    simulator.armed, simulator.mode = True, LOITER
    time.sleep(0.1)  # the heartbeats sent before the change are on their way
    # The companion's heartbeat says disarmed. Read as the vehicle's, it would allow a takeoff over a flying pilot.
    assert {(state["armed"], state["mode"]) for state in (vehicle.telemetry() for _ in range(10))} == {(True, "LOITER")}
    assert vehicle.rtl() == "rtl_mode_confirmed" and simulator.mode == RTL
    assert simulator.targets == {(1, 1)}  # nothing was sent to system 0 or to any component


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
