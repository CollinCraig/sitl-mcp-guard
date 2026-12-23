"""Run one isolated Copter 4.7.2 flight. Use run_sitl_fault_scenarios.sh on Linux or WSL."""

import argparse
import json
import math
import socket
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from sitl_mcp_guard import audit
from sitl_mcp_guard.adapters.sitl_mavlink import SitlMavlinkVehicle, mavlink
from sitl_mcp_guard.guard import Guard
from sitl_mcp_guard.safety_gate import SafetyPolicy

REPO = Path(__file__).resolve().parents[1]
GRID = [{"north_m": 30, "east_m": 0, "alt_m": 10}, {"north_m": 30, "east_m": 15, "alt_m": 10}]
TARGET = "SET_POSITION_TARGET_GLOBAL_INT"
SPEEDUP = 2  # simulator clock rate. Audit ts is wall time, boot_ms is vehicle time.


def require(condition, message):
    if not condition:
        raise ValueError(message)


def wait_state(vehicle, ready, description, timeout=60):
    deadline = time.monotonic() + timeout
    state = None
    while time.monotonic() < deadline:
        state = vehicle.telemetry()
        if state["age_s"] is not None and state["age_s"] <= 2 and ready(state):
            return state
    raise TimeoutError(f"{description}: last sample {state}")


def set_param(control, name, value):
    link = control.master
    link.mav.param_set_send(link.target_system, link.target_component, name.encode(), value,
                            mavlink.MAV_PARAM_TYPE_REAL32)
    deadline = time.monotonic() + 4
    while time.monotonic() < deadline:
        reply = link.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.3)
        # The value travels as a 32-bit float: 0.1 comes back as 0.10000000149. abs_tol covers zero.
        if (reply and control._from_vehicle(reply) and reply.param_id == name
                and math.isclose(reply.param_value, value, rel_tol=1e-5, abs_tol=1e-6)):
            return
    raise TimeoutError(f"no matching PARAM_VALUE for {name}={value}")


def center_pilot_throttle(control):
    # Copter LOITER uses the pilot's throttle stick for vertical speed.
    link = control.master
    link.mav.rc_channels_override_send(link.target_system, link.target_component,
                                       65535, 65535, 1500, 65535, 65535, 65535, 65535, 65535)


def record_sends(vehicle, log):
    # pymavlink calls this after the bytes were written to the guard socket.
    def sent(message):
        log.append({"event": "guard_tx", "message": message.to_dict()})
    vehicle.master.mav.set_send_callback(sent)


def exercise(case, guard, control, log):
    def observe(label, state):
        log.append({"event": "observation", "label": label, "telemetry": state})

    ready = wait_state(control, lambda s: s["ekf_ok"] and s["gps_fix"] >= 3 and s["battery_pct"] >= 25,
                       "healthy before takeoff", 120)
    observe("ready", ready)
    require(guard.propose("propose_takeoff", {"type": "takeoff", "alt_m": 10}).get("outcome") == "completed",
            "takeoff failed")
    grid = {"type": "inspection_grid", "waypoints": GRID, "speed_mps": 2}
    if case == "A":
        # Synchronize at actual arrival. The real adapter flies the leg, then the
        # injector finishes before control returns to Guard._fly_grid for leg 2.
        fly_leg = guard.vehicle.goto_ned

        def fly_then_drop(*args):
            try:
                fly_leg(*args)
            finally:
                guard.vehicle.goto_ned = fly_leg  # also when leg 1 raises: the hook runs once
            observe("leg 1 arrival", control.telemetry())
            set_param(control, "SIM_BATT_VOLTAGE", 11.5)
            # The analog battery monitor integrates current. A voltage step by
            # itself does not reset SYS_STATUS.battery_remaining.
            control._command(mavlink.MAV_CMD_BATTERY_RESET, 1, 20)
            log.append({"event": "injection", "label": "SIM_BATT_VOLTAGE=11.5 V, battery 1 reset to 20%"})
            observe("low charge", wait_state(control, lambda s: 0 <= s["battery_pct"] < 25, "battery drop"))

        guard.vehicle.goto_ned = fly_then_drop
        try:
            guard.propose("propose_inspection_grid", grid)
        finally:
            guard.vehicle.goto_ned = fly_leg  # also when the grid was denied and no leg ran
        observe("landed", wait_state(control, lambda s: s["armed"] is False, "RTL landing", 180))
    elif case == "B":
        with ThreadPoolExecutor(max_workers=1) as executor:
            flight = executor.submit(guard.propose, "propose_inspection_grid", grid)
            state = wait_state(control, lambda s: 4 <= s["north_m"] <= 20 and s["mode"] == "GUIDED", "in transit")
            observe("pilot switch", state)
            center_pilot_throttle(control)
            control._set_mode("LOITER")
            log.append({"event": "injection", "label": "LOITER confirmed on independent link"})
            flight.result()
        for _ in range(5):
            center_pilot_throttle(control)
            observe("pilot hold", control.telemetry())
    else:
        observe("before GPS loss", control.telemetry())
        set_param(control, "SIM_GPS1_ENABLE", 0)
        log.append({"event": "injection", "label": "SIM_GPS1_ENABLE=0 confirmed"})
        observe("GPS loss", wait_state(control, lambda s: s["gps_fix"] < 3, "loss of 3D fix"))
        guard.propose("propose_goto_ned", {"type": "goto_ned", **GRID[0], "speed_mps": 2})


def check_flight(case, rows):
    """Replay acceptance from the chain, including what left the guard socket.

    Raises ValueError for every failed or missing piece of evidence, also when a record or
    a field is absent or has the wrong type.
    """
    try:
        return _check_flight(case, rows)
    except (KeyError, IndexError, TypeError, AttributeError) as exc:
        raise ValueError(f"audit record is missing or malformed: {type(exc).__name__}: {exc}") from exc


def _check_flight(case, rows):
    def events(name):
        return [r for r in rows if r["event"] == name]

    def samples(label):
        return [r["telemetry"] for r in events("observation") if r["label"] == label]

    def first(items, what):
        require(len(items) >= 1, f"missing {what}")
        return items[0]

    proposals = events("proposal")
    outcomes = events("outcome")
    legs = events("leg")
    tx = events("guard_tx")
    state = first(samples("ready"), "ready observation")
    require(str(state["firmware"]).startswith("ArduPilot 4.7.2 (") and state["armed"] is False, "wrong startup state")
    require(len(proposals) == 2 and len(outcomes) >= 1 and proposals[0]["tool"] == "propose_takeoff"
            and proposals[0]["verdict"] == "ALLOW" and outcomes[0]["status"] == "completed", "missing successful takeoff")
    airborne = proposals[1]["telemetry"]
    require(airborne["armed"] and airborne["alt_m"] >= 9, "second proposal was not airborne")
    injections = events("injection")
    require(len(injections) == 1, "expected one confirmed fault")
    injected = injections[0]["seq"]
    sent = [r["message"] for r in tx]
    targets = [m for m in sent if m["mavpackettype"] == TARGET]
    if case == "C":
        commands = [r["message"]["command"] for r in tx
                    if proposals[0]["seq"] < r["seq"] < outcomes[0]["seq"]
                    and r["message"]["mavpackettype"] == "COMMAND_LONG"]
        # A refused arm can be retried before the simulator is ready.
        require(outcomes[0]["seq"] < injected and len(commands) >= 3
                and commands[0] == mavlink.MAV_CMD_DO_SET_MODE and commands[-1] == mavlink.MAV_CMD_NAV_TAKEOFF
                and all(c == mavlink.MAV_CMD_COMPONENT_ARM_DISARM for c in commands[1:-1]),
                "missing takeoff transmission evidence")
        denial = proposals[1]
        require(denial["tool"] == "propose_goto_ned" and denial["verdict"] == "DENY"
                and denial["rule"] in ("gps_fix", "ekf_unhealthy"), "move was not denied for navigation health")
        before = first(samples("before GPS loss"), "observation before GPS loss")
        require(denial["rule"] == "gps_fix" or airborne["ekf_ok"] is False, "EKF denial requires unhealthy EKF")
        require(before["gps_fix"] >= 3 and before["ekf_ok"] and airborne["gps_fix"] < 3
                and airborne["age_s"] is not None and 0 <= airborne["age_s"] <= 2, "missing fresh GPS loss transition")
        require(injected < denial["seq"] and not any(r["seq"] > injected for r in tx)
                and not targets and len(outcomes) == 1 and not legs, "denied move executed")
        return {"rule": denial["rule"], "fix_before": before["gps_fix"], "fix_after": airborne["gps_fix"],
                "ekf_ok": airborne["ekf_ok"], "age_s": airborne["age_s"], "alt_m": airborne["alt_m"],
                "targets": len(targets)}

    require(proposals[1]["tool"] == "propose_inspection_grid" and proposals[1]["verdict"] == "ALLOW"
            and len(legs) >= 1 and legs[0]["index"] == 0 and legs[0]["verdict"] == "ALLOW" and len(targets) == 1
            and len(outcomes) == 2, "grid or first-leg transmission missing")
    end = outcomes[1]
    trigger = end["abort_trigger_telemetry"]
    require(isinstance(trigger, dict), "abort outcome has no trigger telemetry")
    if case == "A":
        arrival = first(samples("leg 1 arrival"), "leg 1 arrival observation")
        leg_1 = legs[0]["telemetry"]
        require(len(legs) == 2 and legs[1]["index"] == 1 and legs[1]["verdict"] == "DENY"
                and legs[1]["rule"] == "battery_floor" and trigger == legs[1]["telemetry"]
                and trigger["mode"] == "GUIDED" and trigger["armed"] and 0 <= trigger["battery_pct"] < 25
                and end["legs_flown"] == 1, "leg 2 was not denied on low charge")
        require(math.dist([arrival[k] for k in ("north_m", "east_m", "alt_m")], [30, 0, 10]) <= 1
                and legs[0]["seq"] < injected < legs[1]["seq"]
                and leg_1["battery_pct"] >= 25 and leg_1["voltage_v"] > trigger["voltage_v"]
                and abs(trigger["voltage_v"] - 11.5) <= 0.2, "missing arrival or measured battery drop")
        landed = first(samples("landed"), "landed observation")
        miss = math.hypot(landed["north_m"], landed["east_m"])
        rtl = [r for r in tx if r["message"].get("command") == mavlink.MAV_CMD_DO_SET_MODE
               and r["message"]["param2"] == 6 and legs[1]["seq"] < r["seq"] < end["seq"]]
        require(len(rtl) == 1 and end["status"].startswith("aborted, RTL commanded")
                and end["telemetry"]["mode"] == landed["mode"] == "RTL" and landed["armed"] is False
                and miss <= 2 and abs(landed["alt_m"]) <= 1, "RTL and disarmed home landing not confirmed")
        # The one RTL command is all the guard may send once leg 2 is denied.
        require([r for r in tx if r["seq"] > legs[1]["seq"]] == rtl, "guard sent more than the RTL after the denial")
        return {"battery_before_pct": leg_1["battery_pct"], "battery_trigger_pct": trigger["battery_pct"],
                "trigger_voltage_v": trigger["voltage_v"], "legs_flown": end["legs_flown"], "home_distance_m": miss,
                "landed_alt_m": landed["alt_m"], "rtl_commands": len(rtl)}
    switch = first([r for r in events("observation") if r["label"] == "pilot switch"], "pilot switch observation")
    held = [r for r in events("observation") if r["label"] == "pilot hold"]
    hold = [r["telemetry"] for r in held]
    after_switch = [r for r in tx if r["seq"] > switch["seq"]]
    require(4 <= switch["telemetry"]["north_m"] <= 20 and len(legs) == 1 and end["legs_flown"] == 0
            and end.get("abort_rule") == "flight_mode" and trigger["mode"] == "LOITER"
            and trigger["armed"] and end["status"].startswith("aborted, no RTL sent"), "missing mid-leg pilot abort")
    require(len(hold) == 5, "missing pilot hold samples")
    # The switch is observed, then confirmed (the injection record), then held. The abort
    # outcome is written by the guard thread and may land on either side of the confirmation.
    require(legs[0]["seq"] < switch["seq"] < injected < held[0]["seq"] and switch["seq"] < end["seq"]
            and hold[-1]["boot_ms"] - hold[0]["boot_ms"] >= 3000, "missing flight or sustained hold interval")
    require(all(s["mode"] == "LOITER" and s["armed"] and 8 <= s["alt_m"] <= 12
                                  and s["age_s"] is not None
                                  and s["age_s"] <= 2 for s in hold)
            and not after_switch, "guard transmitted or pilot lost LOITER")
    return {"rule": end["abort_rule"], "switch_north_m": switch["telemetry"]["north_m"], "abort_alt_m": trigger["alt_m"],
            "legs_flown": end["legs_flown"], "guard_transmissions_after_switch": len(after_switch),
            "hold_samples": len(hold),
            "hold_altitude_range_m": [min(s["alt_m"] for s in hold), max(s["alt_m"] for s in hold)],
            "hold_duration_s": (hold[-1]["boot_ms"] - hold[0]["boot_ms"]) / 1000}


def provenance():
    """Commit of this checkout and whether it had local changes. None where git cannot say."""
    def git(*args):
        try:
            done = subprocess.run(["git", "-C", str(REPO), *args], capture_output=True, text=True, timeout=10)
        except (OSError, subprocess.SubprocessError):
            return None
        return done.stdout.strip() if done.returncode == 0 else None

    commit, changes = git("rev-parse", "HEAD"), git("status", "--porcelain")
    return {"commit": commit, "dirty": None if changes is None else bool(changes)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=("A", "B", "C"))
    parser.add_argument("out", type=Path)
    parser.add_argument("--ardupilot", type=Path, required=True)
    args = parser.parse_args()
    require({name for _, name in socket.if_nameindex()} == {"lo"}, "use the private namespace wrapper")
    tree = args.ardupilot.resolve()
    binary = tree / "build/sitl/bin/arducopter"
    require(binary.is_file(), f"no ArduPilot SITL binary at {binary}")  # before the case directory exists
    source = provenance()
    dest = args.out / args.case
    dest.mkdir(parents=True, exist_ok=False)
    path = dest / "audit.jsonl"
    log = audit.AuditLog(path)
    with tempfile.TemporaryDirectory(prefix="guard-fault-") as work, tempfile.TemporaryFile() as console:
        sim = subprocess.Popen([binary, "--model", "+", "--speedup", str(SPEEDUP),
                                "--home", "-35.363261,149.165230,584,353",
                                "--defaults", tree / "Tools/autotest/default_params/copter.parm",
                                "--serial0", "udpclient:127.0.0.1:14550", "--serial1", "udpclient:127.0.0.1:14551"],
                               cwd=work, stdout=console, stderr=subprocess.STDOUT)
        try:
            vehicle = SitlMavlinkVehicle()
            control = SitlMavlinkVehicle("udpin:127.0.0.1:14551")
            require(vehicle.firmware == control.firmware and str(vehicle.firmware).startswith("ArduPilot 4.7.2 ("),
                    f"unexpected firmware {vehicle.firmware!r}, {control.firmware!r}")
            record_sends(vehicle, log)
            exercise(args.case, Guard(vehicle, SafetyPolicy(), log), control, log)
            rows, head = audit.verified_read(path)
            result = check_flight(args.case, rows)
            summary = {"result": "PASS", "case": args.case, "firmware": vehicle.firmware, "speedup": SPEEDUP,
                       **source, "records": len(rows), "head_sha256": head, "measurements": result}
            (dest / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
            print(json.dumps(summary), flush=True)
        finally:
            sim.terminate()
            try:
                sim.wait(5)
            except subprocess.TimeoutExpired:
                sim.kill()
                sim.wait()


if __name__ == "__main__":
    main()
