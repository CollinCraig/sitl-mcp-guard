"""Gate, audit, then execute. The vehicle only ever receives a sanitized command.

Order for every proposal:
1. read telemetry (a failed read becomes "no telemetry", which the gate denies)
2. ask the safety gate
3. write the proposal, the verdict and the telemetry snapshot to the audit log
4. only on ALLOW: execute decision.sanitized_cmd, never the raw proposal
5. write the outcome to the audit log

One lock covers all of it. Proposals run one at a time, so two calls can never
interleave telemetry reads and commands on the vehicle link. The cost: a call that
arrives during a move, including trigger_rtl, waits until that move has finished.
"""

from __future__ import annotations

import threading

from sitl_mcp_guard.adapters import FlightStateChanged, Vehicle
from sitl_mcp_guard.audit import AuditLog
from sitl_mcp_guard.safety_gate import GateDecision, SafetyPolicy, evaluate


def _verdict(decision: GateDecision) -> dict:
    return {
        "verdict": "ALLOW" if decision.allowed else "DENY",
        "rule": decision.rule,
        "reason": decision.reason,
        "sanitized_cmd": decision.sanitized_cmd,
    }


class Guard:
    def __init__(self, vehicle: Vehicle, policy: SafetyPolicy, audit: AuditLog):
        self.vehicle = vehicle
        self.policy = policy
        self.audit = audit
        self._lock = threading.Lock()

    def telemetry(self) -> dict | None:
        with self._lock:
            return self._read_telemetry()

    def propose(self, tool: str, cmd: dict) -> dict:
        with self._lock:
            telemetry = self._read_telemetry()
            decision = evaluate(cmd, telemetry, self.policy)
            record = {"event": "proposal", "tool": tool, "proposal": cmd, **_verdict(decision), "telemetry": telemetry}
            self.audit.append(record)
            result = {"verdict": record["verdict"], "rule": decision.rule, "reason": decision.reason}
            if decision.allowed:
                result.update(self._execute(tool, decision.sanitized_cmd))
            return result

    def reject(self, tool: str, arguments, reason: str) -> None:
        """Record a call that was refused before it reached the gate (for example by the MCP schema)."""
        with self._lock:
            self.audit.append(
                {
                    "event": "proposal",
                    "tool": tool,
                    "proposal": arguments,
                    "verdict": "DENY",
                    "rule": "rejected_before_gate",
                    "reason": reason,
                    "sanitized_cmd": None,
                    "telemetry": self._read_telemetry(),
                }
            )

    def _read_telemetry(self) -> dict | None:
        try:
            return self.vehicle.telemetry()
        except Exception:
            return None

    def _execute(self, tool: str, cmd: dict) -> dict:
        if cmd["type"] == "inspection_grid":
            return self._fly_grid(tool, cmd)
        try:
            if cmd["type"] == "rtl":
                return self._outcome(tool, self.vehicle.rtl())
            if cmd["type"] == "takeoff":
                self.vehicle.takeoff(cmd["alt_m"])
            else:
                self.vehicle.goto_ned(cmd["north_m"], cmd["east_m"], cmd["alt_m"], cmd["speed_mps"])
        except FlightStateChanged as exc:
            return self._observed_abort(tool, exc)
        except Exception as exc:
            if cmd["type"] == "rtl":
                return self._outcome(tool, f"failed: RTL command error: {type(exc).__name__}: {exc}")
            why = f"adapter error: {type(exc).__name__}: {exc}"
            return self._abort(tool, why, "adapter_error", self._read_telemetry())
        return self._outcome(tool, "completed")

    def _fly_grid(self, tool: str, cmd: dict) -> dict:
        """Fly an approved grid. Every leg is gated again on fresh telemetry just before it is sent.

        The whole mission passed the gate from the planned waypoints. Here each leg is checked
        from where the vehicle really is, so a short arrival cannot stretch the next leg past
        the step limit, and a change of health or flight mode stops the mission.
        """
        flown = 0
        for index, point in enumerate(cmd["waypoints"]):
            telemetry = self._read_telemetry()
            leg = evaluate({"type": "continue_mission"}, telemetry, self.policy)
            if leg.allowed:
                leg = evaluate({"type": "goto_ned", **point, "speed_mps": cmd["speed_mps"]}, telemetry, self.policy)
            record = {"event": "leg", "tool": tool, "index": index, **_verdict(leg), "telemetry": telemetry}
            recording_error = None
            try:
                self.audit.append(record)
            except Exception as exc:
                if leg.allowed:
                    raise
                recording_error = exc
            if not leg.allowed:
                why = f"before waypoint {index}: {leg.rule}: {leg.reason}"
                return self._abort(tool, why, leg.rule, telemetry, recording_error=recording_error, legs_flown=flown)
            target = leg.sanitized_cmd
            try:
                self.vehicle.goto_ned(target["north_m"], target["east_m"], target["alt_m"], target["speed_mps"])
            except FlightStateChanged as exc:
                return self._observed_abort(tool, exc, legs_flown=flown)
            except Exception as exc:
                why = f"adapter error at waypoint {index}: {type(exc).__name__}: {exc}"
                return self._abort(tool, why, "adapter_error", self._read_telemetry(), legs_flown=flown)
            flown += 1
        return self._outcome(tool, "completed", legs_flown=flown)

    def _observed_abort(self, tool: str, exc: FlightStateChanged, **extra) -> dict:
        """Stop after the adapter itself saw a takeover (armed, not in GUIDED) or a disarm.

        The observation decides. A missing follow-up sample must never turn it into a new RTL
        command. An observation that shows neither state goes through the normal abort.
        """
        rule = self._observed_rule(exc.telemetry)
        if rule:
            return self._outcome(tool, f"aborted, no RTL sent: {exc}", abort_rule=rule,
                                 abort_trigger_telemetry=exc.telemetry, **extra)
        return self._abort(tool, f"adapter error: {type(exc).__name__}: {exc}", "adapter_error", exc.telemetry, **extra)

    def _abort(
        self, tool: str, why: str, rule: str, trigger: dict | None, *,
        recording_error: Exception | None = None, **extra,
    ) -> dict:
        """Stop the command and log the telemetry that triggered the stop.

        RTL is commanded only when the vehicle is armed and still in GUIDED, or when its state
        is unknown. A vehicle that is disarmed, or that a failsafe or a pilot already moved to
        another mode (LAND, RTL, BRAKE, LOITER, ...), is left alone: the abort must not override it.

        That decision needs current telemetry. When the trigger is missing or stale, one new read
        is tried. If that is not fresh either, the state counts as unknown.

        rule names what stopped the command: the gate rule that denied a leg, or adapter_error.
        Every abort outcome carries it as abort_rule.
        """
        state = trigger if self._usable_abort_state(trigger) else None
        if state is None:
            recheck = self._read_telemetry()
            extra["abort_recheck_telemetry"] = recheck
            state = recheck if self._usable_abort_state(recheck) else {}
        mode = state.get("mode")
        if state.get("armed") is False:
            status = f"aborted, no RTL sent: vehicle is disarmed ({why})"
        elif isinstance(mode, str) and mode != "GUIDED":
            status = f"aborted, no RTL sent: vehicle is already in {mode} mode ({why})"
        else:
            try:
                self.vehicle.rtl()
                status = f"aborted, RTL commanded ({why})"
            except Exception as exc:
                status = f"aborted, RTL command FAILED ({why}; RTL error: {type(exc).__name__}: {exc})"
        if recording_error is not None:
            if hasattr(recording_error, "add_note"):
                recording_error.add_note(status)
            raise recording_error
        return self._outcome(tool, status, abort_rule=rule, abort_trigger_telemetry=trigger, **extra)

    @staticmethod
    def _observed_rule(telemetry) -> str | None:
        if not isinstance(telemetry, dict):
            return None
        armed, mode = telemetry.get("armed"), telemetry.get("mode")
        if armed is False:
            return "armed_state"
        if armed is True and isinstance(mode, str) and mode != "GUIDED":
            return "flight_mode"
        return None

    def _usable_abort_state(self, telemetry) -> bool:
        if not isinstance(telemetry, dict):
            return False
        age = telemetry.get("age_s")
        if age is None and "age_s" in telemetry:
            # A missing position makes the aggregate age unknown even with a new heartbeat.
            return self._observed_rule(telemetry) is not None
        is_number = isinstance(age, (int, float)) and not isinstance(age, bool)
        return is_number and 0 <= age <= self.policy.max_telemetry_age_s

    def _outcome(self, tool: str, status: str, **extra) -> dict:
        record = {"event": "outcome", "tool": tool, "status": status, **extra, "telemetry": self._read_telemetry()}
        self.audit.append(record)
        for audit_only in ("abort_trigger_telemetry", "abort_recheck_telemetry"):
            extra.pop(audit_only, None)  # the caller gets the status text
        return {"outcome": status, **extra}
