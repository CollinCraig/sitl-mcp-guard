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

Two things can stop a flight from inside the guard, and both end the same way:

- An abort (a denied leg, an adapter error) commands RTL when the vehicle is armed and
  still in GUIDED, or when its state is unknown.
- A failed audit write does the same and then raises AuditWriteError. The guard does not
  fly on without an audit trail, and it does not leave the vehicle armed in GUIDED either.

When the vehicle does not confirm RTL, LAND, BRAKE and LOITER are tried in that order,
once each. That is at most four mode commands, never a retry loop.
"""

from __future__ import annotations

import threading
from collections.abc import Callable

from sitl_mcp_guard.adapters import FALLBACK_MODES, FlightStateChanged, Vehicle
from sitl_mcp_guard.audit import AuditLog
from sitl_mcp_guard.safety_gate import GateDecision, SafetyPolicy, evaluate


class AuditWriteError(RuntimeError):
    """An audit record could not be written. The message says what was done with the vehicle."""


def _verdict(decision: GateDecision) -> dict:
    return {
        "verdict": "ALLOW" if decision.allowed else "DENY",
        "rule": decision.rule,
        "reason": decision.reason,
        "sanitized_cmd": decision.sanitized_cmd,
    }


def _error(label: str, exc: Exception) -> str:
    return f"{label}: {type(exc).__name__}: {exc}"


class Guard:
    def __init__(self, vehicle: Vehicle, policy: SafetyPolicy, audit: AuditLog):
        self.vehicle = vehicle
        self.policy = policy
        self.audit = audit
        self._lock = threading.Lock()
        self._has_flown = False  # True once this guard has commanded a takeoff or a move

    def telemetry(self, cancelled: Callable[[], bool] = lambda: False) -> dict | None:
        """Read the vehicle. A read the caller withdrew while it waited is skipped: it only delays what comes next."""
        with self._lock:
            return None if cancelled() else self._read_telemetry()

    def propose(self, tool: str, cmd: dict, cancelled: Callable[[], bool] = lambda: False) -> dict:
        """Gate, audit and execute one command. cancelled() says whether the caller has withdrawn it.

        It is asked after the wait for the lock and before every grid leg. A cancelled RTL still runs.
        """
        with self._lock:
            telemetry = self._read_telemetry()
            decision = evaluate(cmd, telemetry, self.policy)
            if decision.allowed and cmd["type"] != "rtl" and cancelled():
                decision = GateDecision(False, "cancelled", "the client cancelled this call before it started")
            record = {"event": "proposal", "tool": tool, "proposal": cmd, **_verdict(decision), "telemetry": telemetry}
            self._record(tool, record)
            result = {"verdict": record["verdict"], "rule": decision.rule, "reason": decision.reason}
            if decision.allowed:
                result.update(self._execute(tool, decision.sanitized_cmd, cancelled))
            return result

    def reject(self, tool: str, arguments, reason: str) -> None:
        """Record a call that was refused before it reached the gate (for example by the MCP schema)."""
        with self._lock:
            self._record(
                tool,
                {
                    "event": "proposal",
                    "tool": tool,
                    "proposal": arguments,
                    "verdict": "DENY",
                    "rule": "rejected_before_gate",
                    "reason": reason,
                    "sanitized_cmd": None,
                    "telemetry": self._read_telemetry(),
                },
            )

    def client_gone(self) -> None:
        """The client disconnected. A vehicle this guard has flown is not left in GUIDED with nobody in charge."""
        with self._lock:
            if not self._has_flown:
                return
            telemetry = self._read_telemetry()
            if self._usable_abort_state(telemetry) and self._taken_over(telemetry) is not None:
                return  # disarmed, or already in RTL, LAND or a pilot's mode
            self._abort("client_disconnect", "the MCP client went away", "client_gone", telemetry)

    def _read_telemetry(self) -> dict | None:
        try:
            return self.vehicle.telemetry()
        except Exception:
            return None

    def _record(self, tool: str, record: dict, flight_stopped: bool = False, **extra) -> None:
        """Append one audit record. When that fails, stop the flight and raise AuditWriteError.

        The log can fail in the middle of a mission: a full disk, a locked file, a checkpoint that
        cannot be replaced, a second writer. The vehicle may then be armed in GUIDED with a guard
        that will not command it again, so the flight is stopped exactly as an abort stops it,
        from the telemetry of the record that could not be written.

        flight_stopped is True for the outcome of a command that already stopped the flight or
        handed it over (an abort, an RTL). Nothing more is commanded then.

        After stopping, one outcome record is tried, because some failures do not last. Whether
        or not it is written, the call ends with AuditWriteError: its audit trail has a gap.
        """
        try:
            self.audit.append(record)
        except Exception as exc:
            why = _error("audit write failed", exc)
            if flight_stopped:
                raise AuditWriteError(f"{why}; outcome not recorded: {record.get('status')}") from exc
            trigger = record.get("telemetry")
            action, detail, found = self._stop_flight(trigger)
            status = f"aborted, {action} ({why}{detail})"
            try:
                self.audit.append({
                    "event": "outcome", "tool": tool, "status": status, "abort_rule": "audit_failure",
                    "abort_trigger_telemetry": trigger, **extra, **found, "telemetry": self._read_telemetry(),
                })
            except Exception:
                pass  # the caller still learns what was done: it is in the error below
            raise AuditWriteError(status) from exc

    def _execute(self, tool: str, cmd: dict, cancelled: Callable[[], bool]) -> dict:
        if cmd["type"] == "inspection_grid":
            return self._fly_grid(tool, cmd, cancelled)
        if cmd["type"] == "rtl":
            return self._rtl(tool)
        self._has_flown = True
        try:
            if cmd["type"] == "takeoff":
                self.vehicle.takeoff(cmd["alt_m"])
            else:
                self.vehicle.goto_ned(cmd["north_m"], cmd["east_m"], cmd["alt_m"], cmd["speed_mps"])
        except FlightStateChanged as exc:
            return self._observed_abort(tool, exc)
        except Exception as exc:
            return self._abort(tool, _error("adapter error", exc), "adapter_error", self._read_telemetry())
        return self._outcome(tool, "completed")

    def _rtl(self, tool: str) -> dict:
        """trigger_rtl: RTL, and the same bounded fallback as an abort when RTL is not confirmed."""
        try:
            confirmed = self.vehicle.rtl()
        except Exception as exc:
            action, errors, mode = self._fallback(exc)
            return self._outcome(tool, f"{action} ({'; '.join(errors)})", flight_stopped=True, fallback_mode=mode)
        return self._outcome(tool, confirmed, flight_stopped=True)

    def _fly_grid(self, tool: str, cmd: dict, cancelled: Callable[[], bool]) -> dict:
        """Fly an approved grid. Every leg is gated again on fresh telemetry just before it is sent.

        The whole mission passed the gate from the planned waypoints. Here each leg is checked
        from where the vehicle really is, so a short arrival cannot stretch the next leg past
        the step limit, and a change of health or flight mode stops the mission.
        """
        self._has_flown = True
        flown = 0
        for index, point in enumerate(cmd["waypoints"]):
            telemetry = self._read_telemetry()
            if cancelled():
                return self._abort(tool, f"before waypoint {index}: the client cancelled this call", "cancelled",
                                   telemetry, legs_flown=flown)
            leg = evaluate({"type": "continue_mission"}, telemetry, self.policy)
            if leg.allowed:
                leg = evaluate({"type": "goto_ned", **point, "speed_mps": cmd["speed_mps"]}, telemetry, self.policy)
            record = {"event": "leg", "tool": tool, "index": index, **_verdict(leg), "telemetry": telemetry}
            self._record(tool, record, legs_flown=flown)
            if not leg.allowed:
                why = f"before waypoint {index}: {leg.rule}: {leg.reason}"
                return self._abort(tool, why, leg.rule, telemetry, legs_flown=flown)
            target = leg.sanitized_cmd
            try:
                self.vehicle.goto_ned(target["north_m"], target["east_m"], target["alt_m"], target["speed_mps"])
            except FlightStateChanged as exc:
                return self._observed_abort(tool, exc, legs_flown=flown)
            except Exception as exc:
                why = _error(f"adapter error at waypoint {index}", exc)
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
            return self._outcome(tool, f"aborted, no RTL sent: {exc}", flight_stopped=True, abort_rule=rule,
                                 abort_trigger_telemetry=exc.telemetry, **extra)
        return self._abort(tool, _error("adapter error", exc), "adapter_error", exc.telemetry, **extra)

    def _abort(self, tool: str, why: str, rule: str, trigger: dict | None, **extra) -> dict:
        """Stop the command and log the telemetry that triggered the stop.

        rule names what stopped the command: the gate rule that denied a leg, or adapter_error.
        Every abort outcome carries it as abort_rule.
        """
        action, detail, found = self._stop_flight(trigger)
        status = f"aborted, {action} ({why}{detail})"
        return self._outcome(tool, status, flight_stopped=True, abort_rule=rule, abort_trigger_telemetry=trigger,
                             **extra, **found)

    def _stop_flight(self, trigger: dict | None) -> tuple[str, str, dict]:
        """Send the vehicle home, or leave it alone. Return (what was done, error detail, audit fields).

        RTL is commanded only when the vehicle is armed and still in GUIDED, or when its state
        is unknown. A vehicle that is disarmed, or that a failsafe or a pilot already moved to
        another mode (LAND, RTL, BRAKE, LOITER, ...), is left alone: the stop must not override it.

        That decision needs current telemetry. When the trigger is missing or stale, one new read
        is tried. If that is not fresh either, the state counts as unknown. A sample whose aggregate
        age is unknown (no position) still counts when it shows a disarm or a mode change.
        """
        found: dict = {}
        state = trigger if self._usable_abort_state(trigger) else None
        if state is None:
            recheck = self._read_telemetry()
            found["abort_recheck_telemetry"] = recheck
            state = recheck if self._usable_abort_state(recheck) else {}
        taken = self._taken_over(state)
        if taken is not None:
            return f"no RTL sent: {taken}", "", found
        try:
            self.vehicle.rtl()
        except Exception as exc:
            action, errors, found["fallback_mode"] = self._fallback(exc)
            return action, "; " + "; ".join(errors), found
        return "RTL commanded", "", found

    def _fallback(self, rtl_error: Exception) -> tuple[str, list[str], str | None]:
        """RTL was not confirmed. Try each fallback mode once. Return (what was done, errors, confirmed mode).

        Copter refuses RTL without a good position, and a lost position is a common reason to stop.
        LAND needs no position. BRAKE and LOITER only hold, for the case that LAND is not confirmed.

        Before each attempt the vehicle is read again. Fresh telemetry that shows a disarm or any
        mode other than GUIDED ends the sequence: a failsafe or a pilot has the vehicle (or the
        RTL did take effect and only its confirmation was lost), and no fallback may override that.
        """
        errors = [_error("RTL error", rtl_error)]
        for mode in FALLBACK_MODES:
            state = self._read_telemetry()
            taken = self._taken_over(state) if self._usable_abort_state(state) else None
            if taken is not None:
                return f"RTL command FAILED, no fallback sent: {taken}", errors, None
            try:
                self.vehicle.fallback_mode(mode)
            except Exception as exc:
                errors.append(_error(f"{mode} error", exc))
            else:
                return f"RTL command FAILED, {mode} commanded", errors, mode
        return "RTL command FAILED, no fallback mode accepted", errors, None

    @staticmethod
    def _taken_over(state: dict) -> str | None:
        """Why a vehicle in this state must be left alone, or None when the guard still has it."""
        mode = state.get("mode")
        if state.get("armed") is False:
            return "vehicle is disarmed"
        if isinstance(mode, str) and mode != "GUIDED":
            return f"vehicle is already in {mode} mode"
        return None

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

    def _outcome(self, tool: str, status: str, flight_stopped: bool = False, **extra) -> dict:
        record = {"event": "outcome", "tool": tool, "status": status, **extra, "telemetry": self._read_telemetry()}
        carried = {key: value for key, value in extra.items() if key == "legs_flown"}
        self._record(tool, record, flight_stopped, **carried)
        for audit_only in ("abort_trigger_telemetry", "abort_recheck_telemetry"):
            extra.pop(audit_only, None)  # the caller gets the status text
        return {"outcome": status, **extra}
