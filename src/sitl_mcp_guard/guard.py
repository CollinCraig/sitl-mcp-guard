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
Once the client has gone, the RTL for that goes before every call that still waits.

Two things can stop a flight from inside the guard, and both end the same way:

- An abort (a denied leg, an adapter error) commands RTL when the vehicle is armed and
  still in GUIDED, or when its state is unknown.
- A failed audit write does the same and then raises AuditWriteError. The guard does not
  fly on without an audit trail, and it does not leave the vehicle armed in GUIDED either.

Neither commands anything unless the flight is this guard's: it has sent a takeoff or a move,
and since then nobody was seen to disarm the vehicle or switch it to another mode. Somebody
else's flight is left alone.

When the vehicle does not confirm RTL, LAND, BRAKE and LOITER are tried in that order,
once each. That is at most four mode commands, never a retry loop.
"""

from __future__ import annotations

import threading
from collections.abc import Callable, Iterator
from contextlib import contextmanager

from sitl_mcp_guard.adapters import FALLBACK_MODES, CommandNotSent, FlightStateChanged, Vehicle
from sitl_mcp_guard.audit import AuditLog
from sitl_mcp_guard.safety_gate import GateDecision, SafetyPolicy, evaluate


NOT_FLYING = "no RTL sent: this guard is not flying the vehicle"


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
        self._turns = threading.Condition()  # guards the three flags below
        self._busy = False
        self._gone = False  # the client has left: every call that still waits is withdrawn
        self._leaving = False  # client_gone() is waiting or at work, and goes first
        # True from the first takeoff or move this guard sends until the vehicle is seen disarmed or in
        # another mode, or confirms RTL. Only such a flight is ever stopped by the guard on its own.
        self._owns_flight = False

    @contextmanager
    def _turn(self, first: bool = False) -> Iterator[None]:
        """The one lock. first is for client_gone(), which overtakes everybody who waits."""
        with self._turns:
            self._turns.wait_for(lambda: not self._busy and (first or not self._leaving))
            self._busy = True
        try:
            yield
        finally:
            with self._turns:
                self._busy = False
                self._turns.notify_all()

    def telemetry(self, cancelled: Callable[[], bool] = lambda: False) -> dict | None:
        """Read the vehicle. A read the caller withdrew while it waited is skipped: it only delays what comes next."""
        with self._turn():
            return None if self._gone or cancelled() else self._read_telemetry()

    def propose(self, tool: str, cmd: dict, cancelled: Callable[[], bool] = lambda: False) -> dict:
        """Gate, audit and execute one command. cancelled() says whether the caller has withdrawn it.

        It is asked after the wait for the lock, once more after the gate, and before every grid leg. A
        withdrawn call is recorded without reading the vehicle, which would hold up the calls behind it.
        A cancelled RTL still runs.
        """

        def withdrawn() -> bool:
            return not is_rtl and (self._gone or cancelled())

        is_rtl = isinstance(cmd, dict) and cmd.get("type") == "rtl"
        with self._turn():
            telemetry, decision = None, None
            if not withdrawn():
                telemetry = self._read_telemetry()
                decision = evaluate(cmd, telemetry, self.policy)
            if decision is None or decision.allowed and withdrawn():
                decision = GateDecision(False, "cancelled", "the client cancelled this call or left before it started")
            record = {"event": "proposal", "tool": tool, "proposal": cmd, **_verdict(decision), "telemetry": telemetry}
            self._record(tool, record, withdrawn=withdrawn)
            result = {"verdict": record["verdict"], "rule": decision.rule, "reason": decision.reason}
            if decision.allowed:
                result.update(self._execute(tool, decision.sanitized_cmd, withdrawn))
            return result

    def reject(self, tool: str, arguments, reason: str, rule: str = "rejected_before_gate") -> None:
        """Record a call that was refused before it reached the gate (for example by the MCP schema)."""
        withdrawn = lambda: self._gone or rule == "cancelled"  # noqa: E731
        with self._turn():
            self._record(
                tool,
                {
                    "event": "proposal",
                    "tool": tool,
                    "proposal": arguments,
                    "verdict": "DENY",
                    "rule": rule,
                    "reason": reason,
                    "sanitized_cmd": None,
                    "telemetry": None if withdrawn() else self._read_telemetry(),
                },
                withdrawn=withdrawn,
            )

    def client_leaving(self) -> None:
        """The client has disconnected. From now on client_gone(), which must follow, goes before every waiting call."""
        with self._turns:
            self._gone = self._leaving = True

    def client_gone(self) -> None:
        """The client disconnected. A vehicle this guard is flying is not left in GUIDED with nobody in charge.

        Waits only for the call that is running. The calls behind it are withdrawn from this moment.
        """
        self.client_leaving()
        try:
            with self._turn(first=True):
                telemetry = self._read_telemetry() if self._owns_flight else None
                if self._owns_flight:  # the read shows no disarm, and not RTL, LAND or a pilot's mode
                    self._abort("client_disconnect", "the MCP client went away", "client_gone", telemetry)
        finally:
            with self._turns:
                self._leaving = False
                self._turns.notify_all()

    def _read_telemetry(self) -> dict | None:
        try:
            state = self.vehicle.telemetry()
        except Exception:
            return None
        if self._usable_abort_state(state) and self._taken_over(state) is not None:
            self._owns_flight = False
        return state

    def _fly(self, command: Callable[..., None], *arguments) -> None:
        """Run a takeoff or a move. From the first transmission on, the flight is this guard's."""
        owned, self._owns_flight = self._owns_flight, True
        try:
            command(*arguments)
        except CommandNotSent:
            self._owns_flight = owned
            raise

    def _record(
        self, tool: str, record: dict, flight_stopped: bool = False, withdrawn=lambda: False, **extra
    ) -> None:
        """Append one audit record. When that fails, stop the flight and raise AuditWriteError.

        The log can fail in the middle of a mission: a full disk, a locked file, a checkpoint that
        cannot be replaced, a second writer. The vehicle may then be armed in GUIDED with a guard
        that will not command it again, so the flight is stopped exactly as an abort stops it,
        from the telemetry of the record that could not be written.

        flight_stopped is True for the outcome of a command that already stopped the flight or
        handed it over (an abort, an RTL). Nothing more is commanded then.

        withdrawn() is True for a call the client no longer waits for. It is asked when the log has
        failed. If the flight is not this guard's either, there is nothing to stop, and the vehicle
        is not read.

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
            unread = not self._owns_flight and withdrawn()
            action, detail, found = (NOT_FLYING, "", {}) if unread else self._stop_flight(trigger)
            status = f"aborted, {action} ({why}{detail})"
            try:
                self.audit.append({
                    "event": "outcome", "tool": tool, "status": status, "abort_rule": "audit_failure",
                    "abort_trigger_telemetry": trigger, **extra, **found,
                    "telemetry": None if unread else self._read_telemetry(),
                })
            except Exception:
                pass  # the caller still learns what was done: it is in the error below
            raise AuditWriteError(status) from exc

    def _execute(self, tool: str, cmd: dict, cancelled: Callable[[], bool]) -> dict:
        if cmd["type"] == "inspection_grid":
            return self._fly_grid(tool, cmd, cancelled)
        if cmd["type"] == "rtl":
            return self._rtl(tool)
        try:
            if cmd["type"] == "takeoff":
                self._fly(self.vehicle.takeoff, cmd["alt_m"])
            else:
                self._fly(self.vehicle.goto_ned, cmd["north_m"], cmd["east_m"], cmd["alt_m"], cmd["speed_mps"])
        except (FlightStateChanged, CommandNotSent) as exc:
            return self._observed_abort(tool, exc)
        except Exception as exc:
            return self._abort(tool, _error("adapter error", exc), "adapter_error", self._read_telemetry())
        return self._outcome(tool, "completed", withdrawn=cancelled)

    def _rtl(self, tool: str) -> dict:
        """trigger_rtl: RTL, and the same bounded fallback as an abort when RTL is not confirmed."""
        try:
            confirmed = self.vehicle.rtl()
        except Exception as exc:
            action, errors, mode = self._fallback(exc)
            return self._outcome(tool, f"{action} ({'; '.join(errors)})", flight_stopped=True, fallback_mode=mode)
        self._owns_flight = False
        return self._outcome(tool, confirmed, flight_stopped=True)

    def _fly_grid(self, tool: str, cmd: dict, cancelled: Callable[[], bool]) -> dict:
        """Fly an approved grid. Every leg is gated again on fresh telemetry just before it is sent.

        The whole mission passed the gate from the planned waypoints. Here each leg is checked
        from where the vehicle really is, so a short arrival cannot stretch the next leg past
        the step limit, and a change of health or flight mode stops the mission.
        """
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
            self._record(tool, record, withdrawn=cancelled, legs_flown=flown)
            if not leg.allowed:
                why = f"before waypoint {index}: {leg.rule}: {leg.reason}"
                return self._abort(tool, why, leg.rule, telemetry, legs_flown=flown)
            target = leg.sanitized_cmd
            try:
                self._fly(self.vehicle.goto_ned, *(target[key] for key in ("north_m", "east_m", "alt_m", "speed_mps")))
            except (FlightStateChanged, CommandNotSent) as exc:
                return self._observed_abort(tool, exc, legs_flown=flown)
            except Exception as exc:
                why = _error(f"adapter error at waypoint {index}", exc)
                return self._abort(tool, why, "adapter_error", self._read_telemetry(), legs_flown=flown)
            flown += 1
        return self._outcome(tool, "completed", withdrawn=cancelled, legs_flown=flown)

    def _observed_abort(self, tool: str, exc: FlightStateChanged | CommandNotSent, **extra) -> dict:
        """Stop after the adapter itself saw a takeover (armed, not in GUIDED) or a disarm, or sent nothing.

        The observation decides. A missing follow-up sample must never turn it into a new RTL
        command. An observation that shows neither state goes through the normal abort.
        """
        rule = self._observed_rule(exc.telemetry)
        if rule:
            self._owns_flight = False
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

        RTL is commanded only when this guard is flying the vehicle, and it is armed and still in
        GUIDED or its state is unknown. A vehicle that is disarmed, or that a failsafe or a pilot already moved to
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
            self._owns_flight = False
            return f"no RTL sent: {taken}", "", found
        if not self._owns_flight:
            return NOT_FLYING, "", found
        try:
            self.vehicle.rtl()
        except Exception as exc:
            action, errors, found["fallback_mode"] = self._fallback(exc)
            return action, "; " + "; ".join(errors), found
        self._owns_flight = False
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
                self._owns_flight = False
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

    def _outcome(
        self, tool: str, status: str, flight_stopped: bool = False, withdrawn=lambda: False, **extra
    ) -> dict:
        record = {"event": "outcome", "tool": tool, "status": status, **extra, "telemetry": self._read_telemetry()}
        carried = {key: value for key, value in extra.items() if key == "legs_flown"}
        self._record(tool, record, flight_stopped, withdrawn, **carried)
        for audit_only in ("abort_trigger_telemetry", "abort_recheck_telemetry"):
            extra.pop(audit_only, None)  # the caller gets the status text
        return {"outcome": status, **extra}
