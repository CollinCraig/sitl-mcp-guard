"""Gate, audit, then execute. The vehicle only ever receives a sanitized command.

Order for every proposal:
1. read telemetry (a failed read becomes "no telemetry", which the gate denies)
2. ask the safety gate
3. write the proposal, the verdict and the telemetry snapshot to the audit log
4. only on ALLOW: execute decision.sanitized_cmd, never the raw proposal
5. write the outcome to the audit log
"""

from __future__ import annotations

from sitl_mcp_guard.adapters import Vehicle
from sitl_mcp_guard.audit import AuditLog
from sitl_mcp_guard.safety_gate import SafetyPolicy, evaluate


class Guard:
    def __init__(self, vehicle: Vehicle, policy: SafetyPolicy, audit: AuditLog):
        self.vehicle = vehicle
        self.policy = policy
        self.audit = audit

    def telemetry(self) -> dict | None:
        try:
            return self.vehicle.telemetry()
        except Exception:
            return None

    def propose(self, tool: str, cmd: dict) -> dict:
        telemetry = self.telemetry()
        decision = evaluate(cmd, telemetry, self.policy)
        verdict = "ALLOW" if decision.allowed else "DENY"
        self.audit.append(
            {
                "event": "proposal",
                "tool": tool,
                "proposal": cmd,
                "verdict": verdict,
                "rule": decision.rule,
                "reason": decision.reason,
                "sanitized_cmd": decision.sanitized_cmd,
                "telemetry": telemetry,
            }
        )
        result = {"verdict": verdict, "rule": decision.rule, "reason": decision.reason}
        if decision.allowed:
            result["outcome"] = self._execute(tool, decision.sanitized_cmd)
        return result

    def reject(self, tool: str, arguments, reason: str) -> None:
        """Record a call that was refused before it reached the gate (for example by the MCP schema)."""
        self.audit.append(
            {
                "event": "proposal",
                "tool": tool,
                "proposal": arguments,
                "verdict": "DENY",
                "rule": "rejected_before_gate",
                "reason": reason,
                "sanitized_cmd": None,
                "telemetry": self.telemetry(),
            }
        )

    def _execute(self, tool: str, cmd: dict) -> str:
        try:
            if cmd["type"] == "rtl":
                self.vehicle.rtl()
            elif cmd["type"] == "takeoff":
                self.vehicle.takeoff(cmd["alt_m"])
            elif cmd["type"] == "goto_ned":
                self.vehicle.goto_ned(cmd["north_m"], cmd["east_m"], cmd["alt_m"], cmd["speed_mps"])
            elif cmd["type"] == "inspection_grid":
                for index, point in enumerate(cmd["waypoints"]):
                    # The whole mission passed the gate already. Health can change in flight,
                    # so ask the gate again before each leg and return home if it says no.
                    health = evaluate({"type": "continue_mission"}, self.telemetry(), self.policy)
                    if not health.allowed:
                        return self._abort(tool, f"before waypoint {index}: {health.rule}: {health.reason}")
                    self.vehicle.goto_ned(point["north_m"], point["east_m"], point["alt_m"], cmd["speed_mps"])
        except Exception as exc:
            if cmd["type"] == "rtl":
                return self._outcome(tool, f"failed: RTL command error: {type(exc).__name__}: {exc}")
            return self._abort(tool, f"adapter error: {type(exc).__name__}: {exc}")
        return self._outcome(tool, "completed")

    def _abort(self, tool: str, why: str) -> str:
        try:
            self.vehicle.rtl()
            status = f"aborted, RTL commanded ({why})"
        except Exception as exc:
            status = f"aborted, RTL command FAILED ({why}; RTL error: {type(exc).__name__}: {exc})"
        return self._outcome(tool, status)

    def _outcome(self, tool: str, status: str) -> str:
        self.audit.append({"event": "outcome", "tool": tool, "status": status, "telemetry": self.telemetry()})
        return status
