"""MCP server: six bounded tools in front of the safety gate.

Run offline:  python -m sitl_mcp_guard.server --backend fake
Run on SITL:  python -m sitl_mcp_guard.server --backend sitl --connect udpin:127.0.0.1:14550
"""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict

from mcp.server.mcpserver import MCPServer

from sitl_mcp_guard.adapters import Vehicle
from sitl_mcp_guard.audit import AuditLog
from sitl_mcp_guard.guard import Guard
from sitl_mcp_guard.safety_gate import SafetyPolicy

INSTRUCTIONS = (
    "Controls one simulated ArduPilot copter. Positions are metres from home: north_m, east_m, "
    "and alt_m as height above home. Every propose_* call is checked by a deterministic safety "
    "gate and answered with verdict ALLOW or DENY plus the rule that decided. A DENY moves nothing. "
    "trigger_rtl is always allowed."
)


def build_server(vehicle: Vehicle, policy: SafetyPolicy | None = None, audit_path="audit.jsonl") -> MCPServer:
    policy = policy or SafetyPolicy()
    guard = Guard(vehicle, policy, AuditLog(audit_path))

    async def audit_rejected_calls(ctx, call_next):
        """The SDK refuses a call with wrong argument types before any tool runs. Audit that too."""
        result = await call_next(ctx)  # a plain dict in the MCP wire shape
        if ctx.method == "tools/call" and isinstance(result, dict) and result.get("isError"):
            params = ctx.params or {}
            guard.reject(str(params.get("name")), params.get("arguments"), str(result.get("content")))
        return result

    server = MCPServer("sitl-mcp-guard", instructions=INSTRUCTIONS, middleware=[audit_rejected_calls])

    @server.tool()
    def get_telemetry() -> dict:
        """Read the vehicle state. Read-only."""
        return guard.telemetry() or {"error": "telemetry unavailable"}

    @server.tool()
    def get_safety_policy() -> dict:
        """Read the limits the safety gate enforces. Read-only."""
        return asdict(policy)

    @server.tool()
    def propose_takeoff(alt_m: float) -> dict:
        """Propose arming and climbing to alt_m above home. Safety-gated."""
        return guard.propose("propose_takeoff", {"type": "takeoff", "alt_m": alt_m})

    @server.tool()
    def propose_goto_ned(north_m: float, east_m: float, alt_m: float, speed_mps: float = 2.0) -> dict:
        """Propose flying to one position relative to home. Safety-gated."""
        cmd = {"type": "goto_ned", "north_m": north_m, "east_m": east_m, "alt_m": alt_m, "speed_mps": speed_mps}
        return guard.propose("propose_goto_ned", cmd)

    @server.tool()
    def propose_inspection_grid(waypoints: list[dict], speed_mps: float = 2.0) -> dict:
        """Propose a list of {north_m, east_m, alt_m} waypoints flown in order. Safety-gated.

        The whole list is validated before the first waypoint is flown. One bad waypoint denies all of it.
        """
        cmd = {"type": "inspection_grid", "waypoints": waypoints, "speed_mps": speed_mps}
        return guard.propose("propose_inspection_grid", cmd)

    @server.tool()
    def trigger_rtl() -> dict:
        """Return to launch and land. Always allowed."""
        return guard.propose("trigger_rtl", {"type": "rtl"})

    return server


def main() -> None:
    parser = argparse.ArgumentParser(description="Safety-gated MCP server for ArduPilot SITL (stdio transport).")
    parser.add_argument("--backend", choices=["fake", "sitl"], default="fake")
    parser.add_argument("--connect", default="udpin:127.0.0.1:14550", help="pymavlink URL of the SITL vehicle")
    parser.add_argument("--audit", default="audit.jsonl", help="audit log path (appended, never truncated)")
    parser.add_argument("--policy", help="JSON file with SafetyPolicy fields that replace the defaults")
    args = parser.parse_args()

    policy = SafetyPolicy()
    if args.policy:
        with open(args.policy, encoding="utf-8") as handle:
            policy = SafetyPolicy(**json.load(handle))
    if args.backend == "sitl":
        from sitl_mcp_guard.adapters.sitl_mavlink import SitlMavlinkVehicle

        vehicle: Vehicle = SitlMavlinkVehicle(args.connect)
    else:
        from sitl_mcp_guard.adapters.fake_vehicle import FakeVehicle

        vehicle = FakeVehicle()
    build_server(vehicle, policy, args.audit).run("stdio")


if __name__ == "__main__":
    main()
