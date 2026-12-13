"""MCP server: six bounded tools in front of the safety gate.

Run offline:  python -m sitl_mcp_guard.server --backend fake
Run on SITL:  python -m sitl_mcp_guard.server --backend sitl --connect udpin:127.0.0.1:14550

--checkpoint-key-file or --checkpoint-key-env turns on the signed audit checkpoint (see audit.py).
"""

from __future__ import annotations

import argparse
import json
from contextvars import ContextVar
from dataclasses import asdict, fields

import anyio.to_thread
from mcp.server.mcpserver import MCPServer
from pydantic import StrictFloat, StrictInt

from sitl_mcp_guard.adapters import Vehicle, require_loopback_url
from sitl_mcp_guard.audit import AuditLog, _checkpoint_target, add_key_arguments, load_key
from sitl_mcp_guard.guard import Guard
from sitl_mcp_guard.safety_gate import SafetyPolicy, policy_problem

INSTRUCTIONS = (
    "Controls one simulated ArduPilot copter. Positions are metres from home: north_m, east_m, "
    "and alt_m as height above home. Every propose_* call is checked by a deterministic safety "
    "gate and answered with verdict ALLOW or DENY plus the rule that decided. A DENY moves nothing. "
    "Calls run one at a time. trigger_rtl is always allowed and returns when RTL mode is confirmed, "
    "not when the vehicle has landed."
)

# A JSON number and nothing else. Without the strict types the SDK would turn true into 1.0
# and "12" into 12.0 before the gate ever saw the value.
Number = StrictInt | StrictFloat

# Set by the middleware for each request and flipped by a tool when its body starts to run.
# It tells "the SDK refused the arguments" apart from "the tool ran and then failed".
_call_state: ContextVar[dict | None] = ContextVar("sitl_mcp_guard_call_state", default=None)


def _entered_tool() -> None:
    state = _call_state.get()
    if state is not None:
        state["entered"] = True


def build_server(
    vehicle: Vehicle,
    policy: SafetyPolicy | None = None,
    audit_path="audit.jsonl",
    checkpoint_key: bytes | str | None = None,
    checkpoint_path=None,
) -> MCPServer:
    policy = SafetyPolicy() if policy is None else policy
    problem = policy_problem(policy)
    if problem is not None:
        raise ValueError(f"invalid safety policy: {problem}")
    guard = Guard(vehicle, policy, AuditLog(audit_path, checkpoint_key, checkpoint_path))

    async def audit_rejected_calls(ctx, call_next):
        """The SDK refuses a call with wrong argument types before any tool runs. Audit that as a DENY."""
        state = {"entered": False}
        token = _call_state.set(state)
        try:
            result = await call_next(ctx)  # a plain dict in the MCP wire shape
        finally:
            _call_state.reset(token)
        refused = isinstance(result, dict) and result.get("isError") and not state["entered"]
        if ctx.method == "tools/call" and refused:
            params = ctx.params or {}
            reason = str(result.get("content"))
            await anyio.to_thread.run_sync(guard.reject, str(params.get("name")), params.get("arguments"), reason)
        return result

    server = MCPServer("sitl-mcp-guard", instructions=INSTRUCTIONS, middleware=[audit_rejected_calls])

    @server.tool()
    def get_telemetry() -> dict:
        """Read the vehicle state. Read-only."""
        _entered_tool()
        return guard.telemetry() or {"error": "telemetry unavailable"}

    @server.tool()
    def get_safety_policy() -> dict:
        """Read the limits the safety gate enforces. Read-only."""
        _entered_tool()
        return asdict(policy)

    @server.tool()
    def propose_takeoff(alt_m: Number) -> dict:
        """Propose arming and climbing to alt_m above home. Safety-gated."""
        _entered_tool()
        return guard.propose("propose_takeoff", {"type": "takeoff", "alt_m": alt_m})

    @server.tool()
    def propose_goto_ned(north_m: Number, east_m: Number, alt_m: Number, speed_mps: Number = 2.0) -> dict:
        """Propose flying to one position relative to home. Needs GUIDED mode. Safety-gated."""
        _entered_tool()
        cmd = {"type": "goto_ned", "north_m": north_m, "east_m": east_m, "alt_m": alt_m, "speed_mps": speed_mps}
        return guard.propose("propose_goto_ned", cmd)

    @server.tool()
    def propose_inspection_grid(waypoints: list[dict], speed_mps: Number = 2.0) -> dict:
        """Propose a list of {north_m, east_m, alt_m} waypoints flown in order. Safety-gated.

        The whole list is validated before the first waypoint is flown. One bad waypoint denies all of it.
        Each leg is checked again on fresh telemetry just before it is flown.
        """
        _entered_tool()
        cmd = {"type": "inspection_grid", "waypoints": waypoints, "speed_mps": speed_mps}
        return guard.propose("propose_inspection_grid", cmd)

    @server.tool()
    def trigger_rtl() -> dict:
        """Switch to return-to-launch. Always allowed. Returns when RTL mode is confirmed, not at touchdown."""
        _entered_tool()
        return guard.propose("trigger_rtl", {"type": "rtl"})

    return server


def load_policy(path) -> SafetyPolicy:
    """Read SafetyPolicy overrides from a JSON file. Anything doubtful is a ValueError, not a default."""

    def refuse_constant(name: str):
        raise ValueError(f"policy file contains {name}, which is not a finite number")

    with open(path, encoding="utf-8") as handle:
        data = json.load(handle, parse_constant=refuse_constant)
    if not isinstance(data, dict):
        raise ValueError("policy file must hold one JSON object")
    unknown = sorted(set(data) - {field.name for field in fields(SafetyPolicy)})
    if unknown:
        raise ValueError(f"policy file has unknown keys: {', '.join(unknown)}")
    policy = SafetyPolicy(**data)
    problem = policy_problem(policy)  # refuses bool, strings, non-finite and inconsistent limits
    if problem is not None:
        raise ValueError(f"invalid safety policy: {problem}")
    return policy


def main() -> None:
    parser = argparse.ArgumentParser(
        prog="python -m sitl_mcp_guard.server",
        description="Safety-gated MCP server for ArduPilot SITL (stdio transport).",
    )
    parser.add_argument("--backend", choices=["fake", "sitl"], default="fake",
                        help="vehicle backend: offline fake vehicle or loopback ArduPilot SITL (default: fake)")
    parser.add_argument("--connect", default="udpin:127.0.0.1:14550", help="loopback pymavlink URL of the SITL vehicle")
    parser.add_argument("--audit", default="audit.jsonl", help="audit log path (appended, never truncated)")
    parser.add_argument("--policy", help="JSON file with SafetyPolicy fields that replace the defaults")
    add_key_arguments(parser, prefix="checkpoint-")  # --checkpoint-key-file | --checkpoint-key-env
    parser.add_argument("--checkpoint-path", help="signed checkpoint file (default: the audit path plus .checkpoint.json)")
    args = parser.parse_args()
    if args.checkpoint_path is not None and args.key_file is None and args.key_env is None:
        parser.error("--checkpoint-path needs --checkpoint-key-file or --checkpoint-key-env")

    policy = load_policy(args.policy) if args.policy else SafetyPolicy()
    checkpoint_key = load_key(args)  # None: the audit log is written exactly as before, without a checkpoint
    if checkpoint_key is not None:
        _checkpoint_target(args.audit, args.checkpoint_path, args.key_file)
    if args.backend == "sitl":
        require_loopback_url(args.connect)  # checked before pymavlink is even imported
        from sitl_mcp_guard.adapters.sitl_mavlink import SitlMavlinkVehicle

        vehicle: Vehicle = SitlMavlinkVehicle(args.connect, policy)
    else:
        from sitl_mcp_guard.adapters.fake_vehicle import FakeVehicle

        vehicle = FakeVehicle()
    build_server(vehicle, policy, args.audit, checkpoint_key, args.checkpoint_path).run("stdio")


if __name__ == "__main__":
    main()
