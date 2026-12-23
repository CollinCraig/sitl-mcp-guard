"""MCP server: six bounded tools in front of the safety gate.

Run offline:  python -m sitl_mcp_guard.server --backend fake
Run on SITL:  python -m sitl_mcp_guard.server --backend sitl --connect udpin:127.0.0.1:14550

--checkpoint-key-file or --checkpoint-key-env turns on the signed audit checkpoint (see audit.py).
"""

from __future__ import annotations

import argparse
import asyncio
import json
import re
import sys
from contextvars import ContextVar
from dataclasses import asdict, fields
from io import TextIOWrapper

import anyio
import anyio.from_thread
import anyio.to_thread
import pydantic_core
from mcp.server.mcpserver import MCPServer
from mcp.server.mcpserver.exceptions import ToolError
from mcp.server.stdio import stdio_server
from mcp.shared.exceptions import MCPError
from pydantic import StrictFloat, StrictInt, ValidationError

from sitl_mcp_guard.adapters import Vehicle, require_loopback_url
from sitl_mcp_guard.audit import AuditConflictError, AuditLog, _checkpoint_target, add_key_arguments, load_key
from sitl_mcp_guard.guard import AuditWriteError, Guard
from sitl_mcp_guard.safety_gate import SafetyPolicy, policy_problem

INSTRUCTIONS = (
    "Controls one simulated ArduPilot copter. Positions are metres from home: north_m, east_m, "
    "and alt_m as height above home. Every propose_* call is checked by a deterministic safety "
    "gate and answered with verdict ALLOW or DENY plus the rule that decided. A DENY moves nothing. "
    "Calls run one at a time. trigger_rtl is always allowed and returns when RTL mode is confirmed, "
    "not when the vehicle has landed. If the vehicle does not confirm RTL, LAND, BRAKE and LOITER "
    "are tried once each and the outcome names the mode that was confirmed as fallback_mode."
)

# The longest run of digits a JSON number may have before its decimal point or exponent.
# The SDK's JSON parser stops at 4300 digits and then drops the whole message: no reply and
# no audit record. No real coordinate, speed or request id comes near 600 digits.
MAX_INT_DIGITS = 600
# A JSON string, or a JSON number with its integer digits in group 1. Strings come first so
# digits inside one are never taken for a number. Neither branch can fail after its first
# character, so the scan is linear even on a line that is not valid JSON.
_STRING_OR_NUMBER = re.compile(
    r'"(?:[^"\\]|\\.|\\\Z)*(?:"|\Z)|-?([0-9]+)(?:\.[0-9]*)?(?:[eE][-+]?[0-9]*)?', re.DOTALL
)


def bound_json_integers(line: str) -> str:
    """Replace each number with more than MAX_INT_DIGITS integer digits by a string that says so.

    The message then parses, so the call is answered and audited like any other. Where a number
    was required, the string fails the tool schema and the call is recorded as a DENY
    (rejected_before_gate). Inside a waypoint the gate itself denies it, or ignores it when the
    key is not one the gate reads. A number that is the request id comes back as that string.
    """

    def replace(match: re.Match) -> str:
        digits = match.group(1)
        if digits is None or len(digits) <= MAX_INT_DIGITS:
            return match.group(0)
        return f'"<number with {len(digits)} integer digits: too large to read>"'

    return _STRING_OR_NUMBER.sub(replace, line)


async def _bounded_lines(lines, unreadable):
    """The lines of stdin, each passed through bound_json_integers before the SDK parses it.

    unreadable(line, reason) is told about a line the SDK's parser refuses: it never becomes a call.
    """
    async for line in lines:
        line = bound_json_integers(line)
        if line.strip():
            try:
                pydantic_core.from_json(line)
            except ValueError as exc:
                unreadable(line, str(exc))
        yield line


async def serve_stdio(server: MCPServer) -> None:
    """server.run("stdio"), with bound_json_integers between stdin and the SDK's parser."""
    stdin = anyio.wrap_file(TextIOWrapper(sys.stdin.buffer, encoding="utf-8", errors="replace"))
    recorder = anyio.create_task_group()  # the reader must not wait for the guard's lock

    def unreadable(line: str, reason: str) -> None:
        recorder.start_soon(anyio.to_thread.run_sync, server.guard.reject, "(unreadable message)", line[:2000], reason)

    async with recorder, stdio_server(stdin=_bounded_lines(stdin, unreadable)) as (read_stream, write_stream):
        lowlevel = server._lowlevel_server  # the same object MCPServer.run_stdio_async runs
        try:
            await lowlevel.run(read_stream, write_stream, lowlevel.create_initialization_options())
        finally:
            with anyio.CancelScope(shield=True):
                await anyio.to_thread.run_sync(server.guard.client_gone)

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


def _cancelled() -> bool:
    """True once the client cancelled the running request or went away. For a tool's worker thread."""
    try:
        anyio.from_thread.check_cancelled()
    except asyncio.CancelledError:
        return True
    return False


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
        except (MCPError, ValidationError) as exc:  # for example: arguments is not a JSON object
            if ctx.method == "tools/call" and not state["entered"]:
                params = ctx.params or {}
                await anyio.to_thread.run_sync(guard.reject, str(params.get("name")), params.get("arguments"), str(exc))
            raise
        finally:
            _call_state.reset(token)
        refused = isinstance(result, dict) and result.get("isError") and not state["entered"]
        if ctx.method == "tools/call" and refused:
            params = ctx.params or {}
            reason = str(result.get("content"))
            await anyio.to_thread.run_sync(guard.reject, str(params.get("name")), params.get("arguments"), reason)
        return result

    def propose(tool: str, cmd: dict) -> dict:
        _entered_tool()
        try:
            return guard.propose(tool, cmd, _cancelled)
        except AuditWriteError as exc:
            # A ToolError reaches the agent with its text. Any other exception would be reported as
            # a bare "Error executing tool", and the agent would not learn that the flight was stopped.
            raise ToolError(str(exc)) from exc

    server = MCPServer("sitl-mcp-guard", instructions=INSTRUCTIONS, middleware=[audit_rejected_calls])
    # The log holds its writer lock until the process ends. A program that builds a second server
    # on the same log in one process closes the first log here: server.audit_log.close().
    server.audit_log = guard.audit
    server.guard = guard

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
        return propose("propose_takeoff", {"type": "takeoff", "alt_m": alt_m})

    @server.tool()
    def propose_goto_ned(north_m: Number, east_m: Number, alt_m: Number, speed_mps: Number = 2.0) -> dict:
        """Propose flying to one position relative to home. Needs GUIDED mode. Safety-gated."""
        cmd = {"type": "goto_ned", "north_m": north_m, "east_m": east_m, "alt_m": alt_m, "speed_mps": speed_mps}
        return propose("propose_goto_ned", cmd)

    @server.tool()
    def propose_inspection_grid(waypoints: list[dict], speed_mps: Number = 2.0) -> dict:
        """Propose a list of {north_m, east_m, alt_m} waypoints flown in order. Safety-gated.

        The whole list is validated before the first waypoint is flown. One bad waypoint denies all of it.
        Each leg is checked again on fresh telemetry just before it is flown.
        """
        cmd = {"type": "inspection_grid", "waypoints": waypoints, "speed_mps": speed_mps}
        return propose("propose_inspection_grid", cmd)

    @server.tool()
    def trigger_rtl() -> dict:
        """Switch to return-to-launch. Always allowed. Returns when RTL mode is confirmed, not at touchdown.

        If the vehicle does not confirm RTL, LAND, BRAKE and LOITER are tried once each, in that order.
        The outcome then names what happened and fallback_mode is the mode that was confirmed, or null.
        """
        return propose("trigger_rtl", {"type": "rtl"})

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
    try:
        server = build_server(vehicle, policy, args.audit, checkpoint_key, args.checkpoint_path)
    except AuditConflictError as exc:
        raise SystemExit(f"sitl-mcp-guard: {exc}") from None  # one line on stderr, exit status 1
    anyio.run(serve_stdio, server)


if __name__ == "__main__":
    main()
