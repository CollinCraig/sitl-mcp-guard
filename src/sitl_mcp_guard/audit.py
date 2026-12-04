"""Append-only JSONL audit log with a hash chain.

Each line stores the SHA-256 of the line before it, so an edited, removed or
reordered line is detected by verify(). The chain makes changes evident. It does
not stop someone who can rewrite the whole file, and it cannot see that complete
lines were cut off the end: compare the head hash with one recorded elsewhere.

Verify a log:  python -m sitl_mcp_guard.audit verify PATH
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import sys
import threading
from datetime import datetime, timezone
from pathlib import Path

GENESIS = "0" * 64


def _plain(value):
    """Make a value safe for strict JSON. NaN and infinity are not valid JSON numbers."""
    if isinstance(value, float) and not math.isfinite(value):
        return repr(value)
    if isinstance(value, dict):
        return {str(key): _plain(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_plain(item) for item in value]
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    return repr(value)


def _reject_constant(name: str):
    raise ValueError(f"{name} is not standard JSON")


class AuditLog:
    def __init__(self, path):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        self._count, self._head = scan(self.path) if self.path.exists() else (0, GENESIS)

    def append(self, record: dict) -> None:
        with self._lock:  # one writer at a time, so seq and prev_sha256 stay in step with the file
            entry = {
                **_plain(record),
                # Chain fields go last, so a record that carries the same keys cannot replace them.
                "seq": self._count,
                "ts": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                "prev_sha256": self._head,
            }
            line = json.dumps(entry, sort_keys=True, allow_nan=False)
            with open(self.path, "a", encoding="utf-8", newline="\n") as handle:
                handle.write(line + "\n")
                handle.flush()
                os.fsync(handle.fileno())
            self._count += 1
            self._head = hashlib.sha256(line.encode("utf-8")).hexdigest()


def read(path) -> list[dict]:
    with open(path, encoding="utf-8") as handle:
        return [json.loads(line) for line in handle if line.strip()]


def scan(path) -> tuple[int, str]:
    """Check the whole chain in one pass. Return (record count, hash of the last line).

    Raises ValueError on a broken chain, a line that is not a JSON object, or a file
    that does not end with a newline (appending to it would join two records).
    """
    count, head = 0, GENESIS
    for _, head in _verified_entries(path):
        count += 1
    return count, head


def verified_read(path) -> tuple[list[dict], str]:
    """Return the exact records checked and the head of that same file snapshot."""
    records, head = [], GENESIS
    for entry, head in _verified_entries(path):
        records.append(entry)
    return records, head


def _verified_entries(path):
    data = Path(path).read_bytes()
    if data and not data.endswith(b"\n"):
        raise ValueError("audit log does not end with a newline: the last record is incomplete")
    head = GENESIS
    lines = data.split(b"\n")[:-1]
    for number, line in enumerate(lines, start=1):
        try:
            entry = json.loads(line, parse_constant=_reject_constant)
        except ValueError as exc:
            raise ValueError(f"audit line {number} is not valid JSON: {exc}") from None
        if not isinstance(entry, dict):
            raise ValueError(f"audit line {number} is not a JSON object")
        if type(entry.get("seq")) is not int:  # true == 1 and 1.0 == 1 in Python: only a real integer counts
            raise ValueError(f"audit line {number} has no integer seq")
        if entry.get("prev_sha256") != head or entry["seq"] != number - 1:
            raise ValueError(f"audit chain is broken at line {number}")
        head = hashlib.sha256(line).hexdigest()
        yield entry, head


def verify(path) -> int:
    """Return the number of records, or raise ValueError where the log is not intact."""
    return scan(path)[0]


def main(argv: list[str] | None = None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 2 or argv[0] != "verify":
        print("usage: python -m sitl_mcp_guard.audit verify PATH", file=sys.stderr)
        return 2
    try:
        count, head = scan(argv[1])
    except (OSError, ValueError) as exc:
        print(f"FAILED: {argv[1]}: {exc}", file=sys.stderr)
        return 1
    print(f"OK: {argv[1]}: {count} records, chain intact, head sha256 {head}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
