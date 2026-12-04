"""Append-only JSONL audit log with a hash chain.

Each line stores the SHA-256 of the line before it, so an edited, removed or
reordered line is detected by verify(). The chain makes changes evident. It does
not stop someone who can rewrite the whole file.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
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


class AuditLog:
    def __init__(self, path):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._count = verify(self.path) if self.path.exists() else 0
        self._prev = _last_hash(self.path) if self._count else GENESIS

    def append(self, record: dict) -> None:
        entry = {
            "seq": self._count,
            "ts": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
            **_plain(record),
            "prev_sha256": self._prev,
        }
        line = json.dumps(entry, sort_keys=True, allow_nan=False)
        with open(self.path, "a", encoding="utf-8", newline="\n") as handle:
            handle.write(line + "\n")
            handle.flush()
            os.fsync(handle.fileno())
        self._count += 1
        self._prev = hashlib.sha256(line.encode("utf-8")).hexdigest()


def read(path) -> list[dict]:
    with open(path, encoding="utf-8") as handle:
        return [json.loads(line) for line in handle if line.strip()]


def verify(path) -> int:
    """Return the number of records, or raise ValueError where the chain is broken."""
    prev = GENESIS
    count = 0
    with open(path, encoding="utf-8") as handle:
        for count, line in enumerate(handle, start=1):
            line = line.rstrip("\n")
            entry = json.loads(line)
            if entry.get("prev_sha256") != prev or entry.get("seq") != count - 1:
                raise ValueError(f"audit chain is broken at line {count}")
            prev = hashlib.sha256(line.encode("utf-8")).hexdigest()
    return count


def _last_hash(path) -> str:
    with open(path, encoding="utf-8") as handle:
        last = handle.read().rstrip("\n").rsplit("\n", 1)[-1]
    return hashlib.sha256(last.encode("utf-8")).hexdigest()
