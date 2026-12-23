"""Append-only JSONL audit log with a hash chain and an optional signed checkpoint.

Each line stores the SHA-256 of the line before it, so mid-file edits, removals
or reorderings break the chain checked by verify(). The chain makes broken links
evident, but it does not stop someone who can rewrite the whole file, and by
itself it cannot detect an edit to the final record or complete lines cut off
the end.

The optional checkpoint closes that gap for a reader who holds a secret key. It is
a small JSON file beside the log (PATH.checkpoint.json) with the record count, the
hash of the last line, a timestamp and an HMAC-SHA256 over those three values. An
AuditLog opened with a key rewrites it after every append. verify_checkpoint() then
fails when the log is shorter than the checkpoint says (records cut off the end),
longer (records appended without the key) or different (rewritten). The key is
never written to the log or to the checkpoint.

Limits: someone who can read the key can sign anything, so keep the key file away
from the log. Someone who saved an older checkpoint can put it back with the log
cut to match, and that pair verifies: only the signed ts shows the older time.

One writer per log. Two writers would each keep their own record count and head hash
and write lines that both claim the same place in the chain, which breaks it for good.
An AuditLog therefore holds an exclusive operating system lock on PATH.lock from the
moment it opens until close() or the end of the process, and a second AuditLog on the
same log is refused with AuditConflictError. The lock is advisory: it stops other
AuditLog writers, not a program that ignores it. For that case every append first
checks that the file is exactly as long as this writer left it, and refuses to write
when it is not. Readers (verify, scan, read) take no lock.

Verify a log:        python -m sitl_mcp_guard.audit verify PATH
With a checkpoint:   python -m sitl_mcp_guard.audit verify PATH --key-file KEYFILE
Sign an intact log:  python -m sitl_mcp_guard.audit checkpoint PATH --key-file KEYFILE

--key-env NAME reads the key from an environment variable instead (its UTF-8 bytes,
unchanged). A key file is read as raw bytes and trailing CR and LF bytes are
removed, so a file that holds the same text with or without a final newline gives
the same key. The key is never taken from a command line value.
"""

from __future__ import annotations

import argparse
import errno
import hashlib
import hmac
import json
import math
import os
import re
import sys
import tempfile
import threading
import weakref
from datetime import datetime, timezone
from pathlib import Path

GENESIS = "0" * 64
# An integer with more bits than this is stored as a short description, not as a number.
# Python refuses to print an integer above its digit limit (4300 by default, never set below
# 640), so json.dumps would raise on it. 2048 bits is 617 digits: under every such limit, and
# far beyond any number the safety gate can accept.
MAX_INT_BITS = 2048
CHECKPOINT_VERSION = 1
_CHECKPOINT_FIELDS = {"version", "record_count", "tail_sha256", "ts", "hmac_sha256"}
_SHA256_HEX = re.compile(r"[0-9a-f]{64}")
_MAX_DEPTH = 64  # a record nested deeper than this is cut off there: see _plain()


class AuditConflictError(RuntimeError):
    """Another writer holds this audit log, or the file changed under this writer."""


def _plain(value, depth: int = 0, ancestors: frozenset[int] = frozenset()):
    """Make any value safe for strict JSON, so that a record can always be written.

    NaN and infinity are not valid JSON numbers and are stored as their repr. An integer of more
    than MAX_INT_BITS bits is replaced by its size and a hash of its hexadecimal form, so the
    record is still written and the value can still be told apart from another one. A key or an
    object that cannot be printed, and anything nested deeper than _MAX_DEPTH, are stored as a
    short description. Without that, json.dumps() raises and the record, for example a denied
    proposal, is never logged.
    """
    if depth > _MAX_DEPTH:
        return f"<nested deeper than {_MAX_DEPTH} levels>"
    if isinstance(value, float) and not math.isfinite(value):
        return repr(value)
    if isinstance(value, (dict, list, tuple)):
        if id(value) in ancestors:
            return "<cycle>"
        ancestors = ancestors | {id(value)}
        if isinstance(value, dict):
            return {_text(str, key): _plain(item, depth + 1, ancestors) for key, item in value.items()}
        return [_plain(item, depth + 1, ancestors) for item in value]
    if isinstance(value, int) and not isinstance(value, bool):
        if value.bit_length() > MAX_INT_BITS:
            digest = hashlib.sha256(hex(value).encode("ascii")).hexdigest()
            return f"<integer of {value.bit_length()} bits, too large to record: sha256 of hex form {digest}>"
        return value
    if value is None or isinstance(value, (bool, float, str)):
        return value
    return _text(repr, value)


def _text(convert, value) -> str:
    """str() or repr() of a value, or a short description when Python cannot print it."""
    try:
        return convert(value)
    except Exception as exc:
        return f"<{type(value).__name__} that cannot be printed: {type(exc).__name__}>"


def _reject_constant(name: str):
    raise ValueError(f"{name} is not standard JSON")


def _now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def lock_path(log_path) -> Path:
    """PATH.lock beside the real file, so a symlink or another spelling of the path takes the same lock."""
    return Path(f"{os.path.realpath(log_path)}.lock")


def _take_writer_lock(log_path: Path) -> int:
    """Lock PATH.lock for this writer without waiting. Return the open descriptor that holds the lock.

    The lock belongs to the open file, so the operating system drops it when the process ends,
    however it ends. A lock file left behind by a dead process is not a lock. The file itself
    is never removed: deleting it while another process opens it would let two writers in.
    """
    path = lock_path(log_path)
    descriptor = os.open(path, os.O_RDWR | os.O_CREAT, 0o644)
    try:
        if os.name == "nt":
            import msvcrt

            msvcrt.locking(descriptor, msvcrt.LK_NBLCK, 1)
        else:
            import fcntl

            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError as exc:
        os.close(descriptor)
        if exc.errno in (errno.EACCES, errno.EAGAIN, errno.EWOULDBLOCK):  # the three ways to say "held"
            raise AuditConflictError(
                f"audit log {log_path} is already open for writing: another process holds {path}. "
                "Two writers would fork the hash chain. Stop the other one or use a different audit path."
            ) from None
        raise AuditConflictError(f"cannot lock {path} for audit log {log_path}: {exc}") from exc
    return descriptor


def _drop_writer_lock(descriptor: int) -> None:
    try:
        if os.name == "nt":
            import msvcrt

            os.lseek(descriptor, 0, os.SEEK_SET)
            msvcrt.locking(descriptor, msvcrt.LK_UNLCK, 1)
    except OSError:
        pass  # closing the descriptor releases the lock as well
    finally:
        os.close(descriptor)


class AuditLog:
    """One writer for one log file, enforced by an exclusive lock on PATH.lock.

    Opening raises AuditConflictError while another AuditLog, in this process or another,
    holds the same log. close() releases the lock. So does the end of the process.

    Without checkpoint_key nothing but the JSONL file and the lock file is touched. With a key, the
    signed checkpoint is rewritten after every append. Opening a log that already has records
    then requires a checkpoint that matches it: a log that was cut short, extended without
    the key or left without its checkpoint is refused, not signed again. Sign such a log on
    purpose with write_checkpoint() or the checkpoint command.
    """

    def __init__(self, path, checkpoint_key: bytes | str | None = None, checkpoint_path: Path | str | None = None):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        # The lock comes first: the scan below must read a file no other writer is changing.
        self._release = weakref.finalize(self, _drop_writer_lock, _take_writer_lock(self.path))
        try:
            data = self.path.read_bytes() if self.path.exists() else b""
            self._count, self._head, self._size = 0, GENESIS, len(data)
            for _, self._head in _verified_lines(data):
                self._count += 1
            self._checkpoint_key = None if checkpoint_key is None else _key_bytes(checkpoint_key)
            self.checkpoint_path = None
            if self._checkpoint_key is not None:
                self.checkpoint_path = _checkpoint_target(self.path, checkpoint_path)
                self.checkpoint_path.parent.mkdir(parents=True, exist_ok=True)
                if self._count or self.checkpoint_path.exists():
                    check_checkpoint(self._count, self._head, self._checkpoint_key, self.checkpoint_path)
        except BaseException:
            self._release()  # a log that is refused must not stay locked
            raise

    def close(self) -> None:
        """Release the writer lock. Later appends raise ValueError. Calling it again does nothing."""
        with self._lock:
            self._release()

    def __enter__(self) -> AuditLog:
        return self

    def __exit__(self, *exc_info) -> None:
        self.close()

    def append(self, record: dict) -> None:
        with self._lock:  # one writer at a time, so seq and prev_sha256 stay in step with the file
            if not self._release.alive:
                raise ValueError(f"audit log {self.path} is closed")
            entry = {
                **_plain(record),
                # Chain fields go last, so a record that carries the same keys cannot replace them.
                "seq": self._count,
                "ts": _now(),
                "prev_sha256": self._head,
            }
            line = json.dumps(entry, sort_keys=True, allow_nan=False).encode("utf-8")
            # Unbuffered: what write() reports is what reached the file, and nothing is left in a
            # buffer that could still be written after a failure was already reported.
            with open(self.path, "ab", buffering=0) as handle:
                if self._count == 0 and self.checkpoint_path is not None:
                    _checkpoint_target(self.path, self.checkpoint_path)
                size = os.fstat(handle.fileno()).st_size
                if size != self._size:
                    # A program that ignores the lock wrote here, or an earlier write of this writer
                    # failed half way and could not be undone. Appending now would fork the chain.
                    raise AuditConflictError(
                        f"audit log {self.path} is {size} bytes long, this writer left it at {self._size}: "
                        "something else changed it. Nothing was appended."
                    )
                try:
                    written = handle.write(line + b"\n")
                    if written != len(line) + 1:
                        raise OSError(f"short write to {self.path}: {written} of {len(line) + 1} bytes")
                    os.fsync(handle.fileno())
                except BaseException:
                    # Take back a partial line, so the records before it still verify. If this fails
                    # too, the length check above refuses every later append.
                    try:
                        handle.truncate(self._size)
                    except OSError:
                        pass
                    raise
            self._size += len(line) + 1
            self._count += 1
            self._head = hashlib.sha256(line).hexdigest()
            if self._checkpoint_key is not None:
                _store_checkpoint(self.checkpoint_path, self._checkpoint_key, self._count, self._head)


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
    return _verified_lines(Path(path).read_bytes())


def _verified_lines(data: bytes):
    if data and not data.endswith(b"\n"):
        raise ValueError("audit log does not end with a newline: the last record is incomplete")
    head = GENESIS
    lines = data.split(b"\n")[:-1]
    for number, line in enumerate(lines, start=1):
        try:
            entry = json.loads(line, parse_constant=_reject_constant)
        except (ValueError, RecursionError) as exc:  # RecursionError: nested deeper than the JSON parser goes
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


# ---- signed checkpoint ----


def default_checkpoint_path(log_path) -> Path:
    return Path(f"{log_path}.checkpoint.json")


def _checkpoint_target(log_path, checkpoint_path, key_file=None) -> Path:
    target = default_checkpoint_path(log_path) if checkpoint_path is None else Path(checkpoint_path)
    # The lock file counts too: replacing it would let a second writer take a lock on the new file.
    for source in (Path(log_path), lock_path(log_path), key_file):
        if source is None:
            continue
        same_path = os.path.realpath(target) == os.path.realpath(source)
        if same_path or (target.exists() and source.exists() and target.samefile(source)):
            raise ValueError("audit checkpoint path conflicts with an input file")
    return target


def _key_bytes(key) -> bytes:
    """The HMAC key as bytes. A str is encoded as UTF-8. Anything else, and an empty key, is refused."""
    if isinstance(key, str):
        key = key.encode("utf-8")
    if not isinstance(key, bytes):
        raise ValueError("checkpoint key must be bytes or str")
    if not key:
        raise ValueError("checkpoint key must not be empty")
    return key


def _sign(key: bytes, record_count: int, tail_sha256: str, ts: str) -> str:
    payload = f"sitl-mcp-guard:audit-checkpoint:v1\n{record_count}\n{tail_sha256}\n{ts}".encode("utf-8")
    return hmac.new(key, payload, hashlib.sha256).hexdigest()


def _store_checkpoint(path: Path, key: bytes, record_count: int, tail_sha256: str) -> dict:
    """Sign (record_count, tail_sha256) and replace the checkpoint file in one step.

    The new content goes to a temporary file in the same directory, is flushed and synced,
    and is then renamed over the old file. A crash leaves the old checkpoint or the new one.
    """
    ts = _now()
    checkpoint = {
        "version": CHECKPOINT_VERSION,
        "record_count": record_count,
        "tail_sha256": tail_sha256,
        "ts": ts,
        "hmac_sha256": _sign(key, record_count, tail_sha256, ts),
    }
    descriptor, temporary = tempfile.mkstemp(dir=path.parent, prefix=f"{path.name}.", suffix=".tmp")
    try:
        with open(descriptor, "w", encoding="utf-8", newline="\n") as handle:
            handle.write(json.dumps(checkpoint, sort_keys=True) + "\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, path)
    except BaseException:
        try:
            os.unlink(temporary)
        except OSError:
            pass
        raise
    return checkpoint


def _load_checkpoint(path: Path) -> dict:
    """Read a checkpoint file and check its shape. The signature is checked by the caller."""
    try:
        text = Path(path).read_bytes().decode("utf-8")
    except FileNotFoundError:
        raise ValueError(f"audit checkpoint {path} does not exist") from None
    try:
        checkpoint = json.loads(text, parse_constant=_reject_constant)
    except (ValueError, RecursionError) as exc:
        raise ValueError(f"audit checkpoint is not valid JSON: {exc}") from None
    if not isinstance(checkpoint, dict) or set(checkpoint) != _CHECKPOINT_FIELDS:
        raise ValueError(f"audit checkpoint must be one JSON object with exactly: {', '.join(sorted(_CHECKPOINT_FIELDS))}")
    if type(checkpoint["version"]) is not int or checkpoint["version"] != CHECKPOINT_VERSION:
        raise ValueError(f"audit checkpoint version {checkpoint['version']!r} is not supported")
    if type(checkpoint["record_count"]) is not int or checkpoint["record_count"] < 0:
        raise ValueError("audit checkpoint record_count is not a non-negative integer")
    for name in ("tail_sha256", "hmac_sha256"):
        if not isinstance(checkpoint[name], str) or _SHA256_HEX.fullmatch(checkpoint[name]) is None:
            raise ValueError(f"audit checkpoint {name} is not 64 lowercase hex digits")
    if not isinstance(checkpoint["ts"], str) or not checkpoint["ts"]:
        raise ValueError("audit checkpoint ts is not a non-empty string")
    return checkpoint


def check_checkpoint(actual_count: int, actual_head: str, key, checkpoint_path) -> dict:
    """Compare an already scanned log state with its checkpoint. Return the checkpoint or raise ValueError."""
    key = _key_bytes(key)
    checkpoint = _load_checkpoint(Path(checkpoint_path))
    record_count, tail_sha256 = checkpoint["record_count"], checkpoint["tail_sha256"]
    expected = _sign(key, record_count, tail_sha256, checkpoint["ts"])
    if not hmac.compare_digest(expected, checkpoint["hmac_sha256"]):
        raise ValueError("audit checkpoint HMAC does not match: wrong key or altered checkpoint")
    if actual_count < record_count:
        raise ValueError(f"audit log truncated: checkpoint expects {record_count} records, log has {actual_count}")
    if actual_count > record_count:
        raise ValueError(
            f"audit checkpoint mismatch: log has {actual_count} records, checkpoint covers {record_count} "
            "(records were appended without a checkpoint)"
        )
    if actual_head != tail_sha256:
        raise ValueError("audit checkpoint mismatch: the last record differs from the signed one (log was rewritten)")
    return checkpoint


def write_checkpoint(log_path, key, checkpoint_path=None) -> dict:
    """Sign the current state of an intact log. A broken chain raises ValueError and nothing is written.

    Raises AuditConflictError while a writer has the log open. That writer may append and sign between
    the scan and the store here, and this older checkpoint would then replace its newer one.
    """
    key = _key_bytes(key)
    # A writer always has a lock file. Without one there is nothing to wait for, and nothing is left
    # beside a log that is only being signed, which may sit in a read-only archive.
    descriptor = _take_writer_lock(Path(log_path)) if lock_path(log_path).exists() else None
    try:
        count, head = scan(log_path)
        target = _checkpoint_target(log_path, checkpoint_path)
        return _store_checkpoint(target, key, count, head)
    finally:
        if descriptor is not None:
            _drop_writer_lock(descriptor)


def verify_checkpoint(log_path, key, checkpoint_path=None) -> tuple[int, str]:
    """Verify the chain, then the signed checkpoint against it. Return (record count, head hash).

    Raises ValueError for a broken chain, a missing or malformed checkpoint, a wrong key,
    a log with fewer records than were signed (cut off at the end), a log with more
    records than were signed, or a log whose last record is not the signed one.
    """
    key = _key_bytes(key)
    count, head = scan(log_path)
    check_checkpoint(count, head, key, default_checkpoint_path(log_path) if checkpoint_path is None else checkpoint_path)
    return count, head


# ---- command line ----


def add_key_arguments(parser: argparse.ArgumentParser, required: bool = False, prefix: str = "") -> None:
    """Add the two ways to name the checkpoint key. The key itself is never a command line value."""
    source = parser.add_mutually_exclusive_group(required=required)
    source.add_argument(f"--{prefix}key-file", dest="key_file", type=Path, metavar="PATH",
                        help="file that holds the checkpoint key (raw bytes, trailing CR and LF removed)")
    source.add_argument(f"--{prefix}key-env", dest="key_env", metavar="ENV_VAR",
                        help="environment variable that holds the checkpoint key (UTF-8)")


def load_key(args: argparse.Namespace) -> bytes | None:
    """Return the key named by --key-file or --key-env, or None when neither was given."""
    if args.key_file is not None:
        return _key_bytes(args.key_file.read_bytes().rstrip(b"\r\n"))
    if args.key_env is not None:
        value = os.environ.get(args.key_env)
        if not value:
            raise ValueError(f"environment variable {args.key_env} is not set or is empty")
        return _key_bytes(os.fsencode(value))  # on POSIX the exact bytes of the variable, valid UTF-8 or not
    return None


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m sitl_mcp_guard.audit", description="Verify or sign an audit log.")
    commands = parser.add_subparsers(dest="command", required=True)
    verifier = commands.add_parser("verify", help="check the hash chain and, with a key, the signed checkpoint")
    signer = commands.add_parser("checkpoint", help="sign the current state of an intact log")
    for command in (verifier, signer):
        command.add_argument("path", metavar="PATH", help="audit log (JSONL)")
        command.add_argument("--checkpoint", type=Path, metavar="PATH", help="checkpoint file (default: PATH.checkpoint.json)")
        add_key_arguments(command, required=command is signer)
    try:
        args = parser.parse_args(sys.argv[1:] if argv is None else [str(item) for item in argv])
        if args.command == "verify" and args.checkpoint is not None and args.key_file is None and args.key_env is None:
            parser.error("--checkpoint needs --key-file or --key-env")
    except SystemExit as stop:  # argparse already printed the usage text
        return stop.code if isinstance(stop.code, int) else 2
    try:
        key = load_key(args)
        if args.command == "checkpoint":
            target = _checkpoint_target(args.path, args.checkpoint, args.key_file)
            written = write_checkpoint(args.path, key, target)
            message = (f"OK: {args.path}: {written['record_count']} records, head {written['tail_sha256']} "
                       f"(checkpoint written to {target})")
        elif key is not None:
            count, head = verify_checkpoint(args.path, key, args.checkpoint)
            message = f"OK: {args.path}: {count} records, head {head} (checkpoint verified)"
        else:
            count, head = scan(args.path)
            message = f"OK: {args.path}: {count} records, chain intact, head sha256 {head}"
    except (OSError, ValueError, AuditConflictError) as exc:
        print(f"FAILED: {args.path}: {exc}", file=sys.stderr)
        return 1
    # A path the console cannot show is escaped. UnicodeEncodeError is a ValueError: raised in the block
    # above, it would report an intact log as FAILED.
    encoding = sys.stdout.encoding or "utf-8"
    print(message.encode(encoding, "backslashreplace").decode(encoding))
    return 0


if __name__ == "__main__":
    sys.exit(main())
