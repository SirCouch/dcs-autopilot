"""Bounded localhost requests to the offline DCS practice-mission hook.

This transport never sends axis commands or arms a controller. State changes
must be made through FlightSession.practice_action so authority is withdrawn
before the simulator is paused, resumed, or restarted.
"""

from __future__ import annotations

import math
import re
import secrets
import socket
import time
from typing import Any
from urllib.parse import unquote

PREFIX = "DCSAIPRACTICE/2"
PRACTICE_PORT = 34393
ACTIONS = frozenset({"reset", "pause", "resume"})
_TOKEN = re.compile(r"[0-9a-f]{32}\Z")
_FIELDS = frozenset({
    "ok", "generation", "paused", "offline", "loading", "reset_available", "reset_state",
    "mission", "error", "ticket", "player_unit", "restore_unit", "aircraft_present",
})


class PracticeError(RuntimeError):
    """The practice hook is unavailable or declined an operation."""


def encode_request(request_id: str, action: str, ticket: str | None = None) -> bytes:
    if not _TOKEN.fullmatch(request_id):
        raise ValueError("practice request ID must be 32 lowercase hexadecimal characters")
    if action == "status" and ticket is None:
        return f"{PREFIX}|{request_id}|status".encode("ascii")
    if action not in ACTIONS or ticket is None or not _TOKEN.fullmatch(ticket):
        raise ValueError("practice actions require a fresh status ticket")
    return f"{PREFIX}|{request_id}|{action}|{ticket}".encode("ascii")


def parse_reply(packet: bytes, request_id: str) -> dict[str, Any]:
    if len(packet) > 8192:
        raise PracticeError("oversized practice reply")
    try:
        prefix, received_id, *fields = packet.decode("utf-8", errors="strict").split("|")
        if prefix != PREFIX or received_id != request_id:
            raise ValueError("unmatched practice reply")
        raw: dict[str, str] = {}
        for field in fields:
            key, value = field.split("=", 1)
            if key not in _FIELDS or key in raw:
                raise ValueError("unknown or duplicate practice field")
            if re.search(r"%(?![0-9a-fA-F]{2})", value):
                raise ValueError("invalid practice text escape")
            raw[key] = unquote(value, errors="strict")
        if set(raw) != _FIELDS:
            raise ValueError("incomplete practice reply")
        result: dict[str, Any] = dict(raw)
        for key in ("ok", "paused", "offline", "loading", "reset_available", "aircraft_present"):
            if raw[key] not in {"0", "1"}:
                raise ValueError(f"invalid {key}")
            result[key] = raw[key] == "1"
        if not re.fullmatch(r"[0-9]{1,12}", raw["generation"]):
            raise ValueError("invalid mission generation")
        result["generation"] = int(raw["generation"])
        if raw["reset_state"] not in {"idle", "pending", "ready", "resuming", "failed"}:
            raise ValueError("invalid reset state")
        for key in ("player_unit", "restore_unit"):
            if raw[key] and not re.fullmatch(r"[0-9]{1,12}(?:_[0-9]{1,3})?", raw[key]):
                raise ValueError(f"invalid {key}")
        if raw["ticket"] and not _TOKEN.fullmatch(raw["ticket"]):
            raise ValueError("invalid practice ticket")
        return result
    except (UnicodeError, ValueError) as exc:
        raise PracticeError(f"invalid practice reply: {exc}") from exc


class PracticeClient:
    def __init__(self, *, port: int = PRACTICE_PORT, timeout_s: float = 1.5) -> None:
        if isinstance(port, bool) or not isinstance(port, int) or not 1 <= port <= 65535:
            raise ValueError("practice port must be between 1 and 65535")
        if not math.isfinite(timeout_s) or not 0 < timeout_s <= 5:
            raise ValueError("practice request timeout must be in (0, 5] seconds")
        self.port = port
        self.timeout_s = timeout_s

    def _exchange(
        self, sock: socket.socket, action: str, ticket: str | None = None,
    ) -> tuple[str, dict[str, Any]]:
        request_id = secrets.token_hex(16)
        sock.send(encode_request(request_id, action, ticket))
        deadline = time.monotonic() + self.timeout_s
        while (remaining := deadline - time.monotonic()) > 0:
            sock.settimeout(remaining)
            try:
                reply = parse_reply(sock.recv(8193), request_id)
            except PracticeError:
                # Ignore delayed replies to earlier reads; never replay a mutation.
                continue
            if not reply["ok"]:
                raise PracticeError(reply["error"] or "practice operation refused")
            return request_id, reply
        raise TimeoutError("practice reply timed out")

    def request(self, action: str = "status", *, timeout_s: float = 45.0) -> dict[str, Any]:
        if action not in ACTIONS | {"status"}:
            raise ValueError("practice action must be status, reset, pause, or resume")
        if not math.isfinite(timeout_s) or not 0 < timeout_s <= 60:
            raise ValueError("practice completion timeout must be in (0, 60] seconds")
        sent_action = False
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.connect(("127.0.0.1", self.port))
                _, before = self._exchange(sock, "status")
                if action == "status":
                    return before
                if not before["offline"] or not before["mission"] or before["loading"]:
                    raise PracticeError("a loaded offline practice mission is required")
                if action == "reset" and not before["reset_available"]:
                    raise PracticeError("native DCS pause/restart API unavailable")
                sent_action = True
                _, result = self._exchange(sock, action, before["ticket"])
                if action == "pause":
                    return result
                deadline = time.monotonic() + timeout_s
                while time.monotonic() < deadline:
                    if result["reset_state"] == "failed":
                        raise PracticeError(result["error"] or f"DCS practice {action} failed")
                    if result["mission"] != before["mission"] or not result["offline"]:
                        raise PracticeError("offline mission changed during practice operation")
                    if (
                        action == "reset" and result["generation"] > before["generation"]
                        and result["reset_state"] == "ready"
                        and result["paused"] and result["offline"] and not result["loading"]
                    ):
                        return result
                    if action == "resume":
                        if result["generation"] != before["generation"]:
                            raise PracticeError("mission restarted while restoring the cockpit")
                        if (
                            result["reset_state"] == "idle" and not result["paused"]
                            and not result["loading"] and result["aircraft_present"]
                            and result["player_unit"]
                            and (
                                before["reset_state"] != "ready"
                                or result["player_unit"] == before["restore_unit"]
                            )
                        ):
                            return result
                    time.sleep(0.1)
                    try:
                        _, result = self._exchange(sock, "status")
                    except (TimeoutError, ConnectionResetError):
                        # DCS may not service hooks while loading. Only retry reads.
                        continue
                raise PracticeError(
                    f"{action} requested but "
                    + ("a new paused mission" if action == "reset" else "the F-16 cockpit")
                    + " was not confirmed; "
                    "inspect practice status before retrying"
                )
        except OSError as exc:
            detail = (
                "operation may have been accepted; inspect practice status before retrying"
                if sent_action else
                "install the practice hook, restart DCS once, and load an offline mission"
            )
            raise PracticeError(
                f"practice hook unavailable at 127.0.0.1:{self.port}; {detail}"
            ) from exc
