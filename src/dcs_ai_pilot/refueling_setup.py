"""Typed localhost cockpit/radio setup; no flight-axis or arming interface."""

from __future__ import annotations

import json
import math
import re
import secrets
import socket
import time
from contextlib import nullcontext
from pathlib import Path

PREFIX = "DCSAARSETUP/2"
PORT = 34394
TOKEN = re.compile(r"[0-9a-f]{32}\Z")
HOOK_SOURCE = Path(__file__).resolve().parents[2]/"dcs"/"DCSAIPilotRefuelingSetupHook.lua"
FIELDS = frozenset({"schema", "id", "ok", "generation", "mission", "player", "offline",
                    "paused", "loading", "aircraft", "error", "ticket", "dispatched",
                    "ready_sent", "intent_sent", "radio_tanker", "native_radio_available",
                    "radio_setup", "door_open", "contact", "ready_command", "capabilities"})


class SetupError(RuntimeError):
    """Native setup was declined or could not be confirmed."""


def encode_request(request_id: str, action: str, ticket: str | None = None,
                   tanker_id: str | None = None) -> bytes:
    if not TOKEN.fullmatch(request_id):
        raise ValueError("setup request ID must be 32 lowercase hex characters")
    if action == "status" and ticket is None and tanker_id is None:
        return f"{PREFIX}|{request_id}|status".encode("ascii")
    if action not in {"open", "intent", "ready"} or ticket is None or not TOKEN.fullmatch(ticket):
        raise ValueError("only open/intent/ready with a fresh setup ticket are supported")
    suffix = ""
    if action in {"intent", "ready"}:
        if (not isinstance(tanker_id, str) or not tanker_id.strip()
                or len(tanker_id.encode("utf-8")) > 128
                or any(ord(char) < 32 or ord(char) == 127 for char in tanker_id)):
            raise ValueError("radio setup requires an exact tanker name of 1..128 UTF-8 bytes")
        suffix = "|"+tanker_id.encode("utf-8").hex()
    elif tanker_id is not None:
        raise ValueError("AIR REFUEL setup does not accept a tanker parameter")
    return f"{PREFIX}|{request_id}|{action}|{ticket}{suffix}".encode("ascii")


def _unique(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError("duplicate setup reply field")
        result[key] = value
    return result


def parse_reply(packet: bytes, request_id: str) -> dict:
    if len(packet) > 8192:
        raise SetupError("oversized setup reply")
    try:
        data = json.loads(packet.decode("utf-8"), object_pairs_hook=_unique)
        if not isinstance(data, dict) or set(data) != FIELDS:
            raise ValueError("incomplete or unknown setup reply fields")
        if data["schema"] != PREFIX or data["id"] != request_id:
            raise ValueError("unmatched setup reply")
        for key in ("ok", "offline", "paused", "loading", "dispatched", "ready_sent",
                    "intent_sent", "native_radio_available"):
            if type(data[key]) is not bool:
                raise ValueError(f"invalid {key}")
        for key in ("door_open", "contact"):
            if data[key] is not None and type(data[key]) is not bool:
                raise ValueError(f"invalid {key}")
        for key in ("mission", "player", "aircraft", "error", "ticket", "capabilities",
                    "radio_tanker", "radio_setup"):
            if not isinstance(data[key], str):
                raise ValueError(f"invalid {key}")
        if data["ticket"] and not TOKEN.fullmatch(data["ticket"]):
            raise ValueError("invalid setup ticket")
        if type(data["generation"]) is not int or not 0 <= data["generation"] <= 10**12:
            raise ValueError("invalid generation")
        command = data["ready_command"]
        if command is not None and (type(command) is not int or not 1 <= command <= 100_000):
            raise ValueError("invalid native Ready command")
        return data
    except (ValueError, TypeError, UnicodeError) as exc:
        raise SetupError(f"invalid setup reply: {exc}") from exc


class RefuelingSetupClient:
    """Own a single-use 250 ms lease; never retry a cockpit/radio mutation.

    The caller must own a disarmed FlightSession for setup, or use its guarded
    radio worker during explicitly armed station control. Status alone never
    changes DCS. A dispatched action is not proof of switch state or a radio call;
    the independent capture hook supplies that evidence.
    """

    def __init__(self, *, port: int = PORT, timeout_s: float = 1.5):
        if type(port) is not int or not 1 <= port <= 65535:
            raise ValueError("invalid setup port")
        if not math.isfinite(timeout_s) or not 0 < timeout_s <= 5:
            raise ValueError("setup timeout must be in (0, 5] seconds")
        self.port, self.timeout_s = port, timeout_s

    def _exchange(self, sock, action, ticket=None, tanker_id=None, *, dispatch_guard=None):
        request_id = secrets.token_hex(16)
        packet = encode_request(request_id, action, ticket, tanker_id)
        # Only the single nonblocking UDP send can run under the flight lock.
        # Status/reply waits must never stall the deterministic axis loop.
        sock.setblocking(False)
        with dispatch_guard() if dispatch_guard else nullcontext():
            sock.send(packet)
        deadline = time.monotonic()+self.timeout_s
        while (remaining := deadline-time.monotonic()) > 0:
            sock.settimeout(remaining)
            packet = sock.recv(8193)
            data = parse_reply(packet, request_id)
            if not data["ok"]:
                raise SetupError(data["error"] or "native setup declined")
            return data
        raise TimeoutError("setup response timed out")

    def request(self, action: str = "status", *, mission: str | None = None,
                tanker_id: str | None = None, dispatch_guard=None) -> dict:
        # Validate the complete typed request before opening a socket.
        encode_request("0"*32, action, None if action == "status" else "0"*32, tanker_id)
        sent = False
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.connect(("127.0.0.1", self.port))
                before = self._exchange(sock, "status")
                if action == "status":
                    return before
                if (not before["offline"] or before["loading"]
                        or before["aircraft"] != "F-16C_50" or not before["player"]):
                    raise SetupError("occupied offline F-16 required for setup")
                if mission is not None and (before["mission"].replace("\\", "/").casefold()
                                            != mission.replace("\\", "/").casefold()):
                    raise SetupError("setup mission does not match the trial")
                if before["contact"] is not False:
                    raise SetupError("setup requires known no-contact state")
                if action == "open" and not before["paused"]:
                    raise SetupError("pause and disarm before AIR REFUEL setup")
                if action in {"intent", "ready"}:
                    if (before["paused"] or before["door_open"] is not True
                            or not before["native_radio_available"]):
                        raise SetupError("radio requires running/open/native communicator")
                    if action == "intent" and (before["intent_sent"] or before["ready_sent"]):
                        raise SetupError("Intent was already attempted; do not retry")
                    if action == "ready" and (not before["intent_sent"] or before["ready_sent"]
                                              or before["radio_tanker"] != tanker_id):
                        raise SetupError("Ready requires one preceding Intent to this tanker")
                sent = True
                if dispatch_guard is None:
                    result = self._exchange(sock, action, before["ticket"], tanker_id)
                else:
                    result = self._exchange(
                        sock, action, before["ticket"], tanker_id,
                        dispatch_guard=lambda: dispatch_guard(before))
                if any(result[key] != before[key] for key in ("generation", "mission", "player")):
                    raise SetupError("mission or player changed during setup; do not retry")
                return result
        except OSError as exc:
            detail = ("dispatch may have occurred; inspect independent observations before retrying"
                      if sent else "setup hook unavailable; install it and restart DCS")
            raise SetupError(f"refueling setup at 127.0.0.1:{self.port}: {detail}") from exc


def install_setup_hook(variant: Path, *, dry_run: bool = False) -> list[str]:
    from .installer import _atomic_write, _backup

    destination = variant/"Scripts"/"Hooks"/HOOK_SOURCE.name
    source = HOOK_SOURCE.read_bytes()
    current = destination.read_bytes() if destination.exists() else None
    if current == source:
        return [f"refueling setup hook already current: {destination}"]
    if current and not current.startswith((b"-- DCSAIPilotRefuelingSetupHook v1",
                                            b"-- DCSAIPilotRefuelingSetupHook v2")):
        raise ValueError("refusing to replace an unrecognized setup hook")
    if dry_run:
        return [f"would install refueling setup hook: {destination}"]
    messages = [f"backup: {_backup(destination)}"] if current else []
    _atomic_write(destination, source)
    return messages + [f"installed refueling setup hook: {destination}"]


def native_radio_config_bytes(original: bytes) -> bytes:
    """Opt in only trusted user hooks to the main state's native radio API."""
    def states(name: bytes):
        matches = list(re.finditer(rb"(?m)^net\."+name+rb"\s*=\s*\{([^{}]*)\}", original))
        if len(matches) != 1:
            raise ValueError("expected one known DCS hook permission block")
        match = matches[0]
        values = re.findall(rb'"([a-z]+)"', match[1])
        remainder = re.sub(rb'"[a-z]+"', b"", match[1])
        if remainder.strip(b" \t\r\n,"):
            raise ValueError("unrecognized DCS hook permission expression")
        return match, values

    _, origins = states(b"allow_unsafe_api")
    target_match, targets = states(b"allow_dostring_in")
    if origins != [b"userhooks"] or targets not in ([b"mission"], [b"mission", b"server"]):
        raise ValueError("native radio requires the known trusted userhooks/mission policy")
    updated = original
    if targets == [b"mission"]:
        newline = b"\r\n" if b"\r\n" in original else b"\n"
        content = newline+b'    "mission",'+newline+b'    "server",'+newline
        updated = original[:target_match.start(1)]+content+original[target_match.end(1):]
    return updated.replace(
        b"-- Scope is limited to user hooks and the mission scripting target.",
        b"-- Trusted user hooks reach mission telemetry and main-state native refueling radio.")


def enable_native_radio(variant: Path, *, dry_run: bool = False) -> list[str]:
    from .installer import _atomic_write, _backup

    path = variant/"Config"/"autoexec.cfg"
    original = path.read_bytes()
    updated = native_radio_config_bytes(original)
    if original == updated:
        return [f"trusted native refueling radio already configured: {path}"]
    if dry_run:
        return [f"would enable native refueling radio for trusted user hooks only: {path}"]
    backup = _backup(path)
    _atomic_write(path, updated)
    return [f"backup: {backup}", f"enabled trusted native refueling radio: {path}; restart DCS"]
