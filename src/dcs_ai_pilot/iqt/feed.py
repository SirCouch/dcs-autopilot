"""Read-only tailer for DCS_AI_PILOT_IQT| log lines and offline slot switcher."""

from __future__ import annotations

import json
import secrets
import socket
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from ..practice import PRACTICE_PORT, PREFIX, PracticeError, parse_reply
from ..tanker_directory import newest_dcs_log

IQT_RELAY_MARKER = "DCS_AI_PILOT_IQT|"
PRACTICE_HOST = "127.0.0.1"


@dataclass(frozen=True, slots=True)
class IqtTargetUnit:
    """Live position, velocity, and life of one red IQT target unit."""

    group: str
    name: str
    unit_type: str
    north_m: float
    alt_m: float
    east_m: float
    vx_mps: float = 0.0
    vy_mps: float = 0.0
    vz_mps: float = 0.0
    life: float = 100.0

    @property
    def alive(self) -> bool:
        return self.life > 0.5


@dataclass(frozen=True, slots=True)
class IqtMissileThreat:
    """Active hostile missile actively guiding/closing on ownship."""

    guidance: str  # "rf" (radar-guided -> chaff) or "ir" (IR-guided -> flare)
    dist_m: float
    closing_mps: float
    name: str = ""


@dataclass(frozen=True, slots=True)
class IqtMissionSnapshot:
    """Live IQT checkride scoring flags and target positions from dcs.log."""

    model_time: float
    ownship_unit: str
    flags: dict[int, int]
    targets: tuple[IqtTargetUnit, ...]
    threats: tuple[IqtMissileThreat, ...] = ()
    received_at: float = 0.0

    @property
    def rf_missile_guiding(self) -> bool:
        return any(t.guidance == "rf" for t in self.threats)

    @property
    def ir_missile_guiding(self) -> bool:
        return any(t.guidance == "ir" for t in self.threats)

    def flag_passed(self, flag_id: int) -> bool:
        return self.flags.get(flag_id, 0) == 1

    def targets_in_group(self, group_name: str, *, alive_only: bool = True) -> list[IqtTargetUnit]:
        return [t for t in self.targets if t.group == group_name and (not alive_only or t.alive)]

    def primary_target(
        self, group_name: str, *, preferred_type: str | None = None
    ) -> IqtTargetUnit | None:
        units = self.targets_in_group(group_name, alive_only=True)
        if not units:
            return None
        if preferred_type:
            for u in units:
                if u.unit_type == preferred_type:
                    return u
        return units[0]


def parse_iqt_relay_line(line: str, *, received_at: float = 0.0) -> IqtMissionSnapshot | None:
    """Parse one DCS_AI_PILOT_IQT|{...} JSON line (resilient to 4095-byte DCS log truncation)."""
    idx = line.find(IQT_RELAY_MARKER)
    if idx < 0:
        return None
    raw = line[idx + len(IQT_RELAY_MARKER) :].strip()
    try:
        data = json.loads(raw)
    except ValueError:
        # Recover complete target objects if DCS env.info() truncated the tail of a long line.
        last_obj_end = raw.rfind("}")
        if last_obj_end <= 0 or '"targets":[' not in raw:
            return None
        try:
            data = json.loads(raw[: last_obj_end + 1] + "]}")
        except ValueError:
            return None
    if not isinstance(data, dict) or data.get("schema") != "DCSAI_IQT/1":
        return None

    flags: dict[int, int] = {}
    raw_flags = data.get("flags")
    if isinstance(raw_flags, dict):
        for k, v in raw_flags.items():
            try:
                flags[int(k)] = int(v)
            except (TypeError, ValueError):
                continue

    targets: list[IqtTargetUnit] = []
    raw_targets = data.get("targets")
    if isinstance(raw_targets, list):
        for item in raw_targets:
            if not isinstance(item, dict):
                continue
            try:
                targets.append(
                    IqtTargetUnit(
                        group=str(item["group"]),
                        name=str(item.get("name", "")),
                        unit_type=str(item.get("type", "")),
                        north_m=float(item["x"]),
                        alt_m=float(item["y"]),
                        east_m=float(item["z"]),
                        vx_mps=float(item.get("vx", 0.0)),
                        vy_mps=float(item.get("vy", 0.0)),
                        vz_mps=float(item.get("vz", 0.0)),
                        life=float(item.get("life", 100.0)),
                    )
                )
            except (KeyError, TypeError, ValueError):
                continue

    threats: list[IqtMissileThreat] = []
    raw_threats = data.get("threats")
    if isinstance(raw_threats, list):
        for item in raw_threats:
            if not isinstance(item, dict):
                continue
            try:
                g = str(item.get("guidance", "rf")).lower()
                if g not in ("rf", "ir"):
                    g = "rf"
                threats.append(
                    IqtMissileThreat(
                        guidance=g,
                        dist_m=float(item["dist_m"]),
                        closing_mps=float(item.get("closing_mps", 0.0)),
                        name=str(item.get("name", "")),
                    )
                )
            except (KeyError, TypeError, ValueError):
                continue

    try:
        model_time = float(data["model_time"])
    except (KeyError, TypeError, ValueError):
        return None

    return IqtMissionSnapshot(
        model_time=model_time,
        ownship_unit=str(data.get("ownship_unit", "")),
        flags=flags,
        targets=tuple(targets),
        threats=tuple(threats),
        received_at=received_at,
    )


class IqtMissionFeed:
    """Non-blocking dcs.log tailer for DCS_AI_PILOT_IQT| snapshots."""

    def __init__(self, log_path: Path | None = None) -> None:
        self._explicit_path = log_path
        self.path: Path | None = log_path
        self._offset = 0
        self._carry = ""
        self.latest: IqtMissionSnapshot | None = None

    def poll(self, *, received_at: float | None = None) -> IqtMissionSnapshot | None:
        now = time.monotonic() if received_at is None else received_at
        path = self._explicit_path or newest_dcs_log()
        if path is None or not path.is_file():
            return self.latest
        if path != self.path:
            self.path = path
            self._offset = 0
            self._carry = ""

        try:
            size = path.stat().st_size
            if size < self._offset:
                self._offset = 0
                self._carry = ""
            with path.open("r", encoding="utf-8", errors="replace") as stream:
                stream.seek(self._offset)
                chunk = stream.read()
                self._offset = stream.tell()
        except OSError:
            return self.latest

        if not chunk:
            return self.latest

        text = self._carry + chunk
        lines = text.splitlines(keepends=True)
        self._carry = ""
        if lines and not lines[-1].endswith(("\n", "\r")):
            self._carry = lines.pop()

        for line in lines:
            if IQT_RELAY_MARKER in line:
                snap = parse_iqt_relay_line(line, received_at=now)
                if snap is not None:
                    self.latest = snap
        return self.latest


def switch_iqt_slot(
    unit_id: str,
    *,
    host: str = PRACTICE_HOST,
    port: int = PRACTICE_PORT,
    timeout_s: float = 2.0,
) -> dict[str, Any]:
    """Request an offline F-16C client slot switch via DCSAIPilotPracticeHook v4."""
    if not unit_id or not all(ch.isalnum() or ch in "_-" for ch in unit_id):
        raise PracticeError(f"invalid unit_id: {unit_id!r}")
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(timeout_s)
        sock.bind((host, 0))
        status_id = secrets.token_hex(16)
        sock.sendto(f"{PREFIX}|{status_id}|status".encode("ascii"), (host, port))
        raw, _ = sock.recvfrom(4096)
        status = parse_reply(raw, status_id)
        if not status.get("offline"):
            raise PracticeError("slot switching requires an offline single-player mission")
        ticket = status.get("ticket")
        if not ticket:
            raise PracticeError("practice hook did not return a slot-switch ticket")

        req_id = secrets.token_hex(16)
        sock.sendto(
            f"{PREFIX}|{req_id}|slot|{ticket}|{unit_id}".encode("ascii"),
            (host, port),
        )
        raw_ack, _ = sock.recvfrom(4096)
        ack = parse_reply(raw_ack, req_id)
        if not ack.get("ok"):
            raise PracticeError(str(ack.get("error") or f"failed to switch to slot {unit_id}"))
        return ack
