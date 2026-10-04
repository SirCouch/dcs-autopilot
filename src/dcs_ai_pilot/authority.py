"""DCS-acknowledged control proof shared by the session and overlay."""

from __future__ import annotations

import json
import math
from collections.abc import Mapping
from typing import Any

from .models import AxisCommand, FlightDirective, Telemetry

OVERLAY_SOURCE = "DCSAIPilotAuthority"
OVERLAY_VERSION = 1


class AuthorityPacketError(ValueError):
    """Raised when a datagram is not a valid authority-overlay packet."""


def dcs_ack_matches(telemetry: Telemetry | None, session_id: str) -> bool:
    ack = None if telemetry is None else telemetry.control_ack
    return bool(
        ack is not None and ack.active and ack.session == session_id and ack.sequence is not None
    )


def encode_authority_packet(
    *,
    armed: bool,
    fresh: bool,
    telemetry: Telemetry | None,
    directive: FlightDirective,
    command: AxisCommand,
    session_id: str,
    mission: Mapping[str, Any] | None,
    profile: Mapping[str, Any] | None,
    disarm_reason: str | None,
    error: str | None,
) -> bytes:
    ack = None if telemetry is None else telemetry.control_ack
    acknowledged = armed and fresh and dcs_ack_matches(telemetry, session_id)
    if acknowledged:
        mode = "DCS_ACK"
    elif armed:
        mode = "ARMED_WAITING_ACK"
    else:
        mode = "DISARMED"
    payload = {
        "source": OVERLAY_SOURCE,
        "version": OVERLAY_VERSION,
        "mode": mode,
        "armed": armed,
        "telemetry_fresh": fresh,
        "dcs_acknowledged": acknowledged,
        "session_suffix": session_id[-6:],
        "dcs_ack": None
        if ack is None
        else {
            "active": ack.active,
            "session_matches": ack.session == session_id,
            "sequence": ack.sequence,
            "pitch": round(ack.pitch, 3),
            "roll": round(ack.roll, 3),
            "rudder": round(ack.rudder, 3),
            "throttle": round(ack.throttle, 3),
            "gear_down": ack.gear_down,
            "wheel_brake": ack.wheel_brake,
            "fault": ack.fault,
        },
        "aircraft": None if telemetry is None else telemetry.aircraft,
        "telemetry": None if telemetry is None else telemetry.planner_payload(),
        "directive": directive.as_dict(),
        "command": {
            "pitch": round(command.pitch, 3),
            "roll": round(command.roll, 3),
            "rudder": round(command.rudder, 3),
            "throttle": round(command.throttle, 3),
            "gear_down": command.gear_down,
            "wheel_brake": command.wheel_brake,
        },
        "mission": dict(mission) if mission is not None else None,
        "profile": dict(profile) if profile is not None else None,
        "last_disarm_reason": disarm_reason,
        "last_error": error,
    }
    return json.dumps(payload, separators=(",", ":"), allow_nan=False).encode("utf-8")


def parse_authority_packet(datagram: bytes | str) -> dict[str, Any]:
    try:
        text = datagram.decode("utf-8") if isinstance(datagram, bytes) else datagram
        payload = json.loads(text, parse_constant=_reject_constant)
    except (UnicodeDecodeError, json.JSONDecodeError, AuthorityPacketError) as exc:
        raise AuthorityPacketError(f"invalid authority packet: {exc}") from exc
    if not isinstance(payload, dict):
        raise AuthorityPacketError("authority packet must be an object")
    if payload.get("source") != OVERLAY_SOURCE or payload.get("version") != OVERLAY_VERSION:
        raise AuthorityPacketError("unsupported authority source or version")
    if payload.get("mode") not in {"DCS_ACK", "ARMED_WAITING_ACK", "DISARMED"}:
        raise AuthorityPacketError("invalid authority mode")
    for name in ("armed", "telemetry_fresh", "dcs_acknowledged"):
        if not isinstance(payload.get(name), bool):
            raise AuthorityPacketError(f"{name} must be boolean")
    return payload


def _reject_constant(value: str) -> None:
    raise AuthorityPacketError(f"non-finite JSON constant is not allowed: {value}")


def finite_number(value: Any, default: float = 0.0) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return default
    result = float(value)
    return result if math.isfinite(result) else default
