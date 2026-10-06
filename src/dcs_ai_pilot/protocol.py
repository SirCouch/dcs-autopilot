"""Versioned localhost datagrams shared by Python and the DCS Lua bridge."""

from __future__ import annotations

import json
import math
from collections.abc import Mapping
from typing import Any

from .config import MAX_COMMAND_TTL_S
from .models import (
    REFUELING_RELEASE_OUTCOMES,
    AxisCommand,
    ControlAck,
    StoreItem,
    Telemetry,
    Vec3,
)

SOURCE = "DCSAIPilot"
VERSION = 2
# v3 adds fuel, wind at the jet, static pressure, sideslip, mechanism state
# and (once a second) the loaded stores. Command datagrams stay DCSAI/2.
TELEMETRY_VERSION = 3
SUPPORTED_TELEMETRY_VERSIONS = {1, VERSION, TELEMETRY_VERSION}


class PacketError(ValueError):
    """Raised when a datagram is not valid DCS AI Pilot telemetry."""


def _reject_json_constant(value: str) -> None:
    raise PacketError(f"non-finite JSON constant is not allowed: {value}")


def _optional_number(value: Any, name: str) -> float | None:
    if value is None:
        return None
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise PacketError(f"{name} must be a number or null")
    try:
        result = float(value)
    except OverflowError as exc:
        raise PacketError(f"{name} must be finite") from exc
    if not math.isfinite(result):
        raise PacketError(f"{name} must be finite")
    return result


def _required_number(value: Any, name: str) -> float:
    result = _optional_number(value, name)
    if result is None:
        raise PacketError(f"{name} must be a number")
    return result


def _optional_bool(value: Any, name: str) -> bool:
    if value is None:
        return False
    if not isinstance(value, bool):
        raise PacketError(f"{name} must be boolean")
    return value


def _optional_vec(value: Any, name: str) -> Vec3 | None:
    if value is None:
        return None
    try:
        return Vec3.from_mapping(value, name)
    except (ValueError, OverflowError) as exc:
        raise PacketError(str(exc)) from exc


def _optional_mapping(value: Any, name: str) -> Mapping[str, Any]:
    if value is None:
        return {}
    if not isinstance(value, Mapping):
        raise PacketError(f"{name} must be an object or null")
    return value


def _stores(value: Any) -> tuple[StoreItem, ...] | None:
    if value is None:
        return None
    if not isinstance(value, list):
        raise PacketError("payload must be a list or null")
    stores = []
    for item in value:
        if not isinstance(item, Mapping):
            raise PacketError("payload entries must be objects")
        station = item.get("station")
        name = item.get("name")
        count = _optional_number(item.get("count"), "payload.count")
        if isinstance(station, bool) or not isinstance(station, int) or station < 1:
            raise PacketError("payload.station must be a positive integer")
        if not isinstance(name, str) or count is None:
            raise PacketError("payload entries need a name and a count")
        stores.append(StoreItem(station=station, name=name, count=count))
    return tuple(stores)


def _control_ack(value: Any) -> ControlAck | None:
    if value is None:
        return None
    if not isinstance(value, Mapping):
        raise PacketError("control_ack must be an object or null")
    active = value.get("active")
    if not isinstance(active, bool):
        raise PacketError("control_ack.active must be boolean")
    session = value.get("session")
    if session is not None and not isinstance(session, str):
        raise PacketError("control_ack.session must be a string or null")
    sequence = value.get("sequence")
    if sequence is not None and (
        isinstance(sequence, bool) or not isinstance(sequence, int) or sequence < 0
    ):
        raise PacketError("control_ack.sequence must be a non-negative integer or null")
    gear_down = value.get("gear_down")
    if gear_down is not None and not isinstance(gear_down, bool):
        raise PacketError("control_ack.gear_down must be boolean or null")
    wheel_brake = value.get("wheel_brake", False)
    if not isinstance(wheel_brake, bool):
        raise PacketError("control_ack.wheel_brake must be boolean")
    fault = value.get("fault")
    if fault is not None and not isinstance(fault, str):
        raise PacketError("control_ack.fault must be a string or null")
    release = value.get("refueling_release")
    if release is not None and (
        not isinstance(release, str) or release not in REFUELING_RELEASE_OUTCOMES
    ):
        raise PacketError("control_ack.refueling_release is not a known outcome")
    return ControlAck(
        active=active,
        session=session,
        sequence=sequence,
        pitch=_required_number(value.get("pitch", 0.0), "control_ack.pitch"),
        roll=_required_number(value.get("roll", 0.0), "control_ack.roll"),
        rudder=_required_number(value.get("rudder", 0.0), "control_ack.rudder"),
        throttle=_required_number(value.get("throttle", 0.0), "control_ack.throttle"),
        gear_down=gear_down,
        wheel_brake=wheel_brake,
        fault=None if fault is None else fault[:240],
        refueling_disconnect_applied=_optional_bool(
            value.get("refueling_disconnect_applied"), "control_ack.refueling_disconnect_applied"
        ),
        refueling_release=release,
    )


def parse_telemetry(datagram: bytes) -> Telemetry:
    try:
        payload = json.loads(datagram.decode("utf-8"), parse_constant=_reject_json_constant)
    except (UnicodeDecodeError, ValueError, RecursionError) as exc:
        raise PacketError(f"invalid telemetry JSON: {exc}") from exc
    if not isinstance(payload, Mapping):
        raise PacketError("telemetry packet must be a JSON object")
    if payload.get("source") != SOURCE or payload.get("kind") != "telemetry":
        raise PacketError("unexpected telemetry source or kind")
    version = payload.get("version")
    if (
        isinstance(version, bool)
        or not isinstance(version, int)
        or version not in SUPPORTED_TELEMETRY_VERSIONS
    ):
        raise PacketError(f"unsupported telemetry version: {payload.get('version')!r}")

    sequence = payload.get("sequence")
    if isinstance(sequence, bool) or not isinstance(sequence, int) or sequence < 0:
        raise PacketError("sequence must be a non-negative integer")
    model_time = _optional_number(payload.get("model_time"), "model_time")
    if model_time is None:
        raise PacketError("model_time is required")

    aircraft = payload.get("aircraft")
    if aircraft is not None and not isinstance(aircraft, str):
        raise PacketError("aircraft must be a string or null")
    attitude = payload.get("attitude_rad")
    if attitude is not None and not isinstance(attitude, Mapping):
        raise PacketError("attitude_rad must be an object or null")
    attitude = attitude or {}
    fuel = _optional_mapping(payload.get("fuel_kg"), "fuel_kg")
    mech = _optional_mapping(payload.get("mech"), "mech")

    return Telemetry(
        sequence=sequence,
        model_time=model_time,
        aircraft=aircraft,
        position_m=_optional_vec(payload.get("position_m"), "position_m"),
        velocity_mps=_optional_vec(payload.get("velocity_mps"), "velocity_mps"),
        angular_velocity_rps=_optional_vec(
            payload.get("angular_velocity_rps"), "angular_velocity_rps"
        ),
        heading_rad=_optional_number(attitude.get("heading"), "attitude_rad.heading"),
        pitch_rad=_optional_number(attitude.get("pitch"), "attitude_rad.pitch"),
        bank_rad=_optional_number(attitude.get("bank"), "attitude_rad.bank"),
        ias_mps=_optional_number(payload.get("ias_mps"), "ias_mps"),
        tas_mps=_optional_number(payload.get("tas_mps"), "tas_mps"),
        vertical_speed_mps=_optional_number(
            payload.get("vertical_speed_mps"), "vertical_speed_mps"
        ),
        aoa_rad=_optional_number(payload.get("aoa_rad"), "aoa_rad"),
        mach=_optional_number(payload.get("mach"), "mach"),
        agl_m=_optional_number(payload.get("agl_m"), "agl_m"),
        acceleration_g=_optional_vec(payload.get("acceleration_g"), "acceleration_g"),
        gear_nose=_optional_number((payload.get("gear") or {}).get("nose"), "gear.nose")
        if isinstance(payload.get("gear"), Mapping)
        else None,
        gear_right=_optional_number((payload.get("gear") or {}).get("right"), "gear.right")
        if isinstance(payload.get("gear"), Mapping)
        else None,
        gear_left=_optional_number((payload.get("gear") or {}).get("left"), "gear.left")
        if isinstance(payload.get("gear"), Mapping)
        else None,
        control_ack=_control_ack(payload.get("control_ack")),
        refueling_disconnect_supported=_optional_bool(
            payload.get("refueling_disconnect_supported"), "refueling_disconnect_supported"
        ),
        # The wire key says kg, but the values are LoGetEngineInfo fractions.
        fuel_internal=_optional_number(fuel.get("internal"), "fuel_kg.internal"),
        fuel_external=_optional_number(fuel.get("external"), "fuel_kg.external"),
        wind_mps=_optional_vec(payload.get("wind_mps"), "wind_mps"),
        pressure_mmhg=_optional_number(payload.get("pressure_mmhg"), "pressure_mmhg"),
        sideslip_raw=_optional_number(payload.get("sideslip_raw"), "sideslip_raw"),
        flaps=_optional_number(mech.get("flaps"), "mech.flaps"),
        speedbrakes=_optional_number(mech.get("speedbrakes"), "mech.speedbrakes"),
        wheelbrakes=_optional_number(mech.get("wheelbrakes"), "mech.wheelbrakes"),
        stores=_stores(payload.get("payload")),
    )


def encode_command(
    command: AxisCommand,
    *,
    session_id: str,
    sequence: int,
    model_time: float,
    expires_model_time: float,
    armed: bool,
) -> bytes:
    """Encode the deliberately tiny command grammar parsed by Lua."""

    if not session_id or not all(character in "0123456789abcdef" for character in session_id):
        raise ValueError("session_id must contain lowercase hexadecimal characters")
    if isinstance(sequence, bool) or not isinstance(sequence, int) or sequence < 0:
        raise ValueError("sequence must be a non-negative integer")
    if not math.isfinite(model_time) or not math.isfinite(expires_model_time):
        raise ValueError("command times must be finite")
    ttl = expires_model_time - model_time
    if not 0.0 < ttl <= MAX_COMMAND_TTL_S + 1e-6:
        raise ValueError(f"command expiry must be within {MAX_COMMAND_TTL_S} seconds")
    bounded = command.bounded()
    gear_code = -1 if bounded.gear_down is None else int(bounded.gear_down)
    return (
        f"DCSAI/{VERSION}|{session_id}|{sequence}|{expires_model_time:.6f}|"
        f"{1 if armed else 0}|{bounded.pitch:.6f}|{bounded.roll:.6f}|"
        f"{bounded.rudder:.6f}|{bounded.throttle:.6f}|{gear_code}|"
        f"{1 if bounded.wheel_brake else 0}"
    ).encode("ascii")
