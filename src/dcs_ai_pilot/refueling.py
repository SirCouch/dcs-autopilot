"""Strict, map-independent refueling observations and tanker-frame geometry.

The receiver origin and tanker origin are DCS unit origins, not the boom tip or
receptacle. Contact offsets therefore require aircraft-pair calibration.
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass
from typing import Any

from .models import AxisCommand, Telemetry, Vec3
from .protocol import encode_command


def add(a: Vec3, b: Vec3) -> Vec3:
    return Vec3(a.x + b.x, a.y + b.y, a.z + b.z)


def sub(a: Vec3, b: Vec3) -> Vec3:
    return Vec3(a.x - b.x, a.y - b.y, a.z - b.z)


def scale(a: Vec3, k: float) -> Vec3:
    return Vec3(a.x * k, a.y * k, a.z * k)


def dot(a: Vec3, b: Vec3) -> float:
    return a.x * b.x + a.y * b.y + a.z * b.z


def cross(a: Vec3, b: Vec3) -> Vec3:
    return Vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x)


def norm(a: Vec3) -> float:
    return math.sqrt(dot(a, a))


@dataclass(frozen=True, slots=True)
class TankerState:
    unit_id: str
    aircraft: str
    position_m: Vec3
    velocity_mps: Vec3
    forward: Vec3
    up: Vec3
    right: Vec3
    angular_velocity_rps: Vec3

    def to_world(self, local: Vec3) -> Vec3:
        return add(
            add(scale(self.forward, local.x), scale(self.up, local.y)), scale(self.right, local.z)
        )

    def to_local(self, world: Vec3) -> Vec3:
        return Vec3(dot(world, self.forward), dot(world, self.up), dot(world, self.right))


@dataclass(frozen=True, slots=True)
class RefuelingObservation:
    sequence: int
    model_time: float
    mission_id: str
    receiver_id: str
    receiver_type: str
    tanker: TankerState
    fuel_fraction: float
    door_open: bool | None
    contact: bool | None
    ready_precontact: bool
    clearance: str  # unknown, cleared, return_precontact, disconnect, breakaway
    clearance_time: float | None
    offline: bool
    source: str = "DCS"


@dataclass(frozen=True, slots=True)
class RelativeState:
    position_m: Vec3  # forward, up, right; negative x is aft of tanker
    velocity_mps: Vec3  # derivative in the rotating tanker frame


def relative_state(telemetry: Telemetry, tanker: TankerState) -> RelativeState:
    if telemetry.position_m is None or telemetry.velocity_mps is None:
        raise ValueError("refueling requires ownship position and velocity")
    displacement = sub(telemetry.position_m, tanker.position_m)
    rotating_velocity = cross(tanker.angular_velocity_rps, displacement)
    return RelativeState(
        tanker.to_local(displacement),
        tanker.to_local(sub(sub(telemetry.velocity_mps, tanker.velocity_mps), rotating_velocity)),
    )


def _number(value: Any, field: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{field} must be a finite number")
    return float(value)


def _text(value: Any, field: str) -> str:
    if not isinstance(value, str) or not value or len(value) > 160:
        raise ValueError(f"{field} must be a nonempty string of at most 160 characters")
    return value


def _bool(value: Any, field: str, *, optional: bool = False) -> bool | None:
    if optional and value is None:
        return None
    if not isinstance(value, bool):
        raise ValueError(f"{field} must be a boolean")
    return value


def _unique_object(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate refueling field: {key}")
        result[key] = value
    return result


def parse_refueling(packet: bytes | str) -> RefuelingObservation:
    if len(packet) > 16_384:
        raise ValueError("refueling packet is too large")
    try:
        data = json.loads(packet, object_pairs_hook=_unique_object)
    except (UnicodeError, json.JSONDecodeError) as exc:
        raise ValueError("invalid refueling JSON") from exc
    if not isinstance(data, dict) or data.get("schema") != "DCSAI_REFUEL/1":
        raise ValueError("unsupported refueling schema")
    seq = data.get("sequence")
    if isinstance(seq, bool) or not isinstance(seq, int) or seq < 0:
        raise ValueError("refueling sequence must be a nonnegative integer")
    time = _number(data.get("model_time"), "model_time")
    if time < 0:
        raise ValueError("negative refueling model time")
    tanker_data = data.get("tanker")
    if not isinstance(tanker_data, dict):
        raise ValueError("explicit selected tanker required")
    vectors = {
        name: Vec3.from_mapping(tanker_data.get(name), name)
        for name in (
            "position_m",
            "velocity_mps",
            "forward",
            "up",
            "right",
            "angular_velocity_rps",
        )
    }
    f, u, r = (vectors[name] for name in ("forward", "up", "right"))
    if (
        any(abs(norm(v) - 1) > 0.01 for v in (f, u, r))
        or any(abs(dot(a, b)) > 0.01 for a, b in ((f, u), (f, r), (u, r)))
        or norm(sub(cross(f, u), r)) > 0.02
    ):
        raise ValueError("tanker orientation must be a right-handed orthonormal frame")
    if norm(vectors["angular_velocity_rps"]) > 0.3:
        raise ValueError("tanker angular rate is outside the refueling envelope")
    tanker = TankerState(
        _text(tanker_data.get("unit_id"), "tanker unit_id"),
        _text(tanker_data.get("aircraft"), "tanker aircraft"),
        **vectors,
    )
    fuel = _number(data.get("fuel_fraction"), "fuel_fraction")
    # DCS getFuel is relative to internal capacity; external tanks can exceed 1.
    if not 0 <= fuel <= 3:
        raise ValueError("fuel fraction must be between 0 and 3")
    clearance = data.get("clearance")
    if clearance not in {"unknown", "cleared", "return_precontact", "disconnect", "breakaway"}:
        raise ValueError("invalid refueling clearance")
    clearance_time = data.get("clearance_time")
    if clearance_time is not None:
        clearance_time = _number(clearance_time, "clearance_time")
        if not 0 <= clearance_time <= time:
            raise ValueError("clearance timestamp is outside the observation timeline")
    if clearance != "unknown" and clearance_time is None:
        raise ValueError("a clearance needs its observed timestamp")
    return RefuelingObservation(
        seq,
        time,
        _text(data.get("mission_id"), "mission_id"),
        _text(data.get("receiver_id"), "receiver_id"),
        _text(data.get("receiver_type"), "receiver_type"),
        tanker,
        fuel,
        _bool(data.get("door_open"), "door_open", optional=True),
        _bool(data.get("contact"), "contact", optional=True),
        _bool(data.get("ready_precontact"), "ready_precontact"),
        clearance,
        clearance_time,
        _bool(data.get("offline"), "offline"),
        _text(data.get("source"), "source"),
    )


def encode_refueling(observation: RefuelingObservation) -> bytes:
    packet = json.dumps(
        {"schema": "DCSAI_REFUEL/1", **asdict(observation)}, allow_nan=False, separators=(",", ":")
    ).encode("utf-8")
    parse_refueling(packet)
    return packet


def encode_refueling_command(
    command: AxisCommand, *, disconnect: bool, session_id: str, sequence: int,
    model_time: float, expires_model_time: float, armed: bool,
) -> bytes:
    """V3 extends the existing expiring axes with one dedicated disconnect intent.

    Legacy landing commands remain V2. Lua accepts this intent only on an
    airborne F-16 and closes its dedicated AIR REFUEL switch; it never uses the
    combined missile-step/NWS/disconnect HOTAS control.
    """
    if not isinstance(disconnect, bool) or not isinstance(armed, bool):
        raise ValueError("disconnect and armed must be booleans")
    if command.gear_down is not None or command.wheel_brake:
        raise ValueError("refueling commands must not request gear or wheel brakes")
    packet = encode_command(command, session_id=session_id, sequence=sequence,
                            model_time=model_time, expires_model_time=expires_model_time,
                            armed=armed)
    return b"DCSAI/3" + packet[len(b"DCSAI/2"):] + (b"|1" if disconnect and armed else b"|0")
