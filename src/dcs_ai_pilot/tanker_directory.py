"""Every friendly tanker in the mission, at any range (refueling hook v6).

The hook logs one ``DCS_AI_PILOT_TANKERS|`` JSON line per second while an F-16
is occupied. It covers all of the receiver coalition's tanker services, not
only those within the 2 km precision-frame radius, so a tanker can be found
and joined from anywhere. Compatibility is decided here from the real type.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

from .models import MPS_TO_KNOTS, Vec3
from .refueling_stations import compatibility

MARKER = "DCS_AI_PILOT_TANKERS|"
SCHEMA = "DCSAI_TANKERS/1"
METERS_TO_FEET = 1.0 / 0.3048
NM_M = 1852.0
# A tail this size holds many seconds of every relay at the hook's rates.
TAIL_BYTES = 4_000_000


@dataclass(frozen=True, slots=True)
class TankerContact:
    unit_id: str
    aircraft: str
    callsign: str
    position_m: Vec3
    velocity_mps: Vec3
    forward: Vec3
    distance_m: float

    @property
    def compatibility(self) -> str | None:
        return compatibility(self.aircraft)

    @property
    def track_deg(self) -> float:
        return math.degrees(math.atan2(self.velocity_mps.z, self.velocity_mps.x)) % 360.0

    @property
    def ground_speed_mps(self) -> float:
        return math.hypot(self.velocity_mps.x, self.velocity_mps.z)

    def summary(self, receiver: Vec3 | None = None) -> dict[str, object]:
        result: dict[str, object] = {
            "unit_id": self.unit_id,
            "aircraft": self.aircraft,
            "callsign": self.callsign,
            "compatible": self.compatibility is None,
            "incompatibility": self.compatibility,
            "distance_nm": round(self.distance_m / NM_M, 2),
            "altitude_ft": round(self.position_m.y * METERS_TO_FEET),
            "ground_speed_kts": round(self.ground_speed_mps * MPS_TO_KNOTS, 1),
            "track_true_deg": round(self.track_deg, 1),
        }
        if receiver is not None:
            bearing = math.degrees(math.atan2(
                self.position_m.z - receiver.z, self.position_m.x - receiver.x)) % 360.0
            result["bearing_true_deg"] = round(bearing, 1)
        return result


@dataclass(frozen=True, slots=True)
class TankerDirectory:
    mission_id: str
    model_time: float
    receiver_position_m: Vec3
    tankers: tuple[TankerContact, ...]

    def find(self, unit_id: str) -> TankerContact | None:
        return next((tanker for tanker in self.tankers if tanker.unit_id == unit_id), None)

    def summary(self) -> dict[str, object]:
        ordered = sorted(self.tankers, key=lambda tanker: tanker.distance_m)
        return {
            "mission_id": self.mission_id,
            "model_time_s": self.model_time,
            "count": len(ordered),
            "tankers": [tanker.summary(self.receiver_position_m) for tanker in ordered],
        }


def _vector(value: object, name: str) -> Vec3:
    return Vec3.from_mapping(value, name)


def parse_tanker_directory(payload: str) -> TankerDirectory:
    try:
        record = json.loads(payload)
    except json.JSONDecodeError as exc:
        raise ValueError("tanker directory is not valid JSON") from exc
    if not isinstance(record, dict) or record.get("schema") != SCHEMA:
        raise ValueError("unsupported tanker directory schema")
    model_time = record.get("model_time")
    if isinstance(model_time, bool) or not isinstance(model_time, (int, float)) \
            or not math.isfinite(model_time):
        raise ValueError("tanker directory model time is invalid")
    rows = record.get("tankers")
    if not isinstance(rows, list):
        raise ValueError("tanker directory has no tanker list")
    tankers = []
    for row in rows:
        if not isinstance(row, dict):
            raise ValueError("tanker directory row is invalid")
        distance = row.get("distance_m")
        if isinstance(distance, bool) or not isinstance(distance, (int, float)) \
                or not math.isfinite(distance) or distance < 0:
            raise ValueError("tanker distance is invalid")
        tankers.append(TankerContact(
            unit_id=str(row.get("unit_id", "")),
            aircraft=str(row.get("aircraft", "")),
            callsign=str(row.get("callsign", "")),
            position_m=_vector(row.get("position_m"), "position_m"),
            velocity_mps=_vector(row.get("velocity_mps"), "velocity_mps"),
            forward=_vector(row.get("forward"), "forward"),
            distance_m=float(distance),
        ))
    return TankerDirectory(
        mission_id=str(record.get("mission_id", "")),
        model_time=float(model_time),
        receiver_position_m=_vector(record.get("receiver_position_m"), "receiver_position_m"),
        tankers=tuple(tankers),
    )


def newest_dcs_log() -> Path | None:
    paths = list((Path.home() / "Saved Games").glob("DCS*/Logs/dcs.log"))
    return max(paths, key=lambda path: path.stat().st_mtime_ns) if paths else None


def latest_tanker_directory(path: Path) -> TankerDirectory | None:
    """The newest directory line in a dcs.log, or None if there is none yet."""

    with path.open("rb") as stream:
        stream.seek(0, 2)
        size = stream.tell()
        stream.seek(max(0, size - TAIL_BYTES))
        text = stream.read().decode("utf-8", errors="replace")
    for line in reversed(text.splitlines()):
        at = line.find(MARKER)
        if at >= 0:
            return parse_tanker_directory(line[at + len(MARKER):].strip())
    return None


class TankerDirectorySource:
    """Tail a dcs.log for new tanker directory lines without modifying it."""

    def __init__(self, path: Path) -> None:
        self.path = path
        with path.open("rb") as stream:
            stream.seek(0, 2)
            self.offset = stream.tell()
        self._carry = b""
        self.latest: TankerDirectory | None = None

    def poll(self) -> TankerDirectory | None:
        with self.path.open("rb") as stream:
            stream.seek(0, 2)
            if stream.tell() < self.offset:
                self.offset, self._carry = 0, b""
            stream.seek(self.offset)
            chunk = stream.read()
            self.offset = stream.tell()
        lines = (self._carry + chunk).split(b"\n")
        self._carry = lines.pop()
        for raw in lines:
            line = raw.decode("utf-8", errors="replace")
            at = line.find(MARKER)
            if at >= 0:
                try:
                    self.latest = parse_tanker_directory(line[at + len(MARKER):].strip())
                except ValueError:
                    continue
        return self.latest
