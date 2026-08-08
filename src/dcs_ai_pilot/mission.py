"""Authoritative F16LT mission-state protocol and runway geometry."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from urllib.parse import unquote

from .models import Telemetry

NM_M = 1852.0
FEET_TO_METERS = 0.3048


class MissionPacketError(ValueError):
    """Raised when a datagram is not a valid F16LT mission-state packet."""


def normalize_phase(value: str | None) -> str:
    phase = str(value or "SEARCH").strip().upper().replace(" ", "_")
    known = {
        "SEARCH",
        "ARMING",
        "INITIAL",
        "BREAK",
        "DOWNWIND",
        "PERCH",
        "FINAL_TURN",
        "FINAL",
        "SHORT_FINAL",
        "TOUCHDOWN",
        "ROLLOUT",
        "UPWIND",
        "DEBRIEF",
    }
    return phase if phase in known else "SEARCH"


@dataclass(frozen=True, slots=True)
class Runway:
    airbase: str
    designator: str
    heading_deg: float
    width_m: float
    length_m: float
    threshold_x_m: float
    threshold_y_m: float
    threshold_z_m: float

    @property
    def name(self) -> str:
        return f"{self.airbase} RWY {self.designator}".strip()

    @property
    def heading_rad(self) -> float:
        return math.radians(self.heading_deg)

    @property
    def reciprocal_deg(self) -> float:
        return (self.heading_deg + 180.0) % 360.0

    @property
    def pattern_altitude_ft_msl(self) -> float:
        return self.threshold_y_m / FEET_TO_METERS + 1500.0


@dataclass(frozen=True, slots=True)
class RunwayGeometry:
    along_m: float
    lateral_m: float
    lineup_deg: float | None
    glidepath_deg: float | None

    @property
    def along_nm(self) -> float:
        return self.along_m / NM_M

    @property
    def lateral_nm(self) -> float:
        return self.lateral_m / NM_M


@dataclass(frozen=True, slots=True)
class MissionState:
    sequence: int
    received_at: float
    active: bool
    fields: dict[str, str]

    @property
    def phase(self) -> str:
        return normalize_phase(self.fields.get("phase"))

    @property
    def version(self) -> str:
        return self.fields.get("version", "")

    @property
    def player(self) -> str:
        return self.fields.get("player", "")

    @property
    def unit_type(self) -> str:
        return self.fields.get("unit_type", "")

    @property
    def reason(self) -> str:
        return self.fields.get("reason", "")

    def text(self, name: str, default: str = "") -> str:
        value = self.fields.get(name)
        return default if value is None or value == "" else value

    def number(self, name: str, default: float | None = None) -> float | None:
        value = self.fields.get(name)
        if value is None or value == "":
            return default
        try:
            result = float(value)
        except (TypeError, ValueError):
            return default
        return result if math.isfinite(result) else default

    def boolean(self, name: str, default: bool = False) -> bool:
        value = self.fields.get(name)
        if value is None or value == "":
            return default
        return value.lower() in {"1", "true", "yes"}

    def runway(self) -> Runway | None:
        values = {
            name: self.number(name)
            for name in (
                "runway_heading",
                "runway_width",
                "runway_length",
                "runway_threshold_x",
                "runway_threshold_z",
                "runway_threshold_elevation",
            )
        }
        if any(value is None for value in values.values()):
            return None
        return Runway(
            airbase=self.text("runway_airbase", "Unknown"),
            designator=self.text("runway_name", "RWY"),
            heading_deg=float(values["runway_heading"]) % 360.0,
            width_m=float(values["runway_width"]),
            length_m=float(values["runway_length"]),
            threshold_x_m=float(values["runway_threshold_x"]),
            threshold_y_m=float(values["runway_threshold_elevation"]),
            threshold_z_m=float(values["runway_threshold_z"]),
        )

    def summary(self) -> dict[str, object]:
        runway = self.runway()
        return {
            "active": self.active,
            "version": self.version or None,
            "player": self.player or None,
            "unit_type": self.unit_type or None,
            "phase": self.phase,
            "reason": self.reason or None,
            "runway": None
            if runway is None
            else {
                "name": runway.name,
                "heading_deg": round(runway.heading_deg, 1),
                "length_m": round(runway.length_m),
                "width_m": round(runway.width_m),
            },
            "arm_dwell_s": self.number("arm_dwell"),
            "touchdown": None
            if self.number("touchdown_t") is None
            else {
                "distance_ft": self.number("touchdown_tdz"),
                "sink_fpm": self.number("touchdown_sink"),
                "centerline_ft": self.number("touchdown_centerline"),
            },
        }


def parse_mission_state(
    datagram: bytes | str,
    *,
    received_at: float | None = None,
) -> MissionState:
    try:
        text = datagram.decode("utf-8") if isinstance(datagram, bytes) else datagram
    except UnicodeDecodeError as exc:
        raise MissionPacketError("invalid mission-state encoding") from exc
    if not text.startswith("F16LTM1|"):
        raise MissionPacketError("not an F16LT mission-state packet")
    if len(text) > 65_535:
        raise MissionPacketError("mission-state packet is too large")
    fields: dict[str, str] = {}
    for item in text.split("|")[1:]:
        if "=" not in item:
            continue
        key, value = item.split("=", 1)
        if not key or len(key) > 64:
            continue
        fields[key] = unquote(value)
    try:
        sequence = int(fields.get("sequence", "0"))
    except ValueError:
        sequence = 0
    if sequence < 0:
        raise MissionPacketError("mission-state sequence must be non-negative")
    return MissionState(
        sequence=sequence,
        received_at=time.monotonic() if received_at is None else received_at,
        active=fields.get("active") == "1",
        fields=fields,
    )


def runway_geometry(runway: Runway, telemetry: Telemetry) -> RunwayGeometry:
    if telemetry.position_m is None:
        raise ValueError("runway geometry requires aircraft position")
    heading = runway.heading_rad
    forward_x, forward_z = math.cos(heading), math.sin(heading)
    right_x, right_z = math.cos(heading + math.pi / 2), math.sin(heading + math.pi / 2)
    dx = telemetry.position_m.x - runway.threshold_x_m
    dz = telemetry.position_m.z - runway.threshold_z_m
    along = dx * forward_x + dz * forward_z
    lateral = dx * right_x + dz * right_z
    horizontal_range = math.hypot(along, lateral)
    lineup = math.degrees(math.atan2(lateral, -along)) if along < -50.0 else None
    glidepath = None
    if horizontal_range >= 50.0:
        height = telemetry.position_m.y - runway.threshold_y_m
        glidepath = math.degrees(math.atan2(height, horizontal_range))
    return RunwayGeometry(
        along_m=along,
        lateral_m=lateral,
        lineup_deg=lineup,
        glidepath_deg=glidepath,
    )
