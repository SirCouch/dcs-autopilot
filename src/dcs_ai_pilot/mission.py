"""Authoritative F16LT mission-state protocol and runway geometry."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from urllib.parse import unquote

from .models import MPS_TO_KNOTS, Telemetry

NM_M = 1852.0
FEET_TO_METERS = 0.3048
# Two catalogue rows are one runway direction only when their thresholds lie
# this close. DCS names parallel strips alike: Al Dhafra's two runway 13s are
# 1.9 km apart with headings 0.004 degrees apart, so name and heading alone
# merged the second strip away (live 2026-10-08, landed on the wrong one).
DUPLICATE_THRESHOLD_M = 150.0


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
    end_y_m: float | None = None
    raw_length_m: float | None = None
    threshold_offset_m: float = 0.0

    def __post_init__(self) -> None:
        required = (
            self.heading_deg,
            self.width_m,
            self.length_m,
            self.threshold_x_m,
            self.threshold_y_m,
            self.threshold_z_m,
            self.threshold_offset_m,
        )
        if not all(math.isfinite(value) for value in required):
            raise ValueError("runway values must be finite")
        if self.width_m <= 0.0 or self.length_m <= 0.0:
            raise ValueError("runway width and usable length must be positive")
        for value in (self.end_y_m, self.raw_length_m):
            if value is not None and not math.isfinite(value):
                raise ValueError("optional runway values must be finite")
        if self.raw_length_m is not None and self.raw_length_m <= 0.0:
            raise ValueError("physical runway length must be positive")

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

    @property
    def physical_length_m(self) -> float:
        return self.length_m if self.raw_length_m is None else self.raw_length_m

    @property
    def departure_end_x_m(self) -> float:
        return self.threshold_x_m + math.cos(self.heading_rad) * self.length_m

    @property
    def departure_end_z_m(self) -> float:
        return self.threshold_z_m + math.sin(self.heading_rad) * self.length_m

    @property
    def departure_end_y_m(self) -> float:
        return self.threshold_y_m if self.end_y_m is None else self.end_y_m

    @property
    def slope_percent(self) -> float:
        return (self.departure_end_y_m - self.threshold_y_m) / self.length_m * 100.0

    def surface_elevation_m(self, along_m: float) -> float:
        """Linearly interpolate the runway datum between its surveyed ends."""

        progress = max(0.0, min(1.0, along_m / self.length_m))
        return self.threshold_y_m + (
            self.departure_end_y_m - self.threshold_y_m
        ) * progress

    def summary(self) -> dict[str, object]:
        return {
            "name": self.name,
            "airbase": self.airbase,
            "designator": self.designator,
            "heading_deg": round(self.heading_deg, 2),
            "heading_true_deg": round(self.heading_deg, 2),
            "reciprocal_true_deg": round(self.reciprocal_deg, 2),
            "usable_length_m": round(self.length_m, 1),
            "length_m": round(self.length_m, 1),
            "physical_length_m": round(self.physical_length_m, 1),
            "width_m": round(self.width_m, 1),
            "threshold_offset_m": round(self.threshold_offset_m, 1),
            "threshold_world_m": {
                "x_north": round(self.threshold_x_m, 1),
                "y_elevation": round(self.threshold_y_m, 1),
                "z_east": round(self.threshold_z_m, 1),
            },
            "departure_end_world_m": {
                "x_north": round(self.departure_end_x_m, 1),
                "y_elevation": round(self.departure_end_y_m, 1),
                "z_east": round(self.departure_end_z_m, 1),
            },
            "slope_percent": round(self.slope_percent, 3),
        }


@dataclass(frozen=True, slots=True)
class RunwayCatalogEntry:
    """One directional runway discovered through DCS's live airbase API."""

    runway: Runway
    source: str
    # World-frame wind velocity 10 m above the threshold (the direction the air
    # moves toward), from hook v6. None when the hook or DCS build cannot say.
    wind_north_mps: float | None = None
    wind_east_mps: float | None = None
    # Highest terrain (m MSL) in the overhead-pattern area left and right of
    # this landing direction, from hook v6. None when unknown.
    terrain_left_m: float | None = None
    terrain_right_m: float | None = None
    # Highest terrain (m MSL) in the extended arrival (-1.5..-6 NM) and
    # departure/missed-approach (+1..+4 NM) corridors, from hook v7. None when unknown.
    terrain_arrival_m: float | None = None
    terrain_departure_m: float | None = None

    @property
    def key(self) -> tuple[str, str]:
        """Airbase and designator: shared by parallel strips, see same_direction."""
        return (self.runway.airbase.casefold(), self.runway.designator.casefold())

    def same_direction(self, other: RunwayCatalogEntry) -> bool:
        """The same physical runway and landing direction, not a parallel strip."""
        heading_gap = abs((self.runway.heading_deg - other.runway.heading_deg + 180.0) % 360.0
                          - 180.0)
        return bool(
            self.key == other.key
            and heading_gap <= 1.0
            and math.hypot(
                self.runway.threshold_x_m - other.runway.threshold_x_m,
                self.runway.threshold_z_m - other.runway.threshold_z_m,
            ) <= DUPLICATE_THRESHOLD_M
        )

    def wind_components_kts(self) -> tuple[float, float] | None:
        """Headwind and crosswind-from-the-right for landing this direction."""

        if self.wind_north_mps is None or self.wind_east_mps is None:
            return None
        heading = self.runway.heading_rad
        along = self.wind_north_mps * math.cos(heading) + self.wind_east_mps * math.sin(heading)
        across = -self.wind_north_mps * math.sin(heading) + self.wind_east_mps * math.cos(heading)
        return -along * MPS_TO_KNOTS, -across * MPS_TO_KNOTS

    def navigation_summary(self, north_m: float, east_m: float) -> dict[str, object]:
        delta_north = self.runway.threshold_x_m - north_m
        delta_east = self.runway.threshold_z_m - east_m
        summary: dict[str, object] = {
            "runway": self.runway.summary(),
            "source": self.source,
            "distance_to_threshold_nm": round(math.hypot(delta_north, delta_east) / NM_M, 2),
            "bearing_to_threshold_true_deg": round(
                math.degrees(math.atan2(delta_east, delta_north)) % 360.0,
                1,
            ),
        }
        wind = self.wind_components_kts()
        if wind is not None:
            summary["wind"] = {
                "headwind_kts": round(wind[0], 1),
                "crosswind_from_right_kts": round(wind[1], 1),
            }
        return summary


def _optional_number(value: str) -> float | None:
    if not value:
        return None
    try:
        number = float(value)
    except ValueError:
        return None
    return number if math.isfinite(number) else None


def parse_runway_row(encoded: str, *, default_source: str = "DCS_API") -> RunwayCatalogEntry | None:
    """Parse one hook runway row.

    Twelve geometry columns (hook v5), then from hook v6 the threshold wind
    (north, east m/s) and the highest pattern-area terrain (left, right m MSL),
    then from hook v7 arrival and departure corridor terrain (m MSL).
    """

    values = [unquote(value) for value in encoded.split(",")]
    if len(values) not in (12, 14, 16, 18):
        return None
    (
        airbase,
        designator,
        heading_text,
        width_text,
        usable_text,
        raw_text,
        offset_text,
        north_text,
        elevation_text,
        east_text,
        end_elevation_text,
        source,
    ) = values[:12]
    required = tuple(
        _optional_number(value)
        for value in (heading_text, width_text, usable_text, north_text, elevation_text, east_text)
    )
    if any(value is None for value in required):
        return None
    heading, width, usable, north, elevation, east = required
    if (
        heading is None
        or width is None
        or usable is None
        or north is None
        or elevation is None
        or east is None
    ):
        return None
    wind_north = wind_east = None
    if len(values) >= 14:
        wind_north, wind_east = _optional_number(values[12]), _optional_number(values[13])
        if wind_north is None or wind_east is None:
            wind_north = wind_east = None
    terrain_left = terrain_right = None
    if len(values) >= 16:
        terrain_left, terrain_right = _optional_number(values[14]), _optional_number(values[15])
    terrain_arrival = terrain_departure = None
    if len(values) >= 18:
        terrain_arrival, terrain_departure = (
            _optional_number(values[16]),
            _optional_number(values[17]),
        )
    try:
        runway = Runway(
            airbase=airbase or "Unknown",
            designator=designator or "RWY",
            heading_deg=heading % 360.0,
            width_m=float(width),
            length_m=float(usable),
            threshold_x_m=float(north),
            threshold_y_m=float(elevation),
            threshold_z_m=float(east),
            end_y_m=_optional_number(end_elevation_text),
            raw_length_m=_optional_number(raw_text),
            threshold_offset_m=_optional_number(offset_text) or 0.0,
        )
    except ValueError:
        return None
    return RunwayCatalogEntry(
        runway=runway,
        source=source or default_source,
        wind_north_mps=wind_north,
        wind_east_mps=wind_east,
        terrain_left_m=terrain_left,
        terrain_right_m=terrain_right,
        terrain_arrival_m=terrain_arrival,
        terrain_departure_m=terrain_departure,
    )


def merged_catalog(
    *catalogs: tuple[RunwayCatalogEntry, ...] | list[RunwayCatalogEntry],
) -> tuple[RunwayCatalogEntry, ...]:
    """Combine catalogues; the first occurrence of each runway direction wins.

    Parallel strips that share a designator are kept apart by threshold
    position (DUPLICATE_THRESHOLD_M).
    """

    seen: dict[tuple[str, str], list[RunwayCatalogEntry]] = {}
    merged: list[RunwayCatalogEntry] = []
    for catalog in catalogs:
        for entry in catalog:
            same_name = seen.setdefault(entry.key, [])
            if not any(entry.same_direction(kept) for kept in same_name):
                same_name.append(entry)
                merged.append(entry)
    return tuple(merged)


DIRECTORY_MAX_ROWS = 4000
DIRECTORY_MAX_PAGES = 400


class RunwayDirectory:
    """Every runway on the map, reassembled from the hook's paged log lines.

    Hook v6 logs the directory at mission start and every few minutes. Only a
    generation whose pages have all arrived replaces the published entries.
    """

    def __init__(self) -> None:
        self.entries: tuple[RunwayCatalogEntry, ...] = ()
        self.generation: int | None = None
        self.theatre = ""
        self.source = ""
        self._pending_generation: int | None = None
        self._pending_pages: dict[int, tuple[RunwayCatalogEntry, ...]] = {}
        self._pending_total = 0

    def reset(self) -> None:
        self.__init__()

    @property
    def airbases(self) -> tuple[str, ...]:
        return tuple(sorted({entry.runway.airbase for entry in self.entries}, key=str.casefold))

    def accept(self, payload: str) -> bool:
        """Add one page; return True when it completes a generation."""

        fields: dict[str, str] = {}
        for item in payload.split("|"):
            key, separator, value = item.partition("=")
            if separator and key and len(key) <= 64:
                fields[key] = unquote(value)
        try:
            generation = int(fields["generation"])
            page = int(fields["page"])
            pages = int(fields["pages"])
            count = int(fields["count"])
        except (KeyError, ValueError):
            return False
        if not (1 <= page <= pages <= DIRECTORY_MAX_PAGES and 0 <= count <= DIRECTORY_MAX_ROWS):
            return False
        if generation != self._pending_generation or pages != self._pending_total:
            self._pending_generation = generation
            self._pending_pages = {}
            self._pending_total = pages
        source = fields.get("source") or "DCS_API"
        rows = []
        for key, value in fields.items():
            if key.startswith("runway_"):
                entry = parse_runway_row(value, default_source=source)
                if entry is not None:
                    rows.append(entry)
        self._pending_pages[page] = tuple(rows)
        if len(self._pending_pages) < self._pending_total:
            return False
        self.entries = merged_catalog(
            *(self._pending_pages[index] for index in sorted(self._pending_pages))
        )
        self.generation = generation
        self.theatre = fields.get("theatre", "")
        self.source = source
        self._pending_generation = None
        self._pending_pages = {}
        self._pending_total = 0
        return True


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
class RunwaySituation:
    """Ownship state in the exact threshold-origin frame used by F16LT."""

    runway: Runway
    geometry: RunwayGeometry
    longitudinal_zone: str
    inside_runway_footprint: bool
    runway_progress: float
    centerline_error_widths: float
    edge_clearance_m: float
    height_above_threshold_m: float
    height_above_surface_m: float
    along_rate_mps: float | None
    lateral_rate_mps: float | None
    runway_track_error_deg: float | None
    target_glidepath_deg: float
    target_glidepath_height_m: float | None
    glidepath_height_error_m: float | None
    touchdown_aimpoint_m: float
    touchdown_zone_start_m: float
    touchdown_zone_end_m: float
    touchdown_zone_relation: str
    perch_gate_margin_m: float

    def as_dict(self) -> dict[str, object]:
        geometry = self.geometry

        def rounded(value: float | None, digits: int = 1) -> float | None:
            return None if value is None else round(value, digits)

        return {
            # Preserve the original compact keys for existing MCP/overlay consumers.
            "along_nm": round(geometry.along_nm, 3),
            "lateral_nm": round(geometry.lateral_nm, 3),
            "lineup_deg": rounded(geometry.lineup_deg, 2),
            "glidepath_deg": rounded(geometry.glidepath_deg, 2),
            "runway": self.runway.summary(),
            "position": {
                "longitudinal_zone": self.longitudinal_zone,
                "along_m": round(geometry.along_m, 1),
                "lateral_m_right_positive": round(geometry.lateral_m, 1),
                "runway_progress_percent": round(self.runway_progress * 100.0, 1),
                "distance_to_threshold_along_m": round(-geometry.along_m, 1),
                "distance_to_departure_end_m": round(
                    self.runway.length_m - geometry.along_m, 1
                ),
                "inside_runway_footprint": self.inside_runway_footprint,
            },
            "centerline": {
                "error_m_right_positive": round(geometry.lateral_m, 1),
                "error_runway_widths": round(self.centerline_error_widths, 3),
                "edge_clearance_m_positive_inside": round(self.edge_clearance_m, 1),
            },
            "vertical": {
                "height_above_threshold_ft": round(
                    self.height_above_threshold_m / FEET_TO_METERS, 1
                ),
                "height_above_local_runway_ft": round(
                    self.height_above_surface_m / FEET_TO_METERS, 1
                ),
            },
            "motion": {
                "along_runway_kts": rounded(
                    None
                    if self.along_rate_mps is None
                    else self.along_rate_mps * MPS_TO_KNOTS
                ),
                "lateral_right_kts": rounded(
                    None
                    if self.lateral_rate_mps is None
                    else self.lateral_rate_mps * MPS_TO_KNOTS
                ),
                "runway_track_error_deg": rounded(self.runway_track_error_deg, 2),
            },
            "approach": {
                "target_glidepath_deg": round(self.target_glidepath_deg, 2),
                "target_height_ft": rounded(
                    None
                    if self.target_glidepath_height_m is None
                    else self.target_glidepath_height_m / FEET_TO_METERS,
                    1,
                ),
                "height_error_ft_positive_high": rounded(
                    None
                    if self.glidepath_height_error_m is None
                    else self.glidepath_height_error_m / FEET_TO_METERS,
                    1,
                ),
                "perch_gate_margin_m_positive_past_gate": round(
                    self.perch_gate_margin_m, 1
                ),
            },
            "touchdown_zone": {
                "relation": self.touchdown_zone_relation,
                "aimpoint_m_past_threshold": round(self.touchdown_aimpoint_m, 1),
                "ideal_start_m": round(self.touchdown_zone_start_m, 1),
                "ideal_end_m": round(self.touchdown_zone_end_m, 1),
                "distance_to_aimpoint_m": round(
                    self.touchdown_aimpoint_m - geometry.along_m, 1
                ),
            },
        }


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

    @property
    def ownship_in_air(self) -> bool | None:
        """DCS Unit:inAir observation, independent of the optional trainer."""

        value = self.fields.get("ownship_in_air")
        if value not in {"0", "1"}:
            return None
        return value == "1"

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
        try:
            return Runway(
                airbase=self.text("runway_airbase", "Unknown"),
                designator=self.text("runway_name", "RWY"),
                heading_deg=float(values["runway_heading"]) % 360.0,
                width_m=float(values["runway_width"]),
                length_m=float(values["runway_length"]),
                threshold_x_m=float(values["runway_threshold_x"]),
                threshold_y_m=float(values["runway_threshold_elevation"]),
                threshold_z_m=float(values["runway_threshold_z"]),
                end_y_m=self.number("runway_end_elevation"),
                raw_length_m=self.number("runway_raw_length"),
                threshold_offset_m=float(self.number("runway_threshold_offset", 0.0) or 0.0),
            )
        except ValueError:
            return None

    def nearby_runways(self) -> tuple[RunwayCatalogEntry, ...]:
        """Parse the bounded nearby-runway rows exported by the no-.miz hook."""

        try:
            count = int(self.text("nearby_runway_count", "0"))
        except ValueError:
            return ()
        if not 0 <= count <= 24:
            return ()

        rows = []
        for index in range(1, count + 1):
            encoded = self.text(f"nearby_runway_{index}")
            entry = parse_runway_row(encoded) if encoded else None
            if entry is not None:
                rows.append(entry)
        return merged_catalog(rows)

    def summary(self) -> dict[str, object]:
        runway = self.runway()
        catalog = self.nearby_runways()
        return {
            "active": self.active,
            "version": self.version or None,
            "player": self.player or None,
            "unit_type": self.unit_type or None,
            "phase": self.phase,
            "ownship_in_air": self.ownship_in_air,
            "reason": self.reason or None,
            "state_source": self.text("state_source", "mission hook UDP"),
            "theatre": self.text("theatre") or None,
            "runway": None if runway is None else runway.summary(),
            "nearby_runway_catalog": {
                "count": len(catalog),
                "source": self.text("nearby_runway_source") or None,
                "generated_model_time_s": self.number("nearby_runway_generated_t"),
            },
            "arm_dwell_s": self.number("arm_dwell"),
            "landing_weight": None
            if self.number("landing_weight") is None
            else {
                "estimated_lb": round(float(self.number("landing_weight") or 0.0)),
                "source_phase": self.text("landing_weight_source_phase") or None,
            },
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



def height_above_runway_m(runway: Runway, telemetry: Telemetry) -> float | None:
    """Height above the runway datum abeam the aircraft.

    The datum is the threshold elevation before the runway, the surveyed
    surface along it, and the far-end elevation beyond it. Pattern and
    approach gates use this, not radar AGL. A ridge or valley under the
    approach changes radar AGL but not where the runway is. Ground contact
    and terrain protection still use radar AGL.
    """

    if telemetry.position_m is None:
        return None
    along = runway_geometry(runway, telemetry).along_m
    return telemetry.position_m.y - runway.surface_elevation_m(along)


RUNWAY_CONTACT_ELEVATION_TOLERANCE_M = 2.0


def runway_contact_height_m(
    runway: Runway, telemetry: Telemetry, along_m: float,
) -> float | None:
    """Height of the aircraft reference above the pavement beneath it.

    The surveyed ends give a straight line, but DCS pavement need not follow
    it. Abu Dhabi Intl 13 rises about 15 m in its first 400 m and is then
    flat (2026-10-04): mid-runway the line sat 14-59 ft below the wheels, so
    a rolling jet never counted as settled. When radar AGL puts the ground
    inside the runway's surveyed elevation range, that measured ground is the
    pavement. Otherwise the line still cross-checks radar AGL.
    """

    if telemetry.position_m is None:
        return None
    modeled = telemetry.position_m.y - runway.surface_elevation_m(along_m)
    if telemetry.agl_m is None:
        return modeled
    ground_m = telemetry.position_m.y - telemetry.agl_m
    low_m = min(runway.threshold_y_m, runway.departure_end_y_m)
    high_m = max(runway.threshold_y_m, runway.departure_end_y_m)
    if (
        low_m - RUNWAY_CONTACT_ELEVATION_TOLERANCE_M
        <= ground_m
        <= high_m + RUNWAY_CONTACT_ELEVATION_TOLERANCE_M
    ):
        return telemetry.agl_m
    return modeled


def gate_height_ft(runway: Runway, telemetry: Telemetry) -> float | None:
    """Field-relative gate height in feet, radar AGL only if position is missing."""

    height = height_above_runway_m(runway, telemetry)
    if height is None:
        height = telemetry.agl_m
    return None if height is None else height / FEET_TO_METERS

def runway_situation(
    runway: Runway,
    telemetry: Telemetry,
    *,
    target_glidepath_deg: float = 2.5,
    touchdown_aimpoint_ft: float = 1_000.0,
    touchdown_half_length_ft: float = 150.0,
) -> RunwaySituation:
    """Build dimension-aware runway context for control and MCP status."""

    if telemetry.position_m is None:
        raise ValueError("runway situation requires aircraft position")
    if not 0.0 < target_glidepath_deg < 20.0:
        raise ValueError("target glidepath must be between 0 and 20 degrees")
    if touchdown_aimpoint_ft <= 0.0 or touchdown_half_length_ft <= 0.0:
        raise ValueError("touchdown reference dimensions must be positive")

    geometry = runway_geometry(runway, telemetry)
    if geometry.along_m < 0.0:
        longitudinal_zone = "approach"
    elif geometry.along_m <= runway.length_m:
        longitudinal_zone = "runway"
    else:
        longitudinal_zone = "past_departure_end"
    edge_clearance = runway.width_m * 0.5 - abs(geometry.lateral_m)
    inside_footprint = longitudinal_zone == "runway" and edge_clearance >= 0.0
    height_above_threshold = telemetry.position_m.y - runway.threshold_y_m
    height_above_surface = (
        telemetry.position_m.y - runway.surface_elevation_m(geometry.along_m)
    )

    along_rate: float | None = None
    lateral_rate: float | None = None
    track_error: float | None = None
    if telemetry.velocity_mps is not None:
        forward_x, forward_z = math.cos(runway.heading_rad), math.sin(runway.heading_rad)
        right_x = math.cos(runway.heading_rad + math.pi / 2.0)
        right_z = math.sin(runway.heading_rad + math.pi / 2.0)
        along_rate = (
            telemetry.velocity_mps.x * forward_x + telemetry.velocity_mps.z * forward_z
        )
        lateral_rate = (
            telemetry.velocity_mps.x * right_x + telemetry.velocity_mps.z * right_z
        )
        if math.hypot(along_rate, lateral_rate) >= 0.5:
            track_error = math.degrees(math.atan2(lateral_rate, along_rate))

    target_height: float | None = None
    height_error: float | None = None
    if geometry.along_m < 0.0:
        horizontal_range = math.hypot(geometry.along_m, geometry.lateral_m)
        target_height = math.tan(math.radians(target_glidepath_deg)) * horizontal_range
        height_error = height_above_threshold - target_height

    aimpoint_m = touchdown_aimpoint_ft * FEET_TO_METERS
    half_length_m = touchdown_half_length_ft * FEET_TO_METERS
    zone_start = aimpoint_m - half_length_m
    zone_end = aimpoint_m + half_length_m
    if geometry.along_m < 0.0:
        touchdown_relation = "before_threshold"
    elif geometry.along_m < zone_start:
        touchdown_relation = "before_ideal_zone"
    elif geometry.along_m <= zone_end:
        touchdown_relation = "inside_ideal_zone"
    elif geometry.along_m <= runway.length_m:
        touchdown_relation = "past_ideal_zone"
    else:
        touchdown_relation = "past_runway"

    return RunwaySituation(
        runway=runway,
        geometry=geometry,
        longitudinal_zone=longitudinal_zone,
        inside_runway_footprint=inside_footprint,
        runway_progress=geometry.along_m / runway.length_m,
        centerline_error_widths=geometry.lateral_m / runway.width_m,
        edge_clearance_m=edge_clearance,
        height_above_threshold_m=height_above_threshold,
        height_above_surface_m=height_above_surface,
        along_rate_mps=along_rate,
        lateral_rate_mps=lateral_rate,
        runway_track_error_deg=track_error,
        target_glidepath_deg=target_glidepath_deg,
        target_glidepath_height_m=target_height,
        glidepath_height_error_m=height_error,
        touchdown_aimpoint_m=aimpoint_m,
        touchdown_zone_start_m=zone_start,
        touchdown_zone_end_m=zone_end,
        touchdown_zone_relation=touchdown_relation,
        perch_gate_margin_m=-geometry.along_m - abs(geometry.lateral_m),
    )
