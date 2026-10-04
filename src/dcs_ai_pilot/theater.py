"""Dependency-free queries over bundled, decoded DCS theatre maps."""

from __future__ import annotations

import base64
import json
import math
import re
import zlib
from collections.abc import Mapping
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from typing import Any

from .mission import NM_M

THEATER_MAP_FORMAT = "dcs-ai-pilot-theater-map-v1"
TERRAIN_GRID_FORMAT = "dcs-splatmap-8class-grid-v1"


def _finite(value: Any, name: str) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be a finite number") from exc
    if not math.isfinite(number):
        raise ValueError(f"{name} must be a finite number")
    return number


def _normalized_name(value: str) -> str:
    words = re.findall(r"[a-z0-9]+", value.casefold())
    ignored = {
        "afb",
        "airbase",
        "airfield",
        "airport",
        "international",
        "intl",
    }
    return "".join(word for word in words if word not in ignored)


@dataclass(frozen=True, slots=True)
class WorldBounds:
    min_north: float
    min_east: float
    max_north: float
    max_east: float

    def __post_init__(self) -> None:
        values = (self.min_north, self.min_east, self.max_north, self.max_east)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("theatre bounds must be finite")
        if self.min_north >= self.max_north or self.min_east >= self.max_east:
            raise ValueError("theatre bounds must have positive spans")

    def contains(self, north_m: float, east_m: float, *, margin_m: float = 0.0) -> bool:
        return (
            self.min_north - margin_m <= north_m <= self.max_north + margin_m
            and self.min_east - margin_m <= east_m <= self.max_east + margin_m
        )

    def as_dict(self) -> dict[str, float]:
        return {
            "min_north_m": round(self.min_north, 1),
            "min_east_m": round(self.min_east, 1),
            "max_north_m": round(self.max_north, 1),
            "max_east_m": round(self.max_east, 1),
        }


@dataclass(frozen=True, slots=True)
class AirfieldReference:
    name: str
    aliases: tuple[str, ...]
    center_north_m: float
    center_east_m: float
    elevation_m: float | None
    bounds: WorldBounds
    source_file: str

    def distance_m(self, north_m: float, east_m: float) -> float:
        return math.hypot(
            self.center_north_m - north_m,
            self.center_east_m - east_m,
        )

    def bearing_true_deg(self, north_m: float, east_m: float) -> float:
        delta_north = self.center_north_m - north_m
        delta_east = self.center_east_m - east_m
        return math.degrees(math.atan2(delta_east, delta_north)) % 360.0

    def matches(self, value: str) -> bool:
        wanted = _normalized_name(value)
        return bool(wanted) and wanted in {
            _normalized_name(self.name),
            *(_normalized_name(alias) for alias in self.aliases),
        }

    def navigation_summary(self, north_m: float, east_m: float) -> dict[str, object]:
        return {
            "name": self.name,
            "distance_nm": round(self.distance_m(north_m, east_m) / NM_M, 2),
            "bearing_true_deg": round(self.bearing_true_deg(north_m, east_m), 1),
            "center_world_m": {
                "x_north": round(self.center_north_m, 1),
                "z_east": round(self.center_east_m, 1),
            },
            "approximate_elevation_ft": None
            if self.elevation_m is None
            else round(self.elevation_m / 0.3048),
            "source": "decoded installed-terrain airfield reference; not runway authority",
        }


@dataclass(frozen=True, slots=True)
class TerrainClassGrid:
    cell_size_m: float
    min_north_m: float
    min_east_m: float
    columns: int
    rows: int
    values: bytes
    class_names: tuple[str, ...]

    def __post_init__(self) -> None:
        if self.cell_size_m <= 0.0 or not math.isfinite(self.cell_size_m):
            raise ValueError("terrain grid cell size must be positive and finite")
        if self.columns <= 0 or self.rows <= 0:
            raise ValueError("terrain grid dimensions must be positive")
        if len(self.values) != self.columns * self.rows:
            raise ValueError("terrain grid payload does not match its dimensions")

    def sample(self, north_m: float, east_m: float) -> tuple[int, str] | None:
        column = math.floor((north_m - self.min_north_m) / self.cell_size_m)
        row = math.floor((east_m - self.min_east_m) / self.cell_size_m)
        if not (0 <= column < self.columns and 0 <= row < self.rows):
            return None
        value = self.values[row * self.columns + column]
        if value == 255:
            return None
        name = self.class_names[value] if value < len(self.class_names) else f"class {value}"
        return value, name


@dataclass(frozen=True, slots=True)
class TheaterMap:
    identifier: str
    aliases: tuple[str, ...]
    bounds: WorldBounds
    coverage_tiles: tuple[WorldBounds, ...]
    airfields: tuple[AirfieldReference, ...]
    terrain_grid: TerrainClassGrid | None
    metadata: Mapping[str, Any]
    source_path: Path

    def contains(self, north_m: float, east_m: float) -> bool:
        return self.bounds.contains(north_m, east_m)

    def has_decoded_coverage(self, north_m: float, east_m: float) -> bool:
        return not self.coverage_tiles or any(
            bounds.contains(north_m, east_m) for bounds in self.coverage_tiles
        )

    def nearest_airfields(
        self,
        north_m: float,
        east_m: float,
        *,
        limit: int = 5,
    ) -> tuple[AirfieldReference, ...]:
        if limit < 1:
            raise ValueError("nearest-airfield limit must be positive")
        return tuple(
            sorted(
                self.airfields,
                key=lambda airfield: (
                    airfield.distance_m(north_m, east_m),
                    airfield.name.casefold(),
                ),
            )[:limit]
        )

    def find_airfield(self, value: str) -> AirfieldReference | None:
        return next((airfield for airfield in self.airfields if airfield.matches(value)), None)

    def position_context(
        self,
        north_m: float,
        east_m: float,
        *,
        nearest_limit: int = 5,
    ) -> dict[str, object]:
        terrain = None if self.terrain_grid is None else self.terrain_grid.sample(north_m, east_m)
        return {
            "theatre": self.identifier,
            "world_position_m": {
                "x_north": round(north_m, 1),
                "z_east": round(east_m, 1),
            },
            "inside_theatre_bounds": self.contains(north_m, east_m),
            "inside_decoded_coverage": self.has_decoded_coverage(north_m, east_m),
            "terrain_class": None
            if terrain is None
            else {
                "code": terrain[0],
                "name": terrain[1],
                "cell_size_m": self.terrain_grid.cell_size_m,
                "authority": "coarse splatmap context; not an obstacle-clearance source",
            },
            "nearest_airfields": [
                airfield.navigation_summary(north_m, east_m)
                for airfield in self.nearest_airfields(
                    north_m,
                    east_m,
                    limit=nearest_limit,
                )
            ],
            "runway_geometry_authority": "live DCS Airbase:getRunways catalogue",
        }


def _bounds(value: Any, name: str) -> WorldBounds:
    if not isinstance(value, Mapping):
        raise ValueError(f"{name} must be an object")
    return WorldBounds(
        _finite(value.get("min_north"), f"{name}.min_north"),
        _finite(value.get("min_east"), f"{name}.min_east"),
        _finite(value.get("max_north"), f"{name}.max_north"),
        _finite(value.get("max_east"), f"{name}.max_east"),
    )


def _terrain_grid(value: Any) -> TerrainClassGrid | None:
    if value is None:
        return None
    if not isinstance(value, Mapping) or value.get("format") != TERRAIN_GRID_FORMAT:
        raise ValueError("unsupported terrain-class grid")
    encoded = value.get("zlib_base64")
    if not isinstance(encoded, str):
        raise ValueError("terrain grid requires zlib_base64")
    try:
        payload = zlib.decompress(base64.b64decode(encoded, validate=True))
    except (ValueError, zlib.error) as exc:
        raise ValueError("invalid compressed terrain grid") from exc
    names = value.get("class_names")
    if not isinstance(names, list) or not all(isinstance(name, str) for name in names):
        raise ValueError("terrain grid class_names must be strings")
    return TerrainClassGrid(
        cell_size_m=_finite(value.get("cell_size_m"), "terrain_grid.cell_size_m"),
        min_north_m=_finite(value.get("min_north"), "terrain_grid.min_north"),
        min_east_m=_finite(value.get("min_east"), "terrain_grid.min_east"),
        columns=int(value.get("columns", 0)),
        rows=int(value.get("rows", 0)),
        values=payload,
        class_names=tuple(names),
    )


def read_theater_map(path: str | Path) -> TheaterMap:
    source = Path(path).expanduser().resolve()
    try:
        document = json.loads(source.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError) as exc:
        raise ValueError(f"cannot read theatre map {source}: {exc}") from exc
    if not isinstance(document, Mapping) or document.get("format") != THEATER_MAP_FORMAT:
        raise ValueError("unsupported theatre map")
    identifier = str(document.get("id", "")).strip()
    aliases = document.get("theatre_aliases", [])
    if not identifier or not isinstance(aliases, list):
        raise ValueError("theatre map requires an id and aliases")
    coverage = document.get("coverage", {})
    if not isinstance(coverage, Mapping):
        raise ValueError("theatre map coverage must be an object")
    coverage_rows = coverage.get("tiles", [])
    if not isinstance(coverage_rows, list):
        raise ValueError("theatre map coverage tiles must be an array")
    airfield_rows = document.get("airfields", [])
    if not isinstance(airfield_rows, list):
        raise ValueError("theatre map airfields must be an array")
    airfields: list[AirfieldReference] = []
    for index, row in enumerate(airfield_rows):
        if not isinstance(row, Mapping):
            raise ValueError(f"airfield {index} must be an object")
        aliases_value = row.get("aliases", [])
        if not isinstance(aliases_value, list):
            raise ValueError(f"airfield {index} aliases must be an array")
        elevation = row.get("approximate_elevation_m")
        airfields.append(
            AirfieldReference(
                name=str(row.get("name", "")).strip(),
                aliases=tuple(str(alias).strip() for alias in aliases_value if str(alias).strip()),
                center_north_m=_finite(row.get("center_north_m"), f"airfield {index} north"),
                center_east_m=_finite(row.get("center_east_m"), f"airfield {index} east"),
                elevation_m=None
                if elevation is None
                else _finite(elevation, f"airfield {index} elevation"),
                bounds=_bounds(row.get("bounds"), f"airfield {index}.bounds"),
                source_file=str(row.get("source_file", "")),
            )
        )
    if not airfields or any(not airfield.name for airfield in airfields):
        raise ValueError("theatre map requires named airfields")
    return TheaterMap(
        identifier=identifier,
        aliases=tuple(str(alias) for alias in aliases),
        bounds=_bounds(document.get("bounds"), "bounds"),
        coverage_tiles=tuple(
            _bounds(row, f"coverage tile {index}")
            for index, row in enumerate(coverage_rows)
        ),
        airfields=tuple(airfields),
        terrain_grid=_terrain_grid(document.get("terrain_grid")),
        metadata=document,
        source_path=source,
    )


def bundled_theater_root() -> Path:
    return Path(__file__).resolve().parent / "theater_maps"


@lru_cache(maxsize=1)
def bundled_theater_maps() -> tuple[TheaterMap, ...]:
    root = bundled_theater_root()
    return tuple(read_theater_map(path) for path in sorted(root.glob("*.json")))


def detect_theater_map(
    north_m: float,
    east_m: float,
    *,
    theatre_hint: str | None = None,
) -> TheaterMap | None:
    maps = bundled_theater_maps()
    if theatre_hint:
        wanted = _normalized_name(theatre_hint)
        for theater in maps:
            names = (theater.identifier, *theater.aliases)
            if wanted in {_normalized_name(name) for name in names}:
                return theater
        # Coordinate systems overlap between terrains. An explicit terrain
        # identity must not fall back to an unrelated map's bounding box.
        return None
    candidates = [theater for theater in maps if theater.contains(north_m, east_m)]
    return candidates[0] if len(candidates) == 1 else None


__all__ = [
    "AirfieldReference",
    "THEATER_MAP_FORMAT",
    "TERRAIN_GRID_FORMAT",
    "TerrainClassGrid",
    "TheaterMap",
    "WorldBounds",
    "bundled_theater_maps",
    "detect_theater_map",
    "read_theater_map",
]
