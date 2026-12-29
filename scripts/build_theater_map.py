#!/usr/bin/env python3
"""Build the pilot's compact theatre map from installed, read-only DCS assets.

Note: This offline map-generation tool depends on parent-repository terrain
decoders plus optional packages (`numpy`, `pyproj`) that are intentionally
excluded from the core dependency-free flight controller package.
"""

# Repository-local decoder imports follow the explicit sys.path bootstrap below.
# ruff: noqa: E402

from __future__ import annotations

import argparse
import base64
import hashlib
import json
import math
import os
import re
import statistics
import sys
import zlib
from pathlib import Path

try:
    import numpy as np
    from pyproj import CRS, Transformer
except ImportError as exc:
    raise SystemExit(
        "build_theater_map.py requires optional offline terrain dependencies: numpy and pyproj"
    ) from exc

PROJECT_ROOT = Path(__file__).resolve().parents[2]
EXTERNAL_F10_ROOT = PROJECT_ROOT / "external_f10"
for import_root in (PROJECT_ROOT, EXTERNAL_F10_ROOT):
    if str(import_root) not in sys.path:
        sys.path.insert(0, str(import_root))

from build_terrain_profile import fit_transverse_mercator, parse_beacon_control_points
from classify_airfield_parking import decode_rn5
from dcs_satellite_base import read_clipmap_descriptor, resolution_directories
from gen_splatmap_8class import (
    CLASS_NAMES,
    compute_bbox,
    decode_splatmap_worker,
    place_tile_on_grid,
)

FORMAT_NAME = "dcs-ai-pilot-theater-map-v1"
GRID_FORMAT = "dcs-splatmap-8class-grid-v1"
DEFAULT_TERRAIN_ROOT = (
    Path(os.environ["DCS_TERRAIN_ROOT"]) if os.environ.get("DCS_TERRAIN_ROOT") else None
)
DEFAULT_OUTPUT = (
    PROJECT_ROOT
    / "dcs-ai-pilot"
    / "src"
    / "dcs_ai_pilot"
    / "theater_maps"
    / "PersianGulf.json"
)

AIRFIELD_NAMES: dict[str, tuple[str, tuple[str, ...]]] = {
    "Abu_Dhabi_International_Airport": (
        "Abu Dhabi International Airport",
        ("Abu Dhabi Intl",),
    ),
    "abu_musa_airport": ("Abu Musa Island Airport", ("Abu Musa",)),
    "Al_Ain_International_Airport": ("Al Ain International Airport", ("Al Ain",)),
    "Al_Bateen_Airport": ("Al-Bateen Airport", ("Al Bateen",)),
    "Bandar_Abbas_airfield": ("Bandar Abbas International Airport", ("Bandar Abbas",)),
    "Bandar_e_Jask_airfield": ("Bandar-e-Jask Airfield", ("Bandar e Jask", "Jask")),
    "Bandar_Lengeh_Airport": ("Bandar Lengeh Airport", ("Bandar Lengeh",)),
    "Dhafra_AFB": ("Al Dhafra AFB", ("Dhafra AFB", "Al Dhafra")),
    "Dubai_International_Airport": ("Dubai International Airport", ("Dubai Intl",)),
    "Dubai_World_Central_Airport": (
        "Dubai World Central Airport",
        ("Al Maktoum International Airport", "Dubai World Central"),
    ),
    "Fujarirah_AFB": ("Fujairah International Airport", ("Fujairah", "Fujarirah")),
    "Greater_Tunb_Island_AFB": ("Tunb Island AFB", ("Greater Tunb",)),
    "Havadarya_AFB": ("Havadarya Airfield", ("Havadarya",)),
    "Jiroft_airfield": ("Jiroft Airport", ("Jiroft",)),
    "Kerman_AFB": ("Kerman Airport", ("Kerman",)),
    "Khasab_AFB": ("Khasab Airport", ("Khasab",)),
    "Kish_International_Airport": ("Kish International Airport", ("Kish",)),
    "Lar_airbase": ("Lar Airbase", ("Lar",)),
    "Lavan_Island_Airport": ("Lavan Island Airport", ("Lavan",)),
    "Liwa_Airbase": ("Liwa Airbase", ("Liwa",)),
    "Minhad_AFB": ("Al Minhad AFB", ("Minhad AFB", "Al Minhad")),
    "Qeshm_Airport": ("Qeshm Island Airport", ("Qeshm",)),
    "Quasoura_airport": ("Qusahwira Airfield", ("Quasoura", "Qusahwira")),
    "Ras_Al_Khaimah_International_Airport": (
        "Ras Al Khaimah International Airport",
        ("Ras Al Khaimah",),
    ),
    "Sas_Al_Nakheel_Airport": ("Sas Al Nakheel Airport", ("Sas Al Nakheel",)),
    "Sharjah_International_Airport": ("Sharjah International Airport", ("Sharjah",)),
    "Shiraz_AFB": ("Shiraz International Airport", ("Shiraz",)),
    "Siri_Island_AFB": ("Siri Island Airport", ("Siri Island",)),
    "Sir_Abu_Nuair_ Island_Airport": (
        "Sir Abu Nuayr Airport",
        ("Sir Abu Nuair", "Sir Abu Nuayr"),
    ),
    "Tonb_e_Kochak_Airport": ("Tunb Kochak Airfield", ("Tonb-e-Kochak", "Lesser Tunb")),
}

BEACON_GROUP_FALLBACKS = {
    # This legacy Persian Gulf RN5 uses a road-record layout that the typed
    # parking decoder intentionally rejects. Its installed beacon group still
    # provides multiple exact DCS-local control positions for coarse airport
    # location. Live Airbase:getRunways remains the runway authority.
    "Fujarirah_AFB": "airfield7_",
    "Havadarya_AFB": "airfield9_",
    "Khasab_AFB": "airfield10_",
    "Tonb_e_Kochak_Airport": "airfield16_",
}

TOWN_FALLBACKS = {
    "Greater_Tunb_Island_AFB": "Greater Tunb",
}


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _theatre_bounds(terrain_root: Path) -> dict[str, float]:
    path = terrain_root / "MissionGenerator" / "nodesMap.lua"
    source = path.read_text(encoding="utf-8-sig", errors="replace")
    match = re.search(
        r"nodesMapBorders\s*=\s*\{\s*([-+.\d]+)\s*,\s*([-+.\d]+)\s*,"
        r"\s*([-+.\d]+)\s*,\s*([-+.\d]+)",
        source,
    )
    if match is None:
        raise ValueError(f"could not parse theatre bounds from {path}")
    min_north, min_east, max_north, max_east = map(float, match.groups())
    return {
        "min_north": min_north,
        "min_east": min_east,
        "max_north": max_north,
        "max_east": max_east,
    }


def _coverage(terrain_root: Path) -> dict[str, object]:
    directories = resolution_directories(terrain_root / "clipmaps" / "colortexture")
    if not directories:
        raise ValueError("terrain has no color clipmap descriptors")
    source_mpp, directory = max(directories, key=lambda row: row[0])
    tiles = []
    for path in sorted(directory.glob("*.clipmap")):
        descriptor = read_clipmap_descriptor(path)
        tiles.append(
            {
                "min_north": descriptor.origin_north,
                "min_east": descriptor.origin_east,
                "max_north": descriptor.max_north,
                "max_east": descriptor.max_east,
            }
        )
    return {
        "source": f"clipmaps/colortexture/{directory.name} descriptors",
        "source_mpp": source_mpp,
        "tiles": tiles,
    }


def _beacon_group_points(terrain_root: Path, prefix: str) -> list[tuple[float, float, float]]:
    source = (terrain_root / "beacons.lua").read_text(
        encoding="utf-8-sig",
        errors="replace",
    )
    points: list[tuple[float, float, float]] = []
    pattern = re.compile(
        r"beaconId\s*=\s*'([^']+)'.{0,800}?"
        r"position\s*=\s*\{\s*([-+.\d]+)\s*,\s*([-+.\d]+)\s*,"
        r"\s*([-+.\d]+)\s*\}",
        flags=re.DOTALL,
    )
    for match in pattern.finditer(source):
        if match.group(1).startswith(prefix):
            points.append(tuple(map(float, match.groups()[1:])))
    if not points:
        raise ValueError(f"beacons.lua contains no positions for {prefix}")
    return points


def _town_point(
    terrain_root: Path,
    name: str,
    to_local: Transformer,
) -> tuple[float, float, float]:
    source = (terrain_root / "map" / "towns.lua").read_text(
        encoding="utf-8-sig",
        errors="replace",
    )
    pattern = re.compile(
        rf"\[\"{re.escape(name)}\"\]\s*=\s*\{{\s*latitude\s*=\s*([-+.\d]+),"
        r"\s*longitude\s*=\s*([-+.\d]+)",
    )
    match = pattern.search(source)
    if match is None:
        raise ValueError(f"towns.lua contains no coordinate for {name}")
    latitude, longitude = map(float, match.groups())
    east, north = to_local.transform(longitude, latitude)
    return float(north), float("nan"), float(east)


def _airfields(terrain_root: Path, to_local: Transformer) -> list[dict[str, object]]:
    directory = terrain_root / "AirfieldsTaxiways"
    output: list[dict[str, object]] = []
    for path in sorted(directory.glob("*.rn5")):
        source_file = f"AirfieldsTaxiways/{path.name}"
        road_count = 0
        node_count = 0
        fallback_used = False
        try:
            decoded = decode_rn5(path)
        except ValueError as exc:
            fallback = BEACON_GROUP_FALLBACKS.get(path.stem)
            town = TOWN_FALLBACKS.get(path.stem)
            if fallback is not None:
                points = _beacon_group_points(terrain_root, fallback)
                source_file = f"beacons.lua:{fallback}* (legacy RN5 fallback)"
            elif town is not None:
                points = [_town_point(terrain_root, town, to_local)]
                source_file = f"map/towns.lua:{town} (legacy RN5 fallback)"
            else:
                raise ValueError(f"cannot decode RN5 airfield {path.name}: {exc}") from exc
            fallback_used = True
        else:
            points = [point for road in decoded.roads for point in road.points_xyz]
            if not points:
                points = [node.position_xyz for node in decoded.nodes]
            road_count = len(decoded.roads)
            node_count = len(decoded.nodes)
        if not points:
            raise ValueError(f"{path.name} contains no coordinate-bearing records")
        north = [point[0] for point in points]
        east = [point[2] for point in points]
        elevations = [point[1] for point in points if math.isfinite(point[1])]
        padding_m = 2_500.0 if fallback_used else 0.0
        display_name, aliases = AIRFIELD_NAMES.get(
            path.stem,
            (path.stem.replace("_", " ").strip(), ()),
        )
        output.append(
            {
                "name": display_name,
                "aliases": list(dict.fromkeys((*aliases, path.stem.replace("_", " ")))),
                "center_north_m": round((min(north) + max(north)) * 0.5, 3),
                "center_east_m": round((min(east) + max(east)) * 0.5, 3),
                "approximate_elevation_m": None
                if not elevations
                else round(statistics.median(elevations), 3),
                "bounds": {
                    "min_north": round(min(north) - padding_m, 3),
                    "min_east": round(min(east) - padding_m, 3),
                    "max_north": round(max(north) + padding_m, 3),
                    "max_east": round(max(east) + padding_m, 3),
                },
                "source_file": source_file,
                "road_count": road_count,
                "node_count": node_count,
            }
        )
    if len(output) != len(AIRFIELD_NAMES):
        raise ValueError(
            f"expected {len(AIRFIELD_NAMES)} Persian Gulf RN5 airfields, found {len(output)}"
        )
    return sorted(output, key=lambda row: str(row["name"]).casefold())


def _terrain_grid(terrain_root: Path, cell_size_m: float) -> dict[str, object]:
    splat_root = terrain_root / "clipmaps" / "splatmap"
    directories = []
    for directory in splat_root.iterdir():
        match = re.fullmatch(r"(\d+)m", directory.name)
        if match and directory.is_dir() and any(directory.glob("*.clipmap")):
            directories.append((float(match.group(1)), directory))
    if not directories:
        raise ValueError("terrain has no splatmap clipmaps")
    source_mpp, directory = max(directories, key=lambda row: row[0])
    source_dirs = [(source_mpp, directory)]
    min_north, min_east, max_north, max_east = compute_bbox(
        source_dirs,
        min_useful_res=0.0,
        min_file_count=1,
    )
    columns = int(round((max_north - min_north) / cell_size_m))
    rows = int(round((max_east - min_east) / cell_size_m))
    grid = np.full((rows, columns), 255, dtype=np.uint8)
    paths = sorted(directory.glob("*.clipmap"))
    for path in paths:
        result = decode_splatmap_worker((str(path), cell_size_m))
        if "error" in result:
            raise ValueError(f"cannot decode {path.name}: {result['error']}")
        place_tile_on_grid(
            grid,
            result["grid"],
            result["world_x"],
            result["world_y"],
            result["coverage_m"],
            min_north,
            min_east,
            cell_size_m,
            columns,
            rows,
        )
    valid_rows, valid_columns = np.nonzero(grid != 255)
    if not len(valid_rows):
        raise ValueError("decoded splatmap grid contains no data")
    data_bounds = {
        "min_north": min_north + int(valid_columns.min()) * cell_size_m,
        "min_east": min_east + int(valid_rows.min()) * cell_size_m,
        "max_north": min_north + (int(valid_columns.max()) + 1) * cell_size_m,
        "max_east": min_east + (int(valid_rows.max()) + 1) * cell_size_m,
    }
    compressed = zlib.compress(grid.tobytes(order="C"), level=9)
    return {
        "format": GRID_FORMAT,
        "source": f"clipmaps/splatmap/{directory.name}",
        "source_file_count": len(paths),
        "native_resolution_m": source_mpp,
        "cell_size_m": cell_size_m,
        "min_north": min_north,
        "min_east": min_east,
        "columns": columns,
        "rows": rows,
        "data_bounds": data_bounds,
        "axis_order": "row=east/Z increasing, column=north/X increasing",
        "no_data_value": 255,
        "class_names": [CLASS_NAMES[index] for index in range(8)],
        "zlib_base64": base64.b64encode(compressed).decode("ascii"),
    }


def build_map(terrain_root: Path, *, cell_size_m: float) -> dict[str, object]:
    beacons = terrain_root / "beacons.lua"
    points = parse_beacon_control_points(beacons)
    fit = fit_transverse_mercator(points)
    if fit["radial_rms_m"] > 2.0 or fit["max_error_m"] > 5.0:
        raise ValueError(
            "coordinate fit exceeds safety tolerance: "
            f"RMS {fit['radial_rms_m']:.3f} m, max {fit['max_error_m']:.3f} m"
        )
    proj4 = (
        f"+proj=tmerc +lat_0=0 +lon_0={fit['lon_0']:.15g} "
        f"+k={fit['k']:.15g} +x_0={fit['x_0']:.15g} "
        f"+y_0={fit['y_0']:.15g} +ellps=WGS84 +units=m +no_defs"
    )
    to_local = Transformer.from_crs(CRS.from_epsg(4326), CRS.from_proj4(proj4), always_xy=True)
    terrain_grid = _terrain_grid(terrain_root, cell_size_m)
    return {
        "format": FORMAT_NAME,
        "id": "PersianGulf",
        "terrain_folder": terrain_root.name,
        "theatre_aliases": ["PersianGulf", "Persian Gulf"],
        "coordinate_system": "DCS local world metres: x=northing, z=easting",
        "bounds": terrain_grid["data_bounds"],
        "mission_generator_bounds": _theatre_bounds(terrain_root),
        "local_crs": {
            "geographic_datum": "WGS84",
            "proj4": proj4,
        },
        "control_fit": {
            "source": "beacons.lua",
            "source_sha256": _sha256(beacons),
            "points": len(points),
            "radial_rms_m": fit["radial_rms_m"],
            "max_error_m": fit["max_error_m"],
        },
        "coverage": _coverage(terrain_root),
        "airfields": _airfields(terrain_root, to_local),
        "terrain_grid": terrain_grid,
        "authority": {
            "position": "DCS Export ownship world coordinates",
            "terrain_context": "decoded installed clipmap and RN5 assets",
            "runways": "live DCS Airbase:getRunways catalogue; RN5 is never runway authority",
        },
    }


def parser() -> argparse.ArgumentParser:
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument("terrain_root", type=Path, nargs="?", default=DEFAULT_TERRAIN_ROOT)
    result.add_argument("output", type=Path, nargs="?", default=DEFAULT_OUTPUT)
    result.add_argument(
        "--terrain-cell-m",
        type=float,
        default=1024.0,
        help="coarse splat-class query cell size (default: 1024 m)",
    )
    return result


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    if args.terrain_root is None:
        raise SystemExit(
            "Supply terrain_root on the command line or set DCS_TERRAIN_ROOT in the environment"
        )
    terrain_root = args.terrain_root.expanduser().resolve()
    if args.terrain_cell_m < 256.0:
        raise SystemExit("--terrain-cell-m must be at least 256 m for the runtime package")
    document = build_map(terrain_root, cell_size_m=args.terrain_cell_m)
    output = args.output.expanduser().resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(document, indent=2) + "\n", encoding="utf-8")
    grid = document["terrain_grid"]
    print(
        f"Wrote {output}: {len(document['airfields'])} airfields, "
        f"{document['control_fit']['points']} coordinate controls, "
        f"{grid['columns']}x{grid['rows']} terrain cells"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
