from __future__ import annotations

import argparse
import json
import math
import statistics
from collections import defaultdict
from pathlib import Path
from zipfile import ZipFile

MPS_TO_FPM = 196.8503937007874


def quantile(values: list[float], fraction: float) -> float:
    ordered = sorted(values)
    position = (len(ordered) - 1) * fraction
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return ordered[lower]
    return ordered[lower] + (ordered[upper] - ordered[lower]) * (position - lower)


def analyze(
    archive_path: Path,
    *,
    excluded_markers: tuple[str, ...],
    center_x_m: float,
    center_z_m: float,
    radius_m: float,
    minimum_bank_deg: float,
    minimum_altitude_m: float,
    maximum_altitude_m: float,
) -> dict[str, object]:
    with ZipFile(archive_path) as archive:
        members = [name for name in archive.namelist() if name.lower().endswith(".acmi")]
        if len(members) != 1:
            raise ValueError("Tacview archive must contain exactly one ACMI member")
        lines = archive.read(members[0]).decode("utf-8-sig", "replace").splitlines()

    current_time_s = 0.0
    generation: defaultdict[str, int] = defaultdict(int)
    identities: dict[str, str] = {}
    transforms: dict[str, list[float | None]] = {}
    previous: dict[str, tuple[float, float]] = {}
    maximum_sink_by_trajectory: defaultdict[str, float] = defaultdict(float)
    sample_count_by_trajectory: defaultdict[str, int] = defaultdict(int)
    pilot_by_trajectory: dict[str, str] = {}
    sink_samples_fpm: list[float] = []

    for line in lines:
        if not line:
            continue
        if line.startswith("#"):
            current_time_s = float(line[1:])
            continue
        if line.startswith("-"):
            object_id = line[1:].strip()
            identities.pop(object_id, None)
            transforms.pop(object_id, None)
            previous.pop(object_id, None)
            generation[object_id] += 1
            continue
        if "," not in line:
            continue

        object_id, properties = line.split(",", 1)
        property_map: dict[str, str] = {}
        for item in properties.split(","):
            if "=" in item:
                name, value = item.split("=", 1)
                property_map[name] = value
        pilot = property_map.get("Pilot")
        if pilot is not None:
            identity = " | ".join(
                part
                for part in (
                    property_map.get("Name", ""),
                    pilot,
                    property_map.get("Group", ""),
                )
                if part
            )
            identities[object_id] = identity
        transform_text = property_map.get("T")
        if transform_text is None:
            continue

        fields = transform_text.split("|")
        transform = transforms.setdefault(object_id, [None] * max(9, len(fields)))
        if len(transform) < len(fields):
            transform.extend([None] * (len(fields) - len(transform)))
        for index, value in enumerate(fields):
            if value:
                transform[index] = float(value)

        identity = identities.get(object_id, "")
        normalized = identity.casefold()
        if "f-16" not in normalized or any(
            marker.casefold() in normalized for marker in excluded_markers
        ):
            continue
        if len(transform) < 8 or any(transform[index] is None for index in (2, 3, 6, 7)):
            continue
        altitude_m = float(transform[2])
        bank_deg = abs(float(transform[3]))
        world_x_m = float(transform[6])
        world_z_m = float(transform[7])
        if math.hypot(world_x_m - center_x_m, world_z_m - center_z_m) > radius_m:
            continue
        if not minimum_altitude_m <= altitude_m <= maximum_altitude_m:
            continue
        if bank_deg < minimum_bank_deg:
            continue

        trajectory = f"{generation[object_id]}:{object_id}"
        pilot_by_trajectory[trajectory] = identity
        prior = previous.get(object_id)
        previous[object_id] = (current_time_s, altitude_m)
        if prior is None:
            continue
        dt = current_time_s - prior[0]
        if not 0.05 <= dt <= 1.0:
            continue
        sink_fpm = max(0.0, -(altitude_m - prior[1]) / dt * MPS_TO_FPM)
        if sink_fpm > 10_000.0:
            continue
        sink_samples_fpm.append(sink_fpm)
        maximum_sink_by_trajectory[trajectory] = max(
            maximum_sink_by_trajectory[trajectory],
            sink_fpm,
        )
        sample_count_by_trajectory[trajectory] += 1

    qualified_trajectories = [
        trajectory
        for trajectory, samples in sample_count_by_trajectory.items()
        if samples >= 10 and maximum_sink_by_trajectory[trajectory] > 0.0
    ]
    maxima = [maximum_sink_by_trajectory[trajectory] for trajectory in qualified_trajectories]
    if not maxima:
        raise ValueError("no matching final-turn trajectory samples found")
    return {
        "policy": {
            "excluded_identity_markers": list(excluded_markers),
            "minimum_bank_deg": minimum_bank_deg,
            "altitude_m": [minimum_altitude_m, maximum_altitude_m],
            "center_m": [center_x_m, center_z_m],
            "radius_m": radius_m,
            "role": "diagnostic sink-envelope evidence; F16LT grading remains authoritative",
        },
        "trajectory_count": len(maxima),
        "sink_sample_fpm": {
            "count": len(sink_samples_fpm),
            "median": round(statistics.median(sink_samples_fpm)),
            "q75": round(quantile(sink_samples_fpm, 0.75)),
            "q90": round(quantile(sink_samples_fpm, 0.90)),
            "q95": round(quantile(sink_samples_fpm, 0.95)),
            "q99": round(quantile(sink_samples_fpm, 0.99)),
            "maximum": round(max(sink_samples_fpm)),
        },
        "maximum_sink_fpm": {
            "minimum": round(min(maxima)),
            "q25": round(quantile(maxima, 0.25)),
            "median": round(statistics.median(maxima)),
            "q75": round(quantile(maxima, 0.75)),
            "maximum": round(max(maxima)),
        },
        "trajectories": [
            {
                "trajectory": trajectory,
                "identity": pilot_by_trajectory[trajectory],
                "samples": sample_count_by_trajectory[trajectory],
                "maximum_sink_fpm": round(maximum_sink_by_trajectory[trajectory]),
            }
            for trajectory in sorted(
                qualified_trajectories,
                key=lambda item: maximum_sink_by_trajectory[item],
            )
        ],
    }


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Measure banked Al Dhafra sink rates in non-excluded Tacview trajectories."
    )
    parser.add_argument("archive", type=Path)
    parser.add_argument("--exclude", action="append", default=["WAZE"])
    parser.add_argument("--center-x", type=float, default=-182_500.0)
    parser.add_argument("--center-z", type=float, default=-205_000.0)
    parser.add_argument("--radius-m", type=float, default=15_000.0)
    parser.add_argument("--minimum-bank-deg", type=float, default=25.0)
    parser.add_argument("--minimum-altitude-m", type=float, default=100.0)
    parser.add_argument("--maximum-altitude-m", type=float, default=550.0)
    args = parser.parse_args()
    result = analyze(
        args.archive,
        excluded_markers=tuple(args.exclude),
        center_x_m=args.center_x,
        center_z_m=args.center_z,
        radius_m=args.radius_m,
        minimum_bank_deg=args.minimum_bank_deg,
        minimum_altitude_m=args.minimum_altitude_m,
        maximum_altitude_m=args.maximum_altitude_m,
    )
    print(json.dumps(result, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
