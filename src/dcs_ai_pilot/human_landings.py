"""Deterministic analysis of the supplied human F16LT landing records.

The embedded F16LT grader remains the source of truth for targets.  Human
records are used only to describe demonstrated timing and energy envelopes.
Sources carrying an excluded identity marker are removed before any statistic
is calculated; the bundled reference always excludes ``WAZE``.
"""

from __future__ import annotations

import hashlib
import json
import math
import re
import statistics
from contextlib import suppress
from dataclasses import dataclass
from importlib.resources import files
from pathlib import Path
from typing import Any
from zipfile import ZipFile

DEFAULT_EXCLUDED_MARKERS = ("WAZE",)
DEFAULT_QUALIFYING_SCORE = 80.0
BUNDLED_REFERENCE_NAME = "human_landing_reference.json"


_METRIC_PATTERNS = {
    "initial_altitude_ft": r"^  .. Altitude\s+([\d.]+) ft AGL",
    "initial_airspeed_kcas": r"^  REF Airspeed\s+([\d.]+) KCAS",
    "initial_lateral_nm": r"^  .. Lateral offset\s+([\d.]+) nm",
    "break_entry_kcas": r"^BREAK - ([\d.]+) KCAS",
    "break_peak_bank_deg": r"^  .. Peak bank\s+([\d.]+) deg",
    "break_peak_bank_speed_kcas": (
        r"^  .. Peak bank\s+[\d.]+ deg peak at ([\d.]+) KCAS"
    ),
    "downwind_rollout_altitude_ft": (
        r"^DOWNWIND ROLLOUT\n  .. Altitude held\s+([\d.]+) ft AGL"
    ),
    "downwind_rollout_speed_kcas": (
        r"^DOWNWIND ROLLOUT.*?^  .. Rollout speed\s+([\d.]+) KCAS"
    ),
    "downwind_altitude_ft": r"^DOWNWIND\n  .. Altitude\s+([\d.]+) ft AGL",
    "downwind_airspeed_kcas": (
        r"^DOWNWIND\n.*?^  .. Airspeed\s+([\d.]+) KCAS"
    ),
    "downwind_spacing_nm": (
        r"^DOWNWIND\n.*?^  .. Lateral spacing\s+([\d.]+) nm"
    ),
    "final_turn_start_deg_aft": (
        r"^FINAL TURN\n.*?^  .. Turn start.*?\n       ([\d.]+) deg aft"
    ),
    "final_turn_altitude_ft": (
        r"^FINAL TURN\n.*?^  .. Altitude\s+([\d.]+) ft AGL"
    ),
    "final_turn_bank_deg": r"^FINAL TURN\n.*?^  .. Bank\s+([\d.]+) deg",
    "final_turn_aoa_deg": r"^FINAL TURN\n.*?^  .. AoA\s+([\d.]+) deg",
    "final_rollout_distance_nm": (
        r"^FINAL ROLLOUT\n.*?^  REF Rollout distance\s+([\d.]+) nm"
    ),
    "final_rollout_altitude_ft": (
        r"^FINAL ROLLOUT\n.*?^  REF Rollout altitude\s+([\d.]+) ft AGL"
    ),
    "final_rollout_glidepath_deg": (
        r"^FINAL ROLLOUT\n.*?^  .. Glidepath at rollout\s+([\d.]+) deg"
    ),
    "final_rollout_lineup_deg": (
        r"^FINAL ROLLOUT\n.*?^  .. Lineup at rollout\s+([-\d.]+) deg"
    ),
    "final_rollout_reference_kcas": r"^       ref ([\d.]+) KCAS$",
    "touchdown_ft": (
        r"^TOUCHDOWN\n.*?^  .. Touchdown zone\s+([-\d.]+) ft past threshold"
    ),
    "touchdown_sink_fpm": r"^TOUCHDOWN\n.*?^  .. Sink rate\s+([\d.]+) fpm",
    "touchdown_speed_kcas": r"^TOUCHDOWN\n.*?^  REF Speed\s+([\d.]+) KCAS",
    "touchdown_centerline_ft": (
        r"^TOUCHDOWN\n.*?^  .. Centerline offset\s+([\d.]+) ft"
    ),
    "touchdown_drift_kt": (
        r"^TOUCHDOWN\n.*?^  .. Lateral drift\s+([-\d.]+) kt"
    ),
    "touchdown_aoa_deg": r"^TOUCHDOWN\n.*?^  .. AoA\s+([\d.]+) deg",
    "touchdown_bank_deg": (
        r"^TOUCHDOWN\n.*?^  .. Wings level\s+([-\d.]+) deg"
    ),
    "aerobrake_pitch_deg": (
        r"^ROLLOUT\n.*?^  .. Aerobrake pitch\s+([\d.]+) deg"
    ),
    "nose_down_kcas": (
        r"^ROLLOUT\n.*?^  .. Nose down speed.*?\n       ([\d.]+) KCAS"
    ),
    "landing_weight_lb": (
        r"^ROLLOUT\n.*?^  REF Landing weight\s+([\d.]+) lb"
    ),
    "final_time_s": r"^FINAL\n  Time on final\s+([\d.]+) s",
    "final_mean_glidepath_deg": (
        r"^FINAL\n.*?^  Mean glidepath\s+([\d.]+) deg"
    ),
    "final_mean_aoa_deg": r"^FINAL\n.*?^  Mean AoA\s+([\d.]+) deg",
}

_COMPILED_METRICS = {
    name: re.compile(pattern, re.MULTILINE | re.DOTALL)
    for name, pattern in _METRIC_PATTERNS.items()
}
_SCORE_PATTERN = re.compile(r"^FINAL SCORE\s+([\d.]+)\s*/\s*100", re.MULTILINE)
_OBJECT_LINE_PATTERN = re.compile(r"^([0-9a-fA-F]+),(.*)$")


@dataclass(frozen=True, slots=True)
class LandingPassReport:
    """One F16LT text debrief reduced to numeric runway-relative metrics."""

    member_name: str
    pilot: str
    aircraft_identity: str
    airfield: str
    runway: str
    profile: str
    score: float
    metrics: dict[str, float]

    @property
    def source_identity(self) -> str:
        return " | ".join(
            (self.member_name, self.pilot, self.aircraft_identity, self.airfield)
        )


@dataclass(frozen=True, slots=True)
class MetricDistribution:
    count: int
    minimum: float
    q25: float
    median: float
    q75: float
    maximum: float

    @classmethod
    def from_mapping(cls, raw: Any) -> MetricDistribution:
        if not isinstance(raw, dict):
            raise ValueError("metric distribution must be an object")
        values = {
            name: raw.get(name)
            for name in ("count", "minimum", "q25", "median", "q75", "maximum")
        }
        if isinstance(values["count"], bool) or not isinstance(values["count"], int):
            raise ValueError("metric distribution count must be an integer")
        numeric = [values[name] for name in ("minimum", "q25", "median", "q75", "maximum")]
        if not all(
            isinstance(value, (int, float))
            and not isinstance(value, bool)
            and math.isfinite(float(value))
            for value in numeric
        ):
            raise ValueError("metric distribution values must be finite numbers")
        ordered = [float(value) for value in numeric]
        if ordered != sorted(ordered):
            raise ValueError("metric distribution quantiles must be ordered")
        return cls(
            count=values["count"],
            minimum=ordered[0],
            q25=ordered[1],
            median=ordered[2],
            q75=ordered[3],
            maximum=ordered[4],
        )


@dataclass(frozen=True, slots=True)
class HumanLandingReference:
    """Validated aggregate reference shipped with the deterministic pilot."""

    excluded_markers: tuple[str, ...]
    qualifying_score: float
    total_reports: int
    excluded_reports: int
    eligible_reports: int
    qualified_reports: int
    metrics: dict[str, MetricDistribution]
    pass_archive_sha256: str
    tacview_archive_sha256: str

    @classmethod
    def from_mapping(cls, raw: Any) -> HumanLandingReference:
        if not isinstance(raw, dict) or raw.get("schema_version") != 1:
            raise ValueError("unsupported human landing reference schema")
        policy = raw.get("policy")
        reports = raw.get("pass_reports")
        source = raw.get("source")
        metric_map = raw.get("metrics")
        if not all(isinstance(item, dict) for item in (policy, reports, source, metric_map)):
            raise ValueError("human landing reference is incomplete")
        markers = policy.get("excluded_identity_markers")
        if not isinstance(markers, list) or not all(
            isinstance(item, str) and item.strip() for item in markers
        ):
            raise ValueError("excluded identity markers must be non-empty strings")
        normalized_markers = tuple(item.strip().upper() for item in markers)
        if "WAZE" not in normalized_markers:
            raise ValueError("the bundled human reference must exclude WAZE")
        score = policy.get("qualifying_score_minimum")
        if not isinstance(score, (int, float)) or isinstance(score, bool):
            raise ValueError("qualifying score must be numeric")
        counts = {
            key: reports.get(key)
            for key in (
                "total",
                "excluded_by_identity",
                "eligible",
                "qualified_for_reference",
            )
        }
        if not all(isinstance(value, int) and value >= 0 for value in counts.values()):
            raise ValueError("report counts must be non-negative integers")
        hashes = (
            source.get("pass_archive_sha256"),
            source.get("tacview_archive_sha256"),
        )
        if not all(
            isinstance(value, str)
            and len(value) == 64
            and all(char in "0123456789abcdef" for char in value.lower())
            for value in hashes
        ):
            raise ValueError("source archives must have SHA-256 digests")
        return cls(
            excluded_markers=normalized_markers,
            qualifying_score=float(score),
            total_reports=counts["total"],
            excluded_reports=counts["excluded_by_identity"],
            eligible_reports=counts["eligible"],
            qualified_reports=counts["qualified_for_reference"],
            metrics={
                name: MetricDistribution.from_mapping(value)
                for name, value in metric_map.items()
            },
            pass_archive_sha256=hashes[0].lower(),
            tacview_archive_sha256=hashes[1].lower(),
        )

    def metric(self, name: str) -> MetricDistribution:
        try:
            return self.metrics[name]
        except KeyError as exc:
            raise KeyError(f"human landing reference has no metric {name!r}") from exc

    def controller_context(self) -> dict[str, Any]:
        """Return the small aggregate subset useful to the landing executor."""

        wanted = (
            "downwind_spacing_nm",
            "final_turn_start_deg_aft",
            "final_rollout_distance_nm",
            "final_rollout_reference_kcas",
            "touchdown_speed_kcas",
            "touchdown_aoa_deg",
            "landing_weight_lb",
        )
        return {
            "role": "secondary bounded calibration; F16LT overlay targets remain authoritative",
            "qualified_non_excluded_passes": self.qualified_reports,
            "qualifying_score_minimum": self.qualifying_score,
            "excluded_identity_markers": list(self.excluded_markers),
            "metrics": {
                name: {
                    "count": metric.count,
                    "q25": metric.q25,
                    "median": metric.median,
                    "q75": metric.q75,
                }
                for name in wanted
                if (metric := self.metrics.get(name)) is not None
            },
        }


def parse_pass_report(member_name: str, text: str) -> LandingPassReport:
    """Parse one plain-text F16LT debrief."""

    lines = text.splitlines()
    if not lines or "F-16 LANDING TRAINER" not in lines[0]:
        raise ValueError(f"{member_name}: not an F16LT landing debrief")
    header = next((line for line in lines[1:6] if " | " in line), "")
    parts = [part.strip() for part in header.split(" | ")]
    if len(parts) < 3:
        raise ValueError(f"{member_name}: malformed identity header")
    pilot = parts[0]
    location = parts[-2]
    aircraft_identity = " | ".join(parts[1:-2])
    profile_match = re.search(r"\bprofile\s+([A-Z_]+)", header)
    runway_match = re.fullmatch(r"(.+?)\s+RWY\s+(\S+)", location)
    score_match = _SCORE_PATTERN.search(text)
    if runway_match is None or profile_match is None or score_match is None:
        raise ValueError(f"{member_name}: incomplete runway, profile, or score")
    metrics: dict[str, float] = {}
    for name, pattern in _COMPILED_METRICS.items():
        match = pattern.search(text)
        if match is not None:
            metrics[name] = float(match.group(1))
    return LandingPassReport(
        member_name=member_name,
        pilot=pilot,
        aircraft_identity=aircraft_identity,
        airfield=runway_match.group(1),
        runway=runway_match.group(2),
        profile=profile_match.group(1),
        score=float(score_match.group(1)),
        metrics=metrics,
    )


def source_is_excluded(identity: str, markers: tuple[str, ...]) -> bool:
    normalized = identity.casefold()
    return any(marker.casefold() in normalized for marker in markers)


def _quantile(values: list[float], fraction: float) -> float:
    ordered = sorted(values)
    position = (len(ordered) - 1) * fraction
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return ordered[lower]
    return ordered[lower] + (ordered[upper] - ordered[lower]) * (position - lower)


def _distribution(values: list[float]) -> dict[str, int | float]:
    return {
        "count": len(values),
        "minimum": round(min(values), 3),
        "q25": round(_quantile(values, 0.25), 3),
        "median": round(statistics.median(values), 3),
        "q75": round(_quantile(values, 0.75), 3),
        "maximum": round(max(values), 3),
    }


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def analyze_pass_archive(
    path: Path,
    *,
    excluded_markers: tuple[str, ...] = DEFAULT_EXCLUDED_MARKERS,
    qualifying_score: float = DEFAULT_QUALIFYING_SCORE,
) -> dict[str, Any]:
    """Analyze qualified reports after applying source exclusions first."""

    reports: list[LandingPassReport] = []
    excluded_count = 0
    total = 0
    with ZipFile(path) as archive:
        for member_name in archive.namelist():
            if not member_name.lower().endswith(".txt"):
                continue
            total += 1
            text = archive.read(member_name).decode("utf-8-sig", "replace")
            report = parse_pass_report(member_name, text)
            if source_is_excluded(report.source_identity, excluded_markers):
                excluded_count += 1
                continue
            reports.append(report)

    qualified = [report for report in reports if report.score >= qualifying_score]
    metrics: dict[str, dict[str, int | float]] = {}
    for name in _METRIC_PATTERNS:
        values = [report.metrics[name] for report in qualified if name in report.metrics]
        if values:
            metrics[name] = _distribution(values)
    return {
        "counts": {
            "total": total,
            "excluded_by_identity": excluded_count,
            "eligible": len(reports),
            "zero_score_or_safety_kill": sum(report.score <= 0 for report in reports),
            "below_qualifying_score": sum(
                0 < report.score < qualifying_score for report in reports
            ),
            "qualified_for_reference": len(qualified),
        },
        "included_pilot_count": len({report.pilot for report in reports}),
        "metrics": metrics,
    }


def audit_tacview_archive(
    path: Path,
    *,
    excluded_markers: tuple[str, ...] = DEFAULT_EXCLUDED_MARKERS,
) -> dict[str, int]:
    """Audit F-16 trajectory identities and sample counts without learning targets."""

    objects: dict[str, dict[str, Any]] = {}
    current_time = 0.0
    with ZipFile(path) as archive:
        members = [name for name in archive.namelist() if name.lower().endswith(".acmi")]
        if len(members) != 1:
            raise ValueError("Tacview archive must contain exactly one ACMI member")
        with archive.open(members[0]) as binary:
            for raw_line in binary:
                line = raw_line.decode("utf-8", "replace").rstrip("\r\n")
                if line.startswith("#"):
                    with suppress(ValueError):
                        current_time = float(line[1:])
                    continue
                match = _OBJECT_LINE_PATTERN.match(line)
                if match is None:
                    continue
                object_id, properties = match.groups()
                item = objects.setdefault(
                    object_id.lower(),
                    {"samples": 0, "start": None, "end": None},
                )
                for field in ("Pilot", "Name", "Type"):
                    field_match = re.search(rf"(?:^|,){field}=([^,]*)", properties)
                    if field_match is not None:
                        item[field.lower()] = field_match.group(1)
                if re.search(r"(?:^|,)T=", properties):
                    item["samples"] += 1
                    if item["start"] is None:
                        item["start"] = current_time
                    item["end"] = current_time

    f16_objects = [item for item in objects.values() if item.get("name") == "F-16C_50"]
    excluded = [
        item
        for item in f16_objects
        if source_is_excluded(str(item.get("pilot", "")), excluded_markers)
    ]
    included = [
        item
        for item in f16_objects
        if not source_is_excluded(str(item.get("pilot", "")), excluded_markers)
    ]
    return {
        "total_f16_trajectory_objects": len(f16_objects),
        "included_trajectory_objects": len(included),
        "excluded_trajectory_objects": len(excluded),
        "included_transform_samples": sum(item["samples"] for item in included),
        "excluded_transform_samples": sum(item["samples"] for item in excluded),
        "included_pilot_count": len({item.get("pilot", "") for item in included}),
    }


def build_human_reference(
    pass_archive: Path,
    tacview_archive: Path,
    *,
    excluded_markers: tuple[str, ...] = DEFAULT_EXCLUDED_MARKERS,
    qualifying_score: float = DEFAULT_QUALIFYING_SCORE,
) -> dict[str, Any]:
    """Build the canonical, reproducible aggregate reference document."""

    pass_analysis = analyze_pass_archive(
        pass_archive,
        excluded_markers=excluded_markers,
        qualifying_score=qualifying_score,
    )
    tacview_analysis = audit_tacview_archive(
        tacview_archive,
        excluded_markers=excluded_markers,
    )
    return {
        "schema_version": 1,
        "source": {
            "pass_archive": pass_archive.name,
            "pass_archive_sha256": _sha256(pass_archive),
            "tacview_archive": tacview_archive.name,
            "tacview_archive_sha256": _sha256(tacview_archive),
        },
        "policy": {
            "authority": "F16LT v0.3.0 embedded grader and grading overlay",
            "human_data_role": "secondary bounded calibration only",
            "excluded_identity_markers": [marker.upper() for marker in excluded_markers],
            "qualifying_score_minimum": qualifying_score,
            "selection_order": (
                "exclude source identity before statistics; then require final score"
            ),
        },
        "pass_reports": pass_analysis["counts"],
        "tacview_audit": tacview_analysis,
        "metrics": pass_analysis["metrics"],
    }


def load_bundled_reference() -> HumanLandingReference:
    resource = files("dcs_ai_pilot").joinpath(BUNDLED_REFERENCE_NAME)
    return HumanLandingReference.from_mapping(json.loads(resource.read_text(encoding="utf-8")))


DEFAULT_HUMAN_LANDING_REFERENCE = load_bundled_reference()
