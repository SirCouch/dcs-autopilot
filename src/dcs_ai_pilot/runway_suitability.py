"""Runway suitability for the F-16 overhead recovery.

A runway is judged by what this controller would do on it, not by a published
performance chart.
- Touchdown: no later than the end of the grader's touchdown zone, at on-speed
  AoA for the weight, at true airspeed for the field elevation.
- Stopping: the rollout's own braking model.
- Pattern: overhead pattern altitude must clear the terrain the hook sampled
  on each side.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .airframe import KG_TO_LB, braking_deceleration_mps2, isa_density_ratio
from .f16lt import (
    LANDING_WEIGHT_MAXIMUM_LB,
    LANDING_WEIGHT_MINIMUM_LB,
    PATTERN_ALTITUDE_AGL_FT,
    TOUCHDOWN_TARGET_AOA_DEG,
    TOUCHDOWN_ZONE_END_FT,
    angle_diff,
    on_speed_cas_kts,
)
from .landing import (
    ROLLOUT_BRAKE_RESERVE_M,
    ROLLOUT_BRAKE_RESPONSE_S,
)
from .mission import FEET_TO_METERS, RunwayCatalogEntry
from .models import MPS_TO_KNOTS, clamp

GRAVITY_MPS2 = 9.80665
# Weight is unknown until the pattern's AoA estimate settles. This is a heavy
# but ordinary F-16C landing weight, so an unknown weight errs long.
ASSUMED_LANDING_WEIGHT_LB = 30_000.0
# Conventional performance factoring: half the headwind, 150 % of a tailwind.
HEADWIND_CREDIT = 0.5
TAILWIND_PENALTY = 1.5
MINIMUM_BRAKING_MPS2 = 1.0
PATTERN_TERRAIN_CLEARANCE_FT = 1_000.0
ARRIVAL_TERRAIN_CLEARANCE_FT = 500.0
DEPARTURE_TERRAIN_CLEARANCE_FT = 1_000.0
GUST_INCREMENT_FRACTION = 0.5
MAX_GUST_INCREMENT_KTS = 10.0
# Below this clearance difference neither side is preferred for terrain.
TERRAIN_PREFERENCE_FT = 300.0
PARALLEL_RUNWAY_MAX_ANGLE_DEG = 10.0
PARALLEL_RUNWAY_MIN_OFFSET_M = 100.0


def non_isa_density_scale(
    ownship_altitude_m: float | None,
    ownship_density_ratio: float | None,
) -> float:
    """Estimate the local non-ISA density ratio multiplier (actual / ISA).

    In a hot or low-pressure atmosphere, sigma_actual(h) / sigma_isa(h) stays
    nearly constant across altitude, so measurements at cruise altitude can
    safely scale any runway's ISA field density ratio.
    """
    if (
        ownship_altitude_m is None
        or ownship_density_ratio is None
        or not math.isfinite(ownship_altitude_m)
        or not (0.2 < ownship_density_ratio < 1.5)
    ):
        return 1.0
    isa_own = isa_density_ratio(ownship_altitude_m)
    return clamp(ownship_density_ratio / isa_own, 0.75, 1.15)


@dataclass(frozen=True, slots=True)
class LandingDistance:
    required_m: float
    available_m: float
    weight_lb: float
    weight_assumed: bool
    touchdown_ground_speed_kts: float

    @property
    def suitable(self) -> bool:
        return self.required_m <= self.available_m

    def summary(self) -> dict[str, object]:
        return {
            "required_m": round(self.required_m),
            "available_m": round(self.available_m),
            "margin_m": round(self.available_m - self.required_m),
            "weight_lb": round(self.weight_lb),
            "weight_assumed": self.weight_assumed,
            "touchdown_ground_speed_kts": round(self.touchdown_ground_speed_kts, 1),
        }


def landing_distance(
    entry: RunwayCatalogEntry,
    weight_lb: float | None = None,
    *,
    density_ratio: float | None = None,
    atmosphere_scale: float = 1.0,
    gust_kts: float = 0.0,
) -> LandingDistance:
    """Distance from the threshold this controller needs to stop."""

    runway = entry.runway
    weight = clamp(
        ASSUMED_LANDING_WEIGHT_LB if weight_lb is None else weight_lb,
        LANDING_WEIGHT_MINIMUM_LB,
        LANDING_WEIGHT_MAXIMUM_LB,
    )
    cas_kts = on_speed_cas_kts(weight, TOUCHDOWN_TARGET_AOA_DEG)
    if cas_kts is None:
        raise ValueError(f"cannot compute on-speed CAS for weight {weight:.1f} lb")
    gust_add_kts = clamp(
        max(0.0, gust_kts) * GUST_INCREMENT_FRACTION,
        0.0,
        MAX_GUST_INCREMENT_KTS,
    )
    if density_ratio is not None and math.isfinite(density_ratio) and 0.2 < density_ratio < 1.5:
        effective_sigma = clamp(density_ratio, 0.30, 1.30)
    else:
        scale = clamp(atmosphere_scale, 0.75, 1.15) if math.isfinite(atmosphere_scale) else 1.0
        effective_sigma = clamp(isa_density_ratio(runway.threshold_y_m) * scale, 0.30, 1.30)
    tas_mps = (cas_kts + gust_add_kts) / MPS_TO_KNOTS / math.sqrt(effective_sigma)
    wind = entry.wind_components_kts()
    headwind_kts = 0.0 if wind is None else wind[0]
    factored_kts = headwind_kts * (HEADWIND_CREDIT if headwind_kts > 0 else TAILWIND_PENALTY)
    ground_mps = max(1.0, tas_mps - factored_kts / MPS_TO_KNOTS)
    # Brake torque limits a heavier jet; uphill shortens the stop and
    # downhill lengthens it.
    braking = max(
        MINIMUM_BRAKING_MPS2,
        braking_deceleration_mps2(weight / KG_TO_LB)
        + GRAVITY_MPS2 * runway.slope_percent / 100.0,
    )
    required = (
        TOUCHDOWN_ZONE_END_FT * FEET_TO_METERS
        + ground_mps * ground_mps / (2.0 * braking)
        + ground_mps * ROLLOUT_BRAKE_RESPONSE_S
        + ROLLOUT_BRAKE_RESERVE_M
    )
    return LandingDistance(
        required_m=required,
        available_m=runway.length_m,
        weight_lb=weight,
        weight_assumed=weight_lb is None,
        touchdown_ground_speed_kts=ground_mps * MPS_TO_KNOTS,
    )


def pattern_clearance_ft(entry: RunwayCatalogEntry) -> dict[str, float | None]:
    """Pattern altitude above the highest sampled terrain on each side."""

    pattern_m = entry.runway.threshold_y_m + PATTERN_ALTITUDE_AGL_FT * FEET_TO_METERS
    return {
        side: None if terrain is None else (pattern_m - terrain) / FEET_TO_METERS
        for side, terrain in (("left", entry.terrain_left_m), ("right", entry.terrain_right_m))
    }


def arrival_clearance_ft(entry: RunwayCatalogEntry) -> float | None:
    """Pattern/initial altitude above the highest sampled arrival-corridor terrain."""

    if entry.terrain_arrival_m is None:
        return None
    pattern_m = entry.runway.threshold_y_m + PATTERN_ALTITUDE_AGL_FT * FEET_TO_METERS
    return (pattern_m - entry.terrain_arrival_m) / FEET_TO_METERS


def departure_clearance_ft(entry: RunwayCatalogEntry) -> float | None:
    """Pattern altitude above the highest sampled departure/go-around terrain."""

    if entry.terrain_departure_m is None:
        return None
    pattern_m = entry.runway.threshold_y_m + PATTERN_ALTITUDE_AGL_FT * FEET_TO_METERS
    return (pattern_m - entry.terrain_departure_m) / FEET_TO_METERS


def _side_clear(clearance: float | None) -> bool:
    # Unknown terrain (older hook, or no terrain API) does not block a side.
    return clearance is None or clearance >= PATTERN_TERRAIN_CLEARANCE_FT


def runway_rejection(
    entry: RunwayCatalogEntry,
    *,
    weight_lb: float | None = None,
    max_crosswind_kts: float,
    max_tailwind_kts: float,
    density_ratio: float | None = None,
    atmosphere_scale: float = 1.0,
    gust_kts: float = 0.0,
) -> str | None:
    """Why this landing direction cannot be flown, or None when it can."""

    wind = entry.wind_components_kts()
    if wind is not None:
        headwind, crosswind = wind
        if abs(crosswind) > max_crosswind_kts:
            return f"crosswind {abs(crosswind):.0f} kt exceeds {max_crosswind_kts:.0f} kt"
        if -headwind > max_tailwind_kts:
            return f"tailwind {-headwind:.0f} kt exceeds {max_tailwind_kts:.0f} kt"
    distance = landing_distance(
        entry,
        weight_lb,
        density_ratio=density_ratio,
        atmosphere_scale=atmosphere_scale,
        gust_kts=gust_kts,
    )
    if not distance.suitable:
        assumed = " (assumed weight)" if distance.weight_assumed else ""
        return (
            f"needs {distance.required_m:.0f} m to stop at {distance.weight_lb:.0f} lb"
            f"{assumed}, has {distance.available_m:.0f} m"
        )
    clearance = pattern_clearance_ft(entry)
    if not any(_side_clear(value) for value in clearance.values()):
        return (
            f"terrain within {PATTERN_TERRAIN_CLEARANCE_FT:.0f} ft of pattern altitude on both "
            f"sides (clearance {clearance['left']:.0f} / {clearance['right']:.0f} ft)"
        )
    arrival_clearance = arrival_clearance_ft(entry)
    if arrival_clearance is not None and arrival_clearance < ARRIVAL_TERRAIN_CLEARANCE_FT:
        return (
            f"arrival corridor terrain within {ARRIVAL_TERRAIN_CLEARANCE_FT:.0f} ft of "
            f"initial/pattern altitude (clearance {arrival_clearance:.0f} ft)"
        )
    return None


def parallel_runway_side(
    entry: RunwayCatalogEntry, catalog: tuple[RunwayCatalogEntry, ...]
) -> str | None:
    """Side of this runway on which a parallel runway at the same airbase lies."""

    runway = entry.runway
    heading = math.radians(runway.heading_deg)
    right_north, right_east = -math.sin(heading), math.cos(heading)
    offsets = []
    for other in catalog:
        if (
            other.runway.airbase.casefold() != runway.airbase.casefold()
            or abs(angle_diff(other.runway.heading_deg, runway.heading_deg))
            > PARALLEL_RUNWAY_MAX_ANGLE_DEG
        ):
            continue
        lateral = (
            (other.runway.threshold_x_m - runway.threshold_x_m) * right_north
            + (other.runway.threshold_z_m - runway.threshold_z_m) * right_east
        )
        if abs(lateral) >= PARALLEL_RUNWAY_MIN_OFFSET_M:
            offsets.append(lateral)
    if not offsets or (min(offsets) < 0 < max(offsets)):
        # None, or parallels on both sides: no clear outer side.
        return None
    return "right" if offsets[0] > 0 else "left"


def choose_traffic_side(
    entry: RunwayCatalogEntry,
    catalog: tuple[RunwayCatalogEntry, ...] = (),
    requested: str = "auto",
) -> tuple[str, str]:
    """Pick left or right traffic for this landing direction, with the reason."""

    if requested not in {"auto", "left", "right"}:
        raise ValueError("traffic_side must be 'auto', 'left' or 'right'")
    clearance = pattern_clearance_ft(entry)
    clear = {side: _side_clear(value) for side, value in clearance.items()}

    def described(side: str) -> str:
        value = clearance[side]
        return "terrain unknown" if value is None else f"{value:.0f} ft terrain clearance"

    if requested != "auto":
        if not clear[requested]:
            raise ValueError(
                f"{requested} traffic at {entry.runway.name} has only {described(requested)}; "
                f"{PATTERN_TERRAIN_CLEARANCE_FT:.0f} ft is required"
            )
        return requested, f"requested {requested} traffic, {described(requested)}"
    open_sides = [side for side in ("left", "right") if clear[side]]
    if not open_sides:
        raise ValueError(
            f"terrain within {PATTERN_TERRAIN_CLEARANCE_FT:.0f} ft of pattern altitude on both "
            f"sides of {entry.runway.name}"
        )
    if len(open_sides) == 1:
        side = open_sides[0]
        return side, f"only side clear of terrain, {described(side)}"
    parallel = parallel_runway_side(entry, catalog)
    if parallel is not None:
        side = "left" if parallel == "right" else "right"
        return side, f"away from the parallel runway, {described(side)}"
    left, right = clearance["left"], clearance["right"]
    if left is not None and right is not None and abs(left - right) >= TERRAIN_PREFERENCE_FT:
        side = "left" if left > right else "right"
        return side, f"side with more terrain clearance, {described(side)}"
    return "left", f"standard left traffic, {described('left')}"
