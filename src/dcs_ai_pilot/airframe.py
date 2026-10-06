"""F-16C load, air and wind state from onboard sensors and DCS game files.

Sources (DCS 2.9.30, read 2026-10-05):
- ``CoreMods/aircraft/F-16C/F-16C.lua``: empty mass 9,026 kg, internal fuel
  3,249 kg, maximum mass 19,187 kg.
- ``Mods/aircraft/F-16C/FM/config.lua``: main-wheel brake moment 8,500 N·m on a
  0.352 m radius per wheel, glide friction 0.55, anti-skid.
- ``CoreMods/aircraft/AircraftWeaponPack``: store masses below. The F-16's own
  fuel tanks are encrypted; their empty masses are estimates (the F-4E's
  370-gal tank is 139.7 kg empty). Fuel inside any tank is measured.

Weight from fuel and stores replaces the AoA/CAS estimate when the export
provides fuel; the aerodynamic estimate remains as a cross-check.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

from .f16lt import (
    LANDING_WEIGHT_CAS_PER_AOA_DEG_KTS,
    LANDING_WEIGHT_REFERENCE_CAS_AT_11_AOA_KTS,
    LANDING_WEIGHT_REFERENCE_LB,
    on_speed_cas_kts,
)
from .models import FUEL_CAPACITY_KG, StoreItem, Telemetry, Vec3

KG_TO_LB = 2.2046226218
F16_EMPTY_MASS_KG = 9_026.0
F16_INTERNAL_FUEL_KG = FUEL_CAPACITY_KG["F-16C_50"]
F16_MAX_MASS_KG = 19_187.0

# Braking is brake-torque limited (2 x 8,500 N·m / 0.352 m = 48 kN at the
# tyres), so deceleration falls with mass. The live 2026-10-04 Al Dhafra stop
# measured 3.34 m/s^2 (brakes plus drag) at about 12,000 kg, i.e. 40 kN
# effective. The model keeps 34 kN: exactly the former fixed 2.5 m/s^2 at the
# 30,000-lb default weight, more for a light jet and less for a heavy one.
DEFAULT_LANDING_MASS_KG = 30_000.0 / KG_TO_LB
BRAKING_FORCE_N = 2.5 * DEFAULT_LANDING_MASS_KG
FRICTION_LIMIT_MPS2 = 0.55 * 9.80665 * 0.85

# Gear-down lift. F16LT's 1-g CAS at an AoA, (145 - 5 (AoA - 11)) kt at
# 20,000 lb scaled by sqrt(weight), read 4-5% slow live (2026-10-06, 30,600
# lb measured, 7-15 degrees AoA): either the lift or the counted mass (pilot,
# gun, pylons) differs. The estimator learns the ratio in flight from load
# factor, weight, CAS and AoA, so the two errors cancel either way.
LIFT_RATIO_TIME_CONSTANT_S = 5.0
LIFT_SAMPLE_AOA_DEG = (7.0, 15.0)
LIFT_SAMPLE_LOAD_FACTOR = (0.8, 2.0)
LIFT_SAMPLE_MIN_IAS_KTS = 120.0
LIFT_SAMPLE_MIN_AGL_M = 15.0
LIFT_RATIO_LIMITS = (0.85, 1.20)
# IAS/true-airspeed density is trusted at low AoA only: live 2026-10-06 it
# read 0.955 on the downwind (AoA 6-10) but climbed to 1.20 on final as AoA
# rose to 15 degrees near the ground, where 30 C air cannot exceed 0.96.
DENSITY_SAMPLE_MAX_AOA_DEG = 10.0

UNKNOWN_STORE_MASS_KG = 250.0
# Ordered: the first matching fragment wins.
STORE_MASSES_KG: tuple[tuple[str, float], ...] = (
    ("370", 140.0),  # empty 370-gal wing tank (fuel is measured separately)
    ("300", 120.0),  # empty 300-gal centerline tank (estimate)
    ("AIM-9X", 84.5),
    ("AIM-9P", 77.8),
    ("AIM-9", 85.7),
    ("CATM-9", 85.7),
    ("AIM-120C", 161.5),
    ("AIM-120", 157.9),
    ("ASQ-T50", 62.6),
    ("ALQ-184", 286.0),
    ("ALQ-131", 305.0),
    ("AAQ-28", 208.0),
    ("LITENING", 208.0),
    ("AAQ-33", 194.1),
    ("SNIPER", 194.1),
    ("ASQ-213", 57.2),
    ("HTS", 57.2),
    ("AGM-65", 301.0),
    ("GBU-31", 934.0),
    ("GBU-38", 241.0),
    ("LAU-117", 59.0),
    ("LAU-88", 211.0),
)


def store_mass_kg(name: str) -> tuple[float, bool]:
    """Mass of one store and whether it was recognised."""
    upper = name.upper()
    if "TANK" in upper or "FUEL" in upper:
        for fragment, mass in STORE_MASSES_KG[:2]:
            if fragment in upper:
                return mass, True
        return 130.0, False
    for fragment, mass in STORE_MASSES_KG[2:]:
        if fragment in upper:
            return mass, True
    return UNKNOWN_STORE_MASS_KG, False


def isa_density_ratio(elevation_m: float) -> float:
    """International Standard Atmosphere density ratio below 11 km."""

    return max(0.05, 1.0 - 2.25577e-5 * elevation_m) ** 4.2559


def braking_deceleration_mps2(mass_kg: float | None) -> float:
    """Wheel-braking deceleration the rollout can count on at this mass."""
    mass = DEFAULT_LANDING_MASS_KG if mass_kg is None or mass_kg <= 0 else mass_kg
    return min(BRAKING_FORCE_N / mass, FRICTION_LIMIT_MPS2)


@dataclass(frozen=True, slots=True)
class WindSample:
    north_mps: float
    east_mps: float
    gust_mps: float

    def components_mps(self, runway_heading_deg: float) -> tuple[float, float]:
        """(headwind, crosswind from the right) for a runway heading."""
        heading = math.radians(runway_heading_deg)
        along = self.north_mps * math.cos(heading) + self.east_mps * math.sin(heading)
        right = -self.north_mps * math.sin(heading) + self.east_mps * math.cos(heading)
        return -along, -right


class AirframeEstimator:
    """Track mass, air density and wind from each telemetry sample."""

    WIND_TIME_CONSTANT_S = 3.0
    GUST_WINDOW_S = 10.0
    DENSITY_TIME_CONSTANT_S = 2.0

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self._stores: tuple[StoreItem, ...] | None = None
        self._fuel_kg: float | None = None
        self._wind: Vec3 | None = None
        self._density_ratio: float | None = None
        self._lift_ratio: float | None = None
        self._last_time: float | None = None
        self._wind_history: deque[tuple[float, float, float]] = deque()

    def update(self, telemetry: Telemetry) -> None:
        now = telemetry.model_time
        previous = self._last_time
        dt = 0.0 if previous is None or now < previous else min(now - previous, 1.0)
        if previous is not None and now < previous:
            self.reset()
        self._last_time = now
        if telemetry.stores is not None:
            self._stores = telemetry.stores
        if telemetry.fuel_kg is not None:
            self._fuel_kg = telemetry.fuel_kg
        wind = telemetry.wind_mps
        if wind is not None:
            if self._wind is None or dt <= 0.0:
                self._wind = wind if self._wind is None else self._wind
            else:
                alpha = dt / (self.WIND_TIME_CONSTANT_S + dt)
                self._wind = Vec3(
                    self._wind.x + alpha * (wind.x - self._wind.x),
                    self._wind.y + alpha * (wind.y - self._wind.y),
                    self._wind.z + alpha * (wind.z - self._wind.z),
                )
            self._wind_history.append((now, wind.x, wind.z))
            while self._wind_history and self._wind_history[0][0] < now - self.GUST_WINDOW_S:
                self._wind_history.popleft()
        self._update_lift_ratio(telemetry, dt)
        sigma = telemetry.density_ratio
        if (
            telemetry.aoa_rad is not None
            and math.degrees(telemetry.aoa_rad) > DENSITY_SAMPLE_MAX_AOA_DEG
        ):
            sigma = None
        if sigma is not None and 0.2 < sigma < 1.5:
            if self._density_ratio is None or dt <= 0.0:
                self._density_ratio = sigma if self._density_ratio is None else self._density_ratio
            else:
                alpha = dt / (self.DENSITY_TIME_CONSTANT_S + dt)
                self._density_ratio += alpha * (sigma - self._density_ratio)

    def _update_lift_ratio(self, telemetry: Telemetry, dt: float) -> None:
        weight = self.weight_lb
        accel = telemetry.acceleration_g
        if (
            weight is None or accel is None or telemetry.aoa_rad is None
            or telemetry.ias_kts is None or telemetry.gear_down is not True
            or telemetry.agl_m is None or telemetry.agl_m < LIFT_SAMPLE_MIN_AGL_M
            or telemetry.ias_kts < LIFT_SAMPLE_MIN_IAS_KTS
        ):
            return
        aoa = math.degrees(telemetry.aoa_rad)
        load = accel.y
        if not (
            LIFT_SAMPLE_AOA_DEG[0] <= aoa <= LIFT_SAMPLE_AOA_DEG[1]
            and LIFT_SAMPLE_LOAD_FACTOR[0] <= load <= LIFT_SAMPLE_LOAD_FACTOR[1]
        ):
            return
        model = LANDING_WEIGHT_REFERENCE_CAS_AT_11_AOA_KTS - (
            LANDING_WEIGHT_CAS_PER_AOA_DEG_KTS * (aoa - 11.0)
        )
        measured = telemetry.ias_kts * math.sqrt(LANDING_WEIGHT_REFERENCE_LB / (weight * load))
        sample = min(max(measured / model, LIFT_RATIO_LIMITS[0]), LIFT_RATIO_LIMITS[1])
        if self._lift_ratio is None:
            self._lift_ratio = sample
        elif dt > 0.0:
            self._lift_ratio += dt / (LIFT_RATIO_TIME_CONSTANT_S + dt) * (
                sample - self._lift_ratio
            )

    @property
    def lift_ratio(self) -> float | None:
        """Measured 1-g CAS over F16LT's at the same AoA (gear down)."""
        return self._lift_ratio

    def one_g_cas_kts(self, weight_lb: float | None, aoa_deg: float) -> float | None:
        """CAS that holds 1 g at this AoA, scaled by the measured lift."""
        base = on_speed_cas_kts(weight_lb, aoa_deg)
        return None if base is None else base * (self._lift_ratio or 1.0)

    @property
    def stores_mass_kg(self) -> tuple[float, int]:
        """Store mass and the number of unrecognised stores."""
        if not self._stores:
            return 0.0, 0
        total, unknown = 0.0, 0
        for store in self._stores:
            mass, known = store_mass_kg(store.name)
            total += mass * max(0.0, store.count)
            unknown += 0 if known else 1
        return total, unknown

    @property
    def gross_mass_kg(self) -> float | None:
        if self._fuel_kg is None:
            return None
        stores, _unknown = self.stores_mass_kg
        return min(F16_EMPTY_MASS_KG + self._fuel_kg + stores, F16_MAX_MASS_KG * 1.05)

    @property
    def weight_lb(self) -> float | None:
        mass = self.gross_mass_kg
        return None if mass is None else mass * KG_TO_LB

    @property
    def density_ratio(self) -> float | None:
        return self._density_ratio

    @property
    def wind(self) -> WindSample | None:
        if self._wind is None:
            return None
        gust = 0.0
        if self._wind_history:
            gust = max(
                math.hypot(north - self._wind.x, east - self._wind.z)
                for _time, north, east in self._wind_history
            )
        return WindSample(self._wind.x, self._wind.z, gust)

    def summary(self, runway_heading_deg: float | None = None) -> dict[str, object]:
        stores_mass, unknown = self.stores_mass_kg
        wind = self.wind
        summary: dict[str, object] = {
            "gross_mass_kg": None if self.gross_mass_kg is None else round(self.gross_mass_kg),
            "weight_lb": None if self.weight_lb is None else round(self.weight_lb),
            "fuel_kg": None if self._fuel_kg is None else round(self._fuel_kg),
            "stores": None if self._stores is None else [
                {"station": store.station, "name": store.name, "count": store.count}
                for store in self._stores
            ],
            "stores_mass_kg": round(stores_mass),
            "unrecognised_stores": unknown,
            "density_ratio": None if self._density_ratio is None else round(self._density_ratio, 4),
            "braking_decel_mps2": round(braking_deceleration_mps2(self.gross_mass_kg), 2),
            "lift_ratio": None if self._lift_ratio is None else round(self._lift_ratio, 3),
        }
        if wind is not None:
            summary["wind"] = {
                "north_mps": round(wind.north_mps, 2), "east_mps": round(wind.east_mps, 2),
                "gust_mps": round(wind.gust_mps, 2),
            }
            if runway_heading_deg is not None:
                head, cross = wind.components_mps(runway_heading_deg)
                summary["wind"]["headwind_kts"] = round(head * 1.9438444924406, 1)
                summary["wind"]["crosswind_kts"] = round(cross * 1.9438444924406, 1)
        return summary
