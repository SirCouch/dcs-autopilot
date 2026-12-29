"""Shared flight-state and command models."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

MPS_TO_KNOTS = 1.9438444924406
METERS_TO_FEET = 3.2808398950131


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def wrap_radians(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _finite_float(value: Any, name: str, *, optional: bool = False) -> float | None:
    if value is None and optional:
        return None
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be a finite number")
    return result


@dataclass(frozen=True, slots=True)
class Vec3:
    x: float
    y: float
    z: float

    @classmethod
    def from_mapping(cls, value: Any, name: str) -> Vec3:
        if not isinstance(value, Mapping):
            raise ValueError(f"{name} must be an object")
        return cls(
            x=float(_finite_float(value.get("x"), f"{name}.x")),
            y=float(_finite_float(value.get("y"), f"{name}.y")),
            z=float(_finite_float(value.get("z"), f"{name}.z")),
        )


@dataclass(frozen=True, slots=True)
class ControlAck:
    """The most recent command DCS itself reports applying."""

    active: bool
    session: str | None
    sequence: int | None
    pitch: float = 0.0
    roll: float = 0.0
    rudder: float = 0.0
    throttle: float = 0.0
    gear_down: bool | None = None
    wheel_brake: bool = False
    fault: str | None = None
    refueling_disconnect_applied: bool = False
    cockpit_action_applied: bool = False
    # Outcome of the bridge's breakaway release after refueling authority ended:
    # "disconnected", "not_in_contact", "door_closed", "failed" or "unavailable".
    refueling_release: str | None = None


@dataclass(frozen=True, slots=True)
class EngineState:
    """Engine telemetry reported by Export v4."""

    rpm_pct: float | None = None
    ftit_c: float | None = None
    oil_pct: float | None = None


@dataclass(frozen=True, slots=True)
class CockpitState:
    """Non-combat F-16C cockpit indicator arguments reported by Export v4."""

    main_pwr: float | None = None
    jfs_run: float | None = None
    canopy_pos: float | None = None
    canopy_warn: float | None = None
    canopy_lock: float | None = None
    nws_engaged: float | None = None
    parking_brake: float | None = None
    ins_mode: float | None = None
    ejection_armed: float | None = None
    engine_warn: float | None = None
    hyd_oil_warn: float | None = None
    flcs_fault: float | None = None
    throttle_pos: float | None = None
    air_refuel_door: float | None = None
    rdy_lamp: float | None = None


@dataclass(frozen=True, slots=True)
class CockpitAction:
    """One allowlisted non-combat F-16C cockpit clickable action (DCSAI/4)."""

    device: int
    command: int
    value: float = 0.0

    def bounded(self) -> CockpitAction:
        if (
            isinstance(self.device, bool)
            or not isinstance(self.device, int)
            or self.device < 1
            or isinstance(self.command, bool)
            or not isinstance(self.command, int)
            or self.command < 3000
        ):
            raise ValueError("cockpit action requires positive device and command >= 3000")
        if (
            isinstance(self.value, bool)
            or not isinstance(self.value, (int, float))
            or not math.isfinite(self.value)
        ):
            raise ValueError("cockpit action value must be finite")
        return CockpitAction(
            device=self.device,
            command=self.command,
            value=clamp(float(self.value), -1.0, 1.0),
        )


REFUELING_RELEASE_OUTCOMES = frozenset(
    {"disconnected", "not_in_contact", "door_closed", "failed", "unavailable"}
)
# Must match DCSAIPilotExport.lua refuelingReleaseThrottleStep/Floor.
REFUELING_RELEASE_THROTTLE_STEP = 0.20
REFUELING_RELEASE_THROTTLE_FLOOR = 0.15


@dataclass(frozen=True, slots=True)
class StoreItem:
    """One loaded station as DCS names it (export v3)."""

    station: int
    name: str
    count: float


# Internal fuel capacity (M_fuel_max), the unit of LoGetEngineInfo's fuel
# fractions. Source: CoreMods/aircraft/F-16C/F-16C.lua.
FUEL_CAPACITY_KG = {"F-16C_50": 3_249.0}


@dataclass(frozen=True, slots=True)
class Telemetry:
    sequence: int
    model_time: float
    aircraft: str | None
    position_m: Vec3 | None = None
    velocity_mps: Vec3 | None = None
    angular_velocity_rps: Vec3 | None = None
    heading_rad: float | None = None
    pitch_rad: float | None = None
    bank_rad: float | None = None
    ias_mps: float | None = None
    tas_mps: float | None = None
    vertical_speed_mps: float | None = None
    aoa_rad: float | None = None
    mach: float | None = None
    agl_m: float | None = None
    acceleration_g: Vec3 | None = None
    gear_nose: float | None = None
    gear_right: float | None = None
    gear_left: float | None = None
    control_ack: ControlAck | None = None
    refueling_disconnect_supported: bool = False
    # Export v3: load, air and configuration. ``stores`` arrives once a second
    # and is None on the packets in between, not "no stores". Fuel is exactly
    # as LoGetEngineInfo reports it: for the F-16C, total fuel as a fraction
    # of internal capacity, drop tanks included in ``fuel_internal`` (live
    # 2026-10-06: 1.207 with 1,625 kg internal plus two full 370-gal tanks;
    # ``fuel_external`` read 0).
    fuel_internal: float | None = None
    fuel_external: float | None = None
    wind_mps: Vec3 | None = None
    pressure_mmhg: float | None = None
    sideslip_raw: float | None = None
    flaps: float | None = None
    speedbrakes: float | None = None
    wheelbrakes: float | None = None
    stores: tuple[StoreItem, ...] | None = None
    engine: EngineState | None = None
    cockpit: CockpitState | None = None

    @property
    def fuel_kg(self) -> float | None:
        """Fuel mass, for aircraft whose fuel capacity is known."""
        capacity = FUEL_CAPACITY_KG.get(self.aircraft or "")
        if self.fuel_internal is None or capacity is None:
            return None
        return capacity * (self.fuel_internal + max(0.0, self.fuel_external or 0.0))

    @property
    def true_airspeed_mps(self) -> float | None:
        """Speed through the air: |velocity - wind| (export v3).

        DCS's LoGetTrueAirSpeed is the inertial speed, not airspeed: live on
        2026-10-06, (IAS/TAS)^2 equalled (IAS/ground speed)^2 and swung from
        0.75 downwind to 1.30 into a 29-kt wind. Without the measured wind
        there is no true airspeed.
        """
        if self.velocity_mps is None or self.wind_mps is None:
            return None
        velocity, wind = self.velocity_mps, self.wind_mps
        return math.sqrt(
            (velocity.x - wind.x) ** 2 + (velocity.y - wind.y) ** 2
            + (velocity.z - wind.z) ** 2
        )

    @property
    def density_ratio(self) -> float | None:
        """Measured sigma = (IAS / true airspeed)^2; CAS ~ IAS below Mach 0.5."""
        airspeed = self.true_airspeed_mps
        if self.ias_mps is None or airspeed is None:
            return None
        if self.ias_mps < 30.0 or airspeed < 30.0 or (self.mach or 0.0) > 0.5:
            return None
        return (self.ias_mps / airspeed) ** 2

    @property
    def occupied(self) -> bool:
        return self.aircraft is not None

    @property
    def controllable(self) -> bool:
        return all(
            value is not None
            for value in (
                self.position_m,
                self.heading_rad,
                self.pitch_rad,
                self.bank_rad,
                self.ias_mps,
                self.vertical_speed_mps,
            )
        )

    @property
    def altitude_ft(self) -> float | None:
        return None if self.position_m is None else self.position_m.y * METERS_TO_FEET

    @property
    def heading_deg(self) -> float | None:
        return None if self.heading_rad is None else math.degrees(self.heading_rad) % 360.0

    @property
    def ias_kts(self) -> float | None:
        return None if self.ias_mps is None else self.ias_mps * MPS_TO_KNOTS

    @property
    def ground_speed_kts(self) -> float | None:
        if self.velocity_mps is None:
            return None
        return math.hypot(self.velocity_mps.x, self.velocity_mps.z) * MPS_TO_KNOTS

    @property
    def gear_down(self) -> bool | None:
        legs = (self.gear_nose, self.gear_right, self.gear_left)
        if any(value is None for value in legs):
            return None
        return all(abs(float(value)) >= 0.95 for value in legs)

    def planner_payload(self) -> dict[str, Any]:
        return {
            "aircraft": self.aircraft,
            "model_time_s": round(self.model_time, 3),
            "heading_deg": _rounded(self.heading_deg),
            "altitude_ft_msl": _rounded(self.altitude_ft),
            "altitude_ft_agl": _rounded(
                None if self.agl_m is None else self.agl_m * METERS_TO_FEET
            ),
            "airspeed_kts": _rounded(self.ias_kts),
            "vertical_speed_fpm": _rounded(
                None
                if self.vertical_speed_mps is None
                else self.vertical_speed_mps * METERS_TO_FEET * 60.0
            ),
            "pitch_deg": _rounded(None if self.pitch_rad is None else math.degrees(self.pitch_rad)),
            "bank_deg": _rounded(None if self.bank_rad is None else math.degrees(self.bank_rad)),
            "aoa_deg": _rounded(None if self.aoa_rad is None else math.degrees(self.aoa_rad)),
            "mach": _rounded(self.mach, 3),
            "ground_speed_kts": _rounded(self.ground_speed_kts),
            "gear_down": self.gear_down,
            "fuel_kg": _rounded(self.fuel_kg),
            "wind_mps": None if self.wind_mps is None else {
                "north": _rounded(self.wind_mps.x, 2), "east": _rounded(self.wind_mps.z, 2),
                "up": _rounded(self.wind_mps.y, 2),
            },
            "density_ratio": _rounded(self.density_ratio, 4),
            "pressure_mmhg": _rounded(self.pressure_mmhg, 2),
            "sideslip_raw": _rounded(self.sideslip_raw, 4),
            "load_factor_g": _rounded(
                None if self.acceleration_g is None else self.acceleration_g.y, 3
            ),
            "speedbrakes": _rounded(self.speedbrakes, 2),
            "flaps": _rounded(self.flaps, 2),
            "wheelbrakes": _rounded(self.wheelbrakes, 2),
        }


def _rounded(value: float | None, digits: int = 1) -> float | None:
    return None if value is None else round(value, digits)


@dataclass(frozen=True, slots=True)
class FlightDirective:
    heading_deg: float
    altitude_ft: float
    airspeed_kts: float
    rationale: str = ""
    source: str = "operator"

    def normalized(self) -> FlightDirective:
        values = (self.heading_deg, self.altitude_ft, self.airspeed_kts)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("flight directive values must be finite")
        return FlightDirective(
            heading_deg=self.heading_deg % 360.0,
            altitude_ft=self.altitude_ft,
            airspeed_kts=self.airspeed_kts,
            rationale=self.rationale[:240],
            source=self.source,
        )

    def as_dict(self) -> dict[str, Any]:
        return {
            "heading_deg": round(self.heading_deg % 360.0, 1),
            "altitude_ft": round(self.altitude_ft),
            "airspeed_kts": round(self.airspeed_kts),
            "rationale": self.rationale,
            "source": self.source,
        }


@dataclass(frozen=True, slots=True)
class AxisCommand:
    """Normalized semantic axes; positive pitch means nose-up."""

    pitch: float = 0.0
    roll: float = 0.0
    rudder: float = 0.0
    throttle: float = 0.0
    gear_down: bool | None = None
    wheel_brake: bool = False
    cockpit_action: CockpitAction | None = None

    def bounded(self) -> AxisCommand:
        values = (self.pitch, self.roll, self.rudder, self.throttle)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("axis commands must be finite")
        return AxisCommand(
            pitch=clamp(self.pitch, -1.0, 1.0),
            roll=clamp(self.roll, -1.0, 1.0),
            rudder=clamp(self.rudder, -1.0, 1.0),
            throttle=clamp(self.throttle, 0.0, 1.0),
            gear_down=self.gear_down,
            wheel_brake=bool(self.wheel_brake),
            cockpit_action=None if self.cockpit_action is None else self.cockpit_action.bounded(),
        )
