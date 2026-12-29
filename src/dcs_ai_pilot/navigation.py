"""Universal wind-crabbed en-route navigator for arbitrary waypoints and destinations.

Produces bounded ``FlightDirective`` targets for the deterministic cruise
``FlightController`` with Export v3 wind-crab compensation, turn anticipation,
and live radar-AGL terrain protection.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .control import ControllerConfig, FlightController
from .f16lt import angle_diff
from .mission import FEET_TO_METERS, NM_M
from .models import (
    MPS_TO_KNOTS,
    AxisCommand,
    FlightDirective,
    Telemetry,
    clamp,
)
from .safety import SafetyGate


@dataclass(frozen=True, slots=True)
class RouteWaypoint:
    name: str
    north_m: float
    east_m: float
    altitude_ft: float = 18_000.0
    airspeed_kts: float = 340.0
    capture_radius_nm: float = 2.0

    def __post_init__(self) -> None:
        values = (
            self.north_m,
            self.east_m,
            self.altitude_ft,
            self.airspeed_kts,
            self.capture_radius_nm,
        )
        if not all(math.isfinite(v) for v in values):
            raise ValueError("waypoint geometry must be finite")
        if self.capture_radius_nm <= 0.0:
            raise ValueError("waypoint capture_radius_nm must be positive")


@dataclass(frozen=True, slots=True)
class NavigationGuidance:
    waypoint_name: str
    waypoint_index: int
    waypoint_count: int
    distance_nm: float
    bearing_true_deg: float
    wind_crab_deg: float
    directive: FlightDirective
    complete: bool

    def as_dict(self) -> dict[str, object]:
        return {
            "waypoint_name": self.waypoint_name,
            "waypoint_index": self.waypoint_index,
            "waypoint_count": self.waypoint_count,
            "distance_nm": round(self.distance_nm, 2),
            "bearing_true_deg": round(self.bearing_true_deg, 1),
            "wind_crab_deg": round(self.wind_crab_deg, 1),
            "directive": self.directive.as_dict(),
            "complete": self.complete,
        }


def wind_crab_deg(telemetry: Telemetry, desired_course_deg: float) -> float:
    """Bounded heading crab (deg) into measured Export v3 wind to hold ground track."""
    wind = telemetry.wind_mps
    if wind is None:
        return 0.0
    tas = telemetry.true_airspeed_mps or telemetry.tas_mps or telemetry.ias_mps
    if tas is None or tas < 60.0:
        return 0.0
    crs = math.radians(desired_course_deg)
    # Crosswind component pushing aircraft right of desired course (+).
    cross_mps = -wind.x * math.sin(crs) + wind.z * math.cos(crs)
    ratio = clamp(cross_mps / tas, -0.45, 0.45)
    return clamp(-math.degrees(math.asin(ratio)), -25.0, 25.0)


class RouteNavigator:
    """Flies an ordered list of waypoints with wind-crabbing and AGL protection."""

    def __init__(
        self,
        waypoints: tuple[RouteWaypoint, ...] | list[RouteWaypoint],
        *,
        min_agl_buffer_ft: float = 2_500.0,
        max_bank_deg: float = 30.0,
        safety: SafetyGate | None = None,
    ) -> None:
        if not waypoints:
            raise ValueError("RouteNavigator requires at least one waypoint")
        self.waypoints = tuple(waypoints)
        self.min_agl_buffer_ft = float(min_agl_buffer_ft)
        self.max_bank_deg = float(max_bank_deg)
        self.safety = safety or SafetyGate()
        self.controller = FlightController(
            ControllerConfig(
                max_bank_deg=self.max_bank_deg,
                max_roll_command=0.35,
                heading_bank_gain=1.4,
                roll_gain=1.1,
                max_climb_mps=20.0,
                max_descent_mps=10.0,
                vertical_speed_gain=0.08,
                pitch_gain=1.2,
                pitch_rate_damping=2.4,
                throttle_trim=0.62,
                throttle_speed_gain=0.02,
                throttle_speed_integral_gain=0.002,
                bank_pitch_feedforward=0.08,
            ),
            safety=self.safety,
        )
        self.reset()

    def reset(self) -> None:
        self._wp_index = 0
        self._complete = False
        self.controller.reset()
        self.last_guidance: NavigationGuidance | None = None

    @property
    def complete(self) -> bool:
        return self._complete

    @property
    def current_waypoint(self) -> RouteWaypoint:
        return self.waypoints[min(self._wp_index, len(self.waypoints) - 1)]

    def _turn_lead_m(self, telemetry: Telemetry, idx: int) -> float:
        if idx >= len(self.waypoints) - 1:
            return 0.0
        cur = self.waypoints[idx]
        nxt = self.waypoints[idx + 1]
        if telemetry.position_m is None:
            return 0.0
        in_hdg = math.degrees(
            math.atan2(cur.east_m - telemetry.position_m.z, cur.north_m - telemetry.position_m.x)
        )
        out_hdg = math.degrees(math.atan2(nxt.east_m - cur.east_m, nxt.north_m - cur.north_m))
        turn_rad = math.radians(min(120.0, abs(angle_diff(out_hdg, in_hdg))))
        gs = (telemetry.ground_speed_kts or 320.0) / MPS_TO_KNOTS
        turn_r = gs * gs / max(1.0, 9.80665 * math.tan(math.radians(self.max_bank_deg)))
        return min(3.0 * NM_M, turn_r * math.tan(turn_rad * 0.5))

    def guidance(self, telemetry: Telemetry) -> NavigationGuidance:
        if telemetry.position_m is None:
            raise ValueError("navigation requires ownship position")
        north, east = telemetry.position_m.x, telemetry.position_m.z

        while self._wp_index < len(self.waypoints):
            wp = self.waypoints[self._wp_index]
            dist_m = math.hypot(wp.north_m - north, wp.east_m - east)
            threshold_m = max(
                wp.capture_radius_nm * NM_M, self._turn_lead_m(telemetry, self._wp_index)
            )
            if dist_m <= threshold_m:
                if self._wp_index < len(self.waypoints) - 1:
                    self._wp_index += 1
                else:
                    self._complete = True
                    break
            else:
                break

        wp = self.current_waypoint
        dn = wp.north_m - north
        de = wp.east_m - east
        dist_nm = math.hypot(dn, de) / NM_M
        bearing = math.degrees(math.atan2(de, dn)) % 360.0
        crab = wind_crab_deg(telemetry, bearing)
        heading_deg = (bearing + crab) % 360.0

        alt_ft = wp.altitude_ft
        if telemetry.agl_m is not None:
            local_ground_ft = (telemetry.position_m.y - telemetry.agl_m) / FEET_TO_METERS
            alt_ft = max(alt_ft, local_ground_ft + self.min_agl_buffer_ft)
        alt_ft = clamp(alt_ft, 1_500.0, 50_000.0)

        directive = self.safety.validate_directive(
            FlightDirective(
                heading_deg=heading_deg,
                altitude_ft=alt_ft,
                airspeed_kts=clamp(wp.airspeed_kts, 200.0, 500.0),
                rationale=f"en-route nav to {wp.name} ({dist_nm:.1f} NM)",
                source="route-navigator",
            )
        )
        nav = NavigationGuidance(
            waypoint_name=wp.name,
            waypoint_index=self._wp_index,
            waypoint_count=len(self.waypoints),
            distance_nm=dist_nm,
            bearing_true_deg=bearing,
            wind_crab_deg=crab,
            directive=directive,
            complete=self._complete,
        )
        self.last_guidance = nav
        return nav

    def update(self, telemetry: Telemetry, *, dt: float) -> AxisCommand:
        nav = self.guidance(telemetry)
        return self.controller.update(telemetry, nav.directive, dt=dt)

    def envelope_failure(self, telemetry: Telemetry) -> str | None:
        if "F-16" not in (telemetry.aircraft or "").upper():
            return "aircraft changed during en-route navigation"
        if telemetry.agl_m is not None and telemetry.agl_m < 250.0:
            return "altitude fell below 820 ft AGL during en-route navigation"
        if telemetry.ias_kts is not None and telemetry.ias_kts < 170.0:
            return "airspeed fell below 170 KCAS during en-route navigation"
        return None


__all__ = [
    "NavigationGuidance",
    "RouteNavigator",
    "RouteWaypoint",
    "wind_crab_deg",
]
