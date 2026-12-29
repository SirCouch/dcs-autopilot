"""Join a tanker from anywhere, then hand over to the refueling profile.

Guidance only: the tanker directory becomes heading, altitude and airspeed
directives for the cruise FlightController.
- INTERCEPT: lead intercept of a trail point 1 NM behind and 500 ft below.
- CONVERSION: within 3 NM, roll onto the tanker's track line.
- TRAIL: hold the trail point.
- APPROACH: only on a straight tanker leg, slowly walk the aim forward to an
  observation point inside the refueling profile's arming corridor.
- COMPLETE: hold the observation point.

The cruise controller banks at most 15 degrees, so a turning tanker sends the
join back to the trail point. Contact and refueling remain the refueling
profile's job, prepared and armed separately.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .models import MPS_TO_KNOTS, FlightDirective, Telemetry, Vec3, clamp, wrap_radians
from .tanker_directory import TankerContact, TankerDirectorySource

NM_M = 1852.0
METERS_TO_FEET = 1.0 / 0.3048


@dataclass(frozen=True, slots=True)
class RendezvousConfig:
    trail_behind_m: float = NM_M
    trail_below_m: float = 152.4
    # Inside the refueling arming corridor (within 250 m, below and behind).
    observation_behind_m: float = 200.0
    observation_below_m: float = 30.0
    conversion_range_m: float = 3 * NM_M
    max_closure_mps: float = 60.0
    conversion_closure_mps: float = 20.0
    approach_closure_mps: float = 5.0
    along_speed_gain: float = 0.02
    lateral_heading_gain_deg_per_nm: float = 40.0
    max_track_offset_deg: float = 30.0
    max_tanker_age_s: float = 5.0
    minimum_separation_m: float = 120.0
    straight_track_rate_dps: float = 0.5
    straight_dwell_s: float = 20.0
    min_airspeed_kts: float = 180.0
    max_airspeed_kts: float = 450.0


@dataclass(frozen=True, slots=True)
class RendezvousGuidance:
    stage: str
    reason: str
    directive: FlightDirective
    along_m: float
    lateral_m: float
    height_error_m: float
    closure_mps: float
    tanker_distance_m: float

    def summary(self) -> dict[str, object]:
        return {
            "stage": self.stage,
            "reason": self.reason,
            "directive": {
                "heading_deg": round(self.directive.heading_deg, 1),
                "altitude_ft": round(self.directive.altitude_ft),
                "airspeed_kts": round(self.directive.airspeed_kts, 1),
            },
            "aim_ahead_m": round(self.along_m, 1),
            "right_of_track_m": round(self.lateral_m, 1),
            "height_error_m": round(self.height_error_m, 1),
            "closure_mps": round(self.closure_mps, 2),
            "tanker_distance_m": round(self.tanker_distance_m, 1),
        }


def intercept_heading_rad(offset: tuple[float, float], target_velocity: tuple[float, float],
                          speed: float) -> float:
    """Heading that meets a point moving at ``target_velocity`` flying at ``speed``."""

    dx, dz = offset
    vx, vz = target_velocity
    a = vx * vx + vz * vz - speed * speed
    b = 2.0 * (dx * vx + dz * vz)
    c = dx * dx + dz * dz
    if a < -1e-6:
        time_to_go = (-b - math.sqrt(max(0.0, b * b - 4.0 * a * c))) / (2.0 * a)
        if time_to_go > 0.0:
            return math.atan2(dz + vz * time_to_go, dx + vx * time_to_go)
    return math.atan2(dz, dx)  # cannot catch it: pure pursuit


class RendezvousGuide:
    def __init__(self, tanker_id: str, config: RendezvousConfig | None = None) -> None:
        self.tanker_id = tanker_id
        self.config = config or RendezvousConfig()
        self.stage = "INTERCEPT"
        self.reason = "intercept the trail point"
        self._behind_m = self.config.trail_behind_m
        self._last_track: float | None = None
        self._last_tanker_time: float | None = None
        self._last_model_time: float | None = None
        self._straight_since: float | None = None
        self.last_guidance: RendezvousGuidance | None = None

    def _set(self, stage: str, reason: str) -> None:
        if stage != self.stage:
            self.stage, self.reason = stage, reason

    def update(
        self, own: Telemetry, tanker: TankerContact, tanker_time: float,
    ) -> RendezvousGuidance:
        config = self.config
        if tanker.compatibility is not None:
            raise ValueError(tanker.compatibility)
        if own.position_m is None or own.velocity_mps is None or own.ias_mps is None:
            raise ValueError("join-up needs ownship position, velocity and airspeed")
        age = own.model_time - tanker_time
        if not -0.5 <= age <= config.max_tanker_age_s:
            raise ValueError(f"tanker position is {age:.1f} s old; join-up needs fresh data")
        dt = 0.0 if self._last_model_time is None else max(
            0.0, own.model_time - self._last_model_time)
        self._last_model_time = own.model_time

        vx, vz = tanker.velocity_mps.x, tanker.velocity_mps.z
        tanker_speed = math.hypot(vx, vz)
        if tanker_speed < 50.0:
            raise ValueError("tanker ground speed is too low for a join-up")
        track = math.atan2(vz, vx)
        if self._last_tanker_time is None or tanker_time > self._last_tanker_time:
            if self._last_track is not None and self._last_tanker_time is not None:
                rate = math.degrees(abs(wrap_radians(track - self._last_track))) / (
                    tanker_time - self._last_tanker_time)
                if rate <= config.straight_track_rate_dps:
                    if self._straight_since is None:
                        self._straight_since = tanker_time
                else:
                    self._straight_since = None
            self._last_track, self._last_tanker_time = track, tanker_time
        straight_for = 0.0 if self._straight_since is None else tanker_time - self._straight_since

        lead = max(0.0, age)
        tanker_point = Vec3(
            tanker.position_m.x + tanker.velocity_mps.x * lead,
            tanker.position_m.y + tanker.velocity_mps.y * lead,
            tanker.position_m.z + tanker.velocity_mps.z * lead,
        )
        forward = (math.cos(track), math.sin(track))
        right = (-math.sin(track), math.cos(track))
        own_point = own.position_m
        separation = math.dist(
            (own_point.x, own_point.y, own_point.z),
            (tanker_point.x, tanker_point.y, tanker_point.z),
        )
        if separation < config.minimum_separation_m:
            raise ValueError(
                f"{separation:.0f} m from the tanker during join-up; "
                f"{config.minimum_separation_m:.0f} m is the minimum")

        progress = (config.trail_behind_m - self._behind_m) / (
            config.trail_behind_m - config.observation_behind_m)
        below = config.trail_below_m + progress * (
            config.observation_below_m - config.trail_below_m)
        aim_x = tanker_point.x - forward[0] * self._behind_m
        aim_z = tanker_point.z - forward[1] * self._behind_m
        aim_y = tanker_point.y - below
        dx, dz = aim_x - own_point.x, aim_z - own_point.z
        along = dx * forward[0] + dz * forward[1]
        lateral = -(dx * right[0] + dz * right[1])
        height_error = aim_y - own_point.y
        aim_range = math.hypot(dx, dz)
        own_vx, own_vz = own.velocity_mps.x, own.velocity_mps.z
        closure = (own_vx - vx) * forward[0] + (own_vz - vz) * forward[1]
        own_heading = math.atan2(own_vz, own_vx)
        aligned = abs(math.degrees(wrap_radians(own_heading - track))) <= 10.0

        if self.stage == "INTERCEPT" and aim_range < config.conversion_range_m:
            self._set("CONVERSION", "within 3 NM; roll onto the tanker's track")
        if self.stage != "INTERCEPT" and aim_range > 2 * config.conversion_range_m:
            self._behind_m = config.trail_behind_m
            self._set("INTERCEPT", "fell back beyond 6 NM; intercept again")
        if (self.stage == "CONVERSION" and abs(along) < 300 and abs(lateral) < 300
                and abs(height_error) < 46 and abs(closure) < 10 and aligned):
            self._set("TRAIL", "in trail behind tanker; waiting for a straight tanker leg")
        turning = self._straight_since is None
        if self.stage in {"APPROACH", "COMPLETE"} and turning:
            self._behind_m = config.trail_behind_m
            self._set("TRAIL", "tanker turning; back to trail")
        if self.stage == "TRAIL" and straight_for >= config.straight_dwell_s:
            self._set("APPROACH", "straight tanker leg; slow approach to observation")
        approach_ff = 0.0
        if self.stage == "APPROACH":
            remaining_m = max(0.0, self._behind_m - config.observation_behind_m)
            approach_rate = (
                min(config.approach_closure_mps, max(3.0, remaining_m * 0.045))
                if remaining_m > 0.0
                else 0.0
            )
            # Velocity feedforward tracks the moving aim cleanly while tapering
            # smoothly down to zero as _behind_m reaches observation_behind_m.
            lat_gate = 120.0 if self._behind_m > 600.0 else 60.0
            following = abs(lateral) < lat_gate and abs(height_error) < 35 and abs(along) < 350
            if following and approach_rate > 0.0:
                self._behind_m = max(config.observation_behind_m,
                                     self._behind_m - approach_rate * dt)
                # Taper feedforward smoothly to zero over the final ~150 m so the
                # jet settles right at observation_behind_m without overshooting.
                approach_ff = min(approach_rate, remaining_m * 0.025)
            if (self._behind_m <= config.observation_behind_m and abs(along) < 40
                    and abs(lateral) < 30 and abs(height_error) < 15 and abs(closure) < 2):
                self._set("COMPLETE", "at the observation point; prepare and arm refueling")

        if self.stage == "INTERCEPT":
            closure_target = clamp(aim_range / 120.0, 10.0, config.max_closure_mps)
            speed = tanker_speed + closure_target
            heading = intercept_heading_rad((dx, dz), (vx, vz), speed)
        else:
            limit = {"CONVERSION": config.conversion_closure_mps,
                     "TRAIL": config.conversion_closure_mps,
                     "APPROACH": config.approach_closure_mps,
                     "COMPLETE": 2.0}[self.stage]
            heading_err = abs(wrap_radians(own_heading - track))
            if self.stage == "CONVERSION" and heading_err > math.radians(45.0):
                # Slow down during large stern-conversion turns to tighten turn radius
                # instead of accelerating past the trail point.
                raw_delta = along * config.along_speed_gain * max(0.0, math.cos(heading_err))
                if heading_err > math.radians(75.0):
                    raw_delta = min(raw_delta, -10.0)
            else:
                raw_delta = along * config.along_speed_gain
            speed = tanker_speed + clamp(
                approach_ff + raw_delta,
                -limit,
                max(limit, approach_ff + 4.0),
            )
            offset = clamp(lateral / NM_M * config.lateral_heading_gain_deg_per_nm,
                           -config.max_track_offset_deg, config.max_track_offset_deg)
            heading = track - math.radians(offset)
        ground_speed = max(50.0, math.hypot(own_vx, own_vz))
        airspeed_kts = clamp(speed * (own.ias_mps / ground_speed) * MPS_TO_KNOTS,
                             config.min_airspeed_kts, config.max_airspeed_kts)
        directive = FlightDirective(
            heading_deg=math.degrees(heading) % 360.0,
            altitude_ft=clamp(aim_y * METERS_TO_FEET, 1_000.0, 50_000.0),
            airspeed_kts=airspeed_kts,
            rationale=f"tanker join-up {self.stage}: {self.reason}",
            source="rendezvous",
        )
        guidance = RendezvousGuidance(
            self.stage, self.reason, directive, along, lateral, height_error, closure, separation,
        )
        self.last_guidance = guidance
        return guidance


class RendezvousProfile:
    """Feed the guide from the hook's tanker directory for the session."""

    def __init__(self, source: TankerDirectorySource, tanker_id: str,
                 config: RendezvousConfig | None = None) -> None:
        self.source = source
        self.guide = RendezvousGuide(tanker_id, config)

    @property
    def tanker_id(self) -> str:
        return self.guide.tanker_id

    def directive(self, own: Telemetry) -> FlightDirective:
        directory = self.source.poll()
        if directory is None:
            raise ValueError("no tanker directory received; refueling hook v6 is required")
        tanker = directory.find(self.tanker_id)
        if tanker is None:
            raise ValueError(f"tanker {self.tanker_id!r} is no longer in the directory")
        return self.guide.update(own, tanker, directory.model_time).directive

    def summary(self) -> dict[str, object]:
        guidance = self.guide.last_guidance
        return {
            "tanker_id": self.tanker_id,
            "stage": self.guide.stage,
            "guidance": None if guidance is None else guidance.summary(),
        }
