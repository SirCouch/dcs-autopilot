"""93rd IQT Batumi RWY 13 landing controller wrapping F16LandingExecutor.

Why a dedicated IQT landing wrapper?
- Sortie 1 (Flag 16) follows TACAN 16X R299 straight down the Batumi RWY 13
  extended centerline (125.7 deg T).  A straight-in final avoids an unnecessary
  heavy-weight 180-deg overhead turn while reusing the core repo's DCS-tuned
  F16LandingExecutor for FINAL -> SHORT_FINAL -> FLARE -> TOUCHDOWN -> ROLLOUT.
- Sortie 2 (Flag 20 + Flag 1001) requires flying through Zone 670 (> 1,312 ft,
  > 275 kt) on RWY 13 heading, breaking left over the Black Sea, and then
  intercepting a wide straight-in final into F16LandingExecutor so gross weight
  or crosswind can never cause a 180-deg base overshoot.
"""

from __future__ import annotations

import math

from ..control import FlightController
from ..f16lt import SHORT_FINAL_AGL_FT, ExportContactDetector, angle_diff
from ..landing import LandingProfileExecutor, gate_height_ft
from ..mission import FEET_TO_METERS, MissionState, Runway, runway_geometry
from ..models import AxisCommand, FlightDirective, Telemetry, clamp
from .feed import IqtMissionSnapshot
from .mission_data import FLAG_LANDING_2, IqtMissionSpec
from .weapons import bearing_and_range_nm, safe_fly_directive


class IqtLandingExecutor:
    """Straight-in (Sortie 1) or Overhead-Break + wide-final (Sortie 2) landing controller."""

    def __init__(
        self,
        runway: Runway,
        spec: IqtMissionSpec,
        controller: FlightController,
        *,
        require_overhead_break: bool = False,
    ) -> None:
        self.runway = runway
        self.spec = spec
        self.controller = controller
        self.require_overhead_break = require_overhead_break
        self._landing = LandingProfileExecutor(runway, traffic_side="left")
        self._contact = ExportContactDetector(runway)
        self.stage: str = "OVERHEAD_ENTRY" if require_overhead_break else "APPROACH_LINEUP"
        self.reason: str = (
            "flying Batumi RWY 13 overhead break entry (Zone 670)"
            if require_overhead_break
            else "aligning straight-in final for Batumi RWY 13"
        )
        self._final_phase: str = "FINAL"
        self._touchdown_t: float | None = None
        self._lat_trim_deg: float = 0.0
        self._roll_trim: float = 0.0
        self._seq: int = 0

    def _runway_point_ne(self, along_m: float, lateral_m: float) -> tuple[float, float]:
        hr = self.runway.heading_rad
        n = self.runway.threshold_x_m + along_m * math.cos(hr) - lateral_m * math.sin(hr)
        e = self.runway.threshold_z_m + along_m * math.sin(hr) + lateral_m * math.cos(hr)
        return n, e

    def _synth_mission(self, phase: str, now: float) -> MissionState:
        self._seq += 1
        return MissionState(
            sequence=self._seq,
            received_at=now,
            active=True,
            fields={"phase": phase, "source": "iqt-landing"},
        )

    def update(
        self,
        telemetry: Telemetry,
        snapshot: IqtMissionSnapshot | None,
        *,
        dt: float,
    ) -> AxisCommand:
        assert telemetry.position_m is not None and telemetry.heading_deg is not None
        now = telemetry.model_time
        geom = runway_geometry(self.runway, telemetry)
        height_ft = gate_height_ft(self.runway, telemetry)
        if height_ft is None:
            height_ft = (
                (telemetry.agl_m / FEET_TO_METERS)
                if telemetry.agl_m is not None
                else max(0.0, (telemetry.position_m.y - self.runway.threshold_y_m) / FEET_TO_METERS)
            )
        hdg_err = abs(angle_diff(self.runway.heading_deg, telemetry.heading_deg))
        ias = telemetry.ias_kts or 200.0
        gs = telemetry.ground_speed_kts or ias

        # Warm the airframe estimator during pre-final setup so gross mass & wind are known at FINAL
        # handoff.
        if self.stage not in {
            "FINAL",
            "SHORT_FINAL",
            "FLARE",
            "TOUCHDOWN",
            "ROLLOUT",
            "STOPPED",
            "GO_AROUND",
        }:
            self._landing.airframe.update(telemetry)

        if self.stage == "OVERHEAD_ENTRY":
            # Track RWY 13 centerline tightly at 1,750 ft / 335 KCAS (> 1,312 ft & > 275 kt for Zone
            # 670).
            intercept = clamp(-geom.lateral_m / 45.0, -25.0, 25.0)
            overhead_hdg = (self.runway.heading_deg + intercept) % 360.0
            flag20_done = snapshot is not None and snapshot.flag_passed(FLAG_LANDING_2)
            self.reason = (
                f"Batumi RWY 13 overhead entry (along={geom.along_m:.0f}m, "
                f"lat={geom.lateral_m:.0f}m, alt={telemetry.altitude_ft or 0:.0f}ft, "
                f"ias={ias:.0f}kt)"
            )
            if flag20_done or geom.along_m >= 800.0:
                self.stage = "BREAK_OUT"
                self.reason = (
                    "Overhead break zone crossed; breaking left over Black Sea to wide downwind"
                )
            return safe_fly_directive(
                self.controller,
                telemetry,
                self.spec,
                heading_deg=overhead_hdg,
                altitude_ft=1_750.0,
                airspeed_kts=335.0,
                rationale=self.reason,
                dt=dt,
                max_bank_deg=30.0,
            )

        if self.stage == "BREAK_OUT":
            # Left break over the Black Sea (lat < 0) onto reciprocal downwind (305.7T) at 2.1 NM
            # spacing.
            tn, te = self._runway_point_ne(-3_500.0, -3_900.0)
            brg, rng_nm = bearing_and_range_nm(
                telemetry.position_m.x, telemetry.position_m.z, tn, te
            )
            self.reason = (
                f"left break to wide downwind ({rng_nm:.1f} NM, lat={geom.lateral_m:.0f}m)"
            )
            if (
                geom.lateral_m <= -2_900.0
                and abs(angle_diff(self.runway.reciprocal_deg, telemetry.heading_deg)) <= 35.0
            ):
                self.stage = "DOWNWIND_EXTEND"
            return safe_fly_directive(
                self.controller,
                telemetry,
                self.spec,
                heading_deg=brg,
                altitude_ft=1_850.0,
                airspeed_kts=235.0,
                rationale=self.reason,
                dt=dt,
                max_bank_deg=50.0,
            )

        if self.stage == "DOWNWIND_EXTEND":
            # Extend NW along -3,900 m (2.1 NM) left downwind out to along = -12,000 m (6.5 NM NW of
            # threshold).
            # Also learn steady-state roll trim during this long wings-level leg so asymmetric wing
            # stores
            # (e.g. Sortie 2 Pylon-6 GBU-12) are already trimmed out BEFORE turning left base!
            tn, te = self._runway_point_ne(-12_200.0, -3_900.0)
            brg, rng_nm = bearing_and_range_nm(
                telemetry.position_m.x, telemetry.position_m.z, tn, te
            )
            self.reason = (
                f"extending wide left downwind ({rng_nm:.1f} NM to base, "
                f"along={geom.along_m:.0f}m, rtrim={self._roll_trim:+.3f})"
            )
            if geom.along_m <= -11_200.0:
                self.stage = "BASE_TURN"
            cmd = safe_fly_directive(
                self.controller,
                telemetry,
                self.spec,
                heading_deg=brg,
                altitude_ft=1_800.0,
                airspeed_kts=210.0,
                rationale=self.reason,
                dt=dt,
                max_bank_deg=30.0,
            )
            if telemetry.bank_rad is not None:
                bank_deg = math.degrees(telemetry.bank_rad)
                hdg_delta = angle_diff(brg, telemetry.heading_deg)
                if abs(bank_deg) <= 15.0 and abs(hdg_delta) <= 8.0:
                    expected_bank = clamp(hdg_delta * 1.6, -30.0, 30.0)
                    bank_err = expected_bank - bank_deg
                    self._roll_trim = clamp(
                        self._roll_trim + clamp(bank_err, -10.0, 10.0) * 0.0020 * dt,
                        -0.25,
                        0.25,
                    )
            return AxisCommand(
                pitch=cmd.pitch,
                roll=clamp(cmd.roll + self._roll_trim, -1.0, 1.0),
                rudder=cmd.rudder,
                throttle=cmd.throttle,
                gear_down=cmd.gear_down,
                wheel_brake=cmd.wheel_brake,
            )

        if self.stage == "BASE_TURN":
            # Fly pure perpendicular left-base heading (RWY + 90 deg = 215.7T for RWY 13) with full
            # roll-trim authority; lead the left turn onto final at lat >= -2,200 m so a 40 deg bank
            # rolls out dead on centerline (lat ~ 0 m, hdg 125.7T) without overshooting!
            base_hdg = (self.runway.heading_deg + 90.0) % 360.0
            self.reason = (
                f"flying left base ({base_hdg:.0f}T) to straight-in final "
                f"(along={geom.along_m:.0f}m, lat={geom.lateral_m:.0f}m, "
                f"rtrim={self._roll_trim:+.3f})"
            )
            if geom.lateral_m >= -2_200.0:
                self._lat_trim_deg = 0.0
                self.stage = "APPROACH_LINEUP"
            directive = FlightDirective(
                heading_deg=base_hdg,
                altitude_ft=1_650.0,
                airspeed_kts=205.0,
                rationale=self.reason,
                source="iqt-landing",
            )
            cmd = self.controller.update(
                telemetry, directive, dt=dt, max_bank_deg=40.0, heading_bank_gain=2.0
            )
            return AxisCommand(
                pitch=cmd.pitch,
                roll=clamp(cmd.roll + self._roll_trim, -1.0, 1.0),
                rudder=cmd.rudder,
                throttle=min(cmd.throttle, 0.80),
                gear_down=(ias <= 230.0) or None,
            )

        if self.stage == "APPROACH_LINEUP":
            # If badly overshot right of centerline or arrived inside 3.0 NM unaligned, swing back
            # to wide downwind.
            if abs(geom.lateral_m) > 2_800.0 or (
                geom.along_m > -5_500.0 and (abs(geom.lateral_m) > 250.0 or hdg_err > 15.0)
            ):
                self._lat_trim_deg = 0.0
                self.stage = "BREAK_OUT"
                return safe_fly_directive(
                    self.controller,
                    telemetry,
                    self.spec,
                    heading_deg=self.runway.reciprocal_deg,
                    altitude_ft=1_850.0,
                    airspeed_kts=235.0,
                    rationale="re-extending to wide left downwind for straight-in final",
                    dt=dt,
                    max_bank_deg=45.0,
                )
            # Closed-loop PI ground-track + lateral centerline capture (cancels crosswind &
            # asymmetric
            # wing-store heading bias cleanly so Pass 1 hands off dead-on centerline!).
            if (
                telemetry.velocity_mps is not None
                and math.hypot(telemetry.velocity_mps.x, telemetry.velocity_mps.z) > 25.0
            ):
                track_deg = (
                    math.degrees(math.atan2(telemetry.velocity_mps.z, telemetry.velocity_mps.x))
                    % 360.0
                )
            else:
                track_deg = telemetry.heading_deg
            track_err = angle_diff(track_deg, self.runway.heading_deg)
            intercept = clamp(-geom.lateral_m / 45.0 - 0.8 * track_err, -30.0, 30.0)
            if abs(geom.lateral_m) <= 650.0 and abs(track_err) <= 15.0:
                self._lat_trim_deg = clamp(
                    self._lat_trim_deg
                    + clamp(-geom.lateral_m / 180.0 - 0.25 * track_err, -2.5, 2.5) * 0.45 * dt,
                    -12.0,
                    12.0,
                )
            desired_hdg = (self.runway.heading_deg + intercept + self._lat_trim_deg) % 360.0
            range_m = max(0.0, -geom.along_m)
            glide_ft = math.tan(math.radians(2.5)) * range_m / FEET_TO_METERS
            target_alt_ft = clamp(glide_ft + 40.0, 1_250.0, 2_000.0)
            # Use crisp 40 deg bank / 195 KCAS while turning from base onto final (hdg_err > 20
            # deg),
            # then tighten to smooth 25 deg bank / 174 KCAS once lined up on the extended
            # centerline.
            wide_turn = hdg_err > 20.0
            target_spd = 205.0 if range_m > 13_000.0 else (195.0 if wide_turn else 174.0)
            lineup_max_bank = 40.0 if wide_turn else 25.0
            lineup_bank_gain = 1.8 if wide_turn else 1.4
            drop_gear = range_m <= 13_500.0 and ias <= 230.0
            self.reason = (
                f"straight-in lineup (along={geom.along_m:.0f}m, lat={geom.lateral_m:.0f}m, "
                f"hdg_err={hdg_err:.1f}, trim={self._lat_trim_deg:+.1f}, "
                f"rtrim={self._roll_trim:+.3f}, ias={ias:.0f}kt)"
            )
            aligned_for_final = (
                -10_500.0 <= geom.along_m <= -5_200.0
                and abs(geom.lateral_m) <= 200.0
                and hdg_err <= 10.0
                and (telemetry.bank_rad is None or abs(math.degrees(telemetry.bank_rad)) <= 6.0)
                and ias <= 198.0
                and height_ft <= 2_100.0
                and (telemetry.gear_down is True or drop_gear)
            )
            if aligned_for_final:
                self._landing.reset()
                self._landing.airframe.update(telemetry)
                self._contact = ExportContactDetector(self.runway)
                self._final_phase = "FINAL"
                self._touchdown_t = None
                self.stage = "FINAL"
            else:
                directive = FlightDirective(
                    heading_deg=desired_hdg,
                    altitude_ft=target_alt_ft,
                    airspeed_kts=target_spd,
                    rationale=self.reason,
                    source="iqt-landing",
                )
                cmd = self.controller.update(
                    telemetry,
                    directive,
                    dt=dt,
                    max_bank_deg=lineup_max_bank,
                    heading_bank_gain=lineup_bank_gain,
                )
                # Slowly learn steady-state aileron roll-trim (tau ~ 12s, overdamped) during
                # wings-level APPROACH_LINEUP to cancel asymmetric wing stores (2x Mk-82SE on S1
                # pylon 6 or 1x GBU-12 on S2 pylon 6), then FREEZE it constant on FINAL!
                if telemetry.bank_rad is not None and range_m <= 19_000.0:
                    bank_deg = math.degrees(telemetry.bank_rad)
                    hdg_delta = angle_diff(desired_hdg, telemetry.heading_deg)
                    if abs(bank_deg) <= 15.0 and abs(hdg_delta) <= 8.0:
                        expected_bank = clamp(
                            hdg_delta * lineup_bank_gain, -lineup_max_bank, lineup_max_bank
                        )
                        bank_err = expected_bank - bank_deg
                        self._roll_trim = clamp(
                            self._roll_trim + clamp(bank_err, -10.0, 10.0) * 0.0020 * dt,
                            -0.25,
                            0.25,
                        )
                return AxisCommand(
                    pitch=cmd.pitch,
                    roll=clamp(cmd.roll + self._roll_trim, -1.0, 1.0),
                    rudder=cmd.rudder,
                    throttle=min(cmd.throttle, 0.80),
                    gear_down=True if drop_gear else None,
                )

        # FINAL -> SHORT_FINAL -> FLARE -> TOUCHDOWN -> ROLLOUT -> STOPPED via core
        # LandingProfileExecutor.
        # ExportContactDetector.update() returns True while airborne and False once WOW is
        # confirmed.
        in_air = self._contact.update(telemetry)
        if self._final_phase == "FINAL" and height_ft <= SHORT_FINAL_AGL_FT:
            self._final_phase = "SHORT_FINAL"
        if self._final_phase in {"FINAL", "SHORT_FINAL"} and not in_air:
            self._final_phase = "TOUCHDOWN"
            self._touchdown_t = now
        elif (
            self._final_phase == "TOUCHDOWN"
            and self._touchdown_t is not None
            and (now - self._touchdown_t) >= 1.0
        ):
            self._final_phase = "ROLLOUT"
        elif self._final_phase == "ROLLOUT" and gs <= 3.0 and not in_air:
            self._final_phase = "DEBRIEF"

        mission = self._synth_mission(self._final_phase, now)
        cmd = self._landing.update(telemetry, mission, dt=dt)
        g = self._landing.last_guidance
        self.stage = g.control_stage if g is not None else self._final_phase
        self.reason = g.directive.rationale if g is not None else f"Batumi RWY 13 {self.stage}"
        # Apply the frozen constant aileron roll-trim learned during APPROACH_LINEUP (zero phase
        # lag!)
        # so asymmetric wing stores stay level throughout FINAL/SHORT_FINAL/FLARE without
        # oscillation.
        if self.stage in {"FINAL", "SHORT_FINAL", "FLARE"} and abs(self._roll_trim) > 1e-4:
            cmd = AxisCommand(
                pitch=cmd.pitch,
                roll=clamp(cmd.roll + self._roll_trim, -1.0, 1.0),
                rudder=cmd.rudder,
                throttle=cmd.throttle,
                gear_down=cmd.gear_down,
                wheel_brake=cmd.wheel_brake,
            )
        elif self.stage in {"TOUCHDOWN", "ROLLOUT", "STOPPED"}:
            self._roll_trim = 0.0
        return cmd
