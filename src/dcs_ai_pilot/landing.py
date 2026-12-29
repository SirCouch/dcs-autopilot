"""Guarded executor for the 93rd F-16 overhead landing trainer."""

from __future__ import annotations

import math
import statistics
from dataclasses import replace

from .airframe import AirframeEstimator, isa_density_ratio
from .control import ControllerConfig, FlightController
from .f16lt import (
    AEROBRAKE_TARGET_PITCH_DEG,
    DOWNWIND_AIRSPEED_KTS,
    DOWNWIND_SPACING_NM,
    FINAL_ENTRY_CROSS_LINEUP_DEG,
    FINAL_GLIDEPATH_DEG,
    FINAL_TURN_ALTITUDE_AGL_FT,
    FINAL_TURN_AOA_DEG,
    FINAL_TURN_BANK_DEG,
    LANDING_WEIGHT_MAXIMUM_LB,
    LANDING_WEIGHT_MINIMUM_LB,
    PATTERN_ALTITUDE_AGL_FT,
    TOUCHDOWN_AIMPOINT_HALF_LENGTH_FT,
    TOUCHDOWN_TARGET_AOA_DEG,
    aerobrake_ideal_nose_down_kts,
    angle_diff,
    break_reference_bank_deg,
    estimate_landing_weight_lb,
    on_speed_cas_kts,
)
from .human_landings import DEFAULT_HUMAN_LANDING_REFERENCE, HumanLandingReference
from .landing_decisions import LandingFacts, go_around_decision, rules_summary
from .landing_guidance import (
    COURSE_HOLD_TIME_CONSTANT_S as COURSE_HOLD_TIME_CONSTANT_S,
)
from .landing_guidance import (
    FINAL_APPROACH_HEADING_BANK_GAIN,
    PROFILE_NAME,
    LandingGuidance,
    course_hold_bank_gain,
    stopping_distance_m,
    touchdown_aimpoint_ft,
)
from .landing_guidance import (
    LONG_LANDING_TOUCHDOWN_ALLOWANCE_S as LONG_LANDING_TOUCHDOWN_ALLOWANCE_S,
)
from .landing_guidance import (
    ROLLOUT_BRAKE_RESERVE_M as ROLLOUT_BRAKE_RESERVE_M,
)
from .landing_guidance import (
    ROLLOUT_BRAKE_RESPONSE_S as ROLLOUT_BRAKE_RESPONSE_S,
)
from .landing_guidance import (
    SHORT_RUNWAY_AIMPOINT_FRACTION as SHORT_RUNWAY_AIMPOINT_FRACTION,
)
from .landing_guidance import (
    SHORT_RUNWAY_MIN_AIMPOINT_FT as SHORT_RUNWAY_MIN_AIMPOINT_FT,
)
from .landing_policy import (
    APPROACH_PHASES,
    GO_AROUND_GATE_AGL_FT,
    effective_alignment_angle_deg,
    missed_intercept_reason,
    unstable_final_reason,
)
from .mission import (
    FEET_TO_METERS,
    NM_M,
    MissionState,
    Runway,
    RunwayGeometry,
    gate_height_ft,
    runway_contact_height_m,
    runway_geometry,
    runway_situation,
)
from .models import MPS_TO_KNOTS, AxisCommand, FlightDirective, Telemetry, clamp
from .pid import PID, PIDGains
from .safety import SafetyGate, TargetLimits

GO_AROUND_LEVEL_OFF_START_AGL_FT = 1_000.0
GO_AROUND_LEVEL_OFF_END_AGL_FT = 1_400.0
GO_AROUND_RATE_LIMIT_START_FPM = 2_500.0
GO_AROUND_RATE_LIMIT_FULL_FPM = 6_000.0
GO_AROUND_RATE_LIMIT_PITCH = -0.12
GO_AROUND_RATE_LIMIT_THROTTLE = 0.45
BREAK_DIRECTION_BIAS_DEG = 10.0
# Before the break the initial lines up on centerline. The trainer's INITIAL
# can begin inside its gate while still off centerline: live 2026-10-08 slot 2
# spawned 1,337 m right, held runway heading through INITIAL and broke 500 m
# right of the runway.
INITIAL_INTERCEPT_DEG_PER_M = 0.03
INITIAL_INTERCEPT_LIMIT_DEG = 15.0
DOWNWIND_CAPTURE_HEADING_TOLERANCE_DEG = 15.0
DOWNWIND_CAPTURE_SPACING_TOLERANCE_NM = 0.25
# Short of the scheduled spacing the turn must tighten past its design bank;
# the wing holds little more (see _downwind_capture_ready), so only this much.
DOWNWIND_CAPTURE_SHORT_TOLERANCE_NM = 0.1
# The downwind may extend this far past the perch point (threshold 45 degrees
# aft) to reach its spacing; beyond it the turn starts at whatever spacing it
# has, above the grader's 1.2 NM, and the lift and energy laws take over.
DOWNWIND_MAX_EXTENSION_NM = 2.0
# Established below the downwind speed target plus this margin. A fixed
# 230-kt gate never passed live 2026-10-08 when the heavy jet's target was
# 230 kt and it held 230.4-230.5.
DOWNWIND_CAPTURE_SPEED_MARGIN_KTS = 5.0
# The final turn starts no higher than this above its entry height. After the
# break a light jet zooms on the downwind (the FLCS holds the turn's g as the
# wings come level): live 2026-10-09 slot 6 (24,400 lb) began the turn 290 ft
# high, sank 2,000-2,400 fpm to make it up, the sink guards cut its bank, and
# it crossed centerline 39 degrees short. Short of it the downwind extends,
# descending to the entry height (bounded by DOWNWIND_MAX_EXTENSION_NM).
FINAL_TURN_ENTRY_HIGH_TOLERANCE_FT = 150.0
DOWNWIND_CAPTURE_MAX_IAS_KTS = 230.0
DOWNWIND_CAPTURE_MAX_BANK_DEG = 25.0
# The initial's 0.03 deg/m (about 56 deg/NM). At the old 24 deg/NM the
# spacing converged with a 37-s time constant at 230 kt, slower than the
# 15-36 s of downwind after a wind-narrowed break (live 2026-10-08).
DOWNWIND_SPACING_INTERCEPT_GAIN = INITIAL_INTERCEPT_DEG_PER_M * NM_M
BREAK_ROLLOUT_MAX_BANK_DEG = 45.0
BREAK_ROLLOUT_HEADING_LEAD_DEG = 6.0
BREAK_ROLLOUT_RELEASE_DEG = 8.0
BREAK_PEAK_CAPTURE_TOLERANCE_DEG = 3.0
BREAK_ALTITUDE_PROTECT_AGL_FT = 1_450.0
BREAK_ALTITUDE_PROTECT_SINK_FPM = -900.0
BREAK_ALTITUDE_PROTECT_AOA_DEG = 14.0
BREAK_ALTITUDE_PROTECT_MAX_BANK_DEG = 55.0
BREAK_AOA_RATE_DAMPING = 0.060
BREAK_AOA_PREDICTION_S = 0.75
BREAK_AOA_SOFT_LIMIT_DEG = 13.0
BREAK_AOA_EXCESS_GAIN = 0.08
BREAK_PITCH_SLEW_PER_S = 0.45
BREAK_ROLL_LIFT_LEAD_S = 0.50
BREAK_ROLL_LIFT_LEAD_LIMIT = 0.12
FINAL_TURN_ENTRY_AGL_FT = 1_280.0
FINAL_TURN_PREP_START_PROGRESS = -0.40
FINAL_TURN_PREP_END_PROGRESS = 0.75
PRETURN_MAX_DESCENT_MPS = 3.0
PRETURN_SINK_GUARD_MPS = -4.0
PRETURN_RATE_INTEGRAL_GAIN = 0.015
PRETURN_RATE_INTEGRAL_LIMIT = 0.15
FINAL_TURN_MAX_DESCENT_MPS = 13.5
FINAL_TURN_SINK_GUARD_MPS = -9.0
FINAL_TURN_MIN_PITCH_COMMAND = 0.0
# In the last FINAL_TURN_ROLLOUT_PUSH_COURSE_DEG of the turn, below
# FINAL_TURN_ROLLOUT_PUSH_BANK_DEG, the floor eases linearly to this at wings
# level. Gear down, zero stick holds pitch attitude, so a zero floor turns the
# roll-out's growing vertical lift into a climb (2026-10-04). Never on the
# roll-in: forward stick there diverged into a sinking steep turn (23:33).
FINAL_TURN_ROLLOUT_MIN_PITCH_COMMAND = -0.10
FINAL_TURN_ROLLOUT_PUSH_BANK_DEG = 30.0
FINAL_TURN_ROLLOUT_PUSH_COURSE_DEG = 45.0
FINAL_TURN_FORWARD_SLEW_PER_S = 0.20
FINAL_TURN_PULL_SLEW_PER_S = 2.50
FINAL_TURN_AOA_PITCH_GAIN = 0.105
# Vertical-speed margin above target beyond which AoA trim may not pull.
FINAL_TURN_AOA_TRIM_RELEASE_MPS = 1.0
FINAL_TURN_HIGH_AOA_GUARD_DEG = 14.0
FINAL_TURN_HEIGHT_ERROR_GAIN = 0.050
FINAL_TURN_VERTICAL_SPEED_PITCH_GAIN = 0.045
FINAL_TURN_VERTICAL_ACCEL_PITCH_GAIN = 0.080
FINAL_TURN_ANTICIPATED_BANK_PITCH_GAIN = 0.20
FINAL_TURN_RATE_INTEGRAL_GAIN = 0.025
FINAL_TURN_RATE_INTEGRAL_LIMIT = 0.35
# The learned turn trim fades with bank on the roll-out so a jet on or above
# the schedule cannot zoom (2026-10-04). Below the schedule by more than this
# and sinking faster than asked, it keeps the whole trim: live 2026-10-08 at
# Kerman rolled out 155 ft low at -770 fpm with the stick at its holding
# point, and every 2026-10-06/08 pass entered FINAL 80-155 ft low.
FINAL_TURN_LOW_TRIM_HOLD_M = 15.0
FINAL_TURN_ENTRY_PRELOAD_HEADING_DEG = 168.0
FINAL_TURN_ENTRY_BANK_LIMIT_DEG = 30.0
FINAL_TURN_ENTRY_MIN_PITCH_COMMAND = 0.18
FINAL_TURN_SOFT_SINK_FPM = -2_100.0
FINAL_TURN_RECOVERY_SINK_FPM = -2_700.0
FINAL_TURN_SOFT_SINK_BANK_DEG = 45.0
FINAL_TURN_RECOVERY_BANK_DEG = 15.0
FINAL_TURN_LOW_AOA_DEG = 9.0
FINAL_TURN_ROLLOUT_LEAD_GAIN = 0.25
FINAL_TURN_ROLLOUT_LEAD_LIMIT_DEG = 10.0
# The grader's acceptable band ends at 50 degrees.  Permit two additional
# degrees only when live speed/spacing geometry requires it; a small bank
# deduction is preferable to the recorded ten-runway-width overshoot.
FINAL_TURN_MAX_CAPTURE_BANK_DEG = 52.0
FINAL_TURN_MIN_CAPTURE_BANK_DEG = 15.0
FINAL_TURN_ROLLOUT_BUFFER_WIDTHS = 1.0
FINAL_TURN_ROLLOUT_START_DEG = 10.0
FINAL_TURN_ROLLOUT_BANK_PER_DEG = 5.0
FINAL_TURN_ROLLOUT_RATE_DEG_S = 10.0
FINAL_TURN_ROLLOUT_RESPONSE_LEAD_S = 1.2
FINAL_TURN_ROLLOUT_TRACK_LAG_LIMIT_S = 1.4
# Lift sets the final turn (live 2026-10-06, 30,700 lb, wind 160 at 15 m/s
# at pattern height): at 192 KCAS the wing held about 1.2 g at 13-14 degrees
# AoA, so a 40-45-degree bank sank 2,400 fpm and went around 57 degrees off
# heading at 500 ft, where the 2026-10-04 pass (same load, weight unknown so
# a 205-kt target) turned at 205-211 KCAS, 45-48 degrees, AoA 11-13.7 and
# landed. The design turn is the grader's 45 degrees at 12.5 degrees AoA
# (211 KCAS at 30,700 lb); speed, downwind spacing and the bank cap follow
# from measured weight, lift, density and wind.
FINAL_TURN_DESIGN_BANK_DEG = FINAL_TURN_BANK_DEG
FINAL_TURN_DESIGN_AOA_DEG = 12.5
# Heavier jets fly the design turn at a lower AoA, faster and wider, so the
# vertical loop keeps lift in hand: live 2026-10-08 run 14 (35,000 lb) flew
# 12.5 degrees with the stick saturated and reached 500 ft 39 degrees short.
# With matched spacing the turn plant reached 500 ft 16 degrees short at 11.
FINAL_TURN_HEAVY_DESIGN_AOA_DEG = 11.0
FINAL_TURN_DESIGN_AOA_WEIGHTS_LB = (31_000.0, 35_000.0)
# One degree below the 14-degree high-AoA guard, so the vertical loop keeps
# room to arrest a sink at the bank cap.
FINAL_TURN_LIFT_LIMIT_AOA_DEG = 13.0
FINAL_TURN_LIFT_MIN_BANK_DEG = 15.0
FINAL_TURN_MAX_SPEED_KTS = 230.0
# Turn speed holds until this much heading is left, then tapers to final.
FINAL_TURN_SPEED_TAPER_START_DEG = 135.0
FINAL_TURN_SPEED_TAPER_END_DEG = 45.0
DOWNWIND_MAX_SPACING_NM = 2.0
FINAL_CAPTURE_MAX_BANK_DEG = 45.0
FINAL_CAPTURE_BANK_PER_DEG = 3.0
FINAL_CAPTURE_HEADING_BANK_GAIN = 3.0
# Straight legs to the centerline (recovery, initial) hold a crabbed course.
# The generic 0.8-1.35 heading gains are a 12-21 s heading time constant at
# 320 kt (tau = V / (g * gain)): in a 15-kt crosswind the jet drifted 100-160 m
# before the crab took hold (live 2026-10-08; offline crosswind replay). The
# gain scales with true airspeed for a 6-s time constant at any speed or
# density altitude, within the final approach's live-flown 3.5.
# Pattern turns go the traffic way. The controller turns the shorter way, and
# with both legs crabbed the downwind-to-final turn can exceed 180 degrees:
# live 2026-10-08, right traffic at Al Dhafra (wind from 32 degrees right of
# runway 13) needed 185 degrees right, turned left, and reached the threshold
# 8 km wide. When more than 180 degrees remain the traffic way, the command
# leads the heading by TRAFFIC_TURN_LEAD_DEG in that direction; an overshoot
# of less than TRAFFIC_TURN_REVERSAL_DEG may still be taken back.
TRAFFIC_TURN_LEAD_DEG = 120.0
TRAFFIC_TURN_REVERSAL_DEG = 45.0
TRAFFIC_TURN_STAGES = frozenset({"BREAK_ENTRY", "CLOSED_BREAK_ENTRY", "BREAK", "FINAL_TURN"})
COURSE_HOLD_STAGES = frozenset({"INITIAL_CAPTURE", "INITIAL", "DOWNWIND", "DOWNWIND_CAPTURE"})
# Final-approach vertical loop: largest vertical-speed reduction asked for at
# once, and stick per rad/s of pitch-attitude rate (recovery flies 3.0 live).
FINAL_APPROACH_PUSH_ERROR_LIMIT_MPS = 3.0
FINAL_APPROACH_PITCH_RATE_DAMPING = 3.0
# Largest sink the glidepath correction may ask for (about 1,670 fpm), leaving
# room for overshoot below the 2,360-fpm envelope guard. It was 10.5 m/s.
FINAL_APPROACH_MAX_SINK_MPS = 8.5
# Learned pitch trim on final. Gear down the F-16 holds attitude at about
# 0.15 + 0.029 (AoA - 12.3) stick (2026-10-04 fit), so the proportional loop
# alone settled about 1.4 m/s short of its sink target: live 2026-10-06 runs
# 3 and 7 drifted 45-150 ft below the path with the stick near 0.13-0.21.
# An integral of the vertical-speed error, from zero at FINAL entry, removes
# that offset over the final; it runs only while the command is unsaturated
# and the error small, so it learns the offset, not the roll-out push-over.
# Starting from zero keeps the flare's hand-off as flown.
FINAL_APPROACH_PITCH_TRIM_GAIN = 0.02
FINAL_APPROACH_PITCH_TRIM_LIMITS = (-0.10, 0.25)
FINAL_APPROACH_PITCH_TRIM_ZONE_MPS = 1.5
# Sinking faster than asked is the undershoot direction, so the trim learns a
# larger error there: live 2026-10-08 run 15 crossed the path at 300 ft still
# 2.3 m/s too fast down, outside the 1.5 m/s zone, held 0.18-0.21 stick and
# went around 70 ft low at 92 ft.
FINAL_APPROACH_PITCH_TRIM_PULL_ZONE_MPS = 3.5
FINAL_CENTERLINE_LOOKAHEAD_M = 400.0
FINAL_CENTERLINE_INTERCEPT_LIMIT_DEG = 12.0
FINAL_CENTERLINE_POSITION_GAIN = 3.0
FINAL_CENTERLINE_DRIFT_GAIN = 0.7
FINAL_SPEED_AOA_FILTER_S = 2.0
FINAL_SPEED_AOA_RATE_GAIN = 0.6
FINAL_SPEED_MAX_CHANGE_KTS_S = 2.0
# Keep target adaptation inside the unchanged 10-kt stabilized-speed margin.
FINAL_SPEED_MAX_TRACKING_ERROR_KTS = 9.0
WEIGHT_ESTIMATE_STABLE_DWELL_S = 2.0
WEIGHT_ESTIMATE_MAX_VERTICAL_ACCEL_MPS2 = 0.5
WEIGHT_ESTIMATE_MAX_AOA_RATE_DEG_S = 0.5
ROLLOUT_GROUND_CAPTURE_AGL_FT = 10.0
ROLLOUT_SETTLED_AGL_FT = 7.0
ROLLOUT_RISING_RATE_MPS = 0.3
ROLLOUT_BRAKE_GROUND_DWELL_S = 0.5
# Settled-ground braking may start at any touchdown speed, but only when the
# remaining runway needs it, so a long runway still brakes late. The former
# 135-kt cap left a 180-kt touchdown on a 2,510-m runway unable to stop,
# while the long-landing check assumed braking from touchdown speed.
ROLLOUT_EARLY_BRAKE_MAX_KTS = 190.0
# Live 2026-10-04 Al Dhafra braking measured 3.34 m/s^2 from 134 kt to a stop
# (1.10 m/s^2 coasting); the model keeps its conservative 2.5 m/s^2.
ROLLOUT_BRAKE_DECEL_MPS2 = 2.5
# Rollout steering (no nosewheel steering in the bridge: rudder only). Live
# 2026-10-08 run 8 (30,450 lb, 7 m/s wind from 32 degrees right of the
# runway) weathervaned right after touchdown and left the 60-m runway at
# 67 m with the old proportional rudder pinned at its 0.25 cap. Its trace
# fits a rate-like ground yaw response: about 2.4 deg/s per unit of
# unbalanced rudder at 150 kt, with 0.086 rudder balancing each degree of
# crosswind sideslip. The law now opposes that sideslip directly, damps the
# heading rate, learns the remaining trim, and may use full rudder; below
# about 35 kt the crosswind would need nosewheel steering.
ROLLOUT_WEATHERVANE_RUDDER_PER_DEG = 0.086
ROLLOUT_HEADING_RUDDER_PER_DEG = 0.04
ROLLOUT_LATERAL_INTERCEPT_DEG_PER_M = 0.1
ROLLOUT_LATERAL_INTERCEPT_LIMIT_DEG = 4.0
ROLLOUT_HEADING_RATE_DAMPING = 0.08
ROLLOUT_RUDDER_TRIM_GAIN = 0.01
ROLLOUT_RUDDER_TRIM_LIMIT = 0.5
ROLLOUT_RUDDER_LIMIT = 1.0
# Into-wind aileron keeps the upwind wing down on the rollout.
ROLLOUT_INTO_WIND_ROLL_PER_DEG = 0.01
ROLLOUT_INTO_WIND_ROLL_LIMIT = 0.15
FLARE_FLOAT_ALLOWANCE_FT = 1_250.0
FLARE_CONTACT_REFERENCE_AGL_FT = 7.0
FLARE_TOUCHDOWN_SINK_MPS = -0.8
FLARE_HEIGHT_RATE_GAIN = 0.18
FLARE_VERTICAL_SPEED_GAIN = 0.18
FLARE_ACCELERATION_LEAD_S = 0.40
FLARE_PITCH_SLEW_PER_S = 0.30
FLARE_WINGS_LEVEL_START_AGL_FT = 20.0
# Idle in the flare when floating: faster than the approach target by this
# much, or within this height and no longer descending. Live 2026-10-08 run
# 17 (Lavan, 24,300 lb) held the flare's 0.20 throttle, hung 1-2 ft above the
# wheels, accelerated 162 -> 174 KCAS in ground effect and floated 1.1 km
# down a 2,510-m runway (a long-landing go-around).
FLARE_IDLE_FAST_KTS = 3.0
FLARE_FLOAT_AGL_FT = 15.0
FLARE_FLOAT_SINK_MPS = -0.5
LANDING_THROTTLE_TRIM = 0.35
LANDING_THROTTLE_SPEED_GAIN = 0.025
# Final-approach throttle is PI: the integral learns the trim today's weight,
# drag and air density need. It integrates only near the target so the
# deceleration from pattern speed cannot wind it up, and only for a
# weight-scheduled target: with unknown weight the AoA-adaptive target is
# already the slow trim loop, and two integrators would chase each other.
LANDING_THROTTLE_INTEGRAL_GAIN = 0.0025
LANDING_THROTTLE_INTEGRAL_ZONE_KTS = 8.0
# The final-approach throttle holds total energy, not airspeed alone: height
# below the glidepath counts as speed to add (V dV = g dh, about 16 ft per kt
# at 180 KCAS). Live 2026-10-06 run 3 (30,500 lb, 24-kt headwind) sat 80-150
# ft low at 13 degrees AoA while the speed-only throttle idled at 0.12-0.17,
# because IAS was 1-9 kt fast, and touched down 1.2 km short.
FINAL_ENERGY_HEIGHT_LIMIT_FT = 150.0
# Fast below this AoA, the stick can still trade the extra speed for height,
# so the throttle works on speed alone: live 2026-10-08 run 20 (35,000 lb,
# AoA 11) entered FINAL 109 ft low and 6 kt fast, the height term raised the
# throttle 0.28 -> 0.45, and it reached the 300-ft speed gate 11 kt fast. At
# the AoA limit (run 3, 12.5-13.5 degrees) only thrust can stop the sink.
FINAL_ENERGY_HEIGHT_MIN_AOA_DEG = 12.5
# Path correction on final: descent angle = 2.5 + gain x (angle above the
# threshold - 2.5). At gain 1.5 with a 1-degree floor, a jet 0.7 degrees low
# 3 km out regained only 0.01 degree/s and was still low at the threshold;
# gain 3 levels off when 0.83 degrees low and regains the path before the
# flare (conditions plant: 80-120 ft low at 3.2 km, 28 ft at 150 ft). Above
# the path the flown 1.5 stays: more there dove through the sink guard. The
# low-side gain fades to 1.5 (and the floor to 1 degree) between 200 and
# 100 ft, so the pitch handed to the flare is unchanged.
FINAL_GLIDEPATH_LOW_CORRECTION_GAIN = 3.0
FINAL_GLIDEPATH_HIGH_CORRECTION_GAIN = 1.5
FINAL_GLIDEPATH_MIN_DESCENT_DEG = 0.0
FINAL_GLIDEPATH_LOW_FADE_FT = (100.0, 200.0)
FEET_PER_KT_PER_KT = 0.514444 * 0.514444 / 9.80665 / 0.3048
# Approach speed adds half the measured gust amplitude, capped.
FINAL_GUST_INCREMENT_FRACTION = 0.5
FINAL_GUST_INCREMENT_MAX_KTS = 10.0
# Flare: crab to the last moment, then rudder aligns the nose with the runway.
FLARE_DECRAB_START_AGL_FT = 15.0
FLARE_DECRAB_RUDDER_PER_DEG = 0.03
FLARE_DECRAB_RUDDER_LIMIT = 0.35
LANDING_HEADING_BANK_GAIN = 1.35


class LandingProfileExecutor:
    """Translate the trainer's authoritative phase into bounded flight commands.

    The normal MCP controller remains untouched. This executor owns a dedicated
    landing controller and is usable only after the exact F16LT mission feed has
    supplied a runway.
    """

    def __init__(
        self,
        runway: Runway,
        *,
        traffic_side: str = "left",
        human_reference: HumanLandingReference = DEFAULT_HUMAN_LANDING_REFERENCE,
        departure_terrain_m: float | None = None,
    ) -> None:
        if traffic_side not in {"left", "right"}:
            raise ValueError("traffic_side must be 'left' or 'right'")
        self.runway = runway
        self.traffic_side = traffic_side
        self.side = -1.0 if traffic_side == "left" else 1.0
        self.human_reference = human_reference
        self.touchdown_aimpoint_ft = touchdown_aimpoint_ft(runway.length_m)
        self.departure_terrain_m = (
            departure_terrain_m
            if departure_terrain_m is not None and math.isfinite(departure_terrain_m)
            else None
        )
        max_go_around_agl = max(
            PATTERN_ALTITUDE_AGL_FT,
            45_000.0 - runway.threshold_y_m / FEET_TO_METERS,
        )
        if self.departure_terrain_m is not None:
            terrain_agl_ft = (
                self.departure_terrain_m - runway.threshold_y_m
            ) / FEET_TO_METERS + 1_000.0
            self._go_around_target_agl_ft = clamp(
                max(PATTERN_ALTITUDE_AGL_FT, terrain_agl_ft),
                PATTERN_ALTITUDE_AGL_FT,
                max_go_around_agl,
            )
        else:
            self._go_around_target_agl_ft = PATTERN_ALTITUDE_AGL_FT
        self.airframe = AirframeEstimator()
        self._final_throttle_pid = PID(PIDGains(
            kp=LANDING_THROTTLE_SPEED_GAIN, ki=LANDING_THROTTLE_INTEGRAL_GAIN,
            output_min=0.0, output_max=0.85, integral_min=-0.35, integral_max=0.5,
            derivative_filter_s=0.0,
        ))
        self._human_final_speed = human_reference.metric("final_rollout_reference_kcas")
        human_turn_altitude = human_reference.metric("final_turn_altitude_ft").median
        self._final_turn_target_agl_ft = clamp(human_turn_altitude, 700.0, 900.0)
        self._break_committed = False
        self._break_peak_established = False
        self._break_bank_ceiling: float | None = None
        self._break_pitch_command: float | None = None
        self._last_break_sample: tuple[float, float] | None = None
        self._break_aoa_rate_deg_s = 0.0
        self._break_rollout_complete = False
        self._downwind_established = False
        self._final_turn_started = False
        self._final_speed_kts: float | None = None
        self._last_final_speed_time_s: float | None = None
        self._final_speed_aoa_deg: float | None = None
        self._landing_weight_samples: list[float] = []
        self._landing_weight_lb: float | None = None
        self._landing_weight_source: str | None = None
        self._last_weight_kinematics: tuple[float, float, float] | None = None
        self._weight_stable_since_s: float | None = None
        self._preturn_pitch_command: float | None = None
        self._preturn_rate_integral = 0.0
        self._last_preturn_target_agl_ft: float | None = None
        self._final_turn_pitch_command: float | None = None
        self._last_final_turn_vertical_speed_mps: float | None = None
        self._final_turn_vertical_acceleration_mps2 = 0.0
        self._final_turn_rate_integral = 0.0
        self._final_pitch_command: float | None = None
        self._final_pitch_trim: float | None = None
        self._final_throttle_command: float | None = None
        self._last_flare_sample: tuple[float, float] | None = None
        self._flare_vertical_acceleration_mps2 = 0.0
        self._flare_pitch_command: float | None = None
        self._flare_trim_pitch: float | None = None
        self._rollout_rebound_unloading = False
        self._rollout_rudder_trim = 0.0
        self._rollout_last_heading: tuple[float, float] | None = None
        self._rollout_heading_rate_deg_s = 0.0
        self._rollout_ground_since_s: float | None = None
        self._last_rollout_ground_time_s: float | None = None
        self._runway_braking_latched = False
        self._go_around_reason: str | None = None
        self._go_around_rule: str | None = None
        self._last_guard_reference_kts: float | None = None
        self._last_predicted_rollout_lateral_m: float | None = None
        self._last_guidance: LandingGuidance | None = None
        landing_safety = SafetyGate(
            TargetLimits(
                # A legitimate runway can lie below sea level. Bind this
                # landing-only target floor to its authoritative threshold.
                min_altitude_ft=min(-100.0, runway.threshold_y_m / FEET_TO_METERS - 100.0),
                max_altitude_ft=50_000.0,
                min_airspeed_kts=0.0,
                max_airspeed_kts=600.0,
            ),
            landing_mode=True,
        )
        self.controller = FlightController(
            ControllerConfig(
                max_bank_deg=65.0,
                max_roll_command=0.45,
                max_climb_mps=10.0,
                max_descent_mps=12.0,
                # The generic 0.8 heading-to-bank gain starts unloading more
                # than 55 degrees before a 45-degree final-turn target.  The
                # recorded miss crossed centerline still 28 degrees short.
                # Keep the pattern bank on longer while preserving the exact
                # phase bank limits below.
                heading_bank_gain=LANDING_HEADING_BANK_GAIN,
                roll_gain=0.95,
                roll_rate_damping=0.42,
                vertical_speed_gain=0.06,
                pitch_gain=1.1,
                # The latest live pass established a second measured plateau:
                # 214 KCAS at 0.32 throttle for a 200-KCAS target.  Lower trim
                # removes that steady positive error and gets the jet inside
                # the qualified-human 205-KCAS final-turn ceiling before the
                # perch instead of trying to tighten a 45-degree turn while fast.
                throttle_trim=LANDING_THROTTLE_TRIM,
                throttle_speed_gain=LANDING_THROTTLE_SPEED_GAIN,
                # Proportional-only and undamped, as live-flown, until learned
                # trim and damping are evaluated for the pattern
                # (planning/todo.md, phase 2).
                throttle_speed_integral_gain=0.0,
                pitch_rate_damping=0.0,
                vertical_speed_integral_gain=0.0,
                pitch_slew_per_s=1.1,
                roll_slew_per_s=0.8,
                throttle_slew_per_s=0.65,
                bank_pitch_feedforward=0.14,
            ),
            safety=landing_safety,
        )

    @property
    def last_guidance(self) -> LandingGuidance | None:
        return self._last_guidance

    @property
    def go_around_reason(self) -> str | None:
        return self._go_around_reason

    def reference_context(self) -> dict[str, object]:
        """Describe exact overlay authority and bounded human refinements."""

        return {
            "go_around_rules": rules_summary(),
            "authority": {
                "trainer": "F16LT v0.3.0 embedded grader",
                "overlay": "f16_landing_grading_overlay.lua",
                "precedence": "exact overlay targets override human aggregates",
            },
            "exact_overlay_targets": {
                "pattern_altitude_agl_ft": PATTERN_ALTITUDE_AGL_FT,
                "downwind_spacing_nm": DOWNWIND_SPACING_NM,
                "downwind_airspeed_kcas": DOWNWIND_AIRSPEED_KTS,
                "final_turn_altitude_agl_ft": FINAL_TURN_ALTITUDE_AGL_FT,
                "final_turn_bank_deg": FINAL_TURN_BANK_DEG,
                "final_turn_aoa_deg": FINAL_TURN_AOA_DEG,
                "final_glidepath_deg": FINAL_GLIDEPATH_DEG,
                "touchdown_ideal_zone_ft": [
                    self.touchdown_aimpoint_ft - TOUCHDOWN_AIMPOINT_HALF_LENGTH_FT,
                    self.touchdown_aimpoint_ft + TOUCHDOWN_AIMPOINT_HALF_LENGTH_FT,
                ],
                "runway_length_m": round(self.runway.length_m, 1),
                "break_start_m": round(self.break_start_m, 1),
                "touchdown_aoa_deg": TOUCHDOWN_TARGET_AOA_DEG,
                "aerobrake_pitch_deg": AEROBRAKE_TARGET_PITCH_DEG,
            },
            "controller_refinements": {
                "final_turn_target_agl_ft": round(self._final_turn_target_agl_ft),
                "reason": (
                    "qualified-human median bounded to the overlay's 700-900 ft ideal window"
                ),
                "phase_transition_guard": (
                    "trainer PERCH/FINAL_TURN is accepted only after reciprocal heading, "
                    "1.2-nm spacing, bank, and energy capture"
                ),
                "upwind_closed_break": (
                    "trainer UPWIND starts a traffic-side closed break; UPWIND reached "
                    "after final remains a latched safe climb-out"
                ),
                "downwind_energy_control": (
                    f"landing-specific {LANDING_THROTTLE_TRIM:.2f} throttle trim and "
                    f"{LANDING_THROTTLE_SPEED_GAIN:.3f} speed gain; calibrated against "
                    "the live 214-KCAS/0.32-throttle plateau; a "
                    f"{DOWNWIND_SPACING_INTERCEPT_GAIN:.0f}-degree-per-NM intercept "
                    "recaptures exact 1.2-NM spacing before the perch"
                ),
                "break_rollout_control": (
                    f"retain up to {BREAK_ROLLOUT_MAX_BANK_DEG:.0f}-degree bank with "
                    f"{BREAK_ROLLOUT_HEADING_LEAD_DEG:.0f}-degree rollout lead until "
                    f"within {BREAK_ROLLOUT_RELEASE_DEG:.0f} degrees of reciprocal; "
                    "bounded by qualified non-WAZE downwind spacing; "
                    f"after the graded peak, unload to {BREAK_ALTITUDE_PROTECT_MAX_BANK_DEG:.0f} "
                    "degrees for low-altitude, high-sink, or high-AoA recovery"
                ),
                "final_turn_lineup_control": (
                    "speed- and spacing-derived tangent radius with signed lineup correction "
                    "that reverses correction after centerline crossing; "
                    f"normally bounded by the grader and capped at "
                    f"{FINAL_TURN_MAX_CAPTURE_BANK_DEG:.0f} degrees only for recovery, "
                    "then evaluated through the grader's dual final-entry gate"
                ),
                "final_turn_vertical_control": (
                    f"pre-perch target tapers to {FINAL_TURN_ENTRY_AGL_FT:.0f} ft AGL; "
                    f"final-turn sink demand is capped at "
                    f"{FINAL_TURN_MAX_DESCENT_MPS / FEET_TO_METERS * 60.0:.0f} fpm with "
                    "AoA, anticipated bank-lift, vertical-acceleration, and inertial "
                    "flight-path feedback strengthened by the eleventh live trace; "
                    "low-entry lift preload precedes full bank; altitude recovery takes "
                    "priority over moderate AoA trim, then "
                    f"worsening sink unloads bank from "
                    f"{abs(FINAL_TURN_SOFT_SINK_FPM):.0f} to "
                    f"{abs(FINAL_TURN_RECOVERY_SINK_FPM):.0f} fpm"
                ),
                "rollout_braking": (
                    "normally brake below 95 kt; up to "
                    f"{ROLLOUT_EARLY_BRAKE_MAX_KTS:.0f} kt, require 0.5 seconds "
                    "of settled ground telemetry and brake when the "
                    "weight-scaled stopping estimate (brake-torque limited; "
                    f"{ROLLOUT_BRAKE_DECEL_MPS2:.1f} m/s2 at 30,000 lb) plus "
                    "response and 200 m reserve reaches the remaining runway; "
                    "release aerobrake pitch and hold wheel braking while ground "
                    "contact remains valid"
                ),
                "flare_control": (
                    "continuous sink schedule toward 0.8 m/s at gear contact, "
                    "using approach trim, vertical-acceleration lead, and pitch slew; "
                    "no late AoA integral or added aft-stick bias after contact"
                ),
                "go_around_control": (
                    "latched runway-heading recovery with climb-rate pitch/power "
                    "limiting above 2500 fpm and a stabilized pattern-altitude handoff"
                ),
                "final_speed_model": (
                    "F16LT weight/AoA schedule when available; unknown-weight turns "
                    "use the qualified 205-KCAS upper target to retain lift margin; "
                    "unknown-weight final starts at the qualified median and adapts "
                    "at up to 2 KCAS/s from filtered, nearly wings-level AoA"
                ),
            },
            "human_reference": self.human_reference.controller_context(),
        }

    def reset(self) -> None:
        self.controller.reset()
        self.airframe.reset()
        self._final_throttle_pid.reset()
        self._break_committed = False
        self._break_peak_established = False
        self._break_bank_ceiling = None
        self._break_pitch_command = None
        self._last_break_sample = None
        self._break_aoa_rate_deg_s = 0.0
        self._break_rollout_complete = False
        self._downwind_established = False
        self._final_turn_started = False
        self._final_speed_kts = None
        self._last_final_speed_time_s = None
        self._final_speed_aoa_deg = None
        self._landing_weight_samples.clear()
        self._landing_weight_lb = None
        self._landing_weight_source = None
        self._last_weight_kinematics = None
        self._weight_stable_since_s = None
        self._preturn_pitch_command = None
        self._preturn_rate_integral = 0.0
        self._last_preturn_target_agl_ft = None
        self._final_turn_pitch_command = None
        self._last_final_turn_vertical_speed_mps = None
        self._final_turn_vertical_acceleration_mps2 = 0.0
        self._final_turn_rate_integral = 0.0
        self._final_pitch_command = None
        self._final_pitch_trim = None
        self._final_throttle_command = None
        self._last_flare_sample = None
        self._flare_vertical_acceleration_mps2 = 0.0
        self._flare_pitch_command = None
        self._flare_trim_pitch = None
        self._rollout_rebound_unloading = False
        self._rollout_rudder_trim = 0.0
        self._rollout_last_heading = None
        self._rollout_heading_rate_deg_s = 0.0
        self._rollout_ground_since_s = None
        self._last_rollout_ground_time_s = None
        self._runway_braking_latched = False
        self._go_around_reason = None
        self._go_around_rule = None
        self._last_guard_reference_kts = None
        self._last_guidance = None

    def update(
        self,
        telemetry: Telemetry,
        mission: MissionState,
        *,
        dt: float,
    ) -> AxisCommand:
        self.airframe.update(telemetry)
        self._observe_rollout_ground(telemetry, mission.phase)
        guidance = self.guidance(telemetry, mission)
        if guidance.control_stage in {"BREAK_ENTRY", "CLOSED_BREAK_ENTRY", "BREAK"}:
            self._break_bank_ceiling = min(
                guidance.max_bank_deg,
                guidance.max_bank_deg if self._break_bank_ceiling is None
                else self._break_bank_ceiling,
            )
            guidance = replace(guidance, max_bank_deg=self._break_bank_ceiling)
        if (
            guidance.control_stage in {"TOUCHDOWN", "ROLLOUT", "STOPPED"}
            and guidance.wheel_brake
            and (telemetry.ground_speed_kts or 0.0) > 95.0
        ):
            self._runway_braking_latched = True
        self._last_guidance = guidance
        command = self.controller.update(
            telemetry,
            guidance.directive,
            dt=dt,
            max_bank_deg=guidance.max_bank_deg,
            heading_bank_gain=(
                FINAL_CAPTURE_HEADING_BANK_GAIN
                if guidance.control_stage == "FINAL_TURN"
                else (
                    FINAL_APPROACH_HEADING_BANK_GAIN
                    if guidance.control_stage in {"FINAL", "SHORT_FINAL", "FLARE"}
                    else (
                        course_hold_bank_gain(telemetry, LANDING_HEADING_BANK_GAIN)
                        if guidance.control_stage in COURSE_HOLD_STAGES
                        else None
                    )
                )
            ),
        )
        command = AxisCommand(
            pitch=command.pitch,
            roll=command.roll,
            rudder=command.rudder,
            throttle=command.throttle,
            gear_down=guidance.gear_down,
            wheel_brake=guidance.wheel_brake,
        )
        if guidance.control_stage == "GO_AROUND":
            command = self._go_around_command(telemetry, command)
        elif guidance.control_stage in {
            "BREAK_ENTRY", "CLOSED_BREAK_ENTRY", "BREAK", "BREAK_ROLLOUT",
        }:
            command = self._break_vertical_command(telemetry, command, dt=dt)
        elif guidance.control_stage == "FINAL_TURN":
            command = self._final_turn_vertical_command(
                telemetry,
                command,
                guidance,
                dt=dt,
            )
        elif (
            guidance.control_stage == "DOWNWIND"
            and guidance.target_agl_ft < PATTERN_ALTITUDE_AGL_FT
        ):
            command = self._preturn_vertical_command(
                telemetry,
                command,
                guidance,
                dt=dt,
            )
        elif guidance.control_stage in {"FINAL", "SHORT_FINAL"}:
            command = self._final_approach_command(telemetry, command, guidance, dt=dt)
        elif guidance.control_stage == "FLARE":
            command = self._flare_command(telemetry, command, guidance, dt=dt)
        elif guidance.control_stage in {"TOUCHDOWN", "ROLLOUT", "STOPPED"}:
            command = self._rollout_command(telemetry, guidance)
        return command.bounded()

    @property
    def break_start_m(self) -> float:
        """Along-runway break point: earlier on a short runway, at most 1,200 m."""
        return min(1200.0, self.runway.length_m * 0.35)

    def guidance(self, telemetry: Telemetry, mission: MissionState) -> LandingGuidance:
        situation = runway_situation(
            self.runway,
            telemetry,
            target_glidepath_deg=FINAL_GLIDEPATH_DEG,
            touchdown_aimpoint_ft=self.touchdown_aimpoint_ft,
            touchdown_half_length_ft=TOUCHDOWN_AIMPOINT_HALF_LENGTH_FT,
        )
        geometry = situation.geometry
        phase = mission.phase
        ground_speed_kts = telemetry.ground_speed_kts or telemetry.ias_kts
        self._observe_landing_weight(telemetry, mission, phase, geometry)
        # Always evaluated: it also records the speed reference for diagnostics.
        stability_failure = self._unstable_final_reason(telemetry, geometry, phase)
        if self._go_around_reason is None:
            # The grader's touch-and-go phase gate is later than the first
            # clear airborne sample, so the bounce rule stops ground commands
            # immediately. See landing_decisions.GO_AROUND_RULES.
            decision = go_around_decision(LandingFacts(
                phase=phase,
                radar_agl_ft=None if telemetry.agl_m is None else telemetry.agl_m / FEET_TO_METERS,
                approach_reached_final=self._final_speed_kts is not None,
                unstable_final_reason=stability_failure,
                remaining_runway_m=(
                    self.runway.length_m - geometry.along_m if geometry.along_m > 0.0 else None
                ),
                height_above_runway_ft=(
                    gate_height_ft(self.runway, telemetry) if geometry.along_m < 0.0 else None
                ),
                threshold_glidepath_deg=(
                    geometry.glidepath_deg if geometry.along_m < 0.0 else None
                ),
                predicted_touchdown_along_m=self._predicted_touchdown_along_m(
                    telemetry, geometry,
                ),
                stopping_distance_m=(
                    None if ground_speed_kts is None
                    else stopping_distance_m(
                        ground_speed_kts / MPS_TO_KNOTS, airborne=True,
                        mass_kg=self.airframe.gross_mass_kg,
                        slope_percent=self.runway.slope_percent,
                    )
                ),
            ))
            if decision is not None:
                self._go_around_rule, self._go_around_reason = decision
        target_agl = PATTERN_ALTITUDE_AGL_FT
        target_aoa: float | None = None
        heading = self.runway.heading_deg
        speed = 320.0
        max_bank = 15.0
        gear_down: bool | None = None
        wheel_brake = False
        stage = phase

        if self._go_around_reason is not None:
            # A missed approach is a latched safety state. Keep flying the
            # runway heading and climb back to pattern altitude. The live
            # harness disarms only after pitch, bank, and vertical speed have
            # stabilized; do not hand a high-energy zoom climb to the pilot.
            stage = "GO_AROUND"
            heading = (
                self.runway.heading_deg + self.wind_correction_deg(telemetry)
            ) % 360.0
            speed = 200.0
            max_bank = 15.0
            gear_down = None
            target_agl = self._go_around_target_agl_ft
        elif phase in {"SEARCH", "ARMING"}:
            stage = "INITIAL_CAPTURE"
            heading = self._initial_heading(telemetry, geometry)
        elif phase == "INITIAL":
            if geometry.along_m >= self.break_start_m:
                self._break_committed = True
            if not self._break_committed:
                heading = self._initial_heading(telemetry, geometry)
            if self._break_committed:
                stage = "BREAK_ENTRY"
                heading = (
                    self.runway.reciprocal_deg
                    - self.side * BREAK_DIRECTION_BIAS_DEG
                ) % 360.0
                speed = 220.0
                max_bank = self._break_bank_limit(telemetry)
        elif phase == "UPWIND":
            # The embedded trainer retains circuit membership after an Initial
            # fly-through and waits for the exact closed-break detector:
            # greater than 40 degrees bank and greater than five degrees of
            # heading change from runway heading. Command the same traffic-side
            # break target used by INITIAL/BREAK instead of falling through to
            # the former runway-heading/320-KCAS default.
            stage = "CLOSED_BREAK_ENTRY"
            self._break_committed = True
            heading = (
                self.runway.reciprocal_deg
                - self.side * BREAK_DIRECTION_BIAS_DEG
            ) % 360.0
            speed = 220.0
            max_bank = self._break_bank_limit(telemetry)
            if telemetry.ias_kts is not None and telemetry.ias_kts <= 280.0:
                gear_down = True
        elif phase == "BREAK":
            stage = "BREAK"
            self._break_committed = True
            # A reciprocal target is sign-ambiguous after angle wrapping. The
            # former 0.1-degree tie-break was smaller than normal heading/track
            # variation: on the 2026-08-08 live pass it selected a right break
            # after a left pattern was requested. Carry a deliberate ten-degree
            # bias through the break, then let DOWNWIND capture the exact
            # reciprocal and 1.2-nm spacing.
            heading = (
                self.runway.reciprocal_deg
                - self.side * BREAK_DIRECTION_BIAS_DEG
            ) % 360.0
            speed = 220.0
            max_bank = self._break_bank_limit(telemetry)
            if telemetry.ias_kts is not None and telemetry.ias_kts <= 280.0:
                gear_down = True
        elif phase == "DOWNWIND":
            heading = self._downwind_capture_heading(geometry, telemetry)
            speed = self._downwind_speed_kts(telemetry)
            current_heading = (
                self.runway.reciprocal_deg
                if telemetry.heading_deg is None
                else telemetry.heading_deg
            )
            heading_error = abs(angle_diff(current_heading, self.runway.reciprocal_deg))
            if (
                self._break_committed
                and not self._break_rollout_complete
                and heading_error > BREAK_ROLLOUT_RELEASE_DEG
            ):
                # F16LT changes BREAK -> DOWNWIND once bank is below 30
                # degrees, not once reciprocal heading is captured.  Dropping
                # immediately to 25 degrees let the live jet drift from 0.99
                # to 1.53 NM.  Preserve a bounded 45-degree continuation until
                # the remaining turn is within the tighter rollout release.
                stage = "BREAK_ROLLOUT"
                heading = (
                    heading + self.side * BREAK_ROLLOUT_HEADING_LEAD_DEG
                ) % 360.0
                max_bank = BREAK_ROLLOUT_MAX_BANK_DEG
                lift_bank = self._turn_lift_bank_limit_deg(telemetry, BREAK_AOA_SOFT_LIMIT_DEG)
                if lift_bank is not None:
                    max_bank = min(max_bank, lift_bank)
            else:
                self._break_rollout_complete = True
                stage = "DOWNWIND"
                max_bank = DOWNWIND_CAPTURE_MAX_BANK_DEG
                if abs(geometry.lateral_m) >= self.runway.width_m:
                    # Complete a shallow altitude taper before the perch, then
                    # leave the last quarter-pattern-width to arrest sink.  The
                    # eighth live pass instead carried an open-loop descent bias
                    # all the way to roll-in and reached 49 degrees bank before
                    # vertical lift had stabilized.  The long downwind mean
                    # remains centered inside the grader's pattern-altitude band.
                    downwind_progress = -geometry.along_m / abs(geometry.lateral_m)
                    prep_progress = clamp(
                        (downwind_progress - FINAL_TURN_PREP_START_PROGRESS)
                        / (FINAL_TURN_PREP_END_PROGRESS - FINAL_TURN_PREP_START_PROGRESS),
                        0.0,
                        1.0,
                    )
                    target_agl = PATTERN_ALTITUDE_AGL_FT - prep_progress * (
                        PATTERN_ALTITUDE_AGL_FT - FINAL_TURN_ENTRY_AGL_FT
                    )
            if telemetry.ias_kts is not None and telemetry.ias_kts <= 280.0:
                gear_down = True
            if self._downwind_capture_ready(telemetry, geometry):
                self._downwind_established = True
        elif phase in {"PERCH", "FINAL_TURN"}:
            if self._downwind_capture_ready(telemetry, geometry):
                self._downwind_established = True
            if self._downwind_established and not self._final_turn_started:
                # Only hold a high aircraft on extended downwind while still in
                # PERCH; once FINAL_TURN is active, enter turn recovery rather
                # than pushing forward stick in DOWNWIND_CAPTURE.
                self._final_turn_started = (
                    phase == "FINAL_TURN"
                    or self._final_turn_entry_ready(telemetry, geometry)
                )
            if not self._final_turn_started:
                # F16LT's position-only perch gate can fire while the break is
                # still rolling toward downwind. On the 2026-08-08 live pass
                # it reported FINAL_TURN at 350 degrees for RWY 13, 42 degrees
                # before reciprocal capture. A shortest-angle command then
                # reversed the requested left pattern and flew parallel to the
                # runway 2.8 nm away. Retain local downwind capture until the
                # aircraft has actually established the overlay's pattern.
                stage = "DOWNWIND_CAPTURE"
                heading = self._downwind_capture_heading(geometry, telemetry)
                speed = self._downwind_speed_kts(telemetry)
                max_bank = DOWNWIND_CAPTURE_MAX_BANK_DEG
                gear_down = True
                if self._break_rollout_complete:
                    # An extended downwind holds the turn-entry height it
                    # already descended to.
                    target_agl = FINAL_TURN_ENTRY_AGL_FT
            else:
                stage = "FINAL_TURN"
                # Lead the rollout toward runway heading.  Signed lineup is
                # essential here: after a centerline crossing it reverses the
                # correction immediately.  If the aircraft crosses to the far
                # side of centerline (e.g. under a strong crosswind) before
                # phase transitions to FINAL, apply the bounded centerline
                # recapture intercept instead of a 0.25x lineup lead that
                # flies nearly parallel to the runway.
                spacing_on_pattern_side_m = geometry.lateral_m * self.side
                course_offset = self._final_turn_course_offset_deg(telemetry)
                if spacing_on_pattern_side_m < -self.runway.width_m * 0.5 and course_offset < 45.0:
                    lookahead_m = max(
                        FINAL_CENTERLINE_LOOKAHEAD_M,
                        situation.touchdown_aimpoint_m - geometry.along_m,
                    )
                    pos_intercept_deg = math.degrees(
                        math.atan2(-geometry.lateral_m, lookahead_m)
                    )
                    track_error_deg = situation.runway_track_error_deg or 0.0
                    intercept = clamp(
                        pos_intercept_deg * FINAL_CENTERLINE_POSITION_GAIN
                        - track_error_deg * FINAL_CENTERLINE_DRIFT_GAIN,
                        -FINAL_TURN_ROLLOUT_LEAD_LIMIT_DEG,
                        FINAL_TURN_ROLLOUT_LEAD_LIMIT_DEG,
                    )
                else:
                    lineup = geometry.lineup_deg or 0.0
                    intercept = clamp(
                        -lineup * FINAL_TURN_ROLLOUT_LEAD_GAIN,
                        -FINAL_TURN_ROLLOUT_LEAD_LIMIT_DEG,
                        FINAL_TURN_ROLLOUT_LEAD_LIMIT_DEG,
                    )
                heading = (
                    self.runway.heading_deg + intercept + self.wind_correction_deg(telemetry)
                ) % 360.0
                target_aoa = FINAL_TURN_AOA_DEG
                # AoA in bank cannot infer the wings-level landing speed. The
                # 190-KCAS trial sustained the 14-degree AoA guard and lost
                # its altitude margin before alignment. Retain the qualified
                # upper target until a stable weight estimate is available.
                speed = self._final_turn_speed_kts(
                    self._on_speed_target(telemetry, target_aoa),
                    course_offset,
                )
                if self._landing_weight_lb is None:
                    speed = self._human_final_speed.maximum
                max_bank = self._final_turn_bank_limit(
                    telemetry, geometry, target_heading_deg=heading,
                )
                gear_down = True
                heading_offset = course_offset
                target_agl, _ = self._final_turn_altitude_schedule(heading_offset)
                if heading_offset < 90.0:
                    range_m = math.hypot(geometry.along_m, geometry.lateral_m)
                    glidepath_agl = (
                        math.tan(math.radians(FINAL_GLIDEPATH_DEG))
                        * range_m
                        / FEET_TO_METERS
                    )
                    target_agl = max(glidepath_agl, target_agl)
                speed = self._final_turn_energy_speed_kts(telemetry, speed, target_agl)
        elif phase in {"FINAL", "SHORT_FINAL"}:
            stage = "FINAL"
            target_aoa = FINAL_TURN_AOA_DEG
            # Fly toward the 1,000-ft aiming point instead of multiplying the
            # angular bearing to the threshold.  The latter becomes singular
            # near the threshold and drove the replay across centerline before
            # reversing.  A bounded forward lookahead remains defined after
            # threshold crossing and converges position as well as heading.
            centerline_lookahead_m = max(
                FINAL_CENTERLINE_LOOKAHEAD_M,
                situation.touchdown_aimpoint_m - geometry.along_m,
            )
            position_intercept_deg = math.degrees(
                math.atan2(-geometry.lateral_m, centerline_lookahead_m)
            )
            track_error_deg = situation.runway_track_error_deg or 0.0
            intercept = clamp(
                position_intercept_deg * FINAL_CENTERLINE_POSITION_GAIN
                - track_error_deg * FINAL_CENTERLINE_DRIFT_GAIN,
                -FINAL_CENTERLINE_INTERCEPT_LIMIT_DEG,
                FINAL_CENTERLINE_INTERCEPT_LIMIT_DEG,
            )
            heading = (
                self.runway.heading_deg + intercept + self.wind_correction_deg(telemetry)
            ) % 360.0
            speed = self._final_approach_speed_target(telemetry, target_aoa)
            # Field-relative, not radar AGL: terrain under the jet must not move gates.
            height_ft = gate_height_ft(self.runway, telemetry)
            heading_error = abs(
                angle_diff(
                    heading if telemetry.heading_deg is None else telemetry.heading_deg,
                    self.runway.heading_deg,
                )
            )
            # The grader can award FINAL on a centerline crossing while the
            # aircraft is still banked.  The latest pass crossed with 40
            # degrees of heading still to turn; dropping to 30 degrees then
            # widened the radius and let lateral velocity build a ten-width
            # overshoot.  Keep turn authority until heading capture, then
            # taper quickly inside the last 15 degrees.
            needs_capture_authority = (
                height_ft is not None
                and height_ft > 300.0
                and (
                    heading_error > 8.0
                    or abs(geometry.lateral_m) > self.runway.width_m * 0.5
                )
            )
            if needs_capture_authority:
                capture_heading_error = abs(
                    angle_diff(
                        heading if telemetry.heading_deg is None else telemetry.heading_deg, heading
                    )
                )
                max_bank = min(
                    FINAL_CAPTURE_MAX_BANK_DEG,
                    max(8.0, capture_heading_error * FINAL_CAPTURE_BANK_PER_DEG),
                )
            else:
                max_bank = 15.0
            if height_ft is not None and height_ft <= GO_AROUND_GATE_AGL_FT:
                # A valid rollout must not immediately command a 45-degree
                # recapture below the final phase's 25-degree stability gate.
                # Leave five degrees for the measured roll response.
                max_bank = min(max_bank, 20.0)
            gear_down = True
            # Once the threshold is crossed, distance flown beyond it must not
            # become a new positive approach range. That would command a climb
            # after a missed touchdown. Retain lateral distance only so a small
            # centerline correction cannot create a large altitude target.
            range_m = math.hypot(min(geometry.along_m, 0.0), geometry.lateral_m)
            target_agl = max(
                35.0,
                math.tan(math.radians(FINAL_GLIDEPATH_DEG))
                * range_m
                / FEET_TO_METERS,
            )
            if phase == "SHORT_FINAL":
                stage = "SHORT_FINAL"
            if height_ft is not None and height_ft <= 50.0:
                stage = "FLARE"
                flare_progress = clamp((50.0 - height_ft) / 40.0, 0.0, 1.0)
                target_aoa = FINAL_TURN_AOA_DEG + (
                    TOUCHDOWN_TARGET_AOA_DEG - FINAL_TURN_AOA_DEG
                ) * flare_progress
                # The aircraft continues forward while the flare arrests the
                # 2.5-degree descent and converges on 13 degrees AoA.  A path
                # aimed at the touchdown point itself therefore lands long.
                # The DCS-calibrated full-pattern replay landed 505 ft beyond
                # the 1,000-ft target when the flare path was aimed at that
                # target. Aim the shallow flare path just before the threshold
                # so the ensuing flare travel converges inside the target zone while
                # keeping the grader's 1,000-ft target authoritative.
                aiming_point_m = (
                    self.touchdown_aimpoint_ft - FLARE_FLOAT_ALLOWANCE_FT
                ) * FEET_TO_METERS
                remaining_m = max(0.0, aiming_point_m - geometry.along_m)
                target_agl = math.tan(math.radians(1.3)) * remaining_m / FEET_TO_METERS
        elif phase == "TOUCHDOWN":
            stage = "TOUCHDOWN"
            heading = self.runway.heading_deg
            speed = 100.0
            max_bank = 5.0
            gear_down = True
        elif phase == "ROLLOUT":
            stage = "ROLLOUT"
            heading = self.runway.heading_deg
            speed = 20.0
            max_bank = 5.0
            gear_down = True
            ground_speed = telemetry.ground_speed_kts or telemetry.ias_kts or 0.0
            wheel_brake = self._rollout_wheel_brake(telemetry, geometry, ground_speed)
        elif phase == "DEBRIEF":
            # The grader also finishes at 30 kt or after its rollout timer.
            # Keep braking until the aircraft has actually come to a stop.
            ground_speed = telemetry.ground_speed_kts
            if ground_speed is None:
                ground_speed = telemetry.ias_kts or 0.0
            stage = "STOPPED" if ground_speed <= 1.0 else "ROLLOUT"
            heading = self.runway.heading_deg
            speed = 0.0
            max_bank = 5.0
            gear_down = True
            wheel_brake = self._rollout_wheel_brake(telemetry, geometry, ground_speed)

        if stage in TRAFFIC_TURN_STAGES:
            heading = self._traffic_direction_heading(telemetry, heading)
        altitude_ft = self.runway.threshold_y_m / FEET_TO_METERS + target_agl
        directive = FlightDirective(
            heading_deg=heading,
            altitude_ft=altitude_ft,
            airspeed_kts=speed,
            rationale=f"{PROFILE_NAME}: {stage}",
            source="codex-mission-profile",
        )
        return LandingGuidance(
            trainer_phase=phase,
            control_stage=stage,
            directive=directive,
            max_bank_deg=max_bank,
            gear_down=gear_down,
            wheel_brake=wheel_brake,
            geometry=geometry,
            situation=situation,
            target_agl_ft=target_agl,
            target_aoa_deg=target_aoa,
            landing_weight_lb=self._landing_weight_lb,
            landing_weight_source=self._landing_weight_source,
            go_around_reason=self._go_around_reason,
            stabilized_reference_kts=self._last_guard_reference_kts,
            predicted_rollout_lateral_m=self._last_predicted_rollout_lateral_m,
            airframe={
                **self.airframe.summary(self.runway.heading_deg),
                "gust_increment_kts": round(self._gust_increment_kts(), 1),
                "final_throttle_trim": round(
                    LANDING_THROTTLE_TRIM + self._final_throttle_pid.integral, 3,
                ),
            },
        )

    def _break_bank_limit(self, telemetry: Telemetry) -> float:
        """Honor the peak-bank reference, then unload to protect pattern altitude."""

        reference_bank = clamp(break_reference_bank_deg(telemetry.ias_kts), 41.0, 74.0)
        current_bank = abs(math.degrees(telemetry.bank_rad or 0.0))
        if current_bank >= max(
            41.0,
            reference_bank - BREAK_PEAK_CAPTURE_TOLERANCE_DEG,
        ):
            self._break_peak_established = True

        # Field-relative, not radar AGL: terrain under the jet must not move gates.
        height_ft = gate_height_ft(self.runway, telemetry)
        vertical_speed_fpm = (
            0.0
            if telemetry.vertical_speed_mps is None
            else telemetry.vertical_speed_mps / FEET_TO_METERS * 60.0
        )
        aoa_deg = None if telemetry.aoa_rad is None else math.degrees(telemetry.aoa_rad)
        altitude_protection_needed = (
            (height_ft is not None and height_ft < BREAK_ALTITUDE_PROTECT_AGL_FT)
            or vertical_speed_fpm < BREAK_ALTITUDE_PROTECT_SINK_FPM
            or (aoa_deg is not None and aoa_deg > BREAK_ALTITUDE_PROTECT_AOA_DEG)
        )
        if self._break_peak_established and altitude_protection_needed:
            reference_bank = min(reference_bank, BREAK_ALTITUDE_PROTECT_MAX_BANK_DEG)
        if self._break_bank_ceiling is not None:
            reference_bank = min(reference_bank, self._break_bank_ceiling)
        # A heavy jet decelerating through the break runs out of lift: live
        # 2026-10-08 at 35,000 lb held 56 degrees down to 228 KCAS at 13.6
        # degrees AoA (about 51 degrees available) and sank 2,200 fpm.
        lift_bank = self._turn_lift_bank_limit_deg(telemetry, BREAK_AOA_SOFT_LIMIT_DEG)
        if lift_bank is not None:
            reference_bank = min(reference_bank, lift_bank)
        return reference_bank

    def _break_vertical_command(
        self, telemetry: Telemetry, base: AxisCommand, *, dt: float,
    ) -> AxisCommand:
        """Damp the measured AoA oscillation before it becomes a second pull."""
        if telemetry.aoa_rad is None:
            return base
        now = telemetry.model_time
        aoa_deg = math.degrees(telemetry.aoa_rad)
        previous = self._last_break_sample
        if previous is not None:
            elapsed = now - previous[0]
            if elapsed == 0.0 and self._break_pitch_command is not None:
                return replace(base, pitch=self._break_pitch_command)
            if 0.0 < elapsed <= 0.25:
                rate = (aoa_deg - previous[1]) / elapsed
                self._break_aoa_rate_deg_s += elapsed / (0.35 + elapsed) * (
                    rate - self._break_aoa_rate_deg_s
                )
                dt = elapsed
            else:
                self._break_aoa_rate_deg_s = 0.0
                self._break_pitch_command = None
        self._last_break_sample = (now, aoa_deg)
        forecast = aoa_deg + max(0.0, self._break_aoa_rate_deg_s) * BREAK_AOA_PREDICTION_S
        bank = telemetry.bank_rad or 0.0
        roll_rate = (
            telemetry.angular_velocity_rps.x if telemetry.angular_velocity_rps is not None else 0.0
        )
        anticipated_bank = clamp(
            bank + roll_rate * BREAK_ROLL_LIFT_LEAD_S, -math.radians(74), math.radians(74),
        )
        lift_lead = clamp(
            self.controller.config.bank_pitch_feedforward * (
                1.0 / max(math.cos(anticipated_bank), 0.35)
                - 1.0 / max(math.cos(bank), 0.35)
            ),
            -BREAK_ROLL_LIFT_LEAD_LIMIT,
            BREAK_ROLL_LIFT_LEAD_LIMIT,
        )
        requested = (
            base.pitch
            + lift_lead
            - self._break_aoa_rate_deg_s * BREAK_AOA_RATE_DAMPING
            - max(0.0, forecast - BREAK_AOA_SOFT_LIMIT_DEG) * BREAK_AOA_EXCESS_GAIN
        )
        # A falling AoA must not generate another abrupt compensating pull.
        requested = min(requested, base.pitch + max(0.0, lift_lead) + 0.10)
        requested = clamp(requested, -0.25, 0.65)
        previous_pitch = (
            base.pitch if self._break_pitch_command is None else self._break_pitch_command
        )
        pitch = previous_pitch + clamp(
            requested - previous_pitch,
            -BREAK_PITCH_SLEW_PER_S * dt,
            BREAK_PITCH_SLEW_PER_S * dt,
        )
        self._break_pitch_command = pitch
        return replace(base, pitch=pitch)

    def _final_turn_altitude_schedule(self, course_offset_deg: float) -> tuple[float, float]:
        """Continuous height and slope through the unchanged three turn targets."""
        progress = clamp(course_offset_deg / 90.0, 0.0, 2.0)
        # The two straight segments abruptly increased sink demand at midturn.
        # A single quadratic passes through 250 ft, the qualified midpoint,
        # and 1280 ft without that change in slope or an added altitude bump.
        curvature = (FINAL_TURN_ENTRY_AGL_FT - 2.0 * self._final_turn_target_agl_ft + 250.0) / 2.0
        slope = self._final_turn_target_agl_ft - 250.0 - curvature
        return (
            250.0 + slope * progress + curvature * progress * progress,
            (slope + 2.0 * curvature * progress) / 90.0,
        )

    def _final_turn_course_offset_deg(self, telemetry: Telemetry) -> float:
        """Measure trajectory progress; a banked F-16's nose leads its track."""
        velocity = telemetry.velocity_mps
        if velocity is not None and math.hypot(velocity.x, velocity.z) >= 0.5:
            course_deg = math.degrees(math.atan2(velocity.z, velocity.x))
        else:
            course_deg = (
                self.runway.reciprocal_deg
                if telemetry.heading_deg is None else telemetry.heading_deg
            )
        return abs(angle_diff(course_deg, self.runway.heading_deg))

    def _final_turn_bank_limit(
        self,
        telemetry: Telemetry,
        geometry: RunwayGeometry,
        *,
        target_heading_deg: float | None = None,
    ) -> float:
        """Choose a turn radius that is tangent to centerline, then roll out early.

        A fixed 45-degree bank only has the right radius at one combination of
        speed and downwind spacing.  The last live pass was still at 215 KCAS;
        its turn radius was wider than half the 1.12-NM spacing, so it reached
        centerline with 40 degrees of heading still to turn.  This computes the
        coordinated bank required by the live runway-relative geometry and
        tapers it before the crossing to account for roll response.
        """

        current_heading = (
            self.runway.reciprocal_deg
            if telemetry.heading_deg is None else telemetry.heading_deg
        )
        heading_offset = abs(angle_diff(current_heading, self.runway.heading_deg))
        course_offset = self._final_turn_course_offset_deg(telemetry)
        entry_height_ft = (
            None if telemetry.position_m is None
            else (telemetry.position_m.y - self.runway.threshold_y_m) / FEET_TO_METERS
        )
        spacing_on_pattern_side_m = geometry.lateral_m * self.side
        if spacing_on_pattern_side_m <= 0.0:
            capture_offset = (
                heading_offset
                if target_heading_deg is None
                else max(heading_offset, abs(angle_diff(current_heading, target_heading_deg)))
            )
            overshoot_bank = max(
                8.0,
                min(
                    20.0,
                    capture_offset * FINAL_TURN_ROLLOUT_BANK_PER_DEG,
                ),
            )
            if entry_height_ft is not None and entry_height_ft < 350.0:
                overshoot_bank = min(overshoot_bank, 18.0)
            return overshoot_bank

        turn_denominator = max(
            1.0 - math.cos(math.radians(course_offset)),
            0.05,
        )
        rollout_buffer_m = self.runway.width_m * FINAL_TURN_ROLLOUT_BUFFER_WIDTHS
        turn_displacement_m = max(
            spacing_on_pattern_side_m - rollout_buffer_m,
            self.runway.width_m,
        )
        airspeed_mps = telemetry.true_airspeed_mps
        speed_mps = (
            airspeed_mps if airspeed_mps is not None
            else (telemetry.ground_speed_kts / MPS_TO_KNOTS)
            if telemetry.ground_speed_kts is not None
            else (telemetry.tas_mps or telemetry.ias_mps or 100.0)
        )
        # Bank sets the radius through the air. Over the remaining arc
        # (course offset x R / V) the wind moves the air mass; outward drift
        # needs a wider air path to cover the same ground. Measured live: the
        # ground-speed radius asked for 47 degrees where 37 sufficed.
        outward_mps = self._outward_wind_mps() if airspeed_mps is not None else 0.0
        drift_denominator = turn_denominator - outward_mps * math.radians(course_offset) / max(
            speed_mps, 30.0,
        )
        required_radius_m = max(
            turn_displacement_m / max(drift_denominator, 0.05),
            self.runway.width_m * 2.0,
        )
        required_bank = math.degrees(math.atan2(speed_mps * speed_mps, 9.80665 * required_radius_m))
        bank_limit = clamp(
            required_bank,
            FINAL_TURN_MIN_CAPTURE_BANK_DEG,
            FINAL_TURN_MAX_CAPTURE_BANK_DEG,
        )
        lift_bank_limit = self._turn_lift_bank_limit_deg(telemetry)
        if lift_bank_limit is not None:
            bank_limit = min(bank_limit, lift_bank_limit)
        if heading_offset < FINAL_TURN_ROLLOUT_START_DEG:
            rollout_limit = max(
                8.0,
                heading_offset * FINAL_TURN_ROLLOUT_BANK_PER_DEG,
            )
            bank_limit = min(bank_limit, rollout_limit)

        if geometry.along_m < 0.0 and heading_offset < 45.0:
            velocity = telemetry.velocity_mps
            if velocity is not None:
                lateral_rate = (
                    -velocity.x * math.sin(self.runway.heading_rad)
                    + velocity.z * math.cos(self.runway.heading_rad)
                )
                closing_rate = -self.side * lateral_rate
                if closing_rate > 1.0:
                    # The measured rollout lost 15 degrees of bank per second,
                    # but started too late: FINAL arrived at 28.9 degrees bank.
                    # Lead the exact crossing gate using a conservative 10-deg/s
                    # rollout plus response delay, while retaining all guards.
                    gate_lateral_m = -geometry.along_m * math.tan(
                        math.radians(FINAL_ENTRY_CROSS_LINEUP_DEG),
                    )
                    time_to_gate = max(
                        0.0, (spacing_on_pattern_side_m - gate_lateral_m) / closing_rate,
                    )
                    turn_rate_deg_s = math.degrees(
                        9.80665 * math.tan(abs(telemetry.bank_rad or 0.0))
                        / max(speed_mps, 1.0)
                    )
                    # A nose-leading track also needs time to converge during
                    # rollout. The measured DCS roll response has a 1.4-second
                    # lag; include that bounded allowance only when the path
                    # actually trails the heading, not in a zero-drift replay.
                    track_lag_s = clamp(
                        abs(course_offset - heading_offset) / max(turn_rate_deg_s, 1.0),
                        0.0, FINAL_TURN_ROLLOUT_TRACK_LAG_LIMIT_S,
                    )
                    gate_bank_limit = 25.0 + FINAL_TURN_ROLLOUT_RATE_DEG_S * (
                        time_to_gate - FINAL_TURN_ROLLOUT_RESPONSE_LEAD_S - track_lag_s
                    )
                    # Do not slash bank to 8 degrees while still 20-35 degrees
                    # off runway heading in a crosswind; keep turn authority to
                    # finish aligning instead of sailing straight across final.
                    min_align_bank = (
                        min(35.0, heading_offset * 1.4)
                        if heading_offset > 18.0
                        else 8.0
                    )
                    bank_limit = min(bank_limit, max(min_align_bank, gate_bank_limit))

        # Taper bank smoothly below the 20-degree 300-ft stability gate before
        # crossing 330 ft AGL when aligned within 45 degrees of final.
        if (
            heading_offset < 45.0
            and entry_height_ft is not None
            and entry_height_ft < 450.0
        ):
            taper = clamp((entry_height_ft - 330.0) / 120.0, 0.0, 1.0)
            bank_limit = min(bank_limit, 18.0 + 27.0 * taper)

        vertical_speed_fpm = (
            0.0
            if telemetry.vertical_speed_mps is None
            else telemetry.vertical_speed_mps / FEET_TO_METERS * 60.0
        )
        aoa_deg = None if telemetry.aoa_rad is None else math.degrees(telemetry.aoa_rad)

        # The eighth supervised pass entered the turn already descending at
        # 809 fpm.  Full tangent-radius bank then arrived before the F-16 had
        # built the corresponding lift, and sink accelerated through 3,912 fpm.
        # Give the vertical loop the first twelve degrees of heading change to
        # preload lift, including when the aircraft reaches the perch below the
        # entry schedule.  The ninth pass showed that unloading to 22 degrees
        # at a still-qualified 1,912-fpm sink prevents centerline capture; keep
        # turn authority there and reserve progressive unloading for a rapidly
        # worsening 2,100-2,700-fpm descent.
        below_entry_schedule = bool(
            entry_height_ft is not None and entry_height_ft < FINAL_TURN_ENTRY_AGL_FT - 50.0
        )
        if (
            heading_offset > FINAL_TURN_ENTRY_PRELOAD_HEADING_DEG
            and (vertical_speed_fpm < -500.0 or below_entry_schedule)
        ):
            bank_limit = min(bank_limit, FINAL_TURN_ENTRY_BANK_LIMIT_DEG)
        if vertical_speed_fpm <= FINAL_TURN_RECOVERY_SINK_FPM:
            bank_limit = min(bank_limit, FINAL_TURN_RECOVERY_BANK_DEG)
        elif (
            vertical_speed_fpm < FINAL_TURN_SOFT_SINK_FPM
            and self._final_turn_vertical_acceleration_mps2 < -0.5
        ):
            sink_fraction = (
                (vertical_speed_fpm - FINAL_TURN_SOFT_SINK_FPM)
                / (FINAL_TURN_RECOVERY_SINK_FPM - FINAL_TURN_SOFT_SINK_FPM)
            )
            sink_bank_limit = FINAL_TURN_SOFT_SINK_BANK_DEG + sink_fraction * (
                FINAL_TURN_RECOVERY_BANK_DEG - FINAL_TURN_SOFT_SINK_BANK_DEG
            )
            bank_limit = min(bank_limit, sink_bank_limit)
        if (
            aoa_deg is not None
            and aoa_deg < FINAL_TURN_LOW_AOA_DEG
            and abs(math.degrees(telemetry.bank_rad or 0.0)) > FINAL_TURN_ENTRY_BANK_LIMIT_DEG
            and self._final_turn_vertical_acceleration_mps2 < -0.5
            and vertical_speed_fpm < -1_500.0
        ):
            # At 210 KCAS, 8.8 degrees AoA occurred during a shallower-than-
            # scheduled descent. Unloading there repeatedly widened the turn
            # until the jet crossed centerline 45 degrees short of heading.
            # Retain early protection for the recorded 1,750-2,050-fpm
            # low-AoA transient, before the independent 2,100-fpm sink guard.
            bank_limit = min(bank_limit, FINAL_TURN_ENTRY_BANK_LIMIT_DEG)
        return bank_limit

    def _outward_wind_mps(self) -> float:
        """Measured wind component carrying the jet away from the runway."""
        wind = self.airframe.wind
        if wind is None:
            return 0.0
        _headwind, crosswind_from_right = wind.components_mps(self.runway.heading_deg)
        return -self.side * crosswind_from_right

    def _predicted_touchdown_along_m(
        self, telemetry: Telemetry, geometry: RunwayGeometry,
    ) -> float | None:
        """Along-runway point where the current flight path meets the runway."""
        height_ft = gate_height_ft(self.runway, telemetry)
        vertical_speed = telemetry.vertical_speed_mps
        ground_speed_kts = telemetry.ground_speed_kts
        if (
            height_ft is None or vertical_speed is None or ground_speed_kts is None
            or vertical_speed > -0.1 or ground_speed_kts < 30.0
        ):
            return None
        time_to_ground_s = height_ft * FEET_TO_METERS / -vertical_speed
        return geometry.along_m + ground_speed_kts / MPS_TO_KNOTS * time_to_ground_s

    def _measured_one_g_cas_kts(self, aoa_deg: float) -> float | None:
        """1-g CAS at an AoA from the measured weight, else None.

        F16LT's lift until the estimator has learned the ratio on the
        gear-down downwind. The grader's weight is an AoA/CAS estimate taken
        while maneuvering (40,000 lb on passes whose turn lift matched about
        30,000 lb): too coarse to cap bank or widen the pattern, so without
        export v3 those paths are unchanged.
        """
        weight_lb = self.airframe.weight_lb
        if weight_lb is None:
            return None
        return self.airframe.one_g_cas_kts(weight_lb, aoa_deg)

    def _final_turn_design_aoa_deg(self) -> float:
        """Design-turn AoA for the measured weight: lower for a heavy jet."""
        weight_lb = self.airframe.weight_lb
        light_lb, heavy_lb = FINAL_TURN_DESIGN_AOA_WEIGHTS_LB
        if weight_lb is None or weight_lb <= light_lb:
            return FINAL_TURN_DESIGN_AOA_DEG
        fraction = clamp((weight_lb - light_lb) / (heavy_lb - light_lb), 0.0, 1.0)
        return FINAL_TURN_DESIGN_AOA_DEG + fraction * (
            FINAL_TURN_HEAVY_DESIGN_AOA_DEG - FINAL_TURN_DESIGN_AOA_DEG
        )

    def _turn_lift_bank_limit_deg(
        self, telemetry: Telemetry, aoa_limit_deg: float | None = None,
    ) -> float | None:
        """Steepest level bank the wing holds at the AoA limit and this CAS."""
        one_g = self._measured_one_g_cas_kts(
            FINAL_TURN_LIFT_LIMIT_AOA_DEG if aoa_limit_deg is None else aoa_limit_deg,
        )
        if one_g is None or telemetry.ias_kts is None:
            return None
        load = (telemetry.ias_kts / one_g) ** 2
        bank = math.degrees(math.acos(1.0 / load)) if load > 1.0 else 0.0
        return max(FINAL_TURN_LIFT_MIN_BANK_DEG, bank)

    def _final_turn_energy_speed_kts(
        self, telemetry: Telemetry, speed_kts: float, target_agl_ft: float,
    ) -> float:
        """Below the turn's height schedule at the AoA limit, ask thrust for it.

        As on final (FINAL_ENERGY_HEIGHT_LIMIT_FT), only thrust can stop the
        sink once the wing is at its working AoA; height below the schedule
        counts as speed to add. Live 2026-10-08 (34,800 lb, right traffic) the
        speed-only throttle fell 0.38 -> 0.12 while the jet sat at 13.5 degrees
        AoA, 300 ft below the turn schedule and sinking 2,470 fpm.
        """
        height_ft = gate_height_ft(self.runway, telemetry)
        if (
            height_ft is None or telemetry.ias_kts is None or telemetry.aoa_rad is None
            or math.degrees(telemetry.aoa_rad) < FINAL_ENERGY_HEIGHT_MIN_AOA_DEG
        ):
            return speed_kts
        deficit_ft = clamp(target_agl_ft - height_ft, 0.0, FINAL_ENERGY_HEIGHT_LIMIT_FT)
        return min(
            speed_kts + deficit_ft / (max(telemetry.ias_kts, 100.0) * FEET_PER_KT_PER_KT),
            max(speed_kts, FINAL_TURN_MAX_SPEED_KTS),
        )

    def _final_turn_design(self) -> tuple[float, float] | None:
        """Design final turn (CAS kt, bank deg) for the measured weight.

        45 degrees at the design AoA, unless that needs more than
        FINAL_TURN_MAX_SPEED_KTS: then the capped speed and the bank the design
        AoA holds there. Live 2026-10-08 (34,800 lb) a 45-degree design at the
        capped 225-230 kt needed 12.6 degrees AoA just to stay level; the
        stick reached its 0.55 limit at 1.49 g and the jet sank 300 ft below
        the turn schedule with no lift left to stop it.
        """
        one_g = self._measured_one_g_cas_kts(self._final_turn_design_aoa_deg())
        if one_g is None:
            return None
        bank_deg = FINAL_TURN_DESIGN_BANK_DEG
        speed = one_g / math.sqrt(math.cos(math.radians(bank_deg)))
        if speed > FINAL_TURN_MAX_SPEED_KTS:
            speed = FINAL_TURN_MAX_SPEED_KTS
            load = (speed / one_g) ** 2
            bank_deg = max(
                FINAL_TURN_LIFT_MIN_BANK_DEG,
                math.degrees(math.acos(1.0 / load)) if load > 1.0 else 0.0,
            )
        return speed, bank_deg

    def _final_turn_speed_kts(self, floor_kts: float, course_offset_deg: float) -> float:
        """Hold the design AoA in the design bank, then taper to final speed.

        The 1-g on-speed in a 45-degree bank asks for 1.41 g at that speed's
        AoA. Live, the throttle cut to 0.19 to slow to it and the jet sank.
        """
        design = self._final_turn_design()
        if design is None:
            return floor_kts
        turn = max(floor_kts, design[0])
        fraction = clamp(
            (course_offset_deg - FINAL_TURN_SPEED_TAPER_END_DEG)
            / (FINAL_TURN_SPEED_TAPER_START_DEG - FINAL_TURN_SPEED_TAPER_END_DEG),
            0.0, 1.0,
        )
        return floor_kts + (turn - floor_kts) * fraction

    def _downwind_speed_kts(self, telemetry: Telemetry) -> float:
        """Grader downwind speed, or the final-turn entry speed if faster."""
        if self._measured_one_g_cas_kts(self._final_turn_design_aoa_deg()) is None:
            return DOWNWIND_AIRSPEED_KTS
        floor = self._on_speed_target(telemetry, FINAL_TURN_AOA_DEG)
        return max(DOWNWIND_AIRSPEED_KTS, self._final_turn_speed_kts(floor, 180.0))

    def _downwind_spacing_m(self) -> float:
        """Downwind spacing whose design turn ends on centerline.

        The design turn's air radius is V^2 / (g tan bank) for its true
        airspeed and bank (_final_turn_design), so it grows with weight and
        density altitude. Wind carrying the jet away from the runway during the turn
        shortens the spacing it needs; toward the runway lengthens it. Never
        tighter than the grader's 1.2 NM.
        """
        floor = DOWNWIND_SPACING_NM * NM_M
        design = self._final_turn_design()
        if design is None:
            return floor
        speed_kts, bank_deg = design
        sigma = self.airframe.density_ratio or isa_density_ratio(self.runway.threshold_y_m)
        airspeed = speed_kts / MPS_TO_KNOTS / math.sqrt(sigma)
        radius = airspeed * airspeed / (9.80665 * math.tan(math.radians(bank_deg)))
        turn_time_s = math.pi * radius / airspeed
        spacing = (
            2.0 * radius + self.runway.width_m * FINAL_TURN_ROLLOUT_BUFFER_WIDTHS
            - self._outward_wind_mps() * turn_time_s
        )
        return clamp(spacing, floor, DOWNWIND_MAX_SPACING_NM * NM_M)

    def _downwind_capture_heading(
        self, geometry: RunwayGeometry, telemetry: Telemetry | None = None,
    ) -> float:
        target_lateral_m = self.side * self._downwind_spacing_m()
        lateral_error_m = target_lateral_m - geometry.lateral_m
        intercept = clamp(
            -lateral_error_m / NM_M * DOWNWIND_SPACING_INTERCEPT_GAIN,
            -18.0,
            18.0,
        )
        # Crab into a crosswind so the spacing holds without a standing offset.
        correction = 0.0 if telemetry is None else self.wind_correction_deg(
            telemetry, self.runway.reciprocal_deg,
        )
        return (self.runway.reciprocal_deg + intercept + correction) % 360.0

    def _final_turn_entry_ready(self, telemetry: Telemetry, geometry: RunwayGeometry) -> bool:
        """Low enough to begin the final turn, or extended as far as allowed."""
        height_ft = gate_height_ft(self.runway, telemetry)
        past_perch_nm = (-geometry.along_m - abs(geometry.lateral_m)) / NM_M
        return (
            height_ft is None
            or height_ft <= FINAL_TURN_ENTRY_AGL_FT + FINAL_TURN_ENTRY_HIGH_TOLERANCE_FT
            or past_perch_nm > DOWNWIND_MAX_EXTENSION_NM
        )

    def _downwind_capture_ready(
        self,
        telemetry: Telemetry,
        geometry: RunwayGeometry,
    ) -> bool:
        if telemetry.heading_deg is None or telemetry.ias_kts is None:
            return False
        heading_error = abs(angle_diff(telemetry.heading_deg, self.runway.reciprocal_deg))
        # Established within the tolerance of the scheduled spacing (at least
        # the grader's 1.2 NM). Short of it, the jet extends the downwind
        # rather than turn early: live 2026-10-08 (34,800 lb, right traffic,
        # wind pushing the break inward) reached the perch 600 m inside its
        # 3,676-m schedule, and the tighter turn needed more lift than the
        # wing had; it sank 300 ft below the turn schedule.
        spacing_nm = geometry.lateral_m * self.side / NM_M
        scheduled_nm = self._downwind_spacing_m() / NM_M
        short_scale = DOWNWIND_CAPTURE_SPACING_TOLERANCE_NM / DOWNWIND_CAPTURE_SHORT_TOLERANCE_NM
        past_perch_nm = (-geometry.along_m - abs(geometry.lateral_m)) / NM_M
        if past_perch_nm > DOWNWIND_MAX_EXTENSION_NM:
            # Extended as far as it may: turn from anywhere outside 1.2 NM.
            scheduled_nm = min(scheduled_nm, max(spacing_nm, DOWNWIND_SPACING_NM))
            short_scale = 1.0
        spacing_error_nm = max(
            spacing_nm - scheduled_nm,
            (scheduled_nm - spacing_nm) * short_scale,
        )
        bank_deg = abs(math.degrees(telemetry.bank_rad or 0.0))
        speed_limit_kts = max(
            DOWNWIND_CAPTURE_MAX_IAS_KTS,
            self._downwind_speed_kts(telemetry) + DOWNWIND_CAPTURE_SPEED_MARGIN_KTS,
        )
        return (
            heading_error <= DOWNWIND_CAPTURE_HEADING_TOLERANCE_DEG
            and spacing_error_nm <= DOWNWIND_CAPTURE_SPACING_TOLERANCE_NM
            and telemetry.ias_kts <= speed_limit_kts
            and bank_deg <= DOWNWIND_CAPTURE_MAX_BANK_DEG
        )

    def _observe_landing_weight(
        self,
        telemetry: Telemetry,
        mission: MissionState,
        phase: str,
        geometry: RunwayGeometry,
    ) -> None:
        """Prefer measured fuel and stores; else the grader or local AoA estimate."""

        sensed_weight = self.airframe.weight_lb
        if (
            sensed_weight is not None
            and LANDING_WEIGHT_MINIMUM_LB <= sensed_weight <= LANDING_WEIGHT_MAXIMUM_LB
        ):
            self._landing_weight_lb = sensed_weight
            self._landing_weight_source = "measured fuel and stores (export v3)"
            return

        mission_weight = mission.number("landing_weight")
        if (
            mission_weight is not None
            and LANDING_WEIGHT_MINIMUM_LB <= mission_weight <= LANDING_WEIGHT_MAXIMUM_LB
        ):
            self._landing_weight_lb = mission_weight
            source_phase = mission.text("landing_weight_source_phase")
            self._landing_weight_source = (
                f"F16LT grader {source_phase}" if source_phase else "F16LT grader"
            )
            return

        if (
            phase not in {"DOWNWIND", "FINAL", "SHORT_FINAL"}
            or telemetry.gear_down is not True
            or telemetry.aoa_rad is None
            or telemetry.vertical_speed_mps is None
        ):
            self._last_weight_kinematics = None
            self._weight_stable_since_s = None
            return
        current_kinematics = (
            telemetry.model_time,
            telemetry.vertical_speed_mps,
            math.degrees(telemetry.aoa_rad),
        )
        previous_kinematics = self._last_weight_kinematics
        if previous_kinematics is not None and telemetry.model_time <= previous_kinematics[0]:
            return
        self._last_weight_kinematics = current_kinematics
        settled_motion = False
        if previous_kinematics is not None:
            sample_dt = telemetry.model_time - previous_kinematics[0]
            if 0.0 < sample_dt <= 0.5:
                vertical_acceleration = (
                    current_kinematics[1] - previous_kinematics[1]
                ) / sample_dt
                aoa_rate = (current_kinematics[2] - previous_kinematics[2]) / sample_dt
                settled_motion = (
                    abs(vertical_acceleration) <= WEIGHT_ESTIMATE_MAX_VERTICAL_ACCEL_MPS2
                    and abs(aoa_rate) <= WEIGHT_ESTIMATE_MAX_AOA_RATE_DEG_S
                )
        bank_deg = abs(math.degrees(telemetry.bank_rad or 0.0))
        vertical_speed_fpm = (
            0.0
            if telemetry.vertical_speed_mps is None
            else telemetry.vertical_speed_mps / FEET_TO_METERS * 60.0
        )
        # Field-relative, not radar AGL: terrain under the jet must not move gates.
        height_ft = gate_height_ft(self.runway, telemetry)
        downwind_progress = (
            None
            if abs(geometry.lateral_m) < 1.0
            else -geometry.along_m / abs(geometry.lateral_m)
        )
        stable_downwind = (
            phase == "DOWNWIND"
            and bank_deg <= 5.0
            and abs(vertical_speed_fpm) <= 300.0
            and downwind_progress is not None
            and 0.25 <= downwind_progress <= 0.75
        )
        stable_final_fallback = (
            phase in {"FINAL", "SHORT_FINAL"}
            and height_ft is not None
            and 100.0 <= height_ft <= 600.0
            and bank_deg <= 5.0
            and -1_200.0 <= vertical_speed_fpm <= -100.0
        )
        if not (stable_downwind or stable_final_fallback) or not settled_motion:
            self._weight_stable_since_s = None
            return
        estimate = estimate_landing_weight_lb(
            telemetry.ias_kts,
            math.degrees(telemetry.aoa_rad),
        )
        if estimate is None:
            self._weight_stable_since_s = None
            return
        # A wings-level pull-up still has extra lift. The live 16:38 pass
        # accepted one such sample as 34,833 lb and froze final speed at
        # 191 KCAS. Require settled motion throughout a short dwell, keeping
        # all of the original phase, gear, AoA and vertical-speed restrictions.
        if self._weight_stable_since_s is None:
            self._weight_stable_since_s = telemetry.model_time
            return
        if telemetry.model_time - self._weight_stable_since_s < WEIGHT_ESTIMATE_STABLE_DWELL_S:
            return
        self._landing_weight_samples.append(estimate)
        self._landing_weight_samples = self._landing_weight_samples[-25:]
        self._landing_weight_lb = statistics.median(self._landing_weight_samples)
        self._landing_weight_source = f"local F16LT aerodynamic estimate ({phase})"

    def _final_speed_ceiling_kts(self, target_aoa_deg: float) -> float:
        """The qualified human maximum, raised to on-speed for a heavier jet.

        The human ceiling came from one field's passes at ordinary weights.
        Capping a known heavy jet below its on-speed would push it toward the
        high-AoA guard, so a stable weight estimate may raise the ceiling.
        """

        ceiling = self._human_final_speed.maximum
        scheduled = on_speed_cas_kts(self._landing_weight_lb, target_aoa_deg)
        return ceiling if scheduled is None else max(ceiling, scheduled)

    def _on_speed_target(self, telemetry: Telemetry, target_aoa_deg: float) -> float:
        """Select an on-speed target without learning an unsafe human error."""

        qualified_upper = self._final_speed_ceiling_kts(target_aoa_deg)
        scheduled = on_speed_cas_kts(self._landing_weight_lb, target_aoa_deg)
        if scheduled is not None:
            return clamp(scheduled, 135.0, qualified_upper)
        if telemetry.ias_kts is not None:
            observed_target = telemetry.ias_kts
            if telemetry.aoa_rad is not None:
                observed_target += (
                    math.degrees(telemetry.aoa_rad) - target_aoa_deg
                ) * 4.0
            return clamp(observed_target, 135.0, qualified_upper)
        return clamp(self._human_final_speed.median, 135.0, qualified_upper)

    def _traffic_direction_heading(self, telemetry: Telemetry, target_deg: float) -> float:
        """A heading command the shorter way round of which is the traffic way."""
        if telemetry.heading_deg is None:
            return target_deg
        remaining = ((target_deg - telemetry.heading_deg) * self.side) % 360.0
        if 180.0 < remaining < 360.0 - TRAFFIC_TURN_REVERSAL_DEG:
            return (telemetry.heading_deg + self.side * TRAFFIC_TURN_LEAD_DEG) % 360.0
        return target_deg

    def _initial_heading(self, telemetry: Telemetry, geometry: RunwayGeometry) -> float:
        """Track the extended centerline into the break, crabbed for wind."""
        intercept = clamp(
            -geometry.lateral_m * INITIAL_INTERCEPT_DEG_PER_M,
            -INITIAL_INTERCEPT_LIMIT_DEG, INITIAL_INTERCEPT_LIMIT_DEG,
        )
        course = self.runway.heading_deg + intercept
        return (course + self.wind_correction_deg(telemetry, course)) % 360.0

    def wind_correction_deg(
        self, telemetry: Telemetry, course_deg: float | None = None,
    ) -> float:
        """Crab angle that holds the runway track in the measured crosswind.

        Without it the heading loop takes the crab out and only a standing
        downwind offset builds enough centerline correction (33-40 m at 100 ft
        in a 15-kt crosswind, conditions matrix).
        """
        wind = self.airframe.wind
        airspeed = telemetry.true_airspeed_mps or telemetry.ias_mps
        if wind is None or not airspeed or airspeed < 30.0:
            return 0.0
        _headwind, crosswind = wind.components_mps(
            self.runway.heading_deg if course_deg is None else course_deg,
        )
        return math.degrees(math.asin(clamp(crosswind / airspeed, -0.4, 0.4)))

    def _gust_increment_kts(self) -> float:
        wind = self.airframe.wind
        if wind is None:
            return 0.0
        return clamp(
            wind.gust_mps * MPS_TO_KNOTS * FINAL_GUST_INCREMENT_FRACTION,
            0.0, FINAL_GUST_INCREMENT_MAX_KTS,
        )

    def _final_approach_speed_target(self, telemetry: Telemetry, target_aoa_deg: float) -> float:
        """On-speed approach target plus half the measured gust amplitude."""
        return self._base_final_approach_speed_target(
            telemetry, target_aoa_deg,
        ) + self._gust_increment_kts()

    def _base_final_approach_speed_target(
        self, telemetry: Telemetry, target_aoa_deg: float,
    ) -> float:
        """Remove excess turn energy without freezing a banked AoA estimate.

        This outer speed loop uses fresh model time, so repeated status reads
        cannot integrate the target. Banked and flare samples do not represent
        the wings-level final AoA; hold the target through those transients.
        """
        previous_time = self._last_final_speed_time_s
        self._last_final_speed_time_s = telemetry.model_time
        dt = 0.0 if previous_time is None else clamp(
            telemetry.model_time - previous_time, 0.0, 0.25,
        )
        if self._landing_weight_lb is not None:
            self._final_speed_kts = self._on_speed_target(telemetry, target_aoa_deg)
            self._final_speed_aoa_deg = None
            return self._final_speed_kts
        if self._final_speed_kts is None:
            self._final_speed_kts = min(
                self._on_speed_target(telemetry, target_aoa_deg),
                self._human_final_speed.median,
            )
        if (
            telemetry.aoa_rad is None
            or telemetry.bank_rad is None
            or abs(math.degrees(telemetry.bank_rad)) > 10.0
            or (height_ft := gate_height_ft(self.runway, telemetry)) is None
            or height_ft <= 50.0
        ):
            self._final_speed_aoa_deg = None
            return self._final_speed_kts
        aoa_deg = math.degrees(telemetry.aoa_rad)
        if self._final_speed_aoa_deg is None:
            self._final_speed_aoa_deg = aoa_deg
        elif dt > 0.0:
            self._final_speed_aoa_deg += dt / (FINAL_SPEED_AOA_FILTER_S + dt) * (
                aoa_deg - self._final_speed_aoa_deg
            )
        rate = clamp(
            (self._final_speed_aoa_deg - target_aoa_deg) * FINAL_SPEED_AOA_RATE_GAIN,
            -FINAL_SPEED_MAX_CHANGE_KTS_S,
            FINAL_SPEED_MAX_CHANGE_KTS_S,
        )
        change = rate * dt
        ias_kts = telemetry.ias_kts
        if ias_kts is not None:
            # Do not move the target away faster than the aircraft responds.
            # The old 15-kt allowance tightened the 10-kt stability guard past
            # a still-decelerating aircraft at 149 ft. Clamp only the proposed
            # change: an existing overspeed must still trigger that guard.
            if change < 0.0:
                change = max(change, min(
                    0.0, ias_kts - FINAL_SPEED_MAX_TRACKING_ERROR_KTS - self._final_speed_kts,
                ))
            else:
                change = min(change, max(
                    0.0, ias_kts + FINAL_SPEED_MAX_TRACKING_ERROR_KTS - self._final_speed_kts,
                ))
        self._final_speed_kts = clamp(
            self._final_speed_kts + change,
            135.0,
            self._final_speed_ceiling_kts(target_aoa_deg),
        )
        return self._final_speed_kts

    def _unstable_final_reason(
        self,
        telemetry: Telemetry,
        geometry: RunwayGeometry,
        phase: str,
    ) -> str | None:
        """Return a deterministic missed-approach reason below the stable gate."""

        # Keep the original early-return and fallback ordering. The stored
        # reference is diagnostic context only, captured before target adaptation.
        self._last_guard_reference_kts = self._final_speed_kts
        self._last_predicted_rollout_lateral_m = None
        # The stabilized-approach bands are heights above the runway, not radar
        # AGL, so terrain before the threshold cannot loosen or tighten them.
        agl_ft = gate_height_ft(self.runway, telemetry)
        if phase not in APPROACH_PHASES or agl_ft is None:
            return None
        missed = missed_intercept_reason(
            phase=phase, agl_ft=agl_ft, along_m=geometry.along_m,
            lateral_m=geometry.lateral_m, runway_width_m=self.runway.width_m,
        )
        if missed is not None:
            return missed
        if agl_ft > GO_AROUND_GATE_AGL_FT:
            return None
        stabilized_reference = self._final_speed_kts
        if stabilized_reference is None:
            stabilized_reference = self._on_speed_target(telemetry, FINAL_TURN_AOA_DEG)
        stabilized_reference += self._gust_increment_kts()
        self._last_guard_reference_kts = stabilized_reference
        nose_heading_error = angle_diff(
            self.runway.heading_deg if telemetry.heading_deg is None else telemetry.heading_deg,
            self.runway.heading_deg,
        )
        velocity = telemetry.velocity_mps
        track_error = (
            angle_diff(
                math.degrees(math.atan2(velocity.z, velocity.x)), self.runway.heading_deg,
            )
            if velocity is not None and math.hypot(velocity.x, velocity.z) >= 20.0
            else None
        )
        heading_error, _source = effective_alignment_angle_deg(
            phase=phase,
            heading_error_deg=nose_heading_error,
            track_error_deg=track_error,
        )
        rollout_lateral_m = self._predicted_rollout_lateral_m(telemetry, geometry, phase)
        self._last_predicted_rollout_lateral_m = rollout_lateral_m
        return unstable_final_reason(
            phase=phase, agl_ft=agl_ft, along_m=geometry.along_m,
            lateral_m=geometry.lateral_m, runway_width_m=self.runway.width_m,
            heading_error_deg=heading_error, bank_deg=math.degrees(telemetry.bank_rad or 0.0),
            ias_kts=telemetry.ias_kts, stabilized_reference_kts=stabilized_reference,
            rollout_lateral_m=rollout_lateral_m,
        )

    def _predicted_rollout_lateral_m(
        self, telemetry: Telemetry, geometry: RunwayGeometry, phase: str,
    ) -> float | None:
        """Centerline offset left when the current final turn rolls wings level.

        The current turn radius (ground speed and bank) still removes
        r(1 - cos remaining) of offset toward centerline. Positive is on the
        pattern side, negative past centerline. None outside a banked final turn.
        """

        if phase not in {"PERCH", "FINAL_TURN"} or telemetry.bank_rad is None:
            return None
        bank = abs(telemetry.bank_rad)
        ground_speed_kts = telemetry.ground_speed_kts or telemetry.ias_kts
        remaining_deg = self._final_turn_course_offset_deg(telemetry)
        if bank < math.radians(5.0) or ground_speed_kts is None or remaining_deg > 90.0:
            return None
        speed_mps = ground_speed_kts / MPS_TO_KNOTS
        radius_m = speed_mps * speed_mps / (9.80665 * math.tan(bank))
        remaining_m = radius_m * (1.0 - math.cos(math.radians(remaining_deg)))
        return geometry.lateral_m * self.side - remaining_m

    def _go_around_command(
        self,
        telemetry: Telemetry,
        base: AxisCommand,
    ) -> AxisCommand:
        """Climb away, arrest a zoom, and stabilize before authority handoff."""

        pitch_deg = math.degrees(telemetry.pitch_rad or 0.0)
        pitch = 0.42 if pitch_deg < 8.0 else 0.28
        if pitch_deg > 12.0:
            pitch = 0.08
        if telemetry.aoa_rad is not None and math.degrees(telemetry.aoa_rad) > 14.0:
            pitch = min(pitch, 0.05)
        throttle = 1.0
        # Field-relative, not radar AGL: terrain under the jet must not move gates.
        gate_ft = gate_height_ft(self.runway, telemetry)
        height_ft = 0.0 if gate_ft is None else gate_ft
        climb_fpm = (
            0.0
            if telemetry.vertical_speed_mps is None
            else telemetry.vertical_speed_mps / FEET_TO_METERS * 60.0
        )

        # The eleventh supervised go-around accelerated through 5,963 fpm at
        # 707 ft and still carried more than 11,000 fpm when the old 800-ft
        # handoff fired. Positive rate alone is not a stabilized recovery.
        # Reduce both pitch and power progressively once climb rate is already
        # ample; a strong positive rate makes this safe even below 1,000 ft.
        if climb_fpm > GO_AROUND_RATE_LIMIT_START_FPM:
            rate_fraction = clamp(
                (climb_fpm - GO_AROUND_RATE_LIMIT_START_FPM)
                / (GO_AROUND_RATE_LIMIT_FULL_FPM - GO_AROUND_RATE_LIMIT_START_FPM),
                0.0,
                1.0,
            )
            pitch = min(
                pitch,
                0.08
                + rate_fraction * (GO_AROUND_RATE_LIMIT_PITCH - 0.08),
            )
            throttle = min(
                throttle,
                1.0
                + rate_fraction * (GO_AROUND_RATE_LIMIT_THROTTLE - 1.0),
            )
        # Level-off must still engage while the climb-rate limiter is active.
        # The supervised 2026-09-05 run stayed near +4,800 fpm all the way to
        # the 3,000-ft circuit limit because an elif skipped this branch.
        if height_ft > GO_AROUND_LEVEL_OFF_START_AGL_FT:
            level_fraction = clamp(
                (height_ft - GO_AROUND_LEVEL_OFF_START_AGL_FT)
                / (GO_AROUND_LEVEL_OFF_END_AGL_FT - GO_AROUND_LEVEL_OFF_START_AGL_FT),
                0.0,
                1.0,
            )
            pitch += level_fraction * (base.pitch - pitch)
            throttle += level_fraction * (base.throttle - throttle)

        gear_up = climb_fpm > 0.0 and height_ft >= 300.0
        return AxisCommand(
            pitch=pitch,
            roll=base.roll,
            rudder=base.rudder,
            throttle=throttle,
            gear_down=not gear_up,
            wheel_brake=False,
        )

    def _preturn_vertical_command(
        self,
        telemetry: Telemetry,
        base: AxisCommand,
        guidance: LandingGuidance,
        *,
        dt: float,
    ) -> AxisCommand:
        """Begin a shallow, bounded descent before committing to final-turn bank."""

        height_error_m = (
            guidance.target_agl_ft * FEET_TO_METERS - guidance.situation.height_above_threshold_m
        )
        target_rate_mps = 0.0
        if self._last_preturn_target_agl_ft is not None:
            target_rate_mps = (
                (guidance.target_agl_ft - self._last_preturn_target_agl_ft)
                * FEET_TO_METERS
                / max(dt, 0.01)
            )
        self._last_preturn_target_agl_ft = guidance.target_agl_ft
        desired_vertical_speed = clamp(
            target_rate_mps + height_error_m * 0.020,
            -PRETURN_MAX_DESCENT_MPS,
            2.0,
        )
        actual_vertical_speed = telemetry.vertical_speed_mps or 0.0
        horizontal_speed_mps = (
            (telemetry.ground_speed_kts / MPS_TO_KNOTS)
            if telemetry.ground_speed_kts is not None
            else (telemetry.tas_mps or telemetry.ias_mps or 100.0)
        )
        desired_path_angle = math.atan2(desired_vertical_speed, max(horizontal_speed_mps, 1.0))
        actual_path_angle = math.atan2(actual_vertical_speed, max(horizontal_speed_mps, 1.0))
        # Gear-down DCS needs nonzero lift trim even on the moving altitude
        # schedule. The proportional-only loop repeatedly arrived 70 ft low.
        rate_error = desired_vertical_speed - actual_vertical_speed
        if rate_error <= 0.0 or height_error_m > 0.0:
            self._preturn_rate_integral = clamp(
                self._preturn_rate_integral + rate_error * PRETURN_RATE_INTEGRAL_GAIN * dt,
                0.0, PRETURN_RATE_INTEGRAL_LIMIT,
            )
        requested_pitch = clamp(
            (desired_vertical_speed - actual_vertical_speed) * 0.040
            + (desired_path_angle - actual_path_angle) * 0.60
            + self._preturn_rate_integral,
            -0.14,
            0.35,
        )
        if actual_vertical_speed < PRETURN_SINK_GUARD_MPS:
            requested_pitch = max(
                requested_pitch,
                clamp(
                    0.08 + (PRETURN_SINK_GUARD_MPS - actual_vertical_speed) * 0.10,
                    0.08,
                    0.35,
                ),
            )
        pitch_deg = math.degrees(telemetry.pitch_rad or 0.0)
        if pitch_deg < 4.0:
            requested_pitch = max(requested_pitch, 0.12)

        previous_pitch = base.pitch
        if self._preturn_pitch_command is not None:
            previous_pitch = self._preturn_pitch_command
        slew_per_s = 1.2 if requested_pitch >= previous_pitch else 0.20
        pitch = previous_pitch + clamp(
            requested_pitch - previous_pitch,
            -slew_per_s * dt,
            slew_per_s * dt,
        )
        self._preturn_pitch_command = pitch
        return AxisCommand(
            pitch=pitch,
            roll=base.roll,
            rudder=base.rudder,
            throttle=base.throttle,
            gear_down=True,
            wheel_brake=False,
        )

    def _final_turn_vertical_command(
        self,
        telemetry: Telemetry,
        base: AxisCommand,
        guidance: LandingGuidance,
        *,
        dt: float,
    ) -> AxisCommand:
        """Track the final-turn schedule without approaching the safety sink gate."""

        height_error_m = (
            guidance.target_agl_ft * FEET_TO_METERS - guidance.situation.height_above_threshold_m
        )
        horizontal_speed_mps = (
            (telemetry.ground_speed_kts / MPS_TO_KNOTS)
            if telemetry.ground_speed_kts is not None
            else (telemetry.tas_mps or telemetry.ias_mps or 100.0)
        )
        actual_vertical_speed = telemetry.vertical_speed_mps or 0.0
        if self._last_final_turn_vertical_speed_mps is None:
            self._final_turn_vertical_acceleration_mps2 = 0.0
        else:
            raw_vertical_acceleration = (
                actual_vertical_speed - self._last_final_turn_vertical_speed_mps
            ) / max(dt, 0.01)
            acceleration_filter = clamp(dt / 0.30, 0.0, 1.0)
            self._final_turn_vertical_acceleration_mps2 += acceleration_filter * (
                raw_vertical_acceleration - self._final_turn_vertical_acceleration_mps2
            )
        self._last_final_turn_vertical_speed_mps = actual_vertical_speed
        course_offset = self._final_turn_course_offset_deg(telemetry)
        turn_agl, altitude_per_degree_ft = self._final_turn_altitude_schedule(course_offset)
        # Resolve measured lift into turn rate instead of differentiating two
        # altitude targets. Target/phase changes must not create an artificial
        # plunge command. Vertical acceleration also accounts for lift lost in
        # the bank, which the level-turn g*tan(bank)/speed approximation omits.
        vertical_lift_mps2 = max(0.0, 9.80665 + self._final_turn_vertical_acceleration_mps2)
        turn_rate_deg_s = math.degrees(
            vertical_lift_mps2 * math.tan(abs(telemetry.bank_rad or 0.0))
            / max(horizontal_speed_mps, 1.0)
        )
        target_rate_mps = -turn_rate_deg_s * altitude_per_degree_ft * FEET_TO_METERS
        if course_offset < 90.0 and guidance.target_agl_ft > turn_agl + 0.01:
            geometry = guidance.geometry
            range_m = math.hypot(geometry.along_m, geometry.lateral_m)
            range_rate_mps = (
                geometry.along_m * (guidance.situation.along_rate_mps or 0.0)
                + geometry.lateral_m * (guidance.situation.lateral_rate_mps or 0.0)
            ) / max(range_m, 1.0)
            target_rate_mps = math.tan(math.radians(FINAL_GLIDEPATH_DEG)) * range_rate_mps
        desired_vertical_speed = clamp(
            target_rate_mps + height_error_m * FINAL_TURN_HEIGHT_ERROR_GAIN,
            -FINAL_TURN_MAX_DESCENT_MPS,
            3.0,
        )
        # The 10-Hz DCS trace stabilized near -2,400 fpm with a persistent
        # rate error and no high-AoA limiting. Learn the missing lift trim
        # from rate error before it becomes a large altitude deficit.
        rate_error = desired_vertical_speed - actual_vertical_speed
        high_aoa = (
            telemetry.aoa_rad is not None
            and math.degrees(telemetry.aoa_rad) > FINAL_TURN_HIGH_AOA_GUARD_DEG
        )
        if rate_error <= 0.0 or (not high_aoa and height_error_m > 0.0):
            self._final_turn_rate_integral = clamp(
                self._final_turn_rate_integral + rate_error * FINAL_TURN_RATE_INTEGRAL_GAIN * dt,
                0.0,
                FINAL_TURN_RATE_INTEGRAL_LIMIT,
            )
        desired_path_angle = math.atan2(
            desired_vertical_speed,
            max(horizontal_speed_mps, 1.0),
        )
        actual_path_angle = math.atan2(
            actual_vertical_speed,
            max(horizontal_speed_mps, 1.0),
        )
        anticipated_bank_rad = math.radians(
            max(
                abs(math.degrees(telemetry.bank_rad or 0.0)),
                min(guidance.max_bank_deg, FINAL_TURN_BANK_DEG),
            )
        )
        bank_feedforward = FINAL_TURN_ANTICIPATED_BANK_PITCH_GAIN * (
            1.0 / max(math.cos(anticipated_bank_rad), 0.45) - 1.0
        )
        trim_bank_fraction = clamp(
            (1.0 / max(math.cos(anticipated_bank_rad), 0.45) - 1.0)
            / (math.sqrt(2.0) - 1.0),
            0.0,
            1.5,
        )
        trim_fraction = trim_bank_fraction
        if (
            height_error_m > FINAL_TURN_LOW_TRIM_HOLD_M
            and actual_vertical_speed < desired_vertical_speed
        ):
            trim_fraction = max(trim_fraction, 1.0)
        acceleration_correction = 0.0
        if actual_vertical_speed < desired_vertical_speed:
            acceleration_correction = clamp(
                -self._final_turn_vertical_acceleration_mps2
                * FINAL_TURN_VERTICAL_ACCEL_PITCH_GAIN,
                0.0,
                0.25,
            )
        aoa_correction = 0.0
        if telemetry.aoa_rad is not None:
            aoa_deg = math.degrees(telemetry.aoa_rad)
            aoa_error_deg = FINAL_TURN_AOA_DEG - aoa_deg
            aoa_correction = clamp(
                aoa_error_deg * FINAL_TURN_AOA_PITCH_GAIN,
                -0.10,
                0.22,
            )
            # The tenth supervised pass was 133 ft below its moving target and
            # sinking faster than scheduled at 12.7 degrees AoA. Applying the
            # normal -0.10 AoA trim in that state removed precisely the pitch
            # needed to arrest the descent. Moderate AoA remains inside the
            # guarded envelope, so vertical recovery wins until the schedule
            # is recaptured; the independent high-AoA cap below remains active.
            if (
                aoa_correction < 0.0
                and aoa_deg <= FINAL_TURN_HIGH_AOA_GUARD_DEG
                and height_error_m > 0.0
                and actual_vertical_speed < desired_vertical_speed
            ):
                aoa_correction = 0.0
            # The mirror case, on roll-out. The 2026-10-04 Al Dhafra pass
            # held +0.17 stick for 11-degree AoA after the vertical terms had
            # floored at zero. As the wings came level that is more than 1 g:
            # -25 to +1,316 fpm in 4.5 s, 100 ft over the target, and the
            # trainer's go-around detector. Once the jet already climbs faster
            # than its vertical-speed target, AoA trim may not pull further.
            if (
                aoa_correction > 0.0
                and actual_vertical_speed
                > desired_vertical_speed + FINAL_TURN_AOA_TRIM_RELEASE_MPS
            ):
                aoa_correction = 0.0
        # Forward stick in a steep bank or on the roll-in sank the jet hard,
        # so the floor stays at zero there; on the roll-out a small push may
        # start the descent.
        min_pitch = FINAL_TURN_MIN_PITCH_COMMAND
        if course_offset <= FINAL_TURN_ROLLOUT_PUSH_COURSE_DEG:
            bank_abs_deg = abs(math.degrees(telemetry.bank_rad or 0.0))
            min_pitch += (
                FINAL_TURN_ROLLOUT_MIN_PITCH_COMMAND - FINAL_TURN_MIN_PITCH_COMMAND
            ) * clamp(1.0 - bank_abs_deg / FINAL_TURN_ROLLOUT_PUSH_BANK_DEG, 0.0, 1.0)
        requested_pitch = clamp(
            (desired_vertical_speed - actual_vertical_speed)
            * FINAL_TURN_VERTICAL_SPEED_PITCH_GAIN
            + (desired_path_angle - actual_path_angle) * 0.5
            + bank_feedforward
            + self._final_turn_rate_integral * trim_fraction
            + acceleration_correction,
            min_pitch,
            0.55,
        )
        requested_pitch = clamp(
            requested_pitch + aoa_correction,
            min_pitch,
            0.55,
        )
        if (
            actual_vertical_speed < FINAL_TURN_SINK_GUARD_MPS
            and actual_vertical_speed < desired_vertical_speed - 1.0
        ):
            sink_excess_mps = FINAL_TURN_SINK_GUARD_MPS - actual_vertical_speed
            requested_pitch = max(
                requested_pitch,
                clamp(0.10 + sink_excess_mps * 0.10, 0.10, 0.48),
            )
        pitch_deg = math.degrees(telemetry.pitch_rad or 0.0)
        if pitch_deg < 3.0:
            requested_pitch = max(
                requested_pitch,
                clamp(0.12 + (3.0 - pitch_deg) * 0.04, 0.12, 0.35),
            )
        heading_offset = abs(
            angle_diff(
                self.runway.heading_deg
                if telemetry.heading_deg is None else telemetry.heading_deg,
                self.runway.heading_deg,
            )
        )
        if (
            heading_offset > FINAL_TURN_ENTRY_PRELOAD_HEADING_DEG
            and (actual_vertical_speed < -1.5 or height_error_m > 0.0)
        ):
            requested_pitch = max(requested_pitch, FINAL_TURN_ENTRY_MIN_PITCH_COMMAND)
        if (
            telemetry.aoa_rad is not None
            and math.degrees(telemetry.aoa_rad) > FINAL_TURN_HIGH_AOA_GUARD_DEG
        ):
            requested_pitch = min(requested_pitch, 0.08)

        previous_pitch = max(base.pitch, min_pitch)
        if self._final_turn_pitch_command is not None:
            previous_pitch = self._final_turn_pitch_command
        # On the roll-out onto final, releasing aft turn pull back toward neutral
        # must not be throttled to 0.20/s as the wings roll level; otherwise the
        # 1.4 g turn pull converts into upward acceleration and balloons >500 fpm
        # into a spurious UPWIND go-around before actual_vertical_speed catches up.
        rollout_unload = (
            course_offset <= FINAL_TURN_ROLLOUT_PUSH_COURSE_DEG
            and previous_pitch > 0.0
            and requested_pitch < previous_pitch
            and (
                actual_vertical_speed >= desired_vertical_speed
                or (
                    actual_vertical_speed > FINAL_TURN_SINK_GUARD_MPS
                    and height_error_m <= 15.0
                )
            )
        )
        slew_per_s = (
            FINAL_TURN_PULL_SLEW_PER_S
            if requested_pitch >= previous_pitch
            else (1.10 if rollout_unload else FINAL_TURN_FORWARD_SLEW_PER_S)
        )
        pitch = previous_pitch + clamp(
            requested_pitch - previous_pitch,
            -slew_per_s * dt,
            slew_per_s * dt,
        )
        self._final_turn_pitch_command = pitch
        return AxisCommand(
            pitch=pitch,
            roll=base.roll,
            rudder=base.rudder,
            throttle=base.throttle,
            gear_down=True,
            wheel_brake=False,
        )

    def _final_approach_command(
        self,
        telemetry: Telemetry,
        base: AxisCommand,
        guidance: LandingGuidance,
        *,
        dt: float,
    ) -> AxisCommand:
        """Track the moving 2.5-degree path instead of a static altitude.

        The generic altitude loop intentionally has no moving-target
        feedforward. On final that creates a large lag: the target descends
        continuously as the runway approaches. Use groundspeed to command the
        glidepath sink rate, then add bounded height-error correction.
        """

        ground_speed_kts = telemetry.ground_speed_kts or telemetry.ias_kts or 175.0
        ground_speed_mps = ground_speed_kts / 1.9438444924406
        # Correct angular glidepath error, not raw height error. At two miles a
        # modest 0.4-degree deviation is more than 100 ft, and feeding that
        # distance directly into the pitch loop caused a discontinuous dive as
        # the grader changed FINAL_TURN -> FINAL. Bound the resulting sink rate
        # below the envelope guard while still allowing a high path to converge.
        glidepath_deg = guidance.geometry.glidepath_deg or FINAL_GLIDEPATH_DEG
        path_gain, minimum_descent_deg = FINAL_GLIDEPATH_HIGH_CORRECTION_GAIN, 1.0
        height_ft = gate_height_ft(self.runway, telemetry)
        if glidepath_deg < FINAL_GLIDEPATH_DEG and height_ft is not None:
            low, high = FINAL_GLIDEPATH_LOW_FADE_FT
            strength = clamp((height_ft - low) / (high - low), 0.0, 1.0)
            path_gain += strength * (
                FINAL_GLIDEPATH_LOW_CORRECTION_GAIN - FINAL_GLIDEPATH_HIGH_CORRECTION_GAIN
            )
            minimum_descent_deg += strength * (FINAL_GLIDEPATH_MIN_DESCENT_DEG - 1.0)
        desired_descent_angle_deg = clamp(
            FINAL_GLIDEPATH_DEG + (glidepath_deg - FINAL_GLIDEPATH_DEG) * path_gain,
            minimum_descent_deg,
            6.5,
        )
        desired_vertical_speed = -ground_speed_mps * math.tan(
            math.radians(desired_descent_angle_deg)
        )
        desired_vertical_speed = clamp(
            desired_vertical_speed, -FINAL_APPROACH_MAX_SINK_MPS, -0.5,
        )
        actual_vertical_speed = telemetry.vertical_speed_mps or 0.0
        # Gear down, the F-16 stick commands pitch rate, and the path follows
        # pitch through two lags (FLCS ~0.8 s, lift ~2.4 s, fitted to the
        # 2026-10-04 Al Dhafra finals). A vertical-speed loop alone then
        # overshoots: a roll-out at +450 fpm met a full push and reached
        # -2,380 fpm, past the envelope guard. Ask for a bounded change of
        # vertical speed at a time, and damp the nose with its pitch rate.
        desired_vertical_speed = max(
            desired_vertical_speed,
            actual_vertical_speed - FINAL_APPROACH_PUSH_ERROR_LIMIT_MPS,
        )
        actual_path_angle = math.atan2(actual_vertical_speed, max(ground_speed_mps, 1.0))
        desired_path_angle = math.atan2(desired_vertical_speed, max(ground_speed_mps, 1.0))
        proportional_pitch = (
            (desired_vertical_speed - actual_vertical_speed) * 0.08
            + (desired_path_angle - actual_path_angle) * 0.8
            - self.controller.pitch_rate_rps * FINAL_APPROACH_PITCH_RATE_DAMPING
        )
        if self._final_pitch_trim is None:
            self._final_pitch_trim = 0.0
        unclamped_pitch = self._final_pitch_trim + proportional_pitch
        requested_pitch = clamp(unclamped_pitch, -0.35, 0.55)
        vertical_speed_error = desired_vertical_speed - actual_vertical_speed
        if (
            requested_pitch == unclamped_pitch
            and -FINAL_APPROACH_PITCH_TRIM_ZONE_MPS
            <= vertical_speed_error
            <= FINAL_APPROACH_PITCH_TRIM_PULL_ZONE_MPS
        ):
            self._final_pitch_trim = clamp(
                self._final_pitch_trim
                + FINAL_APPROACH_PITCH_TRIM_GAIN * vertical_speed_error * max(dt, 0.0),
                *FINAL_APPROACH_PITCH_TRIM_LIMITS,
            )

        ias_kts = telemetry.ias_kts or guidance.directive.airspeed_kts
        energy_error_kts = guidance.directive.airspeed_kts - ias_kts
        speed_priority = (
            energy_error_kts < 0.0
            and telemetry.aoa_rad is not None
            and math.degrees(telemetry.aoa_rad) < FINAL_ENERGY_HEIGHT_MIN_AOA_DEG
        )
        if (
            height_ft is not None and guidance.control_stage in {"FINAL", "SHORT_FINAL"}
            and not speed_priority
        ):
            height_error_ft = clamp(
                guidance.target_agl_ft - height_ft,
                -FINAL_ENERGY_HEIGHT_LIMIT_FT, FINAL_ENERGY_HEIGHT_LIMIT_FT,
            )
            energy_error_kts += height_error_ft / (max(ias_kts, 100.0) * FEET_PER_KT_PER_KT)
        requested_throttle = self._final_throttle_pid.update(
            energy_error_kts,
            dt=max(dt, 1e-3),
            feedforward=LANDING_THROTTLE_TRIM,
            integrate=(
                self._landing_weight_lb is not None
                and abs(energy_error_kts) <= LANDING_THROTTLE_INTEGRAL_ZONE_KTS
            ),
        )
        previous_pitch = (
            base.pitch if self._final_pitch_command is None else self._final_pitch_command
        )
        previous_throttle = (
            base.throttle
            if self._final_throttle_command is None
            else self._final_throttle_command
        )
        pitch = previous_pitch + clamp(requested_pitch - previous_pitch, -dt, dt)
        throttle = previous_throttle + clamp(
            requested_throttle - previous_throttle,
            -dt,
            dt,
        )
        self._final_pitch_command = pitch
        self._final_throttle_command = throttle
        return AxisCommand(
            pitch=pitch,
            roll=base.roll,
            rudder=base.rudder,
            throttle=throttle,
            gear_down=True,
            wheel_brake=False,
        )

    def _flare_command(
        self,
        telemetry: Telemetry,
        base: AxisCommand,
        guidance: LandingGuidance,
        *,
        dt: float,
    ) -> AxisCommand:
        agl_ft = 0.0 if telemetry.agl_m is None else telemetry.agl_m / FEET_TO_METERS
        descent = telemetry.vertical_speed_mps or 0.0
        previous_sample = self._last_flare_sample
        if self._flare_trim_pitch is None:
            self._flare_trim_pitch = clamp(
                base.pitch if self._final_pitch_command is None else self._final_pitch_command,
                -0.05, 0.30,
            )
        if previous_sample is not None:
            elapsed = telemetry.model_time - previous_sample[0]
            if elapsed == 0.0 and self._flare_pitch_command is not None:
                return replace(base, pitch=self._flare_pitch_command,
                               throttle=self._flare_throttle(telemetry, base, agl_ft),
                               gear_down=True, wheel_brake=False)
            if 0.0 < elapsed <= 0.25:
                acceleration = (descent - previous_sample[1]) / elapsed
                self._flare_vertical_acceleration_mps2 += elapsed / (0.30 + elapsed) * (
                    acceleration - self._flare_vertical_acceleration_mps2
                )
                dt = elapsed
            else:
                self._flare_vertical_acceleration_mps2 = 0.0
                self._flare_pitch_command = None
        self._last_flare_sample = (telemetry.model_time, descent)
        # DCS exports the aircraft reference point above its landing gear.
        # Decay the sink continuously toward a small, definite contact rate.
        # The former 10-ft step and late AoA integral produced a second lift
        # demand immediately before contact in the 22:49 flight.
        clearance_m = max(0.0, agl_ft - FLARE_CONTACT_REFERENCE_AGL_FT) * FEET_TO_METERS
        target_descent_mps = clamp(
            FLARE_TOUCHDOWN_SINK_MPS - clearance_m * FLARE_HEIGHT_RATE_GAIN,
            -3.0,
            FLARE_TOUCHDOWN_SINK_MPS,
        )
        predicted_descent = descent + (
            self._flare_vertical_acceleration_mps2 * FLARE_ACCELERATION_LEAD_S
        )
        requested_pitch = self._flare_trim_pitch + (
            target_descent_mps - predicted_descent
        ) * FLARE_VERTICAL_SPEED_GAIN
        if telemetry.aoa_rad is not None:
            requested_pitch -= max(0.0, math.degrees(telemetry.aoa_rad) - 13.0) * 0.08
        requested_pitch = clamp(requested_pitch, -0.30, 0.45)
        previous_pitch = (
            self._final_pitch_command if self._flare_pitch_command is None
            else self._flare_pitch_command
        )
        if previous_pitch is None:
            previous_pitch = base.pitch
        pitch = previous_pitch + clamp(
            requested_pitch - previous_pitch,
            -FLARE_PITCH_SLEW_PER_S * dt,
            FLARE_PITCH_SLEW_PER_S * dt,
        )
        self._flare_pitch_command = pitch
        bank_rad = telemetry.bank_rad or 0.0
        roll_rate_rps = (
            telemetry.angular_velocity_rps.x
            if telemetry.angular_velocity_rps is not None
            else 0.0
        )
        wings_level_roll = clamp(
            -bank_rad * 1.2 - roll_rate_rps * 0.35,
            -0.15,
            0.15,
        )
        wings_level_progress = clamp(
            (FLARE_WINGS_LEVEL_START_AGL_FT - agl_ft)
            / (FLARE_WINGS_LEVEL_START_AGL_FT - 10.0),
            0.0,
            1.0,
        )
        roll = base.roll + (wings_level_roll - base.roll) * wings_level_progress
        rudder = base.rudder
        if agl_ft <= FLARE_DECRAB_START_AGL_FT and telemetry.heading_deg is not None:
            # Crab to the last moment, then align the nose with the runway so
            # the wheels touch down rolling along it.
            crab_deg = angle_diff(self.runway.heading_deg, telemetry.heading_deg)
            rudder = clamp(
                crab_deg * FLARE_DECRAB_RUDDER_PER_DEG,
                -FLARE_DECRAB_RUDDER_LIMIT, FLARE_DECRAB_RUDDER_LIMIT,
            )
        return AxisCommand(
            pitch=pitch,
            roll=roll,
            rudder=rudder,
            throttle=self._flare_throttle(telemetry, base, agl_ft),
            gear_down=True,
            wheel_brake=False,
        )

    def _flare_throttle(self, telemetry: Telemetry, base: AxisCommand, agl_ft: float) -> float:
        """A little power through the flare; idle once it is floating."""
        target_kts = self._final_speed_kts
        fast = (
            target_kts is not None and telemetry.ias_kts is not None
            and telemetry.ias_kts > target_kts + FLARE_IDLE_FAST_KTS
        )
        hanging = (
            agl_ft < FLARE_FLOAT_AGL_FT
            and (telemetry.vertical_speed_mps or 0.0) > FLARE_FLOAT_SINK_MPS
        )
        if fast or hanging:
            return 0.0
        return min(base.throttle, 0.20)

    def _settled_rollout_ground(self, telemetry: Telemetry, geometry: RunwayGeometry) -> bool:
        """Require a level, occupied-gear ground sample for earlier braking."""
        contact_height_m = runway_contact_height_m(self.runway, telemetry, geometry.along_m)
        return (
            telemetry.gear_down is True
            and telemetry.agl_m is not None
            and 0.0 <= telemetry.agl_m <= ROLLOUT_SETTLED_AGL_FT * FEET_TO_METERS
            and contact_height_m is not None
            and 0.0 <= contact_height_m <= ROLLOUT_SETTLED_AGL_FT * FEET_TO_METERS
            and telemetry.vertical_speed_mps is not None
            and abs(telemetry.vertical_speed_mps) <= 0.3
            and telemetry.pitch_rad is not None
            and -2.0 <= math.degrees(telemetry.pitch_rad) <= 3.0
            and telemetry.bank_rad is not None
            and abs(math.degrees(telemetry.bank_rad)) <= 3.0
            and telemetry.heading_deg is not None
            and abs(angle_diff(telemetry.heading_deg, self.runway.heading_deg)) <= 5.0
            and telemetry.ground_speed_kts is not None
            and 0.0 <= telemetry.ground_speed_kts <= ROLLOUT_EARLY_BRAKE_MAX_KTS
            and 0.0 <= geometry.along_m <= self.runway.length_m
            and abs(geometry.lateral_m) <= self.runway.width_m / 2.0
        )

    def _observe_rollout_ground(self, telemetry: Telemetry, phase: str) -> None:
        previous = self._last_rollout_ground_time_s
        now = telemetry.model_time
        self._last_rollout_ground_time_s = now
        settled = (
            phase in {"TOUCHDOWN", "ROLLOUT", "DEBRIEF"}
            and self._settled_rollout_ground(telemetry, runway_geometry(self.runway, telemetry))
        )
        if (
            not settled
            or (previous is not None and (now < previous or now - previous > 0.25))
        ):
            self._rollout_ground_since_s = None
            self._runway_braking_latched = False
        if settled and self._rollout_ground_since_s is None:
            self._rollout_ground_since_s = now

    def _rollout_wheel_brake(
        self, telemetry: Telemetry, geometry: RunwayGeometry, ground_speed: float,
    ) -> bool:
        if ground_speed <= 95.0:
            return True
        if (
            not self._settled_rollout_ground(telemetry, geometry)
            or self._last_rollout_ground_time_s != telemetry.model_time
            or self._rollout_ground_since_s is None
            or telemetry.model_time - self._rollout_ground_since_s < ROLLOUT_BRAKE_GROUND_DWELL_S
        ):
            return False
        speed_mps = ground_speed / MPS_TO_KNOTS
        required_m = stopping_distance_m(
            speed_mps, mass_kg=self.airframe.gross_mass_kg,
            slope_percent=self.runway.slope_percent,
        )
        # The 22:15 live pass ran out of pavement while coasting toward 95 kt.
        # Once a settled ground rollout needs brakes, keep them applied; a
        # shrinking stopping-distance estimate must not make them chatter.
        return self._runway_braking_latched or self.runway.length_m - geometry.along_m <= required_m

    def _rollout_steering(
        self, telemetry: Telemetry, guidance: LandingGuidance, ground_speed_kts: float,
    ) -> tuple[float, float]:
        """Rudder and into-wind aileron that hold the centerline on the wheels."""
        heading = telemetry.heading_deg or self.runway.heading_deg
        previous = self._rollout_last_heading
        dt = 0.0
        if previous is not None:
            dt = telemetry.model_time - previous[0]
            if 0.0 < dt <= 0.5:
                rate = angle_diff(heading, previous[1]) / dt
                self._rollout_heading_rate_deg_s += dt / (0.3 + dt) * (
                    rate - self._rollout_heading_rate_deg_s
                )
            else:
                dt = 0.0
        self._rollout_last_heading = (telemetry.model_time, heading)

        speed_mps = max(ground_speed_kts / MPS_TO_KNOTS, 5.0)
        sideslip_deg = 0.0
        wind = self.airframe.wind
        if wind is not None:
            _headwind, crosswind_from_right = wind.components_mps(heading)
            sideslip_deg = math.degrees(math.atan2(crosswind_from_right, speed_mps))
        # Steer toward the centerline: a nose offset proportional to lateral.
        heading_target = self.runway.heading_deg - clamp(
            guidance.geometry.lateral_m * ROLLOUT_LATERAL_INTERCEPT_DEG_PER_M,
            -ROLLOUT_LATERAL_INTERCEPT_LIMIT_DEG, ROLLOUT_LATERAL_INTERCEPT_LIMIT_DEG,
        )
        heading_error = angle_diff(heading, heading_target)
        proportional = (
            -sideslip_deg * ROLLOUT_WEATHERVANE_RUDDER_PER_DEG
            - heading_error * ROLLOUT_HEADING_RUDDER_PER_DEG
            - self._rollout_heading_rate_deg_s * ROLLOUT_HEADING_RATE_DAMPING
        )
        unclamped = proportional + self._rollout_rudder_trim
        rudder = clamp(unclamped, -ROLLOUT_RUDDER_LIMIT, ROLLOUT_RUDDER_LIMIT)
        if dt > 0.0 and rudder == unclamped:
            self._rollout_rudder_trim = clamp(
                self._rollout_rudder_trim - ROLLOUT_RUDDER_TRIM_GAIN * heading_error * dt,
                -ROLLOUT_RUDDER_TRIM_LIMIT, ROLLOUT_RUDDER_TRIM_LIMIT,
            )
        into_wind_roll = clamp(
            sideslip_deg * ROLLOUT_INTO_WIND_ROLL_PER_DEG,
            -ROLLOUT_INTO_WIND_ROLL_LIMIT, ROLLOUT_INTO_WIND_ROLL_LIMIT,
        )
        return rudder, into_wind_roll

    def _rollout_command(
        self,
        telemetry: Telemetry,
        guidance: LandingGuidance,
    ) -> AxisCommand:
        pitch_deg = math.degrees(telemetry.pitch_rad or 0.0)
        bank_deg = math.degrees(telemetry.bank_rad or 0.0)
        ground_speed = telemetry.ground_speed_kts or telemetry.ias_kts or 0.0
        nose_down_target = aerobrake_ideal_nose_down_kts(self._landing_weight_lb)
        hold_aerobrake = ground_speed > nose_down_target and not guidance.wheel_brake
        if hold_aerobrake:
            # Avoid a new lift demand immediately after the first contact.
            pitch = clamp(
                (AEROBRAKE_TARGET_PITCH_DEG - pitch_deg) * 0.05,
                -0.1,
                0.40,
            )
        else:
            pitch = clamp(-0.12 + (0.5 - pitch_deg) * 0.04, -0.35, 0.15)
        if (
            (telemetry.vertical_speed_mps or 0.0) > ROLLOUT_RISING_RATE_MPS
            or (
                telemetry.agl_m is not None
                and telemetry.agl_m > ROLLOUT_GROUND_CAPTURE_AGL_FT * FEET_TO_METERS
            )
        ):
            self._rollout_rebound_unloading = True
        elif (
            telemetry.agl_m is not None
            and telemetry.agl_m <= ROLLOUT_SETTLED_AGL_FT * FEET_TO_METERS
            and telemetry.vertical_speed_mps is not None
            and telemetry.vertical_speed_mps <= 0.0
        ):
            self._rollout_rebound_unloading = False
        if self._rollout_rebound_unloading:
            # Keep aft stick released until contact height is recovered.
            # Returning it at the top of the rebound caused repeated rises.
            # The independent 20-ft airborne go-around latch remains active.
            pitch = min(pitch, 0.0)
        rudder, into_wind_roll = self._rollout_steering(telemetry, guidance, ground_speed)
        roll = clamp(
            -math.radians(bank_deg) * 0.5 + into_wind_roll,
            -0.1 - ROLLOUT_INTO_WIND_ROLL_LIMIT, 0.1 + ROLLOUT_INTO_WIND_ROLL_LIMIT,
        )
        return AxisCommand(
            pitch=pitch,
            roll=roll,
            rudder=rudder,
            throttle=0.0,
            gear_down=True,
            wheel_brake=guidance.wheel_brake,
        )
