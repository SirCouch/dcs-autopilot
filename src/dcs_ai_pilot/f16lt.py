"""Exact v0.3.0 phase gates copied from the embedded F16LT mission grader."""

from __future__ import annotations

import math
from dataclasses import dataclass

from .mission import (
    FEET_TO_METERS,
    NM_M,
    Runway,
    RunwayGeometry,
    gate_height_ft,
    runway_geometry,
)
from .models import Telemetry

F16LT_VERSION = "0.3.0"

ARM_DWELL_S = 5.0
ARM_GRACE_S = 1.0
ARM_TRACK_TOL_DEG = 5.0
ARM_ADVISORY_TRACK_TOL_DEG = 30.0
ARM_HEADING_TOL_DEG = 20.0
ARM_ALTITUDE_MIN_FT = 1_000.0
ARM_ALTITUDE_MAX_FT = 2_500.0
ARM_VERTICAL_SPEED_LIMIT_FPM = 1_500.0
ARM_MINIMUM_AIRSPEED_KTS = 300.0
ARM_MAXIMUM_MACH = 1.0
ARM_CORRIDOR_ENTRY_M = -3.0 * NM_M
ARM_CORRIDOR_EXIT_PAST_END_M = 0.5 * NM_M
ARM_CORRIDOR_HALF_WIDTH_M = 0.5 * NM_M

CIRCUIT_EXIT_ALTITUDE_AGL_FT = 3_000.0
CIRCUIT_EXIT_RANGE_NM = 6.0
CIRCUIT_TOUCH_AND_GO_CLIMB_FT = 50.0

BREAK_START_HEADING_CHANGE_DEG = 5.0
BREAK_START_BANK_DEG = 40.0
BREAK_END_BANK_DEG = 30.0
BREAK_END_HOLD_S = 0.4

PERCH_MINIMUM_SPACING_M = 300.0
PERCH_LATE_RATIO = 2.5
FINAL_TURN_START_BANK_DEG = 20.0
FINAL_ENTRY_MAX_RANGE_M = 2.5 * NM_M
FINAL_ENTRY_CROSS_LINEUP_DEG = 0.6
FINAL_ENTRY_LEVEL_LINEUP_DEG = 3.2
FINAL_ENTRY_LEVEL_BANK_DEG = 5.0
SHORT_FINAL_AGL_FT = 150.0

ROLLOUT_PHASE_DELAY_S = 1.0
ROLLOUT_STOP_SPEED_KTS = 30.0
ROLLOUT_TIMEOUT_S = 30.0
ROLLOUT_PAVEMENT_MARGIN_M = 10.0

# Scored targets read by f16_landing_grading_overlay.lua from the embedded
# F16LT v0.3.0 definitions. These remain authoritative over learned human
# aggregates.
PATTERN_ALTITUDE_AGL_FT = 1_500.0
DOWNWIND_ROLLOUT_AIRSPEED_KTS = 220.0
DOWNWIND_AIRSPEED_KTS = 200.0
DOWNWIND_SPACING_NM = 1.20
FINAL_TURN_ALTITUDE_AGL_FT = 800.0
FINAL_TURN_BANK_DEG = 45.0
FINAL_TURN_AOA_DEG = 11.0
FINAL_GLIDEPATH_DEG = 2.5
TOUCHDOWN_AIMPOINT_FT = 1_000.0
TOUCHDOWN_AIMPOINT_HALF_LENGTH_FT = 150.0
TOUCHDOWN_ZONE_END_FT = 2_000.0
TOUCHDOWN_LATE_ZERO_FT = 3_500.0
TOUCHDOWN_TARGET_AOA_DEG = 13.0
AEROBRAKE_TARGET_PITCH_DEG = 11.0

LANDING_WEIGHT_REFERENCE_LB = 20_000.0
LANDING_WEIGHT_MINIMUM_LB = 16_000.0
LANDING_WEIGHT_MAXIMUM_LB = 44_000.0
LANDING_WEIGHT_REFERENCE_CAS_AT_11_AOA_KTS = 145.0
LANDING_WEIGHT_CAS_PER_AOA_DEG_KTS = 5.0
AEROBRAKE_REFERENCE_WEIGHT_LB = 20_000.0
AEROBRAKE_WEIGHT_ALLOWANCE_FACTOR = 0.50
AEROBRAKE_IDEAL_NOSE_DOWN_KTS = 100.0


def angle_diff(a_deg: float, b_deg: float) -> float:
    """Smallest signed angular difference ``a - b`` in degrees."""
    return (a_deg - b_deg + 180.0) % 360.0 - 180.0


def break_reference_bank_deg(cas_kts: float | None) -> float:
    """The grader's one-G-per-100-KCAS Break reference bank."""
    reference_g = max((cas_kts or 0.0) * 0.01, 1.0)
    return math.degrees(math.acos(1.0 / reference_g))


def estimate_landing_weight_lb(cas_kts: float | None, aoa_deg: float | None) -> float | None:
    """Mirror the grader's stable, configured F-16 aerodynamic weight estimate."""

    if cas_kts is None or aoa_deg is None:
        return None
    if not math.isfinite(cas_kts) or not math.isfinite(aoa_deg):
        return None
    if not 10.5 <= aoa_deg <= 13.5 or cas_kts <= 0.0:
        return None
    reference_cas = LANDING_WEIGHT_REFERENCE_CAS_AT_11_AOA_KTS - (
        LANDING_WEIGHT_CAS_PER_AOA_DEG_KTS * (aoa_deg - 11.0)
    )
    estimate = LANDING_WEIGHT_REFERENCE_LB * (cas_kts / reference_cas) ** 2
    if not LANDING_WEIGHT_MINIMUM_LB <= estimate <= LANDING_WEIGHT_MAXIMUM_LB:
        return None
    return estimate


def on_speed_cas_kts(weight_lb: float | None, aoa_deg: float) -> float | None:
    """Return the inverse of F16LT's weight estimate at a requested AoA."""

    if weight_lb is None or not math.isfinite(weight_lb) or not math.isfinite(aoa_deg):
        return None
    if not LANDING_WEIGHT_MINIMUM_LB <= weight_lb <= LANDING_WEIGHT_MAXIMUM_LB:
        return None
    reference_cas = LANDING_WEIGHT_REFERENCE_CAS_AT_11_AOA_KTS - (
        LANDING_WEIGHT_CAS_PER_AOA_DEG_KTS * (aoa_deg - 11.0)
    )
    if reference_cas <= 0.0:
        return None
    return reference_cas * math.sqrt(weight_lb / LANDING_WEIGHT_REFERENCE_LB)


def aerobrake_ideal_nose_down_kts(weight_lb: float | None) -> float:
    """Mirror the overlay's partially weight-adjusted ideal nose-down speed."""

    effective_weight = max(weight_lb or AEROBRAKE_REFERENCE_WEIGHT_LB, 20_000.0)
    theoretical_scale = math.sqrt(effective_weight / AEROBRAKE_REFERENCE_WEIGHT_LB)
    scale = 1.0 + (theoretical_scale - 1.0) * AEROBRAKE_WEIGHT_ALLOWANCE_FACTOR
    return AEROBRAKE_IDEAL_NOSE_DOWN_KTS * scale


def perch_gate_met(geometry: RunwayGeometry) -> bool:
    """True on/past the grader's 45-degree line from the threshold."""
    return (
        geometry.along_m <= -abs(geometry.lateral_m)
        and abs(geometry.lateral_m) > PERCH_MINIMUM_SPACING_M
    )


def final_entry_gate_met(geometry: RunwayGeometry, bank_deg: float) -> bool:
    """Bankler-style centerline/wings-level final-entry test used by F16LT."""
    lineup = geometry.lineup_deg
    if not (
        geometry.along_m < 0.0
        and geometry.along_m > -FINAL_ENTRY_MAX_RANGE_M
        and lineup is not None
    ):
        return False
    crossed_centerline = abs(lineup) < FINAL_ENTRY_CROSS_LINEUP_DEG
    wings_level_near = (
        abs(lineup) < FINAL_ENTRY_LEVEL_LINEUP_DEG
        and abs(bank_deg) < FINAL_ENTRY_LEVEL_BANK_DEG
    )
    return crossed_centerline or wings_level_near


@dataclass(frozen=True, slots=True)
class PhaseTransition:
    previous: str
    current: str
    reason: str


MIRRORED_PHASES = frozenset({
    "SEARCH", "ARMING", "INITIAL", "BREAK", "DOWNWIND", "PERCH", "FINAL_TURN", "FINAL",
    "SHORT_FINAL", "TOUCHDOWN", "ROLLOUT", "UPWIND", "DEBRIEF",
})


class F16LTPhaseTracker:
    """Mirror the embedded grader's OVERHEAD circuit phase transitions.

    DCS's mission grader owns the authoritative state when its Lua API is
    available. This mirror is the narrow fallback for the stock export path.
    It intentionally takes an explicit ``in_air`` observation for touchdown;
    it never manufactures contact merely because the aircraft is low.
    """

    def __init__(self, runway: Runway) -> None:
        self.runway = runway
        self.phase = "SEARCH"
        self.fault: str | None = None
        self.last_transition: PhaseTransition | None = None
        self.arm_dwell_s = 0.0
        self._arm_grace_s = ARM_GRACE_S
        self._state_hold_s = 0.0
        self._last_model_time: float | None = None
        self._phase_entered_model_time: float | None = None
        self._touchdown_model_time: float | None = None
        self._previous_in_air: bool | None = None

    def _transition(self, phase: str, reason: str, model_time: float) -> None:
        if phase == self.phase:
            return
        previous = self.phase
        self.phase = phase
        self._phase_entered_model_time = model_time
        self._state_hold_s = 0.0
        self.last_transition = PhaseTransition(previous, phase, reason)

    def synchronize(self, phase: str, model_time: float) -> None:
        """Adopt the live grader's phase so this mirror can take over mid-pattern.

        While the trainer is authoritative, the mirror still consumes every
        sample but would drift from the trainer's phase. Syncing it keeps it
        ready to continue from the same phase if the trainer state disappears.
        """

        if phase in MIRRORED_PHASES:
            self._transition(phase, "synchronized to live F16LT state", model_time)

    def _reset_arm(self) -> None:
        self.arm_dwell_s = 0.0
        self._arm_grace_s = ARM_GRACE_S

    def _sample_dt(self, telemetry: Telemetry) -> float:
        if self._last_model_time is None:
            self._last_model_time = telemetry.model_time
            return 0.0
        dt = telemetry.model_time - self._last_model_time
        self._last_model_time = telemetry.model_time
        if dt < 0.0:
            self.reset()
            self._last_model_time = telemetry.model_time
            return 0.0
        return dt

    def reset(self) -> None:
        self.phase = "SEARCH"
        self.fault = None
        self.last_transition = None
        self._reset_arm()
        self._state_hold_s = 0.0
        self._last_model_time = None
        self._phase_entered_model_time = None
        self._touchdown_model_time = None
        self._previous_in_air = None

    def _ground_track_deg(self, telemetry: Telemetry) -> float | None:
        velocity = telemetry.velocity_mps
        if velocity is None or math.hypot(velocity.x, velocity.z) < 0.5:
            return None
        return math.degrees(math.atan2(velocity.z, velocity.x)) % 360.0

    def _inside_corridor(self, geometry: RunwayGeometry) -> bool:
        return (
            geometry.along_m >= ARM_CORRIDOR_ENTRY_M
            and geometry.along_m <= self.runway.length_m + ARM_CORRIDOR_EXIT_PAST_END_M
            and abs(geometry.lateral_m) <= ARM_CORRIDOR_HALF_WIDTH_M
        )

    def _arming_conditions_met(
        self,
        telemetry: Telemetry,
        geometry: RunwayGeometry,
    ) -> bool:
        track = self._ground_track_deg(telemetry)
        heading = telemetry.heading_deg
        # Height above the runway, not radar AGL: terrain under the initial
        # must not move the arming window.
        height_ft = gate_height_ft(self.runway, telemetry)
        vertical_speed_fpm = (
            None
            if telemetry.vertical_speed_mps is None
            else telemetry.vertical_speed_mps / FEET_TO_METERS * 60.0
        )
        return (
            self._inside_corridor(geometry)
            and track is not None
            and abs(angle_diff(track, self.runway.heading_deg)) <= ARM_TRACK_TOL_DEG
            and heading is not None
            and abs(angle_diff(heading, self.runway.heading_deg)) <= ARM_HEADING_TOL_DEG
            and height_ft is not None
            and ARM_ALTITUDE_MIN_FT <= height_ft <= ARM_ALTITUDE_MAX_FT
            and vertical_speed_fpm is not None
            and abs(vertical_speed_fpm) <= ARM_VERTICAL_SPEED_LIMIT_FPM
            and telemetry.ias_kts is not None
            and telemetry.ias_kts >= ARM_MINIMUM_AIRSPEED_KTS
            and (telemetry.mach is None or telemetry.mach <= ARM_MAXIMUM_MACH)
        )

    def update(self, telemetry: Telemetry, *, in_air: bool | None = None) -> str:
        """Consume one export sample and return the mirrored grader phase."""
        self.last_transition = None
        dt = self._sample_dt(telemetry)
        geometry = runway_geometry(self.runway, telemetry)
        heading = (
            self.runway.heading_deg if telemetry.heading_deg is None else telemetry.heading_deg
        )
        bank_deg = math.degrees(telemetry.bank_rad or 0.0)
        vertical_speed_fpm = (telemetry.vertical_speed_mps or 0.0) / FEET_TO_METERS * 60.0
        # Height above the runway, not radar AGL (see gate_height_ft).
        gate_ft = gate_height_ft(self.runway, telemetry)
        height_ft = 0.0 if gate_ft is None else gate_ft
        ground_speed_kts = telemetry.ground_speed_kts or telemetry.ias_kts or 0.0
        model_time = telemetry.model_time

        if self.phase == "SEARCH":
            track = self._ground_track_deg(telemetry)
            if (
                self._inside_corridor(geometry)
                and track is not None
                and abs(angle_diff(track, self.runway.heading_deg))
                <= ARM_ADVISORY_TRACK_TOL_DEG
            ):
                self._reset_arm()
                self._transition("ARMING", "initial corridor acquired", model_time)

        elif self.phase == "ARMING":
            if not self._inside_corridor(geometry):
                self._reset_arm()
                self._transition("SEARCH", "left initial corridor", model_time)
            elif self._arming_conditions_met(telemetry, geometry):
                self.arm_dwell_s += dt
                self._arm_grace_s = min(ARM_GRACE_S, self._arm_grace_s + dt * 0.5)
                if self.arm_dwell_s >= ARM_DWELL_S:
                    self._transition("INITIAL", "five-second arming dwell complete", model_time)
            elif self.arm_dwell_s > 0.0:
                self._arm_grace_s -= dt
                if self._arm_grace_s <= 0.0:
                    self._reset_arm()

        elif self.phase == "INITIAL":
            heading_change = abs(angle_diff(heading, self.runway.heading_deg))
            break_started = (
                heading_change > BREAK_START_HEADING_CHANGE_DEG
                and abs(bank_deg) > BREAK_START_BANK_DEG
            )
            if break_started:
                self._transition("BREAK", "bank and heading-change Break gate", model_time)
            elif geometry.along_m > self.runway.length_m + ARM_CORRIDOR_EXIT_PAST_END_M:
                # The embedded trainer aborts only the current pass here. Its
                # circuit remains active and it enters UPWIND so the next
                # closed break can start a new pass without re-arming.
                self._transition("UPWIND", "No break - flew through the pattern", model_time)

        elif self.phase == "UPWIND":
            heading_change = abs(angle_diff(heading, self.runway.heading_deg))
            if (
                heading_change > BREAK_START_HEADING_CHANGE_DEG
                and abs(bank_deg) > BREAK_START_BANK_DEG
            ):
                self._transition(
                    "BREAK",
                    "closed-pattern bank and heading-change Break gate",
                    model_time,
                )

        elif self.phase == "BREAK":
            if abs(bank_deg) < BREAK_END_BANK_DEG:
                self._state_hold_s += dt
                if self._state_hold_s >= BREAK_END_HOLD_S:
                    self._transition(
                        "DOWNWIND",
                        "bank below 30 degrees for 0.4 seconds",
                        model_time,
                    )
            else:
                self._state_hold_s = 0.0

        elif self.phase == "DOWNWIND":
            if perch_gate_met(geometry):
                self._transition("PERCH", "45-degree threshold bearing", model_time)

        elif self.phase == "PERCH":
            if abs(bank_deg) > FINAL_TURN_START_BANK_DEG and vertical_speed_fpm < 0.0:
                self._transition("FINAL_TURN", "descending turn above 20 degrees bank", model_time)

        elif self.phase == "FINAL_TURN":
            if final_entry_gate_met(geometry, bank_deg):
                self._transition("FINAL", "grader centerline capture", model_time)

        elif self.phase in {"FINAL", "SHORT_FINAL"}:
            if self.phase == "FINAL" and height_ft <= SHORT_FINAL_AGL_FT:
                self._transition("SHORT_FINAL", "150 ft AGL sampling gate", model_time)

            if in_air is False and self._previous_in_air is not False:
                self._touchdown_model_time = model_time
                self._transition("TOUCHDOWN", "confirmed weight on wheels", model_time)
            elif vertical_speed_fpm > 500.0 and height_ft > 200.0:
                self._state_hold_s += dt
                if self._state_hold_s > 2.0:
                    self._transition("UPWIND", "go-around / low approach", model_time)
            else:
                self._state_hold_s = 0.0

        elif self.phase == "TOUCHDOWN":
            if (
                in_air is True
                and height_ft > CIRCUIT_TOUCH_AND_GO_CLIMB_FT
                and vertical_speed_fpm > 300.0
            ):
                self._transition("UPWIND", "touch-and-go climb-out", model_time)
            else:
                entered = self._phase_entered_model_time or model_time
                if model_time - entered > ROLLOUT_PHASE_DELAY_S:
                    self._transition("ROLLOUT", "one second after touchdown", model_time)

        elif self.phase == "ROLLOUT":
            if (
                in_air is True
                and height_ft > CIRCUIT_TOUCH_AND_GO_CLIMB_FT
                and vertical_speed_fpm > 300.0
            ):
                self._transition("UPWIND", "touch-and-go climb-out", model_time)
            else:
                touchdown = self._touchdown_model_time or model_time
                off_pavement = abs(geometry.lateral_m) > (
                    self.runway.width_m * 0.5 + ROLLOUT_PAVEMENT_MARGIN_M
                )
                if (
                    ground_speed_kts < ROLLOUT_STOP_SPEED_KTS
                    or off_pavement
                    or model_time - touchdown > ROLLOUT_TIMEOUT_S
                ):
                    self._transition("DEBRIEF", "rollout complete", model_time)

        self._previous_in_air = in_air
        return self.phase


class ExportContactDetector:
    """Conservative WOW proxy for Export.lua, which lacks Unit:inAir()."""

    def __init__(self, runway: Runway) -> None:
        self.runway = runway
        self._last_model_time: float | None = None
        self._contact_hold_s = 0.0
        self._contact_confirmed = False

    def update(self, telemetry: Telemetry) -> bool:
        dt = 0.0
        if self._last_model_time is not None:
            if telemetry.model_time < self._last_model_time:
                self._contact_confirmed = False
                self._contact_hold_s = 0.0
            dt = max(0.0, telemetry.model_time - self._last_model_time)
        self._last_model_time = telemetry.model_time

        geometry = runway_geometry(self.runway, telemetry)
        agl_ft = float("inf") if telemetry.agl_m is None else telemetry.agl_m / FEET_TO_METERS
        if self._contact_confirmed:
            # Use hysteresis above the 10-ft contact band. Ground contact is
            # persistent during rollout, but never across a bounce/climb-out.
            if agl_ft > 20.0 or telemetry.gear_down is False:
                self._contact_confirmed = False
                self._contact_hold_s = 0.0
                return True
            return False
        vertical_speed_fpm = (
            float("inf")
            if telemetry.vertical_speed_mps is None
            else abs(telemetry.vertical_speed_mps / FEET_TO_METERS * 60.0)
        )
        ground_speed_kts = telemetry.ground_speed_kts or telemetry.ias_kts or 0.0
        contact_candidate = (
            telemetry.gear_down is True
            and 0.0 <= geometry.along_m <= self.runway.length_m
            and abs(geometry.lateral_m) <= self.runway.width_m * 0.5
            and agl_ft <= 10.0
            and vertical_speed_fpm <= 120.0
            and ground_speed_kts >= ROLLOUT_STOP_SPEED_KTS
        )
        if contact_candidate:
            self._contact_hold_s += dt
            if self._contact_hold_s >= 0.30:
                self._contact_confirmed = True
        else:
            self._contact_hold_s = 0.0
        return not self._contact_confirmed
