"""Runway recovery and no-.miz handoff to the exact F16LT overhead pattern."""

from __future__ import annotations

import math
import re
import time
import unicodedata
from dataclasses import dataclass

from .control import ControllerConfig, FlightController
from .f16lt import (
    ARM_ALTITUDE_MIN_FT,
    ARM_MINIMUM_AIRSPEED_KTS,
    PATTERN_ALTITUDE_AGL_FT,
    ExportContactDetector,
    F16LTPhaseTracker,
    angle_diff,
)
from .landing import (
    INITIAL_INTERCEPT_DEG_PER_M,
    LandingGuidance,
    LandingProfileExecutor,
    course_hold_bank_gain,
)
from .mission import (
    FEET_TO_METERS,
    NM_M,
    MissionState,
    Runway,
    RunwayCatalogEntry,
    RunwaySituation,
    runway_situation,
)
from .models import AxisCommand, FlightDirective, Telemetry, clamp
from .runway_suitability import (
    PARALLEL_RUNWAY_MAX_ANGLE_DEG,
    isa_density_ratio,
    parallel_runway_side,
    runway_rejection,
)
from .safety import SafetyGate, TargetLimits

PROFILE_NAME = "DCS runway recovery + F-16 overhead landing"
INITIAL_POINT_NM = 5.0
INITIAL_POINT_CAPTURE_RADIUS_NM = 3.0
ARRIVAL_START_NM = 12.0
ARRIVAL_PATH_DEG = 2.0
RECOVERY_AIRSPEED_KTS = 320.0
RECOVERY_MAX_BANK_DEG = 25.0
# Every control phase comes from the pilot's own tracker on DCS export
# telemetry; see RunwayRecoveryExecutor._effective_mission.
PILOT_PHASE_SOURCE = "pilot phase tracker on DCS export telemetry"
# Recovery descent guard. The same flight-path angle sinks faster in thin air
# (true airspeed is IAS/sqrt(sigma)), so the limit scales with field density
# altitude as the pattern sink guards do. Arming catches the practice air start
# mid-dive (about -1,000 fpm/s; armed at -2,041 fpm at Kerman on 2026-10-08,
# and the 0.6 pull-out stick passed -2,360 fpm 0.45 s later through the FLCS
# lag), so for the first seconds it allows a little beyond the armed descent.
RECOVERY_MAX_DESCENT_MPS = 12.0
RECOVERY_ENTRY_GRACE_S = 3.0
RECOVERY_ENTRY_SINK_ALLOWANCE_MPS = 3.0


def normalized_airfield_name(value: str) -> str:
    """Normalize common DCS/briefing variations without guessing an airport."""

    ignored = {
        "ab",
        "afb",
        "airbase",
        "airfield",
        "airport",
        "international",
        "intl",
    }
    normalized = "".join(
        char for char in unicodedata.normalize("NFKD", value.casefold())
        if not unicodedata.combining(char)
    )
    return "".join(
        word
        for word in re.findall(r"[^\W_]+", normalized)
        if word not in ignored
    )


def normalized_runway_designator(value: str) -> str:
    text = re.sub(r"^\s*(?:rwy|runway)\s*", "", value, flags=re.IGNORECASE)
    match = re.fullmatch(r"0*(\d{1,2})\s*([LRC]?)", text.strip(), flags=re.IGNORECASE)
    if match is None:
        return re.sub(r"\s+", "", text).upper()
    return f"{int(match.group(1)):02d}{match.group(2).upper()}"


def runways_match(left: Runway, right: Runway) -> bool:
    """Require geometric agreement before trusting a live trainer phase."""

    threshold_distance = math.hypot(
        left.threshold_x_m - right.threshold_x_m,
        left.threshold_z_m - right.threshold_z_m,
    )
    return bool(
        threshold_distance <= 150.0
        and abs(angle_diff(left.heading_deg, right.heading_deg)) <= 3.0
    )


# Landing-direction wind limits. Every live landing so far was flown in calm
# air, so these are deliberately conservative until crosswind is qualified.
MAX_CROSSWIND_KTS = 15.0
MAX_TAILWIND_KTS = 5.0
# Directions whose headwinds differ by less than this are treated as equal,
# and the nearer threshold wins.
HEADWIND_TIE_KTS = 1.0


def _threshold_distance(entry: RunwayCatalogEntry, north_m: float, east_m: float) -> float:
    return math.hypot(entry.runway.threshold_x_m - north_m, entry.runway.threshold_z_m - east_m)


def _centerline_offset_m(entry: RunwayCatalogEntry, north_m: float, east_m: float) -> float:
    """Distance right of the runway's extended centerline (negative: left)."""
    heading = entry.runway.heading_rad
    return (
        -(north_m - entry.runway.threshold_x_m) * math.sin(heading)
        + (east_m - entry.runway.threshold_z_m) * math.cos(heading)
    )


def select_runway(
    entries: tuple[RunwayCatalogEntry, ...],
    *,
    north_m: float,
    east_m: float,
    airbase: str = "",
    designator: str = "",
    max_crosswind_kts: float = MAX_CROSSWIND_KTS,
    max_tailwind_kts: float = MAX_TAILWIND_KTS,
    weight_lb: float | None = None,
    density_ratio: float | None = None,
    atmosphere_scale: float = 1.0,
    gust_kts: float = 0.0,
) -> tuple[RunwayCatalogEntry, str]:
    """Select a usable live runway anywhere in the catalogue, into wind when known.

    With no airbase, the nearest airbase with at least one usable runway is
    used (skipping closer unsuitable strips). Each landing direction must be
    within the crosswind and tailwind limits, leave room to stop, and have
    pattern-area and arrival-corridor terrain clearance. Explicitly named
    unusable runways or airbases are refused with reasons. Among usable
    directions, the most headwind wins; without wind data, the nearest
    threshold wins.
    """

    candidates = list(entries)
    if not candidates:
        raise ValueError("the live DCS runway catalogue is empty")

    if airbase.strip():
        wanted = normalized_airfield_name(airbase)
        if not wanted:
            raise ValueError("airbase name must include a distinguishing name")
        literal = [entry for entry in candidates
                   if entry.runway.airbase.casefold() == airbase.strip().casefold()]
        exact = literal or [
            entry
            for entry in candidates
            if normalized_airfield_name(entry.runway.airbase) == wanted
        ]
        if not exact:
            partial = [
                entry
                for entry in candidates
                if wanted
                and (
                    wanted in normalized_airfield_name(entry.runway.airbase)
                    or normalized_airfield_name(entry.runway.airbase) in wanted
                )
            ]
            names = {entry.runway.airbase.casefold() for entry in partial}
            if len(names) == 1:
                exact = partial
        if not exact:
            available = ", ".join(
                sorted({entry.runway.airbase for entry in candidates}, key=str.casefold)[:12]
            )
            raise ValueError(
                f"airbase {airbase!r} is not in the live DCS runway catalogue; "
                f"available: {available or 'none'}"
            )
        candidates = exact

    if designator.strip():
        wanted_designator = normalized_runway_designator(designator)
        matching = [
            entry
            for entry in candidates
            if normalized_runway_designator(entry.runway.designator) == wanted_designator
        ]
        if not matching:
            available = ", ".join(
                sorted({entry.runway.designator for entry in candidates})
            )
            raise ValueError(
                f"runway {designator!r} is not available at the selected airbase; "
                f"available: {available or 'none'}"
            )
        candidates = matching

    if airbase.strip() and len({entry.runway.airbase.casefold() for entry in candidates}) > 1:
        names = ", ".join(sorted({entry.runway.airbase for entry in candidates}))
        raise ValueError(f"airbase {airbase!r} is ambiguous; use an exact name: {names}")

    def _partition_acceptable(
        group: list[RunwayCatalogEntry],
    ) -> tuple[list[RunwayCatalogEntry], list[str]]:
        ok_entries: list[RunwayCatalogEntry] = []
        reasons: list[str] = []
        for entry in group:
            reason = runway_rejection(
                entry,
                weight_lb=weight_lb,
                max_crosswind_kts=max_crosswind_kts,
                max_tailwind_kts=max_tailwind_kts,
                density_ratio=density_ratio,
                atmosphere_scale=atmosphere_scale,
                gust_kts=gust_kts,
            )
            if reason is None:
                ok_entries.append(entry)
            else:
                reasons.append(f"{entry.runway.designator}: {reason}")
        return ok_entries, reasons

    skipped_airbases: list[str] = []
    if not airbase.strip() and not designator.strip():
        grouped: dict[str, list[RunwayCatalogEntry]] = {}
        for entry in candidates:
            grouped.setdefault(entry.runway.airbase.casefold(), []).append(entry)
        ordered_groups = sorted(
            grouped.values(),
            key=lambda group: (
                min(_threshold_distance(entry, north_m, east_m) for entry in group),
                group[0].runway.airbase.casefold(),
            ),
        )
        acceptable: list[RunwayCatalogEntry] = []
        first_airbase = ordered_groups[0][0].runway.airbase
        first_rejections: list[str] = []
        for index, group in enumerate(ordered_groups):
            ok_entries, reasons = _partition_acceptable(group)
            if index == 0:
                first_rejections = reasons
            if ok_entries:
                acceptable = ok_entries
                break
            skipped_airbases.append(group[0].runway.airbase)
        if not acceptable:
            extra = (
                f" (and {len(ordered_groups) - 1} other airbase(s))"
                if len(ordered_groups) > 1
                else ""
            )
            raise ValueError(
                f"no usable runway at {first_airbase}{extra} ({'; '.join(first_rejections)})"
            )
    else:
        acceptable, rejections = _partition_acceptable(candidates)
        if not acceptable:
            raise ValueError(
                f"no usable runway at {candidates[0].runway.airbase} ({'; '.join(rejections)})"
            )
    candidates = acceptable
    wind_known = all(entry.wind_components_kts() is not None for entry in candidates)
    if wind_known:
        best = max((entry.wind_components_kts() or (0.0, 0.0))[0] for entry in acceptable)
        candidates = [
            entry for entry in acceptable
            if (entry.wind_components_kts() or (0.0, 0.0))[0] >= best - HEADWIND_TIE_KTS
        ]

    nearest = min(
        candidates,
        key=lambda entry: (
            _threshold_distance(entry, north_m, east_m),
            entry.runway.airbase.casefold(),
            normalized_runway_designator(entry.runway.designator),
        ),
    )
    # DCS gives parallel strips the same designator; take the one the jet is
    # lined up with, not the nearer threshold. Live 2026-10-08: spawned on
    # Al Dhafra's right-hand 13, the pilot crossed 1.3 km to the left one.
    parallel = [
        entry for entry in candidates
        if entry.runway.airbase.casefold() == nearest.runway.airbase.casefold()
        and abs(angle_diff(entry.runway.heading_deg, nearest.runway.heading_deg))
        <= PARALLEL_RUNWAY_MAX_ANGLE_DEG
    ]
    selected = min(
        parallel,
        key=lambda entry: (
            abs(_centerline_offset_m(entry, north_m, east_m)),
            _threshold_distance(entry, north_m, east_m),
        ),
    )
    if airbase.strip() and designator.strip():
        basis = "requested live DCS airbase and runway"
    elif airbase.strip():
        basis = "requested live DCS airbase"
    elif designator.strip():
        basis = "requested runway designator; nearest matching threshold"
    elif skipped_airbases:
        skipped = ", ".join(skipped_airbases[:4])
        basis = f"nearest usable live DCS airbase (skipped closer unsuitable: {skipped})"
    else:
        basis = "nearest live DCS airbase"
    if wind_known:
        headwind, crosswind = selected.wind_components_kts() or (0.0, 0.0)
        side = "right" if crosswind >= 0 else "left"
        basis += (
            f"; within wind limits, headwind {headwind:.0f} kt, "
            f"crosswind {abs(crosswind):.0f} kt from the {side}"
        )
        if not designator.strip():
            basis += "; most-into-wind direction"
    elif not designator.strip():
        basis += "; wind unavailable, nearest directional threshold"
    if len(parallel) > 1:
        others_side = parallel_runway_side(selected, tuple(parallel))
        side = {"left": "right", "right": "left"}.get(others_side or "", "center")
        basis += (
            f"; {side} of {len(parallel)} parallel runways, "
            f"the extended centerline nearest the jet "
            f"({abs(_centerline_offset_m(selected, north_m, east_m)):.0f} m)"
        )
    return selected, basis


@dataclass(frozen=True, slots=True)
class RecoveryGuidance:
    trainer_phase: str
    phase_source: str
    control_stage: str
    directive: FlightDirective
    max_bank_deg: float
    situation: RunwaySituation
    initial_point_north_m: float
    initial_point_east_m: float
    distance_to_initial_nm: float
    bearing_to_initial_deg: float
    landing_guidance: LandingGuidance | None = None
    # A matching trainer script's own phase, reported only.
    live_trainer_phase: str | None = None

    def as_dict(self) -> dict[str, object]:
        return {
            "name": PROFILE_NAME,
            "trainer_phase": self.trainer_phase,
            "phase_source": self.phase_source,
            "live_trainer_phase": self.live_trainer_phase,
            "control_stage": self.control_stage,
            "target": self.directive.as_dict(),
            "maximum_bank_deg": self.max_bank_deg,
            "runway_relative": self.situation.as_dict(),
            "initial_point": {
                "distance_before_threshold_nm": INITIAL_POINT_NM,
                "world_m": {
                    "x_north": round(self.initial_point_north_m, 1),
                    "z_east": round(self.initial_point_east_m, 1),
                },
                "distance_nm": round(self.distance_to_initial_nm, 2),
                "bearing_true_deg": round(self.bearing_to_initial_deg, 1),
            },
            "pattern_guidance": None
            if self.landing_guidance is None
            else self.landing_guidance.as_dict(),
        }


class RunwayRecoveryExecutor:
    """Recover to a live runway and enter the copied F16LT overhead pattern."""

    def __init__(
        self,
        runway: Runway,
        *,
        traffic_side: str = "left",
        cruise_altitude_ft: float,
        runway_source: str,
        selection_basis: str,
        arrival_terrain_m: float | None = None,
        departure_terrain_m: float | None = None,
    ) -> None:
        if not math.isfinite(cruise_altitude_ft):
            raise ValueError("cruise altitude must be finite")
        self.runway = runway
        self.traffic_side = traffic_side
        self.runway_source = runway_source
        self.selection_basis = selection_basis
        self.arrival_terrain_m = (
            arrival_terrain_m
            if arrival_terrain_m is not None and math.isfinite(arrival_terrain_m)
            else None
        )
        self.departure_terrain_m = (
            departure_terrain_m
            if departure_terrain_m is not None and math.isfinite(departure_terrain_m)
            else None
        )
        self.landing = LandingProfileExecutor(
            runway,
            traffic_side=traffic_side,
            departure_terrain_m=self.departure_terrain_m,
        )
        navigation_safety = SafetyGate(
            TargetLimits(
                min_altitude_ft=min(-100.0, runway.threshold_y_m / FEET_TO_METERS - 100.0),
                max_altitude_ft=50_000.0,
                min_airspeed_kts=150.0,
                max_airspeed_kts=600.0,
            )
        )
        self.navigation_controller = FlightController(
            ControllerConfig(
                max_bank_deg=RECOVERY_MAX_BANK_DEG,
                max_roll_command=0.25,
                max_climb_mps=8.0,
                max_descent_mps=8.0,
                roll_gain=0.8,
                roll_rate_damping=0.38,
                vertical_speed_gain=0.055,
                pitch_gain=1.15,
                # The supervised 425-KCAS startup overshot from sink into a
                # climb, then back through the sink guard. Dampen nose motion
                # before the slower flight-path response reaches its target.
                pitch_rate_damping=3.0,
                throttle_trim=0.60,
                throttle_speed_gain=0.015,
                # Bounded PI speed trim adapts across weights and field density
                # altitudes (e.g. sea level vs. 6,000 ft Kerman/Kabul).
                throttle_speed_integral_gain=0.002,
                vertical_speed_integral_gain=0.0,
                # At -1,960 fpm on startup, the old 0.8/s ramp reached
                # useful lift only after sink crossed 2,360 fpm. Retain
                # pitch-rate damping while building the bounded command sooner.
                pitch_slew_per_s=1.5,
                roll_slew_per_s=0.55,
                throttle_slew_per_s=0.4,
                bank_pitch_feedforward=0.10,
            ),
            safety=navigation_safety,
        )
        pattern_altitude_ft = runway.pattern_altitude_ft_msl
        self.cruise_altitude_ft = clamp(
            max(cruise_altitude_ft, pattern_altitude_ft),
            pattern_altitude_ft,
            50_000.0,
        )
        self._phase_tracker = F16LTPhaseTracker(runway)
        self._contact_detector = ExportContactDetector(runway)
        self._reversal_stage = "NONE"
        self._arrival_committed = False
        self._alignment_committed = False
        self._pattern_committed = False
        self._handed_off = False
        self._live_trainer_phase: str | None = None
        self._current_phase = "SEARCH"
        self._phase_source = PILOT_PHASE_SOURCE
        self._last_guidance: RecoveryGuidance | None = None
        self._entry_time_s: float | None = None
        self._entry_vertical_speed_mps = 0.0

    @property
    def controller(self) -> FlightController:
        return self.landing.controller if self._handed_off else self.navigation_controller

    @property
    def last_guidance(self) -> RecoveryGuidance | None:
        return self._last_guidance

    @property
    def handed_off(self) -> bool:
        return self._handed_off

    @property
    def current_phase(self) -> str:
        return self._current_phase

    def reset(self) -> None:
        self.navigation_controller.reset()
        self.landing.reset()
        self._phase_tracker.reset()
        self._contact_detector = ExportContactDetector(self.runway)
        self._reversal_stage = "NONE"
        self._arrival_committed = False
        self._alignment_committed = False
        self._pattern_committed = False
        self._handed_off = False
        self._live_trainer_phase = None
        self._current_phase = "SEARCH"
        self._phase_source = PILOT_PHASE_SOURCE
        self._last_guidance = None
        self._entry_time_s = None
        self._entry_vertical_speed_mps = 0.0

    def reference_context(self) -> dict[str, object]:
        landing_reference = self.landing.reference_context()
        return {
            "runway_selection": {
                "source": self.runway_source,
                "basis": self.selection_basis,
                "runway": self.runway.summary(),
            },
            "recovery_targets": {
                "initial_point_nm_before_threshold": INITIAL_POINT_NM,
                "initial_capture_radius_nm": INITIAL_POINT_CAPTURE_RADIUS_NM,
                "initial_altitude_agl_ft": PATTERN_ALTITUDE_AGL_FT,
                "initial_airspeed_kcas": RECOVERY_AIRSPEED_KTS,
                "maximum_recovery_bank_deg": RECOVERY_MAX_BANK_DEG,
                "arrival_path_deg": ARRIVAL_PATH_DEG,
            },
            "phase_authority": (
                "the pilot's own phase tracker on DCS export telemetry, in any "
                "mission; a matching F16LT trainer's phase is reported, never obeyed"
            ),
            "terrain_limit": (
                "decoded splat classes provide map context only; current DCS AGL is the "
                "safety input and this is not a terrain-avoidance route planner"
            ),
            "landing_profile": landing_reference,
        }

    def _initial_point(self) -> tuple[float, float]:
        distance_m = INITIAL_POINT_NM * NM_M
        return (
            self.runway.threshold_x_m - math.cos(self.runway.heading_rad) * distance_m,
            self.runway.threshold_z_m - math.sin(self.runway.heading_rad) * distance_m,
        )

    def _reversal_gate_point(self) -> tuple[float, float]:
        """Extended-centerline turn-in point behind initial for opposite-end arrivals.

        Flying out to 12.0 NM behind the threshold and turning strictly toward
        the clear traffic side keeps the entire 180-degree reversal off the
        non-traffic terrain and leaves ample room to intercept the 5-NM initial
        without crossing the extended centerline at a steep angle.
        """
        distance_m = 14.0 * NM_M
        return (
            self.runway.threshold_x_m - math.cos(self.runway.heading_rad) * distance_m,
            self.runway.threshold_z_m - math.sin(self.runway.heading_rad) * distance_m,
        )

    def _matching_live_mission(self, mission: MissionState | None) -> MissionState | None:
        if mission is None or not mission.active or mission.version != "0.3.0":
            return None
        live_runway = mission.runway()
        if live_runway is None or not runways_match(self.runway, live_runway):
            return None
        return mission

    def _mirrored_mission(
        self, telemetry: Telemetry, mission: MissionState | None, *, advance: bool
    ) -> MissionState:
        if advance:
            in_air = self._contact_detector.update(telemetry)
            if mission is not None and mission.ownship_in_air is not None:
                in_air = mission.ownship_in_air
            self._phase_tracker.update(telemetry, in_air=in_air)
        return MissionState(
            sequence=telemetry.sequence,
            received_at=time.monotonic(),
            active=True,
            fields={
                "phase": self._phase_tracker.phase,
                "version": "0.3.0",
                "state_source": PILOT_PHASE_SOURCE,
            },
        )

    def _effective_mission(
        self,
        telemetry: Telemetry,
        mission: MissionState | None,
        *,
        advance: bool,
    ) -> MissionState:
        """The pilot's own phase, from DCS export telemetry alone.

        A trainer script in the mission (F16LT) is reported, never obeyed: the
        pilot must land the same way in any .miz on any map, whatever scripts
        the mission or server carries. Live, the trainer held no runway at
        arm, lost its state on the rollout, and could hold the pilot in its
        own arming gates.
        """
        live = self._matching_live_mission(mission)
        self._live_trainer_phase = None if live is None else live.phase
        return self._mirrored_mission(telemetry, mission, advance=advance)

    def _update_handoff(self, phase: str) -> None:
        if phase not in {"SEARCH", "ARMING"}:
            self._pattern_committed = True
        self._handed_off = self._pattern_committed or phase != "SEARCH"

    def _navigation_guidance(
        self,
        telemetry: Telemetry,
        mission: MissionState,
    ) -> RecoveryGuidance:
        if telemetry.position_m is None:
            raise ValueError("runway recovery requires ownship position")
        situation = runway_situation(self.runway, telemetry)
        initial_north, initial_east = self._initial_point()
        delta_north = initial_north - telemetry.position_m.x
        delta_east = initial_east - telemetry.position_m.z
        distance_m = math.hypot(delta_north, delta_east)
        distance_nm = distance_m / NM_M
        bearing = math.degrees(math.atan2(delta_east, delta_north)) % 360.0
        bearing_to_runway_err = abs(angle_diff(bearing, self.runway.heading_deg))
        heading_to_runway_err = (
            abs(angle_diff(telemetry.heading_deg, self.runway.heading_deg))
            if telemetry.heading_deg is not None
            else bearing_to_runway_err
        )

        # When arriving from the departure/opposite end of the runway, fly out
        # to the extended-centerline reversal gate and turn strictly toward the
        # clear traffic side before intercepting the 5-NM initial point.
        course = bearing
        max_bank = RECOVERY_MAX_BANK_DEG
        in_reversal = False
        if not self._alignment_committed:
            if self._reversal_stage == "NONE" and bearing_to_runway_err > 95.0:
                self._reversal_stage = "OUTBOUND"
            if self._reversal_stage == "OUTBOUND":
                gate_north, gate_east = self._reversal_gate_point()
                gate_d_north = gate_north - telemetry.position_m.x
                gate_d_east = gate_east - telemetry.position_m.z
                gate_distance_nm = math.hypot(gate_d_north, gate_d_east) / NM_M
                if (
                    gate_distance_nm <= 1.2
                    or (
                        situation.geometry.along_m <= -13.5 * NM_M
                        and abs(situation.geometry.lateral_m) <= 3.0 * NM_M
                    )
                ):
                    self._reversal_stage = "TURN"
                else:
                    in_reversal = True
                    course = math.degrees(math.atan2(gate_d_east, gate_d_north)) % 360.0
            if self._reversal_stage == "TURN":
                traffic_displacement_m = situation.geometry.lateral_m * self.landing.side
                if heading_to_runway_err <= 95.0 and traffic_displacement_m >= 1.5 * NM_M:
                    self._reversal_stage = "DONE"
                else:
                    in_reversal = True
                    course = (self.runway.heading_deg + self.landing.side * 90.0) % 360.0
                    max_bank = 30.0
            elif self._reversal_stage == "DONE":
                # 60-degree centerline intercept after completing the
                # traffic-side reversal turn so the jet captures the extended
                # centerline well ahead of the 5-NM initial without crossing
                # perpendicular to the runway.
                intercept = clamp(
                    -situation.geometry.lateral_m * INITIAL_INTERCEPT_DEG_PER_M,
                    -60.0,
                    60.0,
                )
                course = (self.runway.heading_deg + intercept) % 360.0
                max_bank = 30.0

        ready_for_alignment = (
            distance_nm <= INITIAL_POINT_CAPTURE_RADIUS_NM
            or (
                self._reversal_stage == "DONE"
                and situation.geometry.along_m < 0.0
                and abs(situation.geometry.lateral_m) <= 2.6 * NM_M
            )
        )
        if not in_reversal and ready_for_alignment and heading_to_runway_err <= 95.0:
            self._alignment_committed = True
        if distance_nm <= ARRIVAL_START_NM:
            self._arrival_committed = True
        if self._alignment_committed:
            # The initial's intercept law; 12 degrees per nm was a 54-s
            # lateral time constant at 320 kt.
            intercept = clamp(
                -situation.geometry.lateral_m * INITIAL_INTERCEPT_DEG_PER_M, -20.0, 20.0,
            )
            course = self.runway.heading_deg + intercept
            stage = "RUNWAY_ALIGNMENT"
            max_bank = 30.0 if heading_to_runway_err > 18.0 else 20.0
        else:
            stage = (
                "RECOVERY_ENROUTE"
                if distance_nm > ARRIVAL_START_NM and not self._arrival_committed
                else "RECOVERY_ARRIVAL"
            )

        pattern_altitude_ft = self.runway.pattern_altitude_ft_msl
        arrival_height_ft = (
            math.tan(math.radians(ARRIVAL_PATH_DEG)) * distance_m / FEET_TO_METERS
        )
        arrival_floor_ft = pattern_altitude_ft
        if self.arrival_terrain_m is not None:
            arrival_floor_ft = max(
                pattern_altitude_ft,
                self.arrival_terrain_m / FEET_TO_METERS + 1_000.0,
            )
        altitude_ft = (
            pattern_altitude_ft
            if self._alignment_committed
            else clamp(
                max(pattern_altitude_ft + arrival_height_ft, arrival_floor_ft),
                arrival_floor_ft,
                max(self.cruise_altitude_ft, arrival_floor_ft),
            )
        )
        # Live radar-AGL terrain protection across all recovery stages: if the
        # aircraft is passing over elevated terrain (e.g. valley foothills),
        # keep a safe AGL buffer above the local ground without disturbing
        # 1,500-ft pattern altitude over flat field terrain.
        if telemetry.agl_m is not None:
            local_ground_ft = (telemetry.position_m.y - telemetry.agl_m) / FEET_TO_METERS
            agl_buffer_ft = 3_200.0 if stage == "RECOVERY_ENROUTE" else 1_200.0
            altitude_ft = min(50_000.0, max(altitude_ft, local_ground_ft + agl_buffer_ft))
        # Crab into the measured wind so the ground track, not the nose,
        # follows the course; a 15-kt crosswind otherwise slid the jet 100 m
        # or more off the initial.
        heading = (course + self.landing.wind_correction_deg(telemetry, course)) % 360.0
        directive = FlightDirective(
            heading_deg=heading,
            altitude_ft=altitude_ft,
            airspeed_kts=RECOVERY_AIRSPEED_KTS,
            rationale=f"{PROFILE_NAME}: {stage}",
            source="codex-runway-recovery",
        )
        return RecoveryGuidance(
            trainer_phase=mission.phase,
            phase_source=self._phase_source,
            control_stage=stage,
            directive=directive,
            max_bank_deg=max_bank,
            situation=situation,
            initial_point_north_m=initial_north,
            initial_point_east_m=initial_east,
            distance_to_initial_nm=distance_nm,
            bearing_to_initial_deg=bearing,
            live_trainer_phase=self._live_trainer_phase,
        )

    def _landing_recovery_guidance(
        self,
        telemetry: Telemetry,
        mission: MissionState,
        landing: LandingGuidance | None = None,
    ) -> RecoveryGuidance:
        landing = landing or self.landing.guidance(telemetry, mission)
        initial_north, initial_east = self._initial_point()
        if telemetry.position_m is None:
            raise ValueError("complete occupied-aircraft telemetry is required")
        delta_north = initial_north - telemetry.position_m.x
        delta_east = initial_east - telemetry.position_m.z
        return RecoveryGuidance(
            trainer_phase=mission.phase,
            phase_source=self._phase_source,
            control_stage=landing.control_stage,
            directive=landing.directive,
            max_bank_deg=landing.max_bank_deg,
            situation=landing.situation,
            initial_point_north_m=initial_north,
            initial_point_east_m=initial_east,
            distance_to_initial_nm=math.hypot(delta_north, delta_east) / NM_M,
            bearing_to_initial_deg=(
                math.degrees(math.atan2(delta_east, delta_north)) % 360.0
            ),
            landing_guidance=landing,
            live_trainer_phase=self._live_trainer_phase,
        )

    def guidance(
        self,
        telemetry: Telemetry,
        mission: MissionState | None,
    ) -> RecoveryGuidance:
        effective = self._effective_mission(telemetry, mission, advance=False)
        self._current_phase = effective.phase
        self._update_handoff(effective.phase)
        if self._handed_off:
            return self._landing_recovery_guidance(telemetry, effective)
        return self._navigation_guidance(telemetry, effective)

    def update(
        self,
        telemetry: Telemetry,
        mission: MissionState | None,
        *,
        dt: float,
    ) -> AxisCommand:
        if self._entry_time_s is None:
            self._entry_time_s = telemetry.model_time
            self._entry_vertical_speed_mps = telemetry.vertical_speed_mps or 0.0
        effective = self._effective_mission(telemetry, mission, advance=True)
        self._current_phase = effective.phase
        self._update_handoff(effective.phase)

        if self._handed_off:
            command = self.landing.update(telemetry, effective, dt=dt)
            self._last_guidance = self._landing_recovery_guidance(
                telemetry,
                effective,
                self.landing.last_guidance,
            )
            return command

        # The landing executor owns the wind and weight estimates; feed it
        # before handoff so the navigation legs can crab.
        self.landing.airframe.update(telemetry)
        guidance = self._navigation_guidance(telemetry, effective)
        self._last_guidance = guidance
        return self.navigation_controller.update(
            telemetry,
            guidance.directive,
            dt=dt,
            max_bank_deg=guidance.max_bank_deg,
            heading_bank_gain=course_hold_bank_gain(
                telemetry, self.navigation_controller.config.heading_bank_gain,
            ),
        )

    def arming_failure(
        self,
        telemetry: Telemetry,
        mission: MissionState | None,
    ) -> str | None:
        guidance = self.guidance(telemetry, mission)
        if guidance.trainer_phase not in {"SEARCH", "ARMING", "INITIAL"}:
            return (
                "runway recovery must arm before the break, not in "
                f"{guidance.trainer_phase}"
            )
        if telemetry.ias_kts is None or telemetry.ias_kts < ARM_MINIMUM_AIRSPEED_KTS:
            return f"runway recovery arming requires at least {ARM_MINIMUM_AIRSPEED_KTS:.0f} kt"
        if telemetry.bank_rad is None or abs(math.degrees(telemetry.bank_rad)) > 15.0:
            return "runway recovery arming requires bank within 15 degrees"
        if telemetry.pitch_rad is None or abs(math.degrees(telemetry.pitch_rad)) > 10.0:
            return "runway recovery arming requires pitch within 10 degrees"
        agl_ft = None if telemetry.agl_m is None else telemetry.agl_m / FEET_TO_METERS
        if guidance.control_stage == "RECOVERY_ENROUTE":
            if agl_ft is None or agl_ft < 3_000.0:
                return "en-route runway recovery arming requires at least 3,000 ft AGL"
        elif agl_ft is None or agl_ft < ARM_ALTITUDE_MIN_FT:
            return f"runway recovery arming requires at least {ARM_ALTITUDE_MIN_FT:.0f} ft AGL"
        return None

    def max_descent_mps(self, model_time: float) -> float:
        """Recovery descent limit: density-scaled, widened just after arming."""
        sigma = min(1.0, isa_density_ratio(max(0.0, self.runway.threshold_y_m)))
        limit = RECOVERY_MAX_DESCENT_MPS / math.sqrt(sigma)
        if (
            self._entry_time_s is not None
            and model_time - self._entry_time_s <= RECOVERY_ENTRY_GRACE_S
        ):
            limit = max(
                limit, -self._entry_vertical_speed_mps + RECOVERY_ENTRY_SINK_ALLOWANCE_MPS,
            )
        return limit

    def envelope_failure(self, telemetry: Telemetry) -> str | None:
        guidance = self._last_guidance
        if guidance is None:
            return "runway recovery has no current guidance"
        pitch_deg = None if telemetry.pitch_rad is None else math.degrees(telemetry.pitch_rad)
        if pitch_deg is None or not -20.0 <= pitch_deg <= 25.0:
            return "pitch angle left the runway-recovery envelope (-20 to 25 degrees)"
        bank_deg = None if telemetry.bank_rad is None else abs(math.degrees(telemetry.bank_rad))
        if bank_deg is None or bank_deg > 40.0:
            return "bank angle exceeded the 40-degree runway-recovery limit"
        if telemetry.ias_kts is None or telemetry.ias_kts < 200.0:
            return "indicated airspeed fell below the 200-kt runway-recovery limit"
        limit_mps = self.max_descent_mps(telemetry.model_time)
        if (
            telemetry.vertical_speed_mps is not None
            and telemetry.vertical_speed_mps < -limit_mps
        ):
            return (
                f"descent rate exceeded {limit_mps / FEET_TO_METERS * 60.0:,.0f} fpm "
                "during runway recovery"
            )
        agl_ft = None if telemetry.agl_m is None else telemetry.agl_m / FEET_TO_METERS
        minimum_agl_ft = 3_000.0 if guidance.control_stage == "RECOVERY_ENROUTE" else 820.0
        if agl_ft is None or agl_ft < minimum_agl_ft:
            return (
                f"altitude fell below {minimum_agl_ft:.0f} ft AGL during "
                f"{guidance.control_stage}"
            )
        return None


__all__ = [
    "INITIAL_POINT_NM",
    "PROFILE_NAME",
    "RecoveryGuidance",
    "RunwayRecoveryExecutor",
    "normalized_airfield_name",
    "normalized_runway_designator",
    "runways_match",
    "select_runway",
]
