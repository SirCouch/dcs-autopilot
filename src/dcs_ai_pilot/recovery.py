"""Runway recovery and no-.miz handoff to the exact F16LT overhead pattern."""

from __future__ import annotations

import math
import re
import time
import unicodedata
from dataclasses import dataclass, replace

from .control import ControllerConfig, FlightController
from .f16lt import (
    ARM_ALTITUDE_MIN_FT,
    ARM_MINIMUM_AIRSPEED_KTS,
    PATTERN_ALTITUDE_AGL_FT,
    ExportContactDetector,
    F16LTPhaseTracker,
    angle_diff,
)
from .landing import LandingGuidance, LandingProfileExecutor
from .mission import (
    FEET_TO_METERS,
    NM_M,
    MissionState,
    Runway,
    RunwayCatalogEntry,
    RunwaySituation,
    runway_contact_height_m,
    runway_geometry,
    runway_situation,
)
from .models import AxisCommand, FlightDirective, Telemetry, clamp
from .runway_suitability import isa_density_ratio, runway_rejection
from .safety import SafetyGate, TargetLimits

PROFILE_NAME = "DCS runway recovery + F-16 overhead landing"
INITIAL_POINT_NM = 5.0
INITIAL_POINT_CAPTURE_RADIUS_NM = 3.0
ARRIVAL_START_NM = 12.0
ARRIVAL_PATH_DEG = 2.0
RECOVERY_AIRSPEED_KTS = 320.0
RECOVERY_MAX_BANK_DEG = 25.0
DEBRIEF_ROLLOUT_MAX_SECONDS = 60.0
DEBRIEF_ROLLOUT_SOURCE = "DCS export ground rollout after live F16LT debrief"
LIVE_LOSS_MIRROR_SOURCE = "DCS export F16LT v0.3.0 phase mirror after live trainer state was lost"
# Airborne pattern phases in which the synchronized mirror may continue if the
# optional trainer's state disappears. Ground phases keep their stricter
# debrief handoff, and UPWIND keeps the trainer's go-around semantics.
# Losing the trainer continues on the synchronized mirror in these phases.
# On the wheels too: live 2026-10-08 run 8 released control at 112 kt on the
# rollout when the trainer's state vanished, leaving the jet unsteered and
# unbraked.
# Recovery descent guard. The same flight-path angle sinks faster in thin air
# (true airspeed is IAS/sqrt(sigma)), so the limit scales with field density
# altitude as the pattern sink guards do. Arming catches the practice air start
# mid-dive (about -1,000 fpm/s; armed at -2,041 fpm at Kerman on 2026-10-08,
# and the 0.6 pull-out stick passed -2,360 fpm 0.45 s later through the FLCS
# lag), so for the first seconds it allows a little beyond the armed descent.
RECOVERY_MAX_DESCENT_MPS = 12.0
RECOVERY_ENTRY_GRACE_S = 3.0
RECOVERY_ENTRY_SINK_ALLOWANCE_MPS = 3.0

LIVE_LOSS_CONTINUABLE_PHASES = frozenset({
    "ARMING", "INITIAL", "BREAK", "DOWNWIND", "PERCH", "FINAL_TURN", "FINAL", "SHORT_FINAL",
    "TOUCHDOWN", "ROLLOUT",
})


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
) -> tuple[RunwayCatalogEntry, str]:
    """Select a usable live runway anywhere in the catalogue, into wind when known.

    With no airbase, the nearest airbase is used. Each landing direction must
    be within the crosswind and tailwind limits, leave room to stop, and have
    pattern-area terrain clearance on at least one side. Unusable runways are
    refused with reasons, even when requested by name. Among usable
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

    if not airbase.strip() and not designator.strip():
        nearest = min(candidates, key=lambda entry: _threshold_distance(entry, north_m, east_m))
        candidates = [
            entry for entry in candidates
            if entry.runway.airbase.casefold() == nearest.runway.airbase.casefold()
        ]

    acceptable = []
    rejections = []
    for entry in candidates:
        reason = runway_rejection(
            entry,
            weight_lb=weight_lb,
            max_crosswind_kts=max_crosswind_kts,
            max_tailwind_kts=max_tailwind_kts,
        )
        if reason is None:
            acceptable.append(entry)
        else:
            rejections.append(f"{entry.runway.designator}: {reason}")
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

    selected = min(
        candidates,
        key=lambda entry: (
            _threshold_distance(entry, north_m, east_m),
            entry.runway.airbase.casefold(),
            normalized_runway_designator(entry.runway.designator),
        ),
    )
    if airbase.strip() and designator.strip():
        basis = "requested live DCS airbase and runway"
    elif airbase.strip():
        basis = "requested live DCS airbase"
    elif designator.strip():
        basis = "requested runway designator; nearest matching threshold"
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

    def as_dict(self) -> dict[str, object]:
        return {
            "name": PROFILE_NAME,
            "trainer_phase": self.trainer_phase,
            "phase_source": self.phase_source,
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
    ) -> None:
        if not math.isfinite(cruise_altitude_ft):
            raise ValueError("cruise altitude must be finite")
        self.runway = runway
        self.traffic_side = traffic_side
        self.runway_source = runway_source
        self.selection_basis = selection_basis
        self.landing = LandingProfileExecutor(runway, traffic_side=traffic_side)
        navigation_safety = SafetyGate(
            TargetLimits(
                min_altitude_ft=-100.0,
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
                # Proportional-only, as live-flown, until learned trim is
                # evaluated for recovery (planning/todo.md, phase 2).
                throttle_speed_integral_gain=0.0,
                vertical_speed_integral_gain=0.0,
                # At -1,960 fpm on startup, the old 0.8/s ramp reached
                # useful lift only after sink crossed 2,360 fpm. Retain
                # pitch-rate damping while building the bounded command sooner.
                pitch_slew_per_s=1.5,
                roll_slew_per_s=0.55,
                throttle_slew_per_s=0.4,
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
        self._alignment_committed = False
        self._pattern_committed = False
        self._handed_off = False
        self._live_state_seen = False
        self._debrief_rollout_identity: tuple[str, str, str] | None = None
        self._debrief_rollout_time_s: float | None = None
        self._current_phase = "SEARCH"
        self._phase_source = "DCS export F16LT v0.3.0 phase mirror"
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
        self._alignment_committed = False
        self._pattern_committed = False
        self._handed_off = False
        self._live_state_seen = False
        self._debrief_rollout_identity = None
        self._debrief_rollout_time_s = None
        self._current_phase = "SEARCH"
        self._phase_source = "DCS export F16LT v0.3.0 phase mirror"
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
                "matching live F16LT v0.3.0 state when available; otherwise the "
                "tested export-telemetry mirror of the embedded gates; a confirmed "
                "ground rollout may finish for up to 60 model seconds after live "
                "debrief, with fresh mission data and the same physical runway"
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

    def _matching_live_mission(self, mission: MissionState | None) -> MissionState | None:
        if mission is None or not mission.active or mission.version != "0.3.0":
            return None
        live_runway = mission.runway()
        if live_runway is None or not runways_match(self.runway, live_runway):
            return None
        return mission

    @staticmethod
    def _mission_identity(mission: MissionState) -> tuple[str, str, str]:
        return mission.player, mission.unit_type, mission.text("state_source")

    def _same_rollout_runway(self, other: Runway, *, allow_reciprocal: bool = False) -> bool:
        """Require the same pavement, not just the wider airborne phase match."""
        if (
            allow_reciprocal
            and abs(angle_diff(self.runway.heading_deg, other.reciprocal_deg)) <= 0.1
        ):
            # The nearby catalogue can retain only the opposite directional
            # threshold during rollout. Compare both physical endpoints; a
            # different parallel runway with the same number still fails.
            other = replace(
                other,
                heading_deg=other.reciprocal_deg,
                threshold_x_m=other.threshold_x_m + math.cos(other.heading_rad) * other.length_m,
                threshold_y_m=other.surface_elevation_m(other.length_m),
                threshold_z_m=other.threshold_z_m + math.sin(other.heading_rad) * other.length_m,
                end_y_m=other.threshold_y_m,
            )
        return bool(
            math.dist(
                (self.runway.threshold_x_m, self.runway.threshold_y_m,
                 self.runway.threshold_z_m),
                (other.threshold_x_m, other.threshold_y_m, other.threshold_z_m),
            ) <= 1.0
            and abs(angle_diff(self.runway.heading_deg, other.heading_deg)) <= 0.1
            and abs(self.runway.width_m - other.width_m) <= 1.0
            and abs(self.runway.length_m - other.length_m) <= 1.0
            and abs(
                self.runway.surface_elevation_m(self.runway.length_m)
                - other.surface_elevation_m(other.length_m)
            ) <= 1.0
        )

    def _ground_rollout_sample(self, telemetry: Telemetry) -> bool:
        """Bound the debrief handoff to settled contact on the selected runway."""
        if (
            telemetry.position_m is None
            or telemetry.agl_m is None
            or not 0.0 <= telemetry.agl_m <= 10.0 * FEET_TO_METERS
            or telemetry.vertical_speed_mps is None
            or not abs(telemetry.vertical_speed_mps) <= 120.0 * FEET_TO_METERS / 60.0
            or telemetry.ground_speed_kts is None
            or not 0.0 <= telemetry.ground_speed_kts <= 220.0
            or telemetry.gear_down is not True
            or self.landing.go_around_reason is not None
        ):
            return False
        geometry = runway_geometry(self.runway, telemetry)
        height_m = runway_contact_height_m(self.runway, telemetry, geometry.along_m)
        return bool(
            0.0 <= geometry.along_m <= self.runway.length_m
            and abs(geometry.lateral_m) <= self.runway.width_m / 2.0
            and height_m is not None
            and 0.0 <= height_m <= 10.0 * FEET_TO_METERS
        )

    def _debrief_rollout_mission(
        self, telemetry: Telemetry, mission: MissionState, *, advance: bool
    ) -> MissionState | None:
        # F16LT clears its selected runway six seconds after DEBRIEF, even
        # when its rollout timer finished grading above 100 kt. This is only
        # continuation of an already-owned ground rollout, never a new arm.
        # FlightSession rejects stale mission data before calling update; do
        # not cache MissionState or extend that freshness deadline here.
        started = self._debrief_rollout_time_s
        if (
            started is None
            or not 0.0 <= telemetry.model_time - started <= DEBRIEF_ROLLOUT_MAX_SECONDS
            or not mission.active
            or mission.version != "0.3.0"
            or self._mission_identity(mission) != self._debrief_rollout_identity
            or mission.ownship_in_air is True
            or not self._ground_rollout_sample(telemetry)
        ):
            return None
        selected = mission.runway()
        if selected is not None and not self._same_rollout_runway(selected):
            return None
        if not any(
            self._same_rollout_runway(entry.runway, allow_reciprocal=True)
            for entry in mission.nearby_runways()
        ):
            return None
        if advance and self._contact_detector.update(telemetry):
            return None
        self._phase_source = DEBRIEF_ROLLOUT_SOURCE
        return MissionState(
            sequence=mission.sequence,
            received_at=mission.received_at,
            active=mission.active,
            fields={**mission.fields, "phase": "DEBRIEF", "state_source": self._phase_source},
        )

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
                "state_source": "DCS export F16LT v0.3.0 phase mirror",
            },
        )

    def _effective_mission(
        self,
        telemetry: Telemetry,
        mission: MissionState | None,
        *,
        advance: bool,
    ) -> MissionState:
        live = self._matching_live_mission(mission)
        if (
            self._live_state_seen
            and self._pattern_committed
            and self._current_phase in {"TOUCHDOWN", "ROLLOUT", "DEBRIEF"}
            and mission is not None
            and mission.phase == "SEARCH"
        ):
            rollout = self._debrief_rollout_mission(telemetry, mission, advance=advance)
            if rollout is not None:
                return rollout
            # A SEARCH reset must not fall through to INITIAL_CAPTURE even
            # if the raw grader briefly retains its selected runway fields.
            live = None
        if live is not None:
            self._live_state_seen = True
            self._phase_source = "live F16LT v0.3.0 mission state"
            if advance:
                in_air = self._contact_detector.update(telemetry)
                # Keep the mirror consuming samples and aligned to the trainer.
                self._phase_tracker.update(
                    telemetry,
                    in_air=in_air if live.ownship_in_air is None else live.ownship_in_air,
                )
                self._phase_tracker.synchronize(live.phase, telemetry.model_time)
                identity = self._mission_identity(live)
                live_runway = live.runway()
                if (
                    live.phase == "DEBRIEF"
                    and live_runway is not None
                    and self._same_rollout_runway(live_runway)
                    and self._last_guidance is not None
                    and self._last_guidance.control_stage in {"ROLLOUT", "STOPPED"}
                    and not in_air
                    and live.ownship_in_air is not True
                    and all(identity)
                    and self._ground_rollout_sample(telemetry)
                    and self._debrief_rollout_time_s is None
                ):
                    self._debrief_rollout_identity = identity
                    self._debrief_rollout_time_s = telemetry.model_time
            return live
        if self._live_state_seen and self._pattern_committed:
            # DEBRIEF is the trainer's grade of a rollout still in progress.
            current = "ROLLOUT" if self._current_phase == "DEBRIEF" else self._current_phase
            if (
                current in LIVE_LOSS_CONTINUABLE_PHASES
                and self._phase_tracker.phase == current
            ):
                # The trainer is an optional enrichment: the synchronized mirror
                # continues this pattern or rollout from the same phase.
                self._phase_source = LIVE_LOSS_MIRROR_SOURCE
                return self._mirrored_mission(telemetry, mission, advance=advance)
            raise ValueError(
                "matching live F16LT state disappeared during the committed pattern"
            )
        self._live_state_seen = False
        self._phase_source = "DCS export F16LT v0.3.0 phase mirror"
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

        if distance_nm <= INITIAL_POINT_CAPTURE_RADIUS_NM:
            self._alignment_committed = True
        if self._alignment_committed:
            intercept = clamp(-situation.geometry.lateral_nm * 12.0, -20.0, 20.0)
            heading = (self.runway.heading_deg + intercept) % 360.0
            stage = "RUNWAY_ALIGNMENT"
            max_bank = 20.0
        else:
            heading = bearing
            stage = (
                "RECOVERY_ENROUTE"
                if distance_nm > ARRIVAL_START_NM
                else "RECOVERY_ARRIVAL"
            )
            max_bank = RECOVERY_MAX_BANK_DEG

        pattern_altitude_ft = self.runway.pattern_altitude_ft_msl
        arrival_height_ft = (
            math.tan(math.radians(ARRIVAL_PATH_DEG)) * distance_m / FEET_TO_METERS
        )
        altitude_ft = (
            pattern_altitude_ft
            if self._alignment_committed
            else clamp(
                pattern_altitude_ft + arrival_height_ft,
                pattern_altitude_ft,
                self.cruise_altitude_ft,
            )
        )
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
        )

    def _landing_recovery_guidance(
        self,
        telemetry: Telemetry,
        mission: MissionState,
        landing: LandingGuidance | None = None,
    ) -> RecoveryGuidance:
        landing = landing or self.landing.guidance(telemetry, mission)
        initial_north, initial_east = self._initial_point()
        assert telemetry.position_m is not None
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

        guidance = self._navigation_guidance(telemetry, effective)
        self._last_guidance = guidance
        return self.navigation_controller.update(
            telemetry,
            guidance.directive,
            dt=dt,
            max_bank_deg=guidance.max_bank_deg,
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
