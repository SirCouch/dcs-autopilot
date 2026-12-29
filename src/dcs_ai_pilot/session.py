"""Persistent, thread-safe flight session used by the Codex MCP server."""

from __future__ import annotations

import math
import secrets
import socket
import time
from contextlib import contextmanager, suppress
from dataclasses import replace
from pathlib import Path
from threading import Event, RLock, Thread
from typing import Any

from .airframe import AirframeEstimator
from .authority import dcs_ack_matches, encode_authority_packet
from .config import RuntimeConfig
from .control import FlightController
from .f16lt import (
    ARM_ADVISORY_TRACK_TOL_DEG,
    ARM_HEADING_TOL_DEG,
    CIRCUIT_EXIT_ALTITUDE_AGL_FT,
    CIRCUIT_EXIT_RANGE_NM,
    angle_diff,
)
from .landing import BREAK_ROLLOUT_MAX_BANK_DEG, LandingGuidance, LandingProfileExecutor
from .mission import (
    FEET_TO_METERS,
    NM_M,
    MissionPacketError,
    MissionState,
    Runway,
    RunwayCatalogEntry,
    gate_height_ft,
    merged_catalog,
    parse_mission_state,
    runway_situation,
)
from .mission_director import FullFlightPlan, MissionDirector
from .mission_log import BackgroundMissionLog, MissionLogSource
from .models import MPS_TO_KNOTS, AxisCommand, FlightDirective, Telemetry, Vec3
from .practice import ACTIONS as PRACTICE_ACTIONS
from .practice import PracticeClient
from .protocol import PacketError, encode_command, parse_telemetry
from .recovery import RecoveryGuidance, RunwayRecoveryExecutor, runways_match, select_runway
from .refueling import add, encode_refueling_command, norm, relative_state, scale, sub
from .refueling_control import RefuelingConfig
from .refueling_feed import RefuelingFeed
from .refueling_profile import RefuelingProfile, RefuelingRadioSequence
from .refueling_rendezvous import RendezvousProfile
from .refueling_setup import RefuelingSetupClient
from .refueling_stations import station_for
from .runway_suitability import choose_traffic_side, isa_density_ratio, non_isa_density_scale
from .safety import SafetyGate
from .session_timing import (
    GC_TIMER,
    SIMULATION_RATE_MAX,
    SIMULATION_RATE_MIN,
    GarbageCollectionTimer,
    SimulationRateMonitor,
)
from .session_timing import (
    REFUELING_RATE_WINDOW_S as REFUELING_RATE_WINDOW_S,
)
from .session_timing import (
    SIMULATION_RATE_MAX_AGE_S as SIMULATION_RATE_MAX_AGE_S,
)
from .session_timing import (
    SIMULATION_RATE_WINDOW_S as SIMULATION_RATE_WINDOW_S,
)
from .tanker_directory import TankerDirectorySource, latest_tanker_directory, newest_dcs_log
from .taxi import latest_airfield_surface
from .theater import detect_theater_map

ARM_CONFIRMATION = "ARM DCS AI PILOT"
# The control thread reads dcs.log for mission state at this interval, not on
# every telemetry packet (about 100 Hz).
MISSION_LOG_POLL_INTERVAL_S = 0.2
_GarbageCollectionTimer = GarbageCollectionTimer
DEFAULT_MAX_DESCENT_MPS = 12.0
# Qualified-source Tacview diagnostics put the 90th/95th percentiles of banked
# Al Dhafra sink samples at 2,643/3,131 fpm.  Preserve the tighter default in
# every other phase, but do not make a normal final turn trip its own guard.
FINAL_TURN_MAX_DESCENT_MPS = 16.0
# Native frames have stalled for up to ~0.28 s; allow several before pausing.
PRACTICE_RELEASE_WAIT_S = 1.0
GO_AROUND_HANDOFF_MIN_AGL_FT = 1_200.0
GO_AROUND_HANDOFF_MAX_AGL_FT = 2_000.0
GO_AROUND_HANDOFF_MAX_VERTICAL_SPEED_FPM = 1_200.0
GO_AROUND_HANDOFF_MAX_BANK_DEG = 10.0
GO_AROUND_HANDOFF_MAX_PITCH_DEG = 10.0


class FlightSessionError(RuntimeError):
    """Raised when a live-session action cannot be performed safely."""


class FlightSession:
    """Own the DCS sockets and maintain the deterministic control loop.

    State-changing methods are safe to call from MCP request handlers while the
    background thread receives telemetry and sends expiring commands.
    """

    def __init__(
        self,
        directive: FlightDirective | None = None,
        *,
        config: RuntimeConfig | None = None,
        controller: FlightController | None = None,
        safety: SafetyGate | None = None,
        mission_log_source: MissionLogSource | BackgroundMissionLog | None = None,
    ) -> None:
        self.config = config or RuntimeConfig()
        self.safety = safety or SafetyGate()
        self.directive = self.safety.validate_directive(
            directive or FlightDirective(90.0, 15_000.0, 300.0, source="codex")
        )
        self.controller = controller or FlightController(safety=self.safety)
        self._mission_log_source = mission_log_source
        if self._mission_log_source is None and self.config.mission_log_fallback:
            self._mission_log_source = BackgroundMissionLog(MissionLogSource())

        self._lock = RLock()
        self._stop_event = Event()
        self._telemetry_event = Event()
        self._thread: Thread | None = None
        self._receiver: socket.socket | None = None
        self._sender: socket.socket | None = None
        self._last_log_poll_at = 0.0
        self._reset_control_timing()
        self._running = False
        self._armed = False
        self._armed_aircraft: str | None = None
        # Disarming only sends a packet; DCS releases on its next export frame.
        # Pending until telemetry shows this session no longer acknowledged.
        self._release_requested_at: float | None = None
        self._bridge_release: dict[str, Any] | None = None
        self._latest: Telemetry | None = None
        self._latest_received_at = 0.0
        # Load and air from every sample, for runway choice and the guards.
        self._airframe = AirframeEstimator()
        self._latest_mission: MissionState | None = None
        self._latest_mission_received_at = 0.0
        self._last_mission_sequence = -1
        self._previous_model_time: float | None = None
        self._rate_monitor = SimulationRateMonitor()
        self._last_packet_sequence = -1
        self._last_command = AxisCommand()
        self._last_error: str | None = None
        self._last_disarm_reason = "control has not been armed"
        self._command_sequence = 0
        self._session_id = secrets.token_hex(8)
        self._landing_profile: LandingProfileExecutor | None = None
        self._recovery_profile: RunwayRecoveryExecutor | None = None
        self._profile_guidance: LandingGuidance | RecoveryGuidance | None = None
        self._refueling_profile: RefuelingProfile | None = None
        # Tanker join-up: rewrites the cruise directive from the tanker directory.
        self._rendezvous: RendezvousProfile | None = None
        self._rendezvous_failure: str | None = None
        self._refueling_radio_thread: Thread | None = None
        self._mission_director: MissionDirector | None = None
        self._mission_tanker_source: TankerDirectorySource | None = None
        self._mission_tanker_last_poll_s: float = 0.0
        self._mission_refuel_log_path: Path | None = None
        self._mission_refuel_feed: RefuelingFeed | None = None
        self._mission_radio_sequence: RefuelingRadioSequence | None = None
        self._mission_radio_attempts: dict[str, float] = {}
        self._mission_radio_error: str | None = None

    def start(self) -> None:
        with self._lock:
            if self._running:
                return
            # A faulted receiver may be restarted by the next tool call. Its
            # sockets and samples must not survive as a second live session.
            for sock in (self._receiver, self._sender):
                if sock is not None:
                    sock.close()
            self._latest = None
            self._latest_received_at = 0.0
            self._last_packet_sequence = -1
            self._latest_mission = None
            self._latest_mission_received_at = 0.0
            self._last_mission_sequence = -1
            self._previous_model_time = None
            self._armed = False
            self._armed_aircraft = None
            self._last_command = AxisCommand()
            self._landing_profile = None
            self._recovery_profile = None
            self._profile_guidance = None
            self._close_mission_director_locked()
            self._close_refueling_profile_locked()
            self.controller.reset()
            self._reset_simulation_rate_locked()
            receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                receiver.bind((self.config.host, self.config.telemetry_port))
                receiver.settimeout(0.05)
            except Exception:
                receiver.close()
                sender.close()
                raise
            self._receiver = receiver
            self._sender = sender
            self._stop_event.clear()
            self._running = True
            self._thread = Thread(
                target=self._run,
                name="dcs-ai-pilot-control",
                daemon=True,
            )
            self._thread.start()

    def stop(self) -> None:
        with self._lock:
            if self._thread is None and self._receiver is None and self._sender is None:
                return
            self._latch_disarm_locked("flight session stopped")
            if self._latest is not None:
                self._send_locked(AxisCommand(), self._latest, armed=False)
                self._publish_overlay_locked(time.monotonic())
            self._stop_event.set()
            thread = self._thread
        if thread is not None:
            thread.join(timeout=2.0)
        with self._lock:
            for sock in (self._receiver, self._sender):
                if sock is not None:
                    sock.close()
            self._receiver = None
            self._sender = None
            self._thread = None
            self._running = False
            self._close_refueling_profile_locked()

    def latest_snapshot(self) -> tuple[Telemetry | None, AxisCommand]:
        """Return the latest telemetry sample and last axis command under lock."""
        with self._lock:
            return self._latest, self._last_command

    def set_directive(self, directive: FlightDirective) -> dict[str, Any]:
        validated = self.safety.validate_directive(directive)
        with self._lock:
            self._require_no_refueling_locked()
            if self._landing_profile is not None or self._recovery_profile is not None:
                raise FlightSessionError(
                    "cancel the prepared landing/recovery profile before setting a manual directive"
                )
            self._rendezvous = None
            self.directive = FlightDirective(
                heading_deg=validated.heading_deg,
                altitude_ft=validated.altitude_ft,
                airspeed_kts=validated.airspeed_kts,
                rationale=validated.rationale,
                source="codex",
            )
            return self._status_locked(time.monotonic())

    def hold_current_flight(self) -> dict[str, Any]:
        with self._lock:
            self._require_no_refueling_locked()
            self._rendezvous = None
            if self._landing_profile is not None or self._recovery_profile is not None:
                raise FlightSessionError(
                    "cancel the prepared landing/recovery profile before selecting a manual hold"
                )
            now = time.monotonic()
            telemetry = self._require_fresh_telemetry_locked(now)
            if (
                telemetry.heading_deg is None
                or telemetry.altitude_ft is None
                or telemetry.ias_kts is None
            ):
                raise FlightSessionError(
                    "fresh telemetry is missing heading, altitude, or airspeed"
                )
            directive = FlightDirective(
                heading_deg=telemetry.heading_deg,
                altitude_ft=telemetry.altitude_ft,
                airspeed_kts=telemetry.ias_kts,
                rationale="Hold the flight state observed when Codex issued the command.",
                source="codex",
            )
        return self.set_directive(directive)

    def prepare_landing_profile(self, traffic_side: str = "left") -> dict[str, Any]:
        with self._lock:
            self._require_no_refueling_locked()
            now = time.monotonic()
            telemetry = self._require_fresh_telemetry_locked(now)
            if self._armed:
                raise FlightSessionError("disarm before preparing a landing profile")
            if self._recovery_profile is not None:
                raise FlightSessionError(
                    "cancel the prepared runway recovery before selecting the trainer profile"
                )
            mission = self._require_fresh_mission_locked(now)
            if not mission.active:
                raise FlightSessionError(
                    f"the F16LT trainer is not active: {mission.reason or 'no active pass'}"
                )
            if mission.version != "0.3.0":
                raise FlightSessionError(
                    f"unsupported F16LT version {mission.version!r}; expected '0.3.0'"
                )
            if mission.phase not in {"SEARCH", "ARMING", "INITIAL", "UPWIND"}:
                raise FlightSessionError(
                    "the landing profile must be prepared before the break or on upwind "
                    f"(trainer phase is {mission.phase})"
                )
            runway = mission.runway()
            if runway is None:
                raise FlightSessionError(
                    "the trainer has not selected a runway; enter its initial corridor first"
                )
            if "F-16" not in (telemetry.aircraft or "").upper():
                raise FlightSessionError("the 93rd landing profile supports only the F-16")
            self._landing_profile = LandingProfileExecutor(
                runway,
                traffic_side=traffic_side,
            )
            self._profile_guidance = self._landing_profile.guidance(telemetry, mission)
            self._previous_model_time = telemetry.model_time
            self._last_command = AxisCommand()
            return self._status_locked(now)

    def prepare_overhead_recovery(
        self,
        airbase: str = "",
        runway_designator: str = "",
        traffic_side: str = "auto",
    ) -> dict[str, Any]:
        """Prepare recovery from live runway geometry on any DCS terrain."""

        with self._lock:
            self._require_no_refueling_locked()
            now = time.monotonic()
            telemetry = self._require_fresh_telemetry_locked(now)
            if self._armed:
                raise FlightSessionError("disarm before preparing a runway recovery")
            if self._landing_profile is not None:
                raise FlightSessionError(
                    "cancel the prepared trainer landing profile before runway recovery"
                )
            if traffic_side not in {"auto", "left", "right"}:
                raise FlightSessionError("traffic_side must be 'auto', 'left' or 'right'")
            mission = self._require_fresh_mission_locked(now)
            if telemetry.position_m is None or telemetry.altitude_ft is None:
                raise FlightSessionError("runway recovery requires ownship position and altitude")
            if "F-16" not in (telemetry.aircraft or "").upper():
                raise FlightSessionError("the runway-recovery profile supports only the F-16")

            # Nearby rows carry the freshest wind; the directory reaches every
            # other runway on the map.
            catalog = list(merged_catalog(mission.nearby_runways(), self._directory_entries()))
            trainer_runway = mission.runway()
            if trainer_runway is not None and not any(
                runways_match(entry.runway, trainer_runway) for entry in catalog
            ):
                catalog.append(
                    RunwayCatalogEntry(
                        runway=trainer_runway,
                        source="F16LT selected runway",
                    )
                )
            atmosphere_scale = non_isa_density_scale(
                telemetry.position_m.y,
                self._airframe.density_ratio,
            )
            wind_sample = self._airframe.wind
            gust_kts = 0.0 if wind_sample is None else wind_sample.gust_mps * MPS_TO_KNOTS
            try:
                selected, basis = select_runway(
                    tuple(catalog),
                    north_m=telemetry.position_m.x,
                    east_m=telemetry.position_m.z,
                    airbase=airbase,
                    designator=runway_designator,
                    weight_lb=self._airframe.weight_lb,
                    atmosphere_scale=atmosphere_scale,
                    gust_kts=gust_kts,
                )
                traffic_side, side_basis = choose_traffic_side(
                    selected, tuple(catalog), traffic_side
                )
            except ValueError as exc:
                raise FlightSessionError(str(exc)) from exc
            basis = f"{basis}; {traffic_side} traffic: {side_basis}"

            self._recovery_profile = RunwayRecoveryExecutor(
                selected.runway,
                traffic_side=traffic_side,
                cruise_altitude_ft=telemetry.altitude_ft,
                runway_source=selected.source,
                selection_basis=basis,
                arrival_terrain_m=selected.terrain_arrival_m,
                departure_terrain_m=selected.terrain_departure_m,
            )
            self._profile_guidance = self._recovery_profile.guidance(
                telemetry,
                mission,
            )
            self._previous_model_time = telemetry.model_time
            self._last_command = AxisCommand()
            return self._status_locked(now)

    def land_at_airport(
        self,
        confirmation: str,
        airbase: str = "",
        runway_designator: str = "",
        traffic_side: str = "auto",
    ) -> dict[str, Any]:
        """Select, prepare, and arm one runway recovery under a single lock."""

        if confirmation != ARM_CONFIRMATION:
            raise FlightSessionError(
                f"landing requires the exact confirmation phrase: {ARM_CONFIRMATION}"
            )
        with self._lock:
            if self._armed:
                raise FlightSessionError("disarm before starting another landing")
            self._require_no_refueling_locked()
            self._require_fresh_telemetry_locked(time.monotonic())
            previous = (self._landing_profile, self._recovery_profile, self._profile_guidance)
            self._landing_profile = None
            try:
                self.prepare_overhead_recovery(airbase, runway_designator, traffic_side)
                return self.arm(confirmation)
            except Exception as exc:
                self._landing_profile, self._recovery_profile, self._profile_guidance = previous
                self._last_error = f"landing did not start: {exc}"[:240]
                self._latch_disarm_locked(self._last_error)
                raise

    def _require_no_refueling_locked(self) -> None:
        if self._refueling_profile is not None:
            raise FlightSessionError("cancel the refueling profile before another flight mode")

    def _close_refueling_profile_locked(self) -> None:
        if self._refueling_profile is not None:
            self._refueling_profile.close()
            self._refueling_profile = None

    def prepare_refueling_profile(
        self, tanker_id: str, log_path: str = "", *, precontact_only: bool = True,
        maximum_duration_s: float = 10, max_tanker_angular_rate_rps: float = .035,
        radio_mission: str | None = None, contact_m: Vec3 | None = None,
        target_fuel_gain: float | None = None, target_fuel_fraction: float | None = None,
        throttle_trim: float | None = None, max_tanker_roll_rate_rps: float | None = None,
    ) -> dict[str, Any]:
        """Prepare a disarmed experimental profile and tail only new DCS frames.

        Stations come from the tanker type's table (refueling_stations), whose
        contact is an accepted calibration. ``contact_m`` overrides it and must
        also come from an accepted calibration. RefuelingConfig validates both.
        """
        with self._lock:
            if not self._running or self._armed:
                raise FlightSessionError("a running disarmed flight session is required")
            if self._landing_profile is not None or self._recovery_profile is not None:
                raise FlightSessionError("cancel landing/recovery before preparing refueling")
            try:
                station = station_for(RefuelingConfig().tanker_type)
            except ValueError as exc:
                raise FlightSessionError(str(exc)) from exc
            config = RefuelingConfig(precontact_only=precontact_only,
                                     await_ready_precontact=radio_mission is not None,
                                     max_tanker_angular_rate_rps=max_tanker_angular_rate_rps,
                                     target_fuel_gain=target_fuel_gain,
                                     precontact_m=station.precontact_m,
                                     contact_m=station.contact_m,
                                     separation_m=station.separation_m)
            if contact_m is not None:
                config = replace(config, contact_m=contact_m)
            if target_fuel_fraction is not None:
                config = replace(config, target_fuel_fraction=target_fuel_fraction)
            if throttle_trim is not None:
                config = replace(config, throttle_trim=throttle_trim)
            if max_tanker_roll_rate_rps is not None:
                config = replace(config, max_tanker_roll_rate_rps=max_tanker_roll_rate_rps)
            if log_path:
                path = Path(log_path)
            else:
                paths = list((Path.home() / "Saved Games").glob("DCS*/Logs/dcs.log"))
                if not paths:
                    raise FlightSessionError("no DCS log found; supply log_path")
                path = max(paths, key=lambda candidate: candidate.stat().st_mtime_ns)
            feed = RefuelingFeed(path, tanker_id)
            try:
                profile = RefuelingProfile(
                    feed, config=config, maximum_duration_s=maximum_duration_s,
                    radio_mission=radio_mission,
                )
            except Exception:
                feed.close()
                raise
            self._close_refueling_profile_locked()
            self._refueling_profile = profile
            self._last_command = AxisCommand()
            self._last_error = None
            return self._status_locked(time.monotonic())

    def prepare_tanker_rendezvous(self, tanker_id: str, log_path: str = "") -> dict[str, Any]:
        """Fly the cruise controller to an observation point behind a tanker.

        This only changes where the normal cruise controller flies; it does not
        arm. When it reports COMPLETE, the jet is inside the refueling profile's
        arming corridor, ready for a separate prepare and arm.
        """

        with self._lock:
            if not self._running:
                raise FlightSessionError("a running flight session is required")
            self._require_no_refueling_locked()
            if self._landing_profile is not None or self._recovery_profile is not None:
                raise FlightSessionError("cancel landing/recovery before a tanker join-up")
            path = Path(log_path) if log_path else newest_dcs_log()
            if path is None or not path.is_file():
                raise FlightSessionError("no DCS log found; supply log_path")
            directory = latest_tanker_directory(path)
            if directory is None:
                raise FlightSessionError(
                    "no tanker directory logged yet; install refueling hook v6 and occupy an F-16")
            tanker = directory.find(tanker_id)
            if tanker is None:
                available = ", ".join(item.unit_id for item in directory.tankers) or "none"
                raise FlightSessionError(f"tanker {tanker_id!r} not found; available: {available}")
            if tanker.compatibility is not None:
                raise FlightSessionError(tanker.compatibility)
            source = TankerDirectorySource(path)
            # Seed with what was just read so the first tick has data; its age is
            # still checked against model time on every update.
            source.latest = directory
            self._rendezvous = RendezvousProfile(source, tanker_id)
            self._rendezvous_failure = None
            return self._status_locked(time.monotonic())

    def cancel_tanker_rendezvous(self) -> dict[str, Any]:
        """Stop the join-up; the last join-up directive keeps being flown."""

        with self._lock:
            self._rendezvous = None
            return self._status_locked(time.monotonic())

    def cancel_refueling_profile(
        self, reason: str = "refueling profile cancelled",
    ) -> dict[str, Any]:
        with self._lock:
            self.disarm(reason)
            self._close_refueling_profile_locked()
            self.controller.reset()
            self._last_command = AxisCommand()
            return self._status_locked(time.monotonic())

    def _close_mission_director_locked(self) -> None:
        self._mission_director = None
        self._mission_tanker_source = None
        self._mission_refuel_log_path = None
        self._mission_radio_sequence = None
        self._mission_radio_attempts = {}
        self._mission_radio_error = None
        if self._mission_refuel_feed is not None:
            with suppress(Exception):
                self._mission_refuel_feed.close()
            self._mission_refuel_feed = None

    def prepare_universal_mission(
        self,
        plan: FullFlightPlan,
        *,
        log_path: str = "",
    ) -> dict[str, Any]:
        """Prepare (disarmed) a gate-to-gate universal mission from live DCS telemetry."""
        with self._lock:
            now = time.monotonic()
            telemetry = self._require_fresh_telemetry_locked(now)
            if telemetry.aircraft != "F-16C_50":
                raise FlightSessionError("universal mission requires an occupied F-16C_50")
            self._latch_disarm_locked("preparing universal mission")
            self._landing_profile = None
            self._recovery_profile = None
            self._profile_guidance = None
            self._rendezvous = None
            self._close_refueling_profile_locked()
            self._close_mission_director_locked()

            mission = self._latest_mission if self._mission_fresh_locked(now) else None
            directory = getattr(self._mission_log_source, "directory", None)
            catalog = merged_catalog(
                () if mission is None else mission.nearby_runways(),
                () if directory is None else directory.entries,
            )
            if not catalog:
                raise FlightSessionError(
                    "the live DCS runway catalogue is empty; wait for Mission Hook v8"
                )
            resolved_log = Path(log_path) if log_path else newest_dcs_log()
            surface = (
                latest_airfield_surface(resolved_log, airbase=plan.departure_airbase)
                if resolved_log is not None and resolved_log.is_file()
                else None
            )
            self._mission_director = MissionDirector(
                plan,
                runway_catalog=catalog,
                surface_map=surface,
            )
            if plan.tanker_id and resolved_log is not None and resolved_log.is_file():
                self._mission_tanker_source = TankerDirectorySource(resolved_log)
                # Delay opening RefuelingFeed until rendezvous reaches COMPLETE (200 m aft
                # on a straight tanker leg) so earlier turns never poison the feed.
                self._mission_refuel_log_path = resolved_log
                self._mission_refuel_feed = None
            return self._status_locked(time.monotonic())

    def fly_universal_mission(
        self,
        confirmation: str,
        plan: FullFlightPlan,
        *,
        log_path: str = "",
    ) -> dict[str, Any]:
        """Prepare and arm a gate-to-gate universal mission in one guarded call."""
        if confirmation != ARM_CONFIRMATION:
            raise FlightSessionError(
                f"arming requires the exact confirmation phrase: {ARM_CONFIRMATION}"
            )
        self.prepare_universal_mission(plan, log_path=log_path)
        return self.arm(confirmation)

    def cancel_universal_mission(
        self,
        reason: str = "Codex cancelled universal mission",
    ) -> dict[str, Any]:
        with self._lock:
            self._latch_disarm_locked(reason[:240] or "Codex cancelled universal mission")
            if self._latest is not None:
                self._send_locked(AxisCommand(), self._latest, armed=False)
            self._close_mission_director_locked()
            self.controller.reset()
            self._publish_overlay_locked(time.monotonic())
            return self._status_locked(time.monotonic())

    def cancel_landing_profile(
        self,
        reason: str = "Codex cancelled the landing profile",
    ) -> dict[str, Any]:
        with self._lock:
            self._latch_disarm_locked(reason[:240] or "Codex cancelled the landing profile")
            if self._latest is not None:
                self._send_locked(AxisCommand(), self._latest, armed=False)
            self._landing_profile = None
            self._recovery_profile = None
            self._profile_guidance = None
            self._close_mission_director_locked()
            self._close_refueling_profile_locked()
            self.controller.reset()
            self._publish_overlay_locked(time.monotonic())
            return self._status_locked(time.monotonic())

    def arm(self, confirmation: str) -> dict[str, Any]:
        if confirmation != ARM_CONFIRMATION:
            raise FlightSessionError(
                f"arming requires the exact confirmation phrase: {ARM_CONFIRMATION}"
            )
        with self._lock:
            if self._armed:
                return self._status_locked(time.monotonic())
            now = time.monotonic()
            telemetry = self._require_fresh_telemetry_locked(now)
            failure = self._arming_failure_locked(telemetry)
            if failure is not None:
                raise FlightSessionError(f"control cannot be armed: {failure}")
            # Shadow mode computes prospective commands while disarmed. Reset
            # the complete landing executor, not only its inner axis
            # controller: break/downwind/go-around latches are also prospective
            # state. A 2026-08-08 live pass armed on the next initial after a
            # shadow break and inherited ``_break_committed``, causing a break
            # 1.03 nm before the threshold.
            if self._refueling_profile is not None:
                now = time.monotonic()
                self._refueling_profile.begin(telemetry, now)
            elif self._recovery_profile is not None:
                mission = self._require_fresh_mission_locked(now)
                self._recovery_profile.reset()
                self._profile_guidance = self._recovery_profile.guidance(
                    telemetry,
                    mission,
                )
            elif self._landing_profile is not None:
                mission = self._require_fresh_mission_locked(now)
                self._landing_profile.reset()
                self._profile_guidance = self._landing_profile.guidance(
                    telemetry,
                    mission,
                )
            else:
                self.controller.reset()
            self._previous_model_time = telemetry.model_time
            self._last_command = AxisCommand()
            # Lua retires a command session after a fault, expiry, or disarm.
            # Only a deliberate arm action may introduce a new session token.
            self._session_id = secrets.token_hex(8)
            self._command_sequence = 0
            self._reset_control_timing()
            self._armed = True
            self._armed_aircraft = telemetry.aircraft
            self._release_requested_at = None
            self._bridge_release = None
            self._last_disarm_reason = ""
            self._last_error = None
            self._publish_overlay_locked(now)
            return self._status_locked(now)

    def disarm(self, reason: str = "Codex requested disarm") -> dict[str, Any]:
        with self._lock:
            self._latch_disarm_locked(reason[:240] or "Codex requested disarm")
            if self._latest is not None:
                self._send_locked(AxisCommand(), self._latest, armed=False)
                self._publish_overlay_locked(time.monotonic())
            return self._status_locked(time.monotonic())

    def status(self) -> dict[str, Any]:
        with self._lock:
            return self._status_locked(time.monotonic())

    def refueling_readiness(self) -> dict[str, Any]:
        """Inspect the same arming gates without acquiring control or advancing guidance."""
        with self._lock:
            failure = None
            try:
                if self._refueling_profile is None:
                    raise FlightSessionError("prepare a refueling profile first")
                telemetry = self._require_fresh_telemetry_locked(time.monotonic())
                failure = self._arming_failure_locked(telemetry)
            except FlightSessionError as exc:
                failure = str(exc)
            return {"ready": failure is None, "reason": failure, "armed": self._armed}

    def practice_action(
        self, action: str, *, client: PracticeClient | None = None,
    ) -> dict[str, Any]:
        """Withdraw authority and change the offline mission lifecycle.

        Keep the session lock until completion so another caller cannot arm
        during a pause/restart. Faults leave the session disarmed, with no
        prepared profile or authorization carried into the next attempt.
        """
        if action not in PRACTICE_ACTIONS:
            raise ValueError("practice action must be reset, pause, or resume")
        # Withdraw authority, then let DCS run one export frame to apply its
        # release before the lifecycle change. The wait holds no lock: the
        # control loop must ingest the acknowledging telemetry.
        self.disarm(f"practice mission {action}")
        release = self.wait_for_bridge_release(PRACTICE_RELEASE_WAIT_S)
        with self._lock:
            self.cancel_landing_profile(f"practice mission {action}")
            self._last_command = AxisCommand()
            result = (client or PracticeClient()).request(action)
            return {"armed": False, "practice": result, "bridge_release": release}

    def wait_for_fresh_telemetry(self, timeout_s: float) -> bool:
        """Wait briefly for the receiver thread to ingest a fresh DCS packet."""

        if timeout_s < 0.0:
            raise ValueError("timeout_s must be non-negative")
        deadline = time.monotonic() + timeout_s
        while True:
            with self._lock:
                if self._telemetry_fresh_locked(time.monotonic()):
                    return True
                self._telemetry_event.clear()
            remaining = deadline - time.monotonic()
            if remaining <= 0.0 or not self._telemetry_event.wait(remaining):
                return False

    def refueling_setup(self, action: str, *, mission: str, tanker_id: str | None = None,
                        client=None) -> dict:
        """Perform only native refueling setup while this session owns disarmed control."""
        with self._lock:
            if not self._running or self._armed:
                raise FlightSessionError("a running disarmed session must own refueling setup")
            if self._landing_profile is not None or self._recovery_profile is not None:
                raise FlightSessionError("cancel landing/recovery before refueling setup")
            self._status_locked(time.monotonic())
            return (client or RefuelingSetupClient()).request(
                action, mission=mission, tanker_id=tanker_id)

    def _start_refueling_radio_locked(self, telemetry: Telemetry, now: float) -> None:
        if (
            not self._armed
            or not dcs_ack_matches(telemetry, self._session_id)
            or (
                self._refueling_radio_thread is not None
                and self._refueling_radio_thread.is_alive()
            )
        ):
            return
        profile = self._refueling_profile
        if profile is not None:
            if profile.radio_mission is None:
                return
            action = profile.next_radio_action(telemetry, now)
            if action is None:
                return
            # Reserve once before starting the worker. Failure never queues a retry.
            profile.radio_attempts[action] = telemetry.model_time
            self._refueling_radio_thread = Thread(
                target=self._run_refueling_radio, args=(profile, self._session_id, action),
                name="dcs-ai-pilot-refueling-radio", daemon=True,
            )
            self._refueling_radio_thread.start()
            return

        director = self._mission_director
        feed = self._mission_refuel_feed
        if (
            director is None
            or director.phase != "AERIAL_REFUEL"
            or director.refueling is None
            or director.refueling.stage != "WAIT_CLEARANCE"
            or feed is None
            or feed.latest is None
            or self._mission_radio_error is not None
        ):
            return
        frame = feed.latest
        obs = frame.observation
        if obs.door_open is not True or obs.contact is not False or obs.ready_precontact:
            return
        if self._mission_radio_sequence is None:
            self._mission_radio_sequence = RefuelingRadioSequence(obs.receiver_id)
        while feed.radio_events:
            self._mission_radio_sequence.observe(feed.radio_events.popleft())
        current_tanker = replace(
            obs.tanker,
            position_m=add(
                obs.tanker.position_m,
                scale(
                    obs.tanker.velocity_mps,
                    max(0.0, telemetry.model_time - frame.ownship.model_time),
                ),
            ),
        )
        precontact = director.refueling.config.precontact_m
        for rel in (
            relative_state(frame.ownship, obs.tanker),
            relative_state(telemetry, current_tanker),
        ):
            if norm(sub(rel.position_m, precontact)) >= 2.0 or norm(rel.velocity_mps) >= 0.4:
                return
        action = None
        if "intent" not in self._mission_radio_attempts:
            action = "intent"
        elif (
            "ready" not in self._mission_radio_attempts
            and self._mission_radio_sequence.can_call_ready(frame.ownship.model_time)
        ):
            action = "ready"
        if action is None:
            return
        self._mission_radio_attempts[action] = telemetry.model_time
        tanker_id = director.plan.tanker_id
        self._refueling_radio_thread = Thread(
            target=self._run_mission_refueling_radio,
            args=(director, self._session_id, tanker_id, action),
            name="dcs-ai-pilot-mission-refuel-radio",
            daemon=True,
        )
        self._refueling_radio_thread.start()

    def _run_mission_refueling_radio(
        self, director: MissionDirector, session_id: str, tanker_id: str, action: str
    ) -> None:
        def same_authority() -> bool:
            return (
                self._running
                and self._armed
                and self._mission_director is director
                and director.phase == "AERIAL_REFUEL"
                and self._session_id == session_id
            )

        @contextmanager
        def dispatch_guard(_native_state):
            with self._lock:
                if not same_authority():
                    raise FlightSessionError("mission refueling radio authority was withdrawn")
                if action == "intent" and self._mission_radio_sequence is not None:
                    frame = (
                        None
                        if self._mission_refuel_feed is None
                        else self._mission_refuel_feed.latest
                    )
                    if frame is not None:
                        self._mission_radio_sequence.intent_dispatched_at = frame.ownship.model_time
                yield

        try:
            result = RefuelingSetupClient().request(
                action,
                tanker_id=tanker_id,
                dispatch_guard=dispatch_guard,
            )
            if not result["dispatched"]:
                raise FlightSessionError("native refueling radio dispatch was not confirmed")
        except Exception as exc:
            with self._lock:
                if same_authority():
                    self._mission_radio_error = f"mission refueling radio failed: {exc}"
                    self._last_error = self._mission_radio_error
                    self._latch_disarm_locked("refueling radio failed; no automatic retry")
                    if self._latest is not None:
                        self._send_locked(AxisCommand(), self._latest, armed=False)

    def _run_refueling_radio(self, profile: RefuelingProfile, session_id: str,
                             action: str) -> None:
        def same_authority() -> bool:
            return (self._running and self._armed and self._refueling_profile is profile
                    and self._session_id == session_id)

        @contextmanager
        def dispatch_guard(native_state):
            with self._lock:
                if not same_authority():
                    raise FlightSessionError("refueling radio authority was withdrawn")
                now = time.monotonic()
                own = self._require_fresh_telemetry_locked(now)
                failure = (profile.envelope_failure(own, now)
                           or self._simulation_rate_failure_locked(now))
                if failure or not dcs_ack_matches(own, session_id):
                    raise FlightSessionError(failure or "refueling control is not acknowledged")
                profile.validate_radio_dispatch(action, own, now, native_state)
                yield  # Only a nonblocking localhost UDP send, never a receive.

        try:
            result = RefuelingSetupClient().request(
                action, mission=profile.radio_mission, tanker_id=profile.feed.tanker_id,
                dispatch_guard=dispatch_guard,
            )
            if not result["dispatched"]:
                raise FlightSessionError("native refueling radio dispatch was not confirmed")
            with self._lock:
                if same_authority():
                    profile.radio_results[action] = result
        except Exception as exc:
            with self._lock:
                if same_authority():
                    profile.radio_error = f"refueling radio failed: {exc}"
                    self._last_error = profile.radio_error
                    self._latch_disarm_locked("refueling radio failed; no automatic retry")
                    if self._latest is not None:
                        self._send_locked(AxisCommand(), self._latest, armed=False)

    def _run(self) -> None:
        try:
            self._control_loop()
        except Exception as exc:
            with self._lock:
                self._last_error = f"control loop failed: {type(exc).__name__}: {exc}"
                self._latch_disarm_locked("control loop failed; re-arm is required")
        finally:
            with self._lock:
                if self._armed:
                    self._latch_disarm_locked("control loop stopped; re-arm is required")
                self._last_command = AxisCommand()
                # Cleanup must finish even if the encoder, transport, or
                # diagnostics themselves caused the unexpected failure.
                try:
                    if self._latest is not None:
                        self._send_locked(self._last_command, self._latest, armed=False)
                    self._publish_overlay_locked(time.monotonic())
                finally:
                    self._running = False
                    self._stop_event.set()

    def _reset_control_timing(self) -> None:
        """Worst control-thread timings since the last arm (live stall diagnosis).

        Live 2026-10-06, DCS ran at exact 1x while control was released twice:
        once by a 0.63x rate reading, once by an expired command. Both need the
        control thread to have stalled for about 0.3 s; these say where.
        """
        self._timing_last_send_at: float | None = None
        self._timing = {
            "max_send_gap_s": 0.0, "max_poll_s": 0.0, "max_lock_wait_s": 0.0,
            "max_iteration_s": 0.0, "max_drained_packets": 0,
        }
        GC_TIMER.longest_s = 0.0

    def _timing_note(self, key: str, value: float) -> None:
        if value > self._timing[key]:
            self._timing[key] = value

    @staticmethod
    def _parse_datagram(
        datagram: bytes, telemetry: Telemetry | None, mission: MissionState | None,
    ) -> tuple[Telemetry | None, MissionState | None]:
        if datagram.startswith(b"F16LTM1|"):
            with suppress(MissionPacketError):
                mission = parse_mission_state(datagram)
        else:
            with suppress(PacketError):
                telemetry = parse_telemetry(datagram)
        return telemetry, mission

    def _drain_receiver(
        self, telemetry: Telemetry | None, mission: MissionState | None,
    ) -> tuple[Telemetry | None, MissionState | None, int]:
        """Read every queued datagram and keep the newest of each kind.

        After any stall the backlog is old: a command answering a queued
        packet carries an expiry already in DCS's past.
        """
        if self._receiver is None:
            raise FlightSessionError("telemetry receiver socket is not initialized")
        drained = 0
        if not isinstance(self._receiver, socket.socket):
            # Test bridges hand over one frame per iteration by design.
            return telemetry, mission, drained
        self._receiver.settimeout(0.0)
        try:
            while True:
                try:
                    datagram, _address = self._receiver.recvfrom(65_535)
                except OSError:
                    break
                drained += 1
                telemetry, mission = self._parse_datagram(datagram, telemetry, mission)
        finally:
            with suppress(OSError):
                self._receiver.settimeout(0.05)
        return telemetry, mission, drained

    def _control_loop(self) -> None:
        if self._receiver is None:
            raise FlightSessionError("telemetry receiver socket is not initialized")
        while not self._stop_event.is_set():
            candidate: Telemetry | None = None
            mission_candidate: MissionState | None = None
            try:
                datagram, _address = self._receiver.recvfrom(65_535)
            except TimeoutError:
                pass
            except OSError as exc:
                if not self._stop_event.is_set():
                    with self._lock:
                        self._last_error = f"telemetry socket failed: {exc}"
                        self._latch_disarm_locked("telemetry socket failed")
                break
            else:
                candidate, mission_candidate = self._parse_datagram(
                    datagram, candidate, mission_candidate,
                )
                candidate, mission_candidate, drained = self._drain_receiver(
                    candidate, mission_candidate,
                )
                if drained > self._timing["max_drained_packets"]:
                    self._timing["max_drained_packets"] = drained

            received_at = time.monotonic()
            log_mission_candidate = None
            if (
                self._mission_log_source is not None
                and received_at - self._last_log_poll_at >= MISSION_LOG_POLL_INTERVAL_S
            ):
                self._last_log_poll_at = received_at
                log_mission_candidate = self._mission_log_source.poll(received_at=received_at)
                self._timing_note("max_poll_s", time.monotonic() - received_at)
            lock_requested_at = time.monotonic()
            with self._lock:
                self._timing_note("max_lock_wait_s", time.monotonic() - lock_requested_at)
                self._timing_note("max_iteration_s", lock_requested_at - received_at)
                # Arming/readiness may poll the refueling feed while this thread
                # waits for the lock. Its receive timestamp can then be newer
                # than our UDP arrival. Evaluate freshness at processing time,
                # while preserving the actual UDP arrival for age/rate checks.
                now = time.monotonic()
                if candidate is not None:
                    self._accept_telemetry_locked(candidate, received_at)
                if mission_candidate is not None:
                    self._accept_mission_locked(mission_candidate, received_at)
                if log_mission_candidate is not None:
                    self._accept_mission_locked(log_mission_candidate, received_at)

                if self._refueling_profile is not None:
                    try:
                        self._refueling_profile.poll(now)
                    except ValueError as exc:
                        self._last_error = f"refueling feed failed: {exc}"
                        self._latch_disarm_locked("refueling feed failed; prepare a new profile")
                    # File I/O may stall while holding the session lock. Keep
                    # each frame's original receive time, but assess its age
                    # after polling before any command can retain authority.
                    now = time.monotonic()

                fresh = self._telemetry_fresh_locked(now)
                if self._armed and not fresh:
                    self._latch_disarm_locked("telemetry became stale; re-arm is required")
                # The runway recovery flies its own phases on export telemetry;
                # only the trainer-driven profile needs the relayed state live.
                # Live 2026-10-08 a 922-ms dcs.log read aged it past the limit
                # on a long downwind and disarmed a healthy recovery.
                if self._armed and self._landing_profile is not None:
                    if not self._mission_fresh_locked(now):
                        self._latch_disarm_locked(
                            "runway mission state became stale; re-arm is required"
                        )
                    elif (
                        self._landing_profile is not None
                        and self._latest_mission is not None
                        and not self._latest_mission.active
                    ):
                        self._latch_disarm_locked(
                            "trainer mission state became inactive; re-arm is required"
                        )
                if self._armed and self._latest is not None and not self._latest.controllable:
                    self._latch_disarm_locked("occupied-aircraft telemetry was lost")

                telemetry = self._latest
                if telemetry is None:
                    continue
                if not fresh or not telemetry.controllable:
                    self._send_locked(AxisCommand(), telemetry, armed=False)
                    self._publish_overlay_locked(now)
                    continue
                if self._armed:
                    if self._refueling_profile is not None:
                        failure = self._refueling_profile.envelope_failure(telemetry, now)
                        if failure:
                            self._latch_disarm_locked(failure)
                            self._last_command = AxisCommand()
                            self._send_locked(AxisCommand(), telemetry, armed=False)
                            self._publish_overlay_locked(now)
                            continue
                    simulation_rate_failure = self._simulation_rate_failure_locked(now)
                    if simulation_rate_failure is not None:
                        self._latch_disarm_locked(simulation_rate_failure)
                        self._last_command = AxisCommand()
                        self._send_locked(AxisCommand(), telemetry, armed=False)
                        self._publish_overlay_locked(now)
                        continue
                trainer_failure = self._trainer_state_failure_locked(now)
                if trainer_failure is not None:
                    self._latch_disarm_locked(trainer_failure)
                    self._last_command = AxisCommand()
                    self._send_locked(AxisCommand(), telemetry, armed=False)
                    self._publish_overlay_locked(now)
                    continue
                profile_requires_state = self._landing_profile is not None
                strict_trainer_inactive = bool(
                    self._landing_profile is not None
                    and self._latest_mission is not None
                    and not self._latest_mission.active
                )
                if profile_requires_state and (
                    not self._mission_fresh_locked(now)
                    or self._latest_mission is None
                    or strict_trainer_inactive
                ):
                    self._last_command = AxisCommand()
                    self._send_locked(AxisCommand(), telemetry, armed=False)
                    self._publish_overlay_locked(now)
                    continue
                dt = 0.05
                if self._previous_model_time is not None:
                    dt = telemetry.model_time - self._previous_model_time
                if dt <= 0.0:
                    continue
                self._previous_model_time = telemetry.model_time
                try:
                    if self._mission_director is not None:
                        mission = (
                            self._latest_mission if self._mission_fresh_locked(now) else None
                        )
                        tanker_contact = None
                        tanker_time_s = None
                        refuel_obs = None
                        refuel_ownship = None
                        if (
                            self._mission_tanker_source is not None
                            and self._mission_director.phase == "TANKER_RENDEZVOUS"
                        ):
                            if (
                                self._mission_tanker_source.latest is None
                                or now - self._mission_tanker_last_poll_s >= 0.25
                            ):
                                self._mission_tanker_source.poll()
                                self._mission_tanker_last_poll_s = now
                            tdir = self._mission_tanker_source.latest
                            if tdir is not None:
                                tanker_contact = tdir.find(self._mission_director.plan.tanker_id)
                                tanker_time_s = tdir.model_time
                        need_refuel_feed = (
                            self._mission_director.phase == "AERIAL_REFUEL"
                            or (
                                self._mission_director.phase == "TANKER_RENDEZVOUS"
                                and self._mission_director.rendezvous is not None
                                and self._mission_director.rendezvous.stage == "COMPLETE"
                            )
                        )
                        if (
                            need_refuel_feed
                            and self._mission_refuel_feed is None
                            and self._mission_refuel_log_path is not None
                            and self._mission_director.plan.tanker_id
                        ):
                            self._mission_refuel_feed = RefuelingFeed(
                                self._mission_refuel_log_path,
                                self._mission_director.plan.tanker_id,
                            )
                        if not need_refuel_feed and self._mission_refuel_feed is not None:
                            with suppress(Exception):
                                self._mission_refuel_feed.close()
                            self._mission_refuel_feed = None
                        if self._mission_refuel_feed is not None:
                            try:
                                frame = self._mission_refuel_feed.poll(now=now)
                                if self._mission_director.phase == "AERIAL_REFUEL":
                                    max_age = (
                                        self._mission_director.refueling.config.max_feed_wall_age_s
                                        if self._mission_director.refueling is not None
                                        else 0.5
                                    )
                                    frame = self._mission_refuel_feed.require_fresh(
                                        now=now, max_age_s=max_age
                                    )
                                elif frame is None:
                                    frame = self._mission_refuel_feed.latest
                            except ValueError:
                                if self._mission_director.phase == "AERIAL_REFUEL":
                                    raise
                                # Pre-handoff transient frame during rendezvous COMPLETE:
                                # reopen cleanly at EOF instead of aborting join-up.
                                with suppress(Exception):
                                    self._mission_refuel_feed.close()
                                self._mission_refuel_feed = None
                                frame = None
                            if frame is not None:
                                refuel_obs = frame.observation
                                refuel_ownship = frame.ownship
                            if (
                                self._mission_radio_sequence is not None
                                and self._mission_refuel_feed is not None
                            ):
                                while self._mission_refuel_feed.radio_events:
                                    self._mission_radio_sequence.observe(
                                        self._mission_refuel_feed.radio_events.popleft()
                                    )
                        command = self._mission_director.update(
                            telemetry,
                            dt=dt,
                            mission=mission,
                            tanker_contact=tanker_contact,
                            tanker_time_s=tanker_time_s,
                            refueling_obs=refuel_obs,
                            refueling_ownship=refuel_ownship,
                        )
                    elif self._refueling_profile is not None:
                        command = self._refueling_profile.update(telemetry, now)
                    elif self._recovery_profile is not None:
                        # Never a stale packet: its on-ground flag could be old.
                        mission = (
                            self._latest_mission if self._mission_fresh_locked(now) else None
                        )
                        command = self._recovery_profile.update(
                            telemetry,
                            mission,
                            dt=dt,
                        )
                        self._profile_guidance = self._recovery_profile.last_guidance
                    elif self._landing_profile is None:
                        if self._rendezvous is not None:
                            try:
                                self.directive = self._rendezvous.directive(telemetry)
                            except ValueError as exc:
                                # A failed join-up must not keep re-raising each tick.
                                self._rendezvous_failure = str(exc)
                                self._rendezvous = None
                                raise
                        command = self.controller.update(telemetry, self.directive, dt=dt)
                    else:
                        mission = self._require_fresh_mission_locked(now)
                        command = self._landing_profile.update(
                            telemetry,
                            mission,
                            dt=dt,
                        )
                        self._profile_guidance = self._landing_profile.last_guidance
                except (ValueError, ArithmeticError) as exc:
                    self._last_error = f"controller failed: {exc}"
                    self._latch_disarm_locked("controller failed")
                    self._send_locked(AxisCommand(), telemetry, armed=False)
                    self._publish_overlay_locked(now)
                    continue
                # Landing guidance must observe the current sample before the
                # envelope decision. Otherwise an unstable FINAL sample is
                # disarmed before the deterministic executor can latch its
                # wings-level, full-power go-around. The candidate command is
                # still withheld whenever the resulting envelope check fails.
                if self._armed:
                    envelope_failure = self._envelope_failure_locked(telemetry, now)
                    if envelope_failure is not None:
                        self._latch_disarm_locked(
                            f"flight envelope exceeded: {envelope_failure}"
                        )
                        self._last_command = AxisCommand()
                        self._send_locked(AxisCommand(), telemetry, armed=False)
                        self._publish_overlay_locked(now)
                        continue
                    if self._go_around_recovered_locked(telemetry):
                        self._latch_disarm_locked(
                            "go-around stabilized near pattern altitude with bounded "
                            "attitude and vertical speed"
                        )
                        self._last_command = AxisCommand(gear_down=True)
                        self._send_locked(self._last_command, telemetry, armed=False)
                        self._publish_overlay_locked(now)
                        continue
                self._last_command = command
                self._send_locked(command, telemetry, armed=self._armed)
                self._start_refueling_radio_locked(telemetry, now)
                self._publish_overlay_locked(now)

                if (
                    self._armed
                    and self._mission_director is not None
                    and self._mission_director.complete
                ):
                    self._latch_disarm_locked("universal flight mission completed")
                    self._send_locked(
                        AxisCommand(
                            gear_down=True if (telemetry.agl_m or 0.0) < 15.0 else None,
                            wheel_brake=(telemetry.agl_m or 0.0) < 15.0,
                        ),
                        telemetry,
                        armed=False,
                    )
                    self._publish_overlay_locked(now)
                elif (
                    self._armed
                    and self._profile_guidance is not None
                    and self._profile_guidance.control_stage == "STOPPED"
                ):
                    self._latch_disarm_locked("landing profile completed and aircraft stopped")
                    self._send_locked(AxisCommand(gear_down=True), telemetry, armed=False)
                    self._publish_overlay_locked(now)

    def _accept_telemetry_locked(self, candidate: Telemetry, received_at: float) -> None:
        if self._latest is not None and candidate.model_time < self._latest.model_time:
            self._last_packet_sequence = -1
            self._last_mission_sequence = -1
            self._latest_mission = None
            self._latest_mission_received_at = 0.0
            self._previous_model_time = None
            self._reset_simulation_rate_locked()
            self._active_controller_locked().reset()
            self._landing_profile = None
            self._recovery_profile = None
            # A rewound mission timeline invalidates the selected tanker.
            self._rendezvous = None
            self._profile_guidance = None
            self._close_mission_director_locked()
            self._close_refueling_profile_locked()
            self._latch_disarm_locked("DCS model time reset; re-arm is required")
        if candidate.sequence <= self._last_packet_sequence:
            return
        self._latest = candidate
        self._latest_received_at = received_at
        self._airframe.update(candidate)
        self._last_packet_sequence = candidate.sequence
        self._observe_bridge_release_locked(candidate, received_at)
        self._observe_simulation_rate_locked(candidate, received_at)
        self._telemetry_event.set()
        if self._armed and candidate.aircraft != self._armed_aircraft:
            self._latch_disarm_locked("aircraft changed; re-arm is required")
        ack = candidate.control_ack
        if self._armed and ack is not None and ack.session == self._session_id and ack.fault:
            self._last_error = f"DCS bridge fault: {ack.fault}"
            self._latch_disarm_locked("DCS bridge fault; re-arm is required")

    def _accept_mission_locked(
        self,
        candidate: MissionState,
        received_at: float,
    ) -> None:
        if candidate.sequence <= self._last_mission_sequence:
            return
        self._latest_mission = candidate
        self._latest_mission_received_at = received_at
        self._last_mission_sequence = candidate.sequence

    def _send_locked(
        self,
        command: AxisCommand,
        telemetry: Telemetry,
        *,
        armed: bool,
    ) -> None:
        if self._sender is None:
            return
        try:
            encoder = encode_command
            extra = {}
            if self._refueling_profile is not None:
                encoder = encode_refueling_command
                extra["disconnect"] = self._refueling_profile.disconnect_requested
            elif (
                self._mission_director is not None
                and self._mission_director.phase == "AERIAL_REFUEL"
                and self._mission_director.refueling is not None
                and self._mission_director.refueling.last_guidance is not None
            ):
                encoder = encode_refueling_command
                extra["disconnect"] = (
                    self._mission_director.refueling.last_guidance.disconnect_requested
                )
            packet = encoder(
                command,
                session_id=self._session_id,
                sequence=self._command_sequence,
                model_time=telemetry.model_time,
                expires_model_time=telemetry.model_time + self.config.command_ttl_s,
                armed=armed,
                **extra,
            )
            self._command_sequence += 1
            self._sender.sendto(packet, (self.config.host, self.config.command_port))
            sent_at = time.monotonic()
            if armed and self._timing_last_send_at is not None:
                self._timing_note("max_send_gap_s", sent_at - self._timing_last_send_at)
            self._timing_last_send_at = sent_at if armed else None
        except (OSError, ValueError) as exc:
            self._last_error = f"command socket failed: {exc}"
            self._latch_disarm_locked("command socket failed")

    def _publish_overlay_locked(self, now: float) -> None:
        if self._sender is None:
            return
        mission_summary = (
            self._latest_mission.summary()
            if self._latest_mission is not None and self._mission_fresh_locked(now)
            else None
        )
        profile_summary = (
            None if self._profile_guidance is None else self._profile_guidance.as_dict()
        )
        if self._refueling_profile is not None:
            controller = self._refueling_profile.controller
            profile_summary = {
                "mode": "refueling", "control_stage": controller.stage,
                "reason": controller.reason, "precontact_only": controller.config.precontact_only,
                "live_dcs_qualified": False,
            }
        try:
            packet = encode_authority_packet(
                armed=self._armed,
                fresh=self._telemetry_fresh_locked(now),
                telemetry=self._latest,
                directive=self._effective_directive_locked(),
                command=self._last_command,
                session_id=self._session_id,
                mission=mission_summary,
                profile=profile_summary,
                disarm_reason=self._last_disarm_reason or None,
                error=self._last_error,
            )
            self._sender.sendto(packet, (self.config.host, self.config.overlay_port))
        except (OSError, TypeError, ValueError) as exc:
            self._last_error = f"overlay publish failed: {exc}"

    def _telemetry_fresh_locked(self, now: float) -> bool:
        return (
            self._latest is not None
            and now - self._latest_received_at <= self.config.telemetry_timeout_s
        )

    def _mission_fresh_locked(self, now: float) -> bool:
        return (
            self._latest_mission is not None
            and now - self._latest_mission_received_at <= self.config.mission_timeout_s
        )

    @property
    def _simulation_rate(self) -> float | None:
        return self._rate_monitor.rate

    @_simulation_rate.setter
    def _simulation_rate(self, value: float | None) -> None:
        self._rate_monitor.rate = value

    @property
    def _simulation_rate_measured_at(self) -> float | None:
        return self._rate_monitor.measured_at

    @_simulation_rate_measured_at.setter
    def _simulation_rate_measured_at(self, value: float | None) -> None:
        self._rate_monitor.measured_at = value

    def _reset_simulation_rate_locked(self) -> None:
        self._rate_monitor.reset()

    def _observe_simulation_rate_locked(
        self,
        telemetry: Telemetry,
        received_at: float,
    ) -> None:
        self._rate_monitor.observe(telemetry, received_at)

    def _simulation_rate_failure_locked(self, now: float) -> str | None:
        return self._rate_monitor.failure_reason(now, enabled=self.config.simulation_rate_guard)

    def _require_fresh_telemetry_locked(self, now: float) -> Telemetry:
        if not self._running:
            raise FlightSessionError("flight session is not running")
        if not self._telemetry_fresh_locked(now) or self._latest is None:
            raise FlightSessionError("fresh DCS telemetry is required")
        if not self._latest.controllable:
            raise FlightSessionError("an occupied aircraft with complete telemetry is required")
        return self._latest

    def _directory_entries(self) -> tuple[RunwayCatalogEntry, ...]:
        """Every runway on the map from hook v6's directory, or () before it arrives."""

        directory = getattr(self._mission_log_source, "directory", None)
        return () if directory is None else directory.entries

    def _require_fresh_mission_locked(self, now: float) -> MissionState:
        if not self._mission_fresh_locked(now) or self._latest_mission is None:
            raise FlightSessionError("fresh DCS runway/F16LT mission state is required")
        return self._latest_mission

    def _active_controller_locked(self) -> FlightController:
        if self._recovery_profile is not None:
            return self._recovery_profile.controller
        if self._landing_profile is not None:
            return self._landing_profile.controller
        return self.controller

    def _effective_directive_locked(self) -> FlightDirective:
        if self._profile_guidance is not None:
            return self._profile_guidance.directive
        return self.directive

    def _arming_failure_locked(self, telemetry: Telemetry) -> str | None:
        aircraft = telemetry.aircraft or ""
        if "F-16" not in aircraft.upper():
            return f"unsupported aircraft {aircraft!r}; only the F-16 profile is calibrated"
        simulation_rate_failure = self._simulation_rate_failure_locked(time.monotonic())
        if simulation_rate_failure is not None:
            return simulation_rate_failure
        if self._mission_director is not None:
            if telemetry.aircraft != "F-16C_50":
                return "universal mission requires an occupied F-16C_50"
            return None
        if self._refueling_profile is not None:
            profile = self._refueling_profile
            failure = profile.arming_failure(telemetry, time.monotonic())
            if failure is not None:
                return failure
            # The arming check also polls the log. A frame that was fresh when
            # the read began cannot authorize control after a slow read ends.
            now = time.monotonic()
            if not self._telemetry_fresh_locked(now):
                return "fresh DCS telemetry is required"
            try:
                profile.feed.require_fresh(
                    now=now, max_age_s=profile.controller.config.max_feed_wall_age_s,
                )
            except ValueError as exc:
                return str(exc)
            return self._simulation_rate_failure_locked(now)
        # Check the initial-phase sink limit at execution. An external arm
        # request can arrive seconds after its caller inspected a safe sample.
        if self._recovery_profile is not None or self._landing_profile is not None:
            if telemetry.vertical_speed_mps is None:
                return "landing arming requires valid vertical speed"
            if telemetry.vertical_speed_mps < -DEFAULT_MAX_DESCENT_MPS:
                return "descent rate exceeded 2,360 fpm before landing arming"
        if self._recovery_profile is not None:
            if not self._mission_fresh_locked(time.monotonic()):
                return "the live DCS runway catalogue must be fresh"
            return self._recovery_profile.arming_failure(
                telemetry,
                self._latest_mission,
            )
        if self._landing_profile is not None:
            trainer_failure = self._trainer_state_failure_locked(time.monotonic())
            if trainer_failure is not None:
                return trainer_failure
            mission = self._latest_mission
            if mission is None or not mission.active:
                return "the F16LT trainer must be active"
            if mission.phase not in {"SEARCH", "ARMING", "INITIAL", "UPWIND"}:
                return (
                    "landing control must arm before the break or on runway-aligned "
                    f"upwind, not in {mission.phase}"
                )
            agl_ft = None if telemetry.agl_m is None else telemetry.agl_m * 3.2808398950131
            if agl_ft is None or not 1_000.0 <= agl_ft <= 2_500.0:
                return "landing-profile arming requires 1,000-2,500 ft AGL"
            if telemetry.ias_kts is None or telemetry.ias_kts < 300.0:
                return "landing-profile arming requires at least 300 kt indicated"
            if telemetry.bank_rad is None or abs(math.degrees(telemetry.bank_rad)) > 15.0:
                return "landing-profile arming requires bank within 15 degrees"
            if telemetry.pitch_rad is None or abs(math.degrees(telemetry.pitch_rad)) > 10.0:
                return "landing-profile arming requires pitch within 10 degrees"
            if mission.phase == "UPWIND":
                runway = self._landing_profile.runway
                if telemetry.heading_deg is None:
                    return "UPWIND arming requires a valid aircraft heading"
                heading_error = abs(angle_diff(telemetry.heading_deg, runway.heading_deg))
                if heading_error > ARM_HEADING_TOL_DEG:
                    return (
                        "UPWIND arming requires runway-aligned heading within "
                        f"{ARM_HEADING_TOL_DEG:.0f} degrees"
                    )
                try:
                    situation = runway_situation(runway, telemetry)
                except ValueError:
                    return "UPWIND arming requires runway-relative position telemetry"
                track_error = situation.runway_track_error_deg
                if (
                    track_error is None
                    or abs(track_error) > ARM_ADVISORY_TRACK_TOL_DEG
                ):
                    return (
                        "UPWIND arming requires runway-aligned ground track within "
                        f"{ARM_ADVISORY_TRACK_TOL_DEG:.0f} degrees"
                    )
                geometry = situation.geometry
                center_range_nm = math.hypot(
                    geometry.along_m - runway.length_m * 0.5,
                    geometry.lateral_m,
                ) / NM_M
                if center_range_nm > CIRCUIT_EXIT_RANGE_NM:
                    return (
                        "UPWIND arming requires the aircraft within the trainer's "
                        f"{CIRCUIT_EXIT_RANGE_NM:.0f}-NM working area"
                    )
            return None
        if telemetry.agl_m is None or telemetry.agl_m < 1_000.0:
            return "aircraft must be at least 1,000 m AGL"
        if telemetry.ias_mps is None or telemetry.ias_mps * MPS_TO_KNOTS < 160.0:
            return "indicated airspeed must be at least 160 kt"
        if telemetry.bank_rad is None or abs(math.degrees(telemetry.bank_rad)) > 35.0:
            return "bank angle must be within 35 degrees"
        if telemetry.pitch_rad is None or not -15.0 <= math.degrees(telemetry.pitch_rad) <= 20.0:
            return "pitch angle must be between -15 and 20 degrees"
        return None

    def _trainer_state_failure_locked(self, now: float) -> str | None:
        if self._landing_profile is None:
            return None
        mission = self._latest_mission
        if not self._mission_fresh_locked(now) or mission is None:
            return "trainer mission state became stale; re-arm is required"
        if not mission.active or mission.version != "0.3.0":
            return "the prepared profile requires active F16LT v0.3.0 state"
        if mission.runway() != self._landing_profile.runway:
            return "trainer runway changed; cancel and prepare a new landing"
        return None

    def _envelope_failure_locked(self, telemetry: Telemetry, now: float) -> str | None:
        if self._mission_director is not None:
            return self._mission_director.envelope_failure(telemetry)
        if self._refueling_profile is not None:
            return self._refueling_profile.envelope_failure(telemetry, now)
        if self._landing_profile is None and self._recovery_profile is None:
            return self._arming_failure_locked(telemetry)
        if self._recovery_profile is not None and not self._recovery_profile.handed_off:
            return self._recovery_profile.envelope_failure(telemetry)
        if self._landing_profile is not None and (
            not self._mission_fresh_locked(now) or self._latest_mission is None
        ):
            return "runway mission state is stale"
        if self._recovery_profile is not None:
            phase = self._recovery_profile.current_phase
            profile_runway = self._recovery_profile.runway
        else:
            phase = self._latest_mission.phase
            if self._landing_profile is None:
                raise FlightSessionError("landing profile is not prepared")
            profile_runway = self._landing_profile.runway
        if phase == "DEBRIEF":
            phase = "ROLLOUT"
        if telemetry.agl_m is None:
            return "landing control requires valid height above ground"
        going_around = bool(
            self._profile_guidance is not None
            and self._profile_guidance.control_stage == "GO_AROUND"
        )
        if telemetry.pitch_rad is None or not -20.0 <= math.degrees(telemetry.pitch_rad) <= 25.0:
            return "pitch angle left the landing envelope (-20 to 25 degrees)"
        bank_limit = {
            "SEARCH": 35.0,
            "ARMING": 35.0,
            "INITIAL": 75.0,
            "UPWIND": 75.0,
            "BREAK": 75.0,
            # The break roll-out commands up to its 45-degree cap after the
            # phase turns DOWNWIND (bank below 30 for 0.4 s) and hands over to
            # the downwind still carrying it. Live 2026-10-09 slot 1 was
            # disarmed twice at 45.0-45.2 on a healthy pattern; as at FINAL,
            # the guard sits 10 degrees beyond what the phase may command.
            "DOWNWIND": BREAK_ROLLOUT_MAX_BANK_DEG + 10.0,
            "PERCH": 65.0,
            "FINAL_TURN": 65.0,
            # F16LT can award FINAL at a 0.6-degree centerline crossing while
            # the jet is still carrying the exact 45-degree final-turn bank.
            # Preserve rollout authority instead of disarming at the phase
            # boundary; the guidance itself immediately targets <=30 degrees.
            "FINAL": 55.0,
            "SHORT_FINAL": 35.0,
            "TOUCHDOWN": 15.0,
            "ROLLOUT": 15.0,
        }.get(phase, 75.0)
        if going_around:
            bank_limit = 65.0
        if telemetry.bank_rad is None or abs(math.degrees(telemetry.bank_rad)) > bank_limit:
            return f"bank angle exceeded the {bank_limit:.0f}-degree {phase} limit"
        minimum_ias = {
            "SEARCH": 250.0,
            "ARMING": 250.0,
            "INITIAL": 250.0,
            "UPWIND": 150.0,
            "BREAK": 150.0,
            "DOWNWIND": 150.0,
            "PERCH": 130.0,
            "FINAL_TURN": 120.0,
            "FINAL": 115.0,
            "SHORT_FINAL": 105.0,
            "TOUCHDOWN": 0.0,
            "ROLLOUT": 0.0,
        }.get(phase, 0.0)
        if going_around:
            minimum_ias = 80.0
        if telemetry.ias_kts is None or telemetry.ias_kts < minimum_ias:
            return f"indicated airspeed fell below the {minimum_ias:.0f}-kt {phase} limit"
        airborne_phase = phase not in {"TOUCHDOWN", "ROLLOUT"}
        # Both limits come from near-sea-level flying. Over a high field the
        # same indicated airspeed and flight path give a faster true sink, so
        # scale them by the true-to-indicated airspeed ratio: measured (IAS/TAS)
        # when available, else ISA at the field's elevation.
        density_ratio = self._airframe.density_ratio or isa_density_ratio(
            max(0.0, profile_runway.threshold_y_m),
        )
        density_scale = 1.0 / math.sqrt(min(1.0, density_ratio))
        maximum_descent_mps = density_scale * (
            FINAL_TURN_MAX_DESCENT_MPS if phase == "FINAL_TURN" else DEFAULT_MAX_DESCENT_MPS
        )
        if (
            airborne_phase
            and not going_around
            and telemetry.vertical_speed_mps is not None
            and telemetry.vertical_speed_mps < -maximum_descent_mps
        ):
            limit_fpm = round(maximum_descent_mps * 60.0 / FEET_TO_METERS, -1)
            if phase == "FINAL_TURN":
                return f"descent rate exceeded {limit_fpm:,.0f} fpm during FINAL_TURN"
            return f"descent rate exceeded {limit_fpm:,.0f} fpm"
        if (
            phase in {"SEARCH", "ARMING", "INITIAL", "UPWIND", "BREAK", "DOWNWIND"}
            and not going_around
            and telemetry.agl_m is not None
            and telemetry.agl_m < 250.0
        ):
            return f"altitude fell below 820 ft AGL during {phase}"
        if phase == "UPWIND":
            # Circuit altitude is pattern geometry: height above the runway.
            agl_ft = gate_height_ft(profile_runway, telemetry)
            if agl_ft is None or agl_ft > CIRCUIT_EXIT_ALTITUDE_AGL_FT:
                return (
                    "UPWIND left the trainer's "
                    f"{CIRCUIT_EXIT_ALTITUDE_AGL_FT:.0f}-ft circuit altitude limit"
                )
            try:
                situation = runway_situation(profile_runway, telemetry)
            except ValueError:
                return "UPWIND lost runway-relative position telemetry"
            geometry = situation.geometry
            center_range_nm = math.hypot(
                geometry.along_m - profile_runway.length_m * 0.5,
                geometry.lateral_m,
            ) / NM_M
            if center_range_nm > CIRCUIT_EXIT_RANGE_NM:
                return (
                    "UPWIND left the trainer's "
                    f"{CIRCUIT_EXIT_RANGE_NM:.0f}-NM working area"
                )
        return None

    def _go_around_recovered_locked(self, telemetry: Telemetry) -> bool:
        guidance = self._profile_guidance
        if guidance is None or guidance.control_stage != "GO_AROUND":
            return False
        agl_ft = None if telemetry.agl_m is None else telemetry.agl_m * 3.2808398950131
        bank_deg = None if telemetry.bank_rad is None else abs(
            math.degrees(telemetry.bank_rad)
        )
        pitch_deg = None if telemetry.pitch_rad is None else abs(
            math.degrees(telemetry.pitch_rad)
        )
        vertical_speed_fpm = (
            None
            if telemetry.vertical_speed_mps is None
            else telemetry.vertical_speed_mps * 3.2808398950131 * 60.0
        )
        return bool(
            agl_ft is not None
            and GO_AROUND_HANDOFF_MIN_AGL_FT
            <= agl_ft
            <= GO_AROUND_HANDOFF_MAX_AGL_FT
            and vertical_speed_fpm is not None
            and abs(vertical_speed_fpm) <= GO_AROUND_HANDOFF_MAX_VERTICAL_SPEED_FPM
            and bank_deg is not None
            and bank_deg <= GO_AROUND_HANDOFF_MAX_BANK_DEG
            and pitch_deg is not None
            and pitch_deg <= GO_AROUND_HANDOFF_MAX_PITCH_DEG
        )

    def _latch_disarm_locked(self, reason: str) -> None:
        if self._refueling_profile is not None:
            self._refueling_profile.stop()
        if self._armed:
            self._release_requested_at = time.monotonic()
            self._bridge_release = None
        self._armed = False
        self._armed_aircraft = None
        self._last_disarm_reason = reason[:240]

    def _observe_bridge_release_locked(self, telemetry: Telemetry, received_at: float) -> None:
        requested = self._release_requested_at
        if self._armed or requested is None or received_at <= requested:
            return
        ack = telemetry.control_ack
        if ack is not None and ack.active and ack.session == self._session_id:
            return  # DCS has not processed the disarm packet yet.
        ours = ack is not None and ack.session == self._session_id
        self._bridge_release = {
            "acknowledged": True, "model_time": telemetry.model_time,
            "refueling_release": ack.refueling_release if ours else None,
            "fault": ack.fault if ours else None,
        }
        self._release_requested_at = None

    def wait_for_bridge_release(self, timeout_s: float) -> dict[str, Any]:
        """Wait, bounded, until DCS reports it no longer applies this session.

        Lua performs the refueling breakaway release (disconnect when engaged,
        eased thrust) on the export frame that processes the disarm. Pausing
        first would freeze a receiver that is still attached to the boom.
        Never grants authority; an armed session returns immediately.
        """
        if isinstance(timeout_s, bool) or not math.isfinite(timeout_s) or timeout_s < 0:
            raise ValueError("timeout_s must be finite and non-negative")
        deadline = time.monotonic() + timeout_s
        while True:
            with self._lock:
                if self._armed:
                    return {"acknowledged": False, "reason": "control is armed"}
                if self._release_requested_at is None:
                    return dict(self._bridge_release or {
                        "acknowledged": True, "reason": "no authority was held"})
                self._telemetry_event.clear()
            remaining = deadline - time.monotonic()
            if remaining <= 0.0 or not self._telemetry_event.wait(remaining):
                with self._lock:
                    if self._release_requested_at is None:
                        continue
                return {"acknowledged": False,
                        "reason": "DCS did not acknowledge the release before timeout"}

    def _status_locked(self, now: float) -> dict[str, Any]:
        telemetry = self._latest
        fresh = self._telemetry_fresh_locked(now)
        mission_fresh = self._mission_fresh_locked(now)
        age = None if telemetry is None else max(0.0, now - self._latest_received_at)
        mission_age = (
            None
            if self._latest_mission is None
            else max(0.0, now - self._latest_mission_received_at)
        )
        mission_summary = (
            None if self._latest_mission is None else self._latest_mission.summary()
        )
        navigation: dict[str, Any] | None = None
        runway_relative = None
        selected_runway: Runway | None = None
        if self._recovery_profile is not None:
            selected_runway = self._recovery_profile.runway
        elif self._landing_profile is not None:
            selected_runway = self._landing_profile.runway
        elif mission_fresh and self._latest_mission is not None:
            selected_runway = self._latest_mission.runway()

        if fresh and telemetry is not None and telemetry.position_m is not None:
            north_m = telemetry.position_m.x
            east_m = telemetry.position_m.z
            theatre_hint = (
                None
                if self._latest_mission is None
                else self._latest_mission.text("theatre") or None
            )
            theatre = detect_theater_map(
                north_m,
                east_m,
                theatre_hint=theatre_hint,
            )
            if theatre is not None:
                navigation = theatre.position_context(north_m, east_m)
            else:
                navigation = {
                    "theatre": theatre_hint,
                    "world_position_m": {
                        "x_north": round(north_m, 1),
                        "z_east": round(east_m, 1),
                    },
                    "inside_theatre_bounds": None,
                    "inside_decoded_coverage": None,
                    "terrain_class": None,
                    "nearest_airfields": [],
                    "runway_geometry_authority": (
                        "live DCS Airbase:getRunways catalogue"
                    ),
                }
            catalog = (
                ()
                if not mission_fresh or self._latest_mission is None
                else self._latest_mission.nearby_runways()
            )
            nearest_runways = sorted(
                catalog,
                key=lambda entry: math.hypot(
                    entry.runway.threshold_x_m - north_m,
                    entry.runway.threshold_z_m - east_m,
                ),
            )[:12]
            directory = getattr(self._mission_log_source, "directory", None)
            navigation["airfield_directory"] = {
                "complete": bool(directory and directory.generation is not None),
                "theatre": directory.theatre if directory else "",
                "airbase_count": len(directory.airbases) if directory else 0,
                "runway_direction_count": len(directory.entries) if directory else 0,
            }
            navigation["live_runway_catalog"] = {
                "fresh": mission_fresh,
                "count": len(catalog),
                "source": None
                if self._latest_mission is None
                else self._latest_mission.text("nearby_runway_source") or None,
                "runways": [
                    entry.navigation_summary(north_m, east_m)
                    for entry in nearest_runways
                ],
            }
            if selected_runway is not None:
                navigation["selected_runway"] = selected_runway.summary()
                with suppress(ValueError):
                    runway_relative = runway_situation(
                        selected_runway,
                        telemetry,
                    ).as_dict()

        arm_requirements: dict[str, Any]
        if self._refueling_profile is not None:
            arm_requirements = {
                "aircraft": "F-16C_50", "tanker": "KC-135", "offline": True,
                "minimum_agl_m": 1000, "ias_kts": [180, 400],
                "maximum_abs_bank_deg": 35, "maximum_abs_pitch_deg": 15,
                "gear_up": True, "air_refuel_open": True, "contact": False,
                "fresh_paired_refueling_and_udp_telemetry": True,
                "ready_precontact_required": (
                    not self._refueling_profile.controller.config.precontact_only
                    and not self._refueling_profile.controller.config.await_ready_precontact
                ),
                "ready_and_clearance_required_before_closure": True,
                "maximum_duration_s": self._refueling_profile.maximum_duration_s,
            }
        elif self._recovery_profile is not None:
            arm_requirements = {
                "aircraft": "F-16",
                "mission_state": "fresh no-.miz DCS runway catalogue",
                "minimum_ias_kts": 300,
                "maximum_abs_bank_deg": 15,
                "maximum_abs_pitch_deg": 10,
                "minimum_agl_ft": {
                    "recovery_enroute": 3_000,
                    "arrival_and_initial": 1_000,
                },
            }
        elif self._landing_profile is not None:
            arm_requirements = {
                "aircraft": "F-16 in F16LT v0.3.0",
                "phase": "SEARCH, ARMING, INITIAL, or runway-aligned UPWIND",
                "agl_ft": [1_000, 2_500],
                "minimum_ias_kts": 300,
                "maximum_abs_bank_deg": 15,
                "maximum_abs_pitch_deg": 10,
                "upwind_maximum_runway_center_range_nm": CIRCUIT_EXIT_RANGE_NM,
                "upwind_maximum_heading_error_deg": ARM_HEADING_TOL_DEG,
                "upwind_maximum_track_error_deg": ARM_ADVISORY_TRACK_TOL_DEG,
            }
        else:
            arm_requirements = {
                "aircraft": "F-16 profile",
                "minimum_agl_m": 1_000,
                "minimum_ias_kts": 160,
                "maximum_abs_bank_deg": 35,
                "pitch_range_deg": [-15, 20],
            }
        if self.config.simulation_rate_guard:
            arm_requirements["simulation_rate_x"] = [
                SIMULATION_RATE_MIN,
                SIMULATION_RATE_MAX,
            ]
        ack_active = bool(self._armed and fresh and dcs_ack_matches(telemetry, self._session_id))
        effective_directive = self._effective_directive_locked()
        return {
            "running": self._running,
            "connected": telemetry is not None,
            "telemetry_fresh": fresh,
            "telemetry_controllable": bool(
                fresh and telemetry is not None and telemetry.occupied and telemetry.controllable
            ),
            "telemetry_age_s": None if age is None else round(age, 3),
            "simulation_timing": self._rate_monitor.summary(
                now, enabled=self.config.simulation_rate_guard,
            ),
            "control_timing": {
                **{
                    (key[:-2] + "_ms" if key.endswith("_s") else key):
                    (round(value * 1000.0, 1) if key.endswith("_s") else value)
                    for key, value in self._timing.items()
                },
                "max_gc_pause_ms": round(GC_TIMER.longest_s * 1000.0, 1),
                "longest_log_read_ms": round(
                    getattr(self._mission_log_source, "longest_read_s", 0.0) * 1000.0, 1,
                ),
            },
            "armed": self._armed,
            "control_requested": bool(
                self._armed and fresh and telemetry is not None and telemetry.controllable
            ),
            "control_active": ack_active,
            "dcs_control_acknowledged": ack_active,
            "aircraft": None if telemetry is None else telemetry.aircraft,
            "telemetry": None if telemetry is None else telemetry.planner_payload(),
            "airframe": self._airframe.summary(
                None if selected_runway is None else selected_runway.heading_deg,
            ),
            "directive": effective_directive.as_dict(),
            "last_axes": {
                "pitch": round(self._last_command.pitch, 3),
                "roll": round(self._last_command.roll, 3),
                "rudder": round(self._last_command.rudder, 3),
                "throttle": round(self._last_command.throttle, 3),
                "gear_down": self._last_command.gear_down,
                "wheel_brake": self._last_command.wheel_brake,
            },
            "control_proof": {
                "source": "DCS Lua bridge acknowledgement",
                "session_suffix": self._session_id[-6:],
                "acknowledged": ack_active,
                "sequence": None
                if telemetry is None or telemetry.control_ack is None
                else telemetry.control_ack.sequence,
                "session_matches": bool(
                    telemetry is not None
                    and telemetry.control_ack is not None
                    and telemetry.control_ack.session == self._session_id
                ),
            },
            "mission_state_fresh": mission_fresh,
            "mission_state_age_s": None if mission_age is None else round(mission_age, 3),
            "mission": mission_summary,
            "navigation": navigation,
            "runway_relative": runway_relative,
            "landing_profile": None
            if self._landing_profile is None
            else {
                "prepared": True,
                "traffic_side": self._landing_profile.traffic_side,
                "reference": self._landing_profile.reference_context(),
                "guidance": None
                if self._profile_guidance is None
                else self._profile_guidance.as_dict(),
            },
            "overhead_recovery": None
            if self._recovery_profile is None
            else {
                "prepared": True,
                "traffic_side": self._recovery_profile.traffic_side,
                "handed_off_to_pattern": self._recovery_profile.handed_off,
                "phase": self._recovery_profile.current_phase,
                "reference": self._recovery_profile.reference_context(),
                "guidance": None
                if self._profile_guidance is None
                else self._profile_guidance.as_dict(),
            },
            "refueling_profile": None if self._refueling_profile is None
            else self._refueling_profile.status(now),
            "universal_mission": None
            if self._mission_director is None
            else (
                {"prepared": True, "phase": self._mission_director.phase}
                if self._mission_director.last_status is None
                else {"prepared": True, **self._mission_director.last_status.as_dict()}
            ),
            "tanker_rendezvous": {
                "active": self._rendezvous is not None,
                "last_failure": self._rendezvous_failure,
                **({} if self._rendezvous is None else self._rendezvous.summary()),
            },
            "bridge_release": {
                "pending": self._release_requested_at is not None,
                "last": None if self._bridge_release is None else dict(self._bridge_release),
            },
            "last_disarm_reason": self._last_disarm_reason or None,
            "last_error": self._last_error,
            "arm_confirmation_phrase": ARM_CONFIRMATION,
            "arm_requirements": arm_requirements,
        }
