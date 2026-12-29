"""Gate-to-gate universal F-16C autopilot mission director.

Orchestrates any subset or the complete sequence from live DCS aircraft and
hook telemetry with zero .miz pre-planning:

  COLD_START -> TAXI -> TAKEOFF -> NAV_TO_TANKER -> TANKER_RENDEZVOUS
  -> AERIAL_REFUEL -> NAV_TO_DESTINATION -> RECOVERY_AND_LANDING -> COMPLETE

Automatically skips ground phases if armed airborne, skips cold start if the
engine is already hot, skips refueling when no tanker is requested, and lands
at any user-selected airfield from the live map-wide DCS runway directory.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .mission import FEET_TO_METERS, NM_M, MissionState, Runway, RunwayCatalogEntry
from .models import AxisCommand, CockpitAction, Telemetry, Vec3
from .navigation import RouteNavigator, RouteWaypoint
from .recovery import RunwayRecoveryExecutor, select_runway
from .refueling import RefuelingObservation
from .refueling_control import RefuelingConfig, RefuelingController
from .refueling_rendezvous import RendezvousConfig, RendezvousGuide
from .refueling_stations import station_for
from .runway_suitability import choose_traffic_side
from .startup import CMD_AIR_REFUEL, DEV_FUEL, ColdStartConfig, ColdStartExecutor
from .takeoff import TakeoffConfig, TakeoffExecutor
from .tanker_directory import TankerContact
from .taxi import AirfieldSurfaceMap, TaxiConfig, TaxiExecutor, TaxiRoute, plan_taxi_route


@dataclass(frozen=True, slots=True)
class FullFlightPlan:
    """User-facing gate-to-gate flight plan (zero .miz access required)."""

    departure_airbase: str = ""
    departure_runway: str = ""
    tanker_id: str = ""
    destination_airbase: str = ""
    destination_runway: str = ""
    traffic_side: str = "auto"
    cruise_altitude_ft: float = 18_000.0
    cruise_airspeed_kts: float = 340.0
    target_fuel_fraction: float = 0.95
    target_fuel_gain: float | None = None
    waypoints: tuple[RouteWaypoint, ...] = ()
    skip_cold_start: bool = False
    skip_taxi: bool = False
    skip_takeoff: bool = False
    skip_landing: bool = False
    max_tanker_angular_rate_rps: float = 0.04
    max_tanker_roll_rate_rps: float | None = 0.07
    contact_m: Vec3 | None = None


@dataclass(frozen=True, slots=True)
class MissionDirectorStatus:
    phase: str
    reason: str
    departure_runway: str | None
    tanker_id: str | None
    destination_runway: str | None
    complete: bool
    phase_detail: dict[str, object] | None = None

    def as_dict(self) -> dict[str, object]:
        return {
            "phase": self.phase,
            "reason": self.reason,
            "departure_runway": self.departure_runway,
            "tanker_id": self.tanker_id,
            "destination_runway": self.destination_runway,
            "complete": self.complete,
            "phase_detail": self.phase_detail,
        }


class MissionDirector:
    """Unified deterministic gate-to-gate flight orchestrator."""

    def __init__(
        self,
        plan: FullFlightPlan,
        *,
        runway_catalog: tuple[RunwayCatalogEntry, ...],
        surface_map: AirfieldSurfaceMap | None = None,
        cold_start_config: ColdStartConfig | None = None,
        taxi_config: TaxiConfig | None = None,
        takeoff_config: TakeoffConfig | None = None,
        rendezvous_config: RendezvousConfig | None = None,
    ) -> None:
        self.plan = plan
        self.runway_catalog = tuple(runway_catalog)
        self.surface_map = surface_map
        self.cold_start_config = cold_start_config or ColdStartConfig()
        self.taxi_config = taxi_config or TaxiConfig()
        self.takeoff_config = takeoff_config or TakeoffConfig(
            cruise_altitude_ft=plan.cruise_altitude_ft,
            climb_airspeed_kts=min(320.0, plan.cruise_airspeed_kts),
        )
        self.rendezvous_config = rendezvous_config or RendezvousConfig(
            trail_behind_m=1_400.0,
            trail_below_m=60.0,
            observation_behind_m=145.0,
            observation_below_m=20.0,
            conversion_range_m=4_500.0,
            conversion_closure_mps=45.0,
            approach_closure_mps=18.0,
            along_speed_gain=0.03,
            lateral_heading_gain_deg_per_nm=55.0,
            max_track_offset_deg=45.0,
            straight_dwell_s=8.0,
        )

        self.phase = "INIT"
        self.reason = "evaluating initial aircraft state"
        self.departure_entry: RunwayCatalogEntry | None = None
        self.destination_entry: RunwayCatalogEntry | None = None
        self.taxi_route: TaxiRoute | None = None

        self.cold_start: ColdStartExecutor | None = None
        self.taxi: TaxiExecutor | None = None
        self.takeoff: TakeoffExecutor | None = None
        self.navigator: RouteNavigator | None = None
        self.rendezvous: RendezvousGuide | None = None
        self.refueling: RefuelingController | None = None
        self.recovery: RunwayRecoveryExecutor | None = None
        self.last_status: MissionDirectorStatus | None = None
        self._go_around_since_s: float | None = None
        self._go_around_count: int = 0
        self._last_refuel_seq: int | None = None
        self._last_refuel_model_time: float | None = None
        self._last_door_cmd_t: float = -1e9

    @property
    def complete(self) -> bool:
        return self.phase == "COMPLETE"

    def _select_departure(self, telemetry: Telemetry) -> RunwayCatalogEntry:
        if telemetry.position_m is None:
            raise ValueError("departure selection requires ownship position")
        if not self.runway_catalog:
            raise ValueError("departure selection requires a non-empty runway catalog")

        north, east = telemetry.position_m.x, telemetry.position_m.z
        wanted_base = self.plan.departure_airbase.strip().casefold()
        wanted_rwy = self.plan.departure_runway.strip().casefold()

        if wanted_base:
            candidates = [
                e for e in self.runway_catalog if e.runway.airbase.casefold() == wanted_base
            ]
            if not candidates:
                raise ValueError(
                    f"departure airbase {self.plan.departure_airbase!r} not in live runway catalog"
                )
        else:
            # Pick the airbase nearest ownship on the ground.
            nearest = min(
                self.runway_catalog,
                key=lambda e: math.hypot(
                    e.runway.threshold_x_m - north, e.runway.threshold_z_m - east
                ),
            )
            base_cf = nearest.runway.airbase.casefold()
            candidates = [e for e in self.runway_catalog if e.runway.airbase.casefold() == base_cf]

        if wanted_rwy:
            matched = [
                e
                for e in candidates
                if e.runway.designator.casefold() == wanted_rwy
                or e.runway.designator.lstrip("0").casefold() == wanted_rwy.lstrip("0")
            ]
            if not matched:
                raise ValueError(
                    f"departure runway {self.plan.departure_runway!r} "
                    f"not found at {candidates[0].runway.airbase}"
                )
            candidates = matched

        viable = [e for e in candidates if e.runway.length_m >= 1_200.0]
        if not viable:
            raise ValueError(
                f"no runway >= 1200 m available for takeoff at {candidates[0].runway.airbase}"
            )

        def _takeoff_score(entry: RunwayCatalogEntry) -> tuple[float, float]:
            # Prefer headwind (negative tailwind) and longer runway.
            hdg = entry.runway.heading_rad
            headwind = 0.0
            if entry.wind_north_mps is not None and entry.wind_east_mps is not None:
                # Wind vector is direction air moves toward; headwind opposes runway heading.
                headwind = -(
                    entry.wind_north_mps * math.cos(hdg) + entry.wind_east_mps * math.sin(hdg)
                )
            elif telemetry.wind_mps is not None:
                headwind = -(
                    telemetry.wind_mps.x * math.cos(hdg) + telemetry.wind_mps.z * math.sin(hdg)
                )
            return (headwind, entry.runway.length_m)

        return max(viable, key=_takeoff_score)

    def _select_destination(self, telemetry: Telemetry) -> tuple[RunwayCatalogEntry, str]:
        if telemetry.position_m is None:
            raise ValueError("destination selection requires ownship position")
        airbase = self.plan.destination_airbase
        if not airbase and self.departure_entry is not None:
            airbase = self.departure_entry.runway.airbase
        return select_runway(
            self.runway_catalog,
            north_m=telemetry.position_m.x,
            east_m=telemetry.position_m.z,
            airbase=airbase,
            designator=self.plan.destination_runway,
        )

    def _build_taxi(self, telemetry: Telemetry, dep_runway: Runway) -> TaxiExecutor:
        if telemetry.position_m is None or telemetry.heading_deg is None:
            raise ValueError("taxi planning requires position and heading")
        if self.surface_map is not None:
            route = plan_taxi_route(
                self.surface_map,
                start_north_m=telemetry.position_m.x,
                start_east_m=telemetry.position_m.z,
                start_heading_deg=telemetry.heading_deg,
                runway=dep_runway,
            )
        else:
            # Minimal fallback if surface scan has not been provided (e.g., already on runway).
            from .taxi import TaxiWaypoint

            hdg = dep_runway.heading_rad
            ln = dep_runway.threshold_x_m + 35.0 * math.cos(hdg)
            le = dep_runway.threshold_z_m + 35.0 * math.sin(hdg)
            route = TaxiRoute(
                airbase=dep_runway.airbase,
                runway_designator=dep_runway.designator,
                waypoints=(TaxiWaypoint(ln, le, max_speed_kts=6.0, label="runway_lineup"),),
                total_distance_m=math.hypot(
                    ln - telemetry.position_m.x, le - telemetry.position_m.z
                ),
                already_on_runway=True,
            )
        self.taxi_route = route
        return TaxiExecutor(route, dep_runway, surface=self.surface_map, config=self.taxi_config)

    def _enter_airborne_mission(self, telemetry: Telemetry) -> None:
        if self.plan.waypoints:
            self.navigator = RouteNavigator(self.plan.waypoints)
            self.phase = "NAV_WAYPOINTS"
            self.reason = f"navigating {len(self.plan.waypoints)} en-route waypoint(s)"
        elif self.plan.tanker_id:
            self._enter_tanker_rendezvous()
        elif not self.plan.skip_landing:
            self._enter_destination_nav(telemetry)
        else:
            self.phase = "COMPLETE"
            self.reason = "all planned flight phases completed"

    def _enter_tanker_rendezvous(self) -> None:
        self.rendezvous = RendezvousGuide(self.plan.tanker_id, self.rendezvous_config)
        self.navigator = RouteNavigator(
            (
                RouteWaypoint(
                    self.plan.tanker_id,
                    0.0,
                    0.0,
                    self.plan.cruise_altitude_ft,
                    self.plan.cruise_airspeed_kts,
                ),
            )
        )
        self.phase = "TANKER_RENDEZVOUS"
        self.reason = f"joining tanker {self.plan.tanker_id}"

    def _enter_aerial_refuel(self, tanker_aircraft: str) -> None:
        station = station_for(tanker_aircraft)
        contact_m = self.plan.contact_m if self.plan.contact_m is not None else station.contact_m
        cfg = RefuelingConfig(
            tanker_type=tanker_aircraft,
            precontact_only=False,
            await_ready_precontact=True,
            precontact_m=station.precontact_m,
            contact_m=contact_m,
            separation_m=station.separation_m,
            target_fuel_fraction=self.plan.target_fuel_fraction,
            target_fuel_gain=self.plan.target_fuel_gain,
            max_tanker_angular_rate_rps=self.plan.max_tanker_angular_rate_rps,
            max_tanker_roll_rate_rps=self.plan.max_tanker_roll_rate_rps,
        )
        self.refueling = RefuelingController(cfg)
        self._last_refuel_seq = None
        self._last_refuel_model_time = None
        self.phase = "AERIAL_REFUEL"
        self.reason = f"refueling from {self.plan.tanker_id}"

    def _enter_destination_nav(self, telemetry: Telemetry, *, force_iaf: bool = False) -> None:
        if telemetry.position_m is None:
            raise ValueError("destination navigation requires ownship position")
        entry, basis = self._select_destination(telemetry)
        self.destination_entry = entry
        runway = entry.runway
        dist_nm = (
            math.hypot(
                runway.threshold_x_m - telemetry.position_m.x,
                runway.threshold_z_m - telemetry.position_m.z,
            )
            / NM_M
        )
        agl_ft = None if telemetry.agl_m is None else telemetry.agl_m / FEET_TO_METERS
        needs_climb = agl_ft is not None and agl_ft < 3_400.0
        if force_iaf or dist_nm > 14.0 or needs_climb:
            # Always route to a 14-NM extended-centerline IAF (~9 NM before the
            # 5-NM initial point) at pattern + 1,900 ft so handoff lands right on
            # RECOVERY_ARRIVAL's 2-deg arrival slope with zero altitude step.
            hdg = runway.heading_rad
            iaf_standoff_nm = 14.0
            iaf_n = runway.threshold_x_m - iaf_standoff_nm * NM_M * math.cos(hdg)
            iaf_e = runway.threshold_z_m - iaf_standoff_nm * NM_M * math.sin(hdg)
            iaf_alt = max(
                runway.pattern_altitude_ft_msl + 1_900.0,
                min(self.plan.cruise_altitude_ft, runway.pattern_altitude_ft_msl + 2_000.0),
            )
            self.navigator = RouteNavigator(
                (
                    RouteWaypoint(
                        name=f"{runway.airbase} {runway.designator} IAF",
                        north_m=iaf_n,
                        east_m=iaf_e,
                        altitude_ft=iaf_alt,
                        airspeed_kts=min(self.plan.cruise_airspeed_kts, 320.0),
                        capture_radius_nm=2.0,
                    ),
                )
            )
            self.phase = "NAV_TO_DESTINATION"
            self.reason = (
                f"navigating to {runway.airbase} RWY {runway.designator} ({dist_nm:.1f} NM)"
            )
        else:
            self._enter_recovery_and_landing(telemetry, entry, basis)

    def _enter_recovery_and_landing(
        self,
        telemetry: Telemetry,
        entry: RunwayCatalogEntry,
        selection_basis: str,
    ) -> None:
        side, _side_reason = choose_traffic_side(
            entry,
            self.runway_catalog,
            requested=self.plan.traffic_side,
        )
        cruise_ft = (
            telemetry.altitude_ft
            if telemetry.altitude_ft is not None
            else max(entry.runway.pattern_altitude_ft_msl + 1_500.0, 5_000.0)
        )
        self.recovery = RunwayRecoveryExecutor(
            entry.runway,
            traffic_side=side,
            cruise_altitude_ft=cruise_ft,
            runway_source=entry.source,
            selection_basis=selection_basis,
            arrival_terrain_m=entry.terrain_arrival_m,
            departure_terrain_m=entry.terrain_departure_m,
        )
        self.phase = "RECOVERY_AND_LANDING"
        self.reason = (
            f"recovering and landing at {entry.runway.airbase} RWY {entry.runway.designator}"
        )

    def _initialize(self, telemetry: Telemetry) -> None:
        on_ground = (telemetry.agl_m is not None and telemetry.agl_m <= 15.0) and (
            telemetry.ground_speed_kts is None or telemetry.ground_speed_kts < 40.0
        )
        if on_ground:
            self.departure_entry = self._select_departure(telemetry)
            if not self.plan.skip_cold_start:
                self.cold_start = ColdStartExecutor(self.cold_start_config)
                self.phase = "COLD_START"
                self.reason = f"starting F-16C at {self.departure_entry.runway.airbase}"
            elif not self.plan.skip_taxi:
                self.taxi = self._build_taxi(telemetry, self.departure_entry.runway)
                self.phase = "TAXI"
                rwy = self.departure_entry.runway
                self.reason = f"taxiing to {rwy.airbase} RWY {rwy.designator}"
            elif not self.plan.skip_takeoff:
                self.takeoff = TakeoffExecutor(
                    self.departure_entry.runway,
                    config=self.takeoff_config,
                    departure_terrain_m=self.departure_entry.terrain_departure_m,
                )
                self.phase = "TAKEOFF"
                rwy = self.departure_entry.runway
                self.reason = f"taking off from {rwy.airbase} RWY {rwy.designator}"
            else:
                self._enter_airborne_mission(telemetry)
        else:
            self._enter_airborne_mission(telemetry)

    def envelope_failure(self, telemetry: Telemetry) -> str | None:
        if self.phase == "COLD_START" and self.cold_start is not None:
            return self.cold_start.envelope_failure(telemetry)
        if self.phase == "TAXI" and self.taxi is not None:
            return self.taxi.envelope_failure(telemetry)
        if self.phase == "TAKEOFF" and self.takeoff is not None:
            return self.takeoff.envelope_failure(telemetry)
        if (
            self.phase in {"NAV_WAYPOINTS", "NAV_TO_DESTINATION", "TANKER_RENDEZVOUS"}
            and self.navigator is not None
        ):
            return self.navigator.envelope_failure(telemetry)
        if self.phase == "AERIAL_REFUEL" and self.refueling is not None:
            if self.refueling.stage == "FAULT":
                return self.refueling.reason
            return None
        if self.phase == "RECOVERY_AND_LANDING" and self.recovery is not None:
            if self.recovery.last_guidance is None:
                return None
            if not self.recovery.handed_off:
                return self.recovery.envelope_failure(telemetry)
            return None
        return None

    def update(
        self,
        telemetry: Telemetry,
        *,
        dt: float,
        mission: MissionState | None = None,
        tanker_contact: TankerContact | None = None,
        tanker_time_s: float | None = None,
        refueling_obs: RefuelingObservation | None = None,
        refueling_ownship: Telemetry | None = None,
    ) -> AxisCommand:
        if self.phase == "INIT":
            self._initialize(telemetry)

        detail: dict[str, object] | None = None
        command = AxisCommand()

        if self.phase == "COLD_START":
            assert self.cold_start is not None
            command = self.cold_start.update(telemetry, dt=dt)
            detail = (
                None
                if self.cold_start.last_guidance is None
                else self.cold_start.last_guidance.as_dict()
            )
            if self.cold_start.complete:
                assert self.departure_entry is not None
                if not self.plan.skip_taxi:
                    self.taxi = self._build_taxi(telemetry, self.departure_entry.runway)
                    self.phase = "TAXI"
                    rwy = self.departure_entry.runway
                    self.reason = f"taxiing to {rwy.airbase} RWY {rwy.designator}"
                elif not self.plan.skip_takeoff:
                    self.takeoff = TakeoffExecutor(
                        self.departure_entry.runway,
                        config=self.takeoff_config,
                        departure_terrain_m=self.departure_entry.terrain_departure_m,
                    )
                    self.phase = "TAKEOFF"
                    rwy = self.departure_entry.runway
                    self.reason = f"taking off from {rwy.airbase} RWY {rwy.designator}"
                else:
                    self._enter_airborne_mission(telemetry)

        elif self.phase == "TAXI":
            assert self.taxi is not None
            command = self.taxi.update(telemetry, dt=dt)
            detail = None if self.taxi.last_guidance is None else self.taxi.last_guidance.as_dict()
            if self.taxi.complete:
                assert self.departure_entry is not None
                if not self.plan.skip_takeoff:
                    self.takeoff = TakeoffExecutor(
                        self.departure_entry.runway,
                        config=self.takeoff_config,
                        departure_terrain_m=self.departure_entry.terrain_departure_m,
                    )
                    self.phase = "TAKEOFF"
                    rwy = self.departure_entry.runway
                    self.reason = f"taking off from {rwy.airbase} RWY {rwy.designator}"
                else:
                    self.phase = "COMPLETE"
                    self.reason = "taxi to active runway complete"

        elif self.phase == "TAKEOFF":
            assert self.takeoff is not None
            command = self.takeoff.update(telemetry, dt=dt)
            detail = (
                None if self.takeoff.last_guidance is None else self.takeoff.last_guidance.as_dict()
            )
            if self.takeoff.complete:
                self._enter_airborne_mission(telemetry)

        elif self.phase == "NAV_WAYPOINTS":
            assert self.navigator is not None
            command = self.navigator.update(telemetry, dt=dt)
            detail = (
                None
                if self.navigator.last_guidance is None
                else self.navigator.last_guidance.as_dict()
            )
            if self.navigator.complete:
                if self.plan.tanker_id:
                    self._enter_tanker_rendezvous()
                elif not self.plan.skip_landing:
                    self._enter_destination_nav(telemetry)
                else:
                    self.phase = "COMPLETE"
                    self.reason = "en-route navigation complete"

        elif self.phase == "TANKER_RENDEZVOUS":
            assert self.rendezvous is not None and self.navigator is not None
            if tanker_contact is None or tanker_time_s is None:
                raise ValueError(
                    f"tanker {self.plan.tanker_id!r} contact telemetry required for rendezvous"
                )
            guide = self.rendezvous.update(telemetry, tanker_contact, tanker_time_s)
            if self.rendezvous.stage in {"INTERCEPT", "CONVERSION"}:
                bank_cap = 45.0
            elif self.rendezvous.stage == "TRAIL":
                bank_cap = 35.0
            elif self.rendezvous.stage == "APPROACH":
                bank_cap = 20.0
            else:
                bank_cap = 15.0
            command = self.navigator.controller.update(
                telemetry, guide.directive, dt=dt, max_bank_deg=bank_cap
            )
            # Open the F-16C AIR REFUEL slipway door automatically during close-in
            # APPROACH/COMPLETE so RefuelingController enters with door_open=True.
            door_open = (
                (refueling_obs.door_open is True)
                if refueling_obs is not None and refueling_obs.door_open is not None
                else (
                    telemetry.cockpit is None
                    or telemetry.cockpit.air_refuel_door is None
                    or telemetry.cockpit.air_refuel_door >= 0.5
                )
            )
            if (
                self.rendezvous.stage in {"APPROACH", "COMPLETE"}
                and not door_open
                and telemetry.model_time - self._last_door_cmd_t >= 2.0
            ):
                command = AxisCommand(
                    pitch=command.pitch,
                    roll=command.roll,
                    rudder=command.rudder,
                    throttle=command.throttle,
                    cockpit_action=CockpitAction(DEV_FUEL, CMD_AIR_REFUEL, 1.0),
                ).bounded()
                self._last_door_cmd_t = telemetry.model_time
            detail = guide.summary()
            if self.rendezvous.stage == "COMPLETE" and refueling_obs is not None and door_open:
                from .refueling import norm, relative_state

                own_check = refueling_ownship if refueling_ownship is not None else telemetry
                rel = relative_state(own_check, refueling_obs.tanker)
                if norm(rel.position_m) <= 240.0 and norm(rel.velocity_mps) <= 10.0:
                    self._enter_aerial_refuel(tanker_contact.aircraft)

        elif self.phase == "AERIAL_REFUEL":
            assert self.refueling is not None
            if refueling_obs is None:
                raise ValueError("refueling observation required during AERIAL_REFUEL")
            own_for_refuel = refueling_ownship if refueling_ownship is not None else telemetry
            if refueling_obs.sequence != self._last_refuel_seq:
                refuel_dt = (
                    0.05
                    if self._last_refuel_model_time is None
                    else max(0.01, own_for_refuel.model_time - self._last_refuel_model_time)
                )
                guidance = self.refueling.update(own_for_refuel, refueling_obs, dt=refuel_dt)
                self._last_refuel_seq = refueling_obs.sequence
                self._last_refuel_model_time = own_for_refuel.model_time
            else:
                guidance = self.refueling.last_guidance
                if guidance is None:
                    raise ValueError("refueling guidance unavailable")
            command = guidance.command
            detail = guidance.as_dict()
            if self.refueling.stage == "COMPLETE":
                if not self.plan.skip_landing:
                    self._enter_destination_nav(telemetry)
                else:
                    self.phase = "COMPLETE"
                    self.reason = "aerial refueling complete"

        elif self.phase == "NAV_TO_DESTINATION":
            assert self.navigator is not None
            command = self.navigator.update(telemetry, dt=dt)
            detail = (
                None
                if self.navigator.last_guidance is None
                else self.navigator.last_guidance.as_dict()
            )
            agl_ft = None if telemetry.agl_m is None else telemetry.agl_m / FEET_TO_METERS
            if self.navigator.complete and (agl_ft is None or agl_ft >= 3_200.0):
                entry, basis = self._select_destination(telemetry)
                self.destination_entry = entry
                self._enter_recovery_and_landing(telemetry, entry, basis)

        elif self.phase == "RECOVERY_AND_LANDING":
            assert self.recovery is not None
            command = self.recovery.update(telemetry, mission, dt=dt)
            detail = (
                None
                if self.recovery.last_guidance is None
                else self.recovery.last_guidance.as_dict()
            )
            stage_now = (
                None
                if self.recovery.last_guidance is None
                else self.recovery.last_guidance.control_stage
            )
            if stage_now == "STOPPED":
                self.phase = "COMPLETE"
                self.reason = (
                    f"gate-to-gate mission complete; stopped at "
                    f"{self.recovery.runway.airbase} RWY {self.recovery.runway.designator}"
                )
            elif stage_now == "GO_AROUND":
                if self._go_around_since_s is None:
                    self._go_around_since_s = telemetry.model_time
                agl_ft = None if telemetry.agl_m is None else telemetry.agl_m / FEET_TO_METERS
                bank_deg = (
                    0.0 if telemetry.bank_rad is None else abs(math.degrees(telemetry.bank_rad))
                )
                ias_kts = telemetry.ias_kts or 0.0
                if (
                    telemetry.model_time - self._go_around_since_s >= 10.0
                    and (agl_ft is None or agl_ft >= 1_200.0)
                    and ias_kts >= 190.0
                    and bank_deg <= 15.0
                    and self._go_around_count < 2
                ):
                    self._go_around_count += 1
                    self._go_around_since_s = None
                    self.recovery = None
                    self._enter_destination_nav(telemetry, force_iaf=True)
                    dest_name = (
                        self.destination_entry.runway.airbase
                        if self.destination_entry
                        else "destination"
                    )
                    self.reason = (
                        f"go-around stabilized; re-entering approach #{self._go_around_count + 1} "
                        f"for {dest_name}"
                    )
            else:
                self._go_around_since_s = None

        elif self.phase == "COMPLETE":
            on_ground = telemetry.agl_m is not None and telemetry.agl_m < 10.0
            command = AxisCommand(gear_down=True if on_ground else None, wheel_brake=on_ground)

        dep_label = (
            None
            if self.departure_entry is None
            else f"{self.departure_entry.runway.airbase} {self.departure_entry.runway.designator}"
        )
        dst_rwy = None if self.destination_entry is None else self.destination_entry.runway
        dst_label = None if dst_rwy is None else f"{dst_rwy.airbase} {dst_rwy.designator}"
        self.last_status = MissionDirectorStatus(
            phase=self.phase,
            reason=self.reason,
            departure_runway=dep_label,
            tanker_id=self.plan.tanker_id or None,
            destination_runway=dst_label,
            complete=self.complete,
            phase_detail=detail,
        )
        return command


__all__ = [
    "FullFlightPlan",
    "MissionDirector",
    "MissionDirectorStatus",
]
