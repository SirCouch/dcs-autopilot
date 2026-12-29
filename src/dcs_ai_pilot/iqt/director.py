"""End-to-end deterministic F-16C autopilot director for 93rd-iqt-1.5.miz."""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

from ..mission import FEET_TO_METERS, NM_M, MissionState, Runway, RunwayCatalogEntry
from ..models import AxisCommand, Telemetry
from ..recovery import select_runway
from ..takeoff import TakeoffConfig, TakeoffExecutor
from ..taxi import (
    AirfieldSurfaceMap,
    TaxiConfig,
    TaxiExecutor,
    TaxiRoute,
    TaxiWaypoint,
    plan_taxi_route,
)
from .cockpit import AvionicsSequencer, F16AvionicsState
from .feed import IqtMissionSnapshot
from .landing import IqtLandingExecutor
from .mission_data import (
    BATUMI_AIRBASE,
    BATUMI_RWY_LAND,
    BATUMI_RWY_TAKEOFF,
    FLAG_CBU87,
    FLAG_LANDING_1,
    FLAG_MK82SE,
    FLAG_TIMER_STOP,
    IQT_FLAG_LABELS,
    IqtMissionSpec,
    bearing_and_range_nm,
    default_iqt_spec,
)
from .weapons import (
    A2AInterceptExecutor,
    Agm65MaverickExecutor,
    CcrpBombExecutor,
    Gbu12LgbExecutor,
    Gbu38JdamExecutor,
    HarmHtsExecutor,
    HarmRukExecutor,
    Sortie2PrepowerExecutor,
    TacanInterceptExecutor,
    enqueue_safe_weapons,
    enqueue_sortie1_combat_setup,
    enqueue_sortie2_combat_setup,
    make_combat_flight_controller,
    safe_fly_directive,
)

SORTIE_1_PHASES = (
    "S1_TAXI",
    "S1_TAKEOFF",
    "S1_DEPART_AND_SETUP",
    "S1_OBJ1_HARM_RUK",
    "S1_OBJ2_MK82SE",
    "S1_OBJ3_HARM_HTS",
    "S1_OBJ4_CBU87",
    "S1_OBJ5_A2A",
    "S1_OBJ6_TACAN",
    "S1_OBJ7_LANDING_1",
    "RESLOT_TO_IQT2",
)

SORTIE_2_PHASES = (
    "S2_TAXI",
    "S2_TAKEOFF",
    "S2_CLIMB_AND_SETUP",
    "S2_OBJ8_GBU12",
    "S2_OBJ9_GBU38",
    "S2_OBJ10_AGM65",
    "S2_RTB_TO_WP12",
    "S2_OBJ11_OVERHEAD_LANDING_2",
    "COMPLETE",
)

ALL_IQT_PHASES = SORTIE_1_PHASES + SORTIE_2_PHASES


@dataclass(frozen=True, slots=True)
class IqtDirectorStatus:
    sortie: int
    phase: str
    substage: str
    reason: str
    flags: dict[int, int]
    needs_reslot: bool = False
    complete: bool = False

    def scoreboard_summary(self) -> str:
        passed = sum(1 for fid in IQT_FLAG_LABELS if self.flags.get(fid, 0) == 1)
        return f"{passed}/{len(IQT_FLAG_LABELS)} flags passed"

    def as_dict(self) -> dict[str, object]:
        return {
            "sortie": self.sortie,
            "phase": self.phase,
            "substage": self.substage,
            "reason": self.reason,
            "flags": {IQT_FLAG_LABELS.get(k, str(k)): v for k, v in sorted(self.flags.items())},
            "needs_reslot": self.needs_reslot,
            "complete": self.complete,
        }


def _fallback_batumi_runways() -> tuple[RunwayCatalogEntry, ...]:
    """Caucasus Batumi RWY 13 / RWY 31 fallback for offline simulation without hook catalog."""
    # Batumi center near (-355825.9, 617412.2), elevation ~10 m, length ~2400 m, width 45 m.
    cx, cz, elev, length, width = -355825.9, 617412.2, 10.0, 2400.0, 45.0
    entries: list[RunwayCatalogEntry] = []
    for name, hdg_deg in ((BATUMI_RWY_LAND, 125.7), (BATUMI_RWY_TAKEOFF, 305.7)):
        rad = math.radians(hdg_deg)
        tx = cx - math.cos(rad) * (length * 0.5)
        tz = cz - math.sin(rad) * (length * 0.5)
        rwy = Runway(
            airbase=BATUMI_AIRBASE,
            designator=name,
            heading_deg=hdg_deg,
            width_m=width,
            length_m=length,
            threshold_x_m=tx,
            threshold_y_m=elev,
            threshold_z_m=tz,
            end_y_m=elev,
            raw_length_m=length,
            threshold_offset_m=0.0,
        )
        entries.append(RunwayCatalogEntry(runway=rwy, source="IQT_BATUMI_REF"))
    return tuple(entries)


class IqtDirector:
    """Unified two-sortie F-16C autopilot director for 93rd-iqt-1.5.miz."""

    def __init__(
        self,
        spec: IqtMissionSpec | None = None,
        *,
        runway_catalog: tuple[RunwayCatalogEntry, ...] = (),
        surface_map: AirfieldSurfaceMap | None = None,
        sortie_mode: str = "both",  # "1", "2", or "both"
        start_phase: str | None = None,
    ) -> None:
        if sortie_mode not in {"1", "2", "both"}:
            raise ValueError("sortie_mode must be '1', '2', or 'both'")
        if start_phase is not None and start_phase not in ALL_IQT_PHASES:
            raise ValueError(f"unknown IQT start_phase: {start_phase!r}")

        self.spec = spec or default_iqt_spec()
        self.runway_catalog = runway_catalog or _fallback_batumi_runways()
        self.surface_map = surface_map
        self.sortie_mode = sortie_mode
        self._requested_start_phase = start_phase

        self.flight_controller = make_combat_flight_controller()
        self.setup_seq = AvionicsSequencer()
        self.safe_seq = AvionicsSequencer()

        self.sortie = 2 if sortie_mode == "2" else 1
        self.phase = "INIT"
        self.substage = "INIT"
        self.reason = "evaluating initial aircraft and IQT mission state"
        self._phase_entered_t: float | None = None
        self._depart_leg: int = 0
        self._overhead_safe_done = False
        self._go_around_since_s: float | None = None
        self._go_around_count: int = 0

        self._taxi: TaxiExecutor | None = None
        self._takeoff: TakeoffExecutor | None = None
        self._landing: IqtLandingExecutor | None = None
        self._engagement: object | None = None
        self._s2_prepower: Sortie2PrepowerExecutor | None = None
        self.last_status: IqtDirectorStatus | None = None

    @property
    def complete(self) -> bool:
        return self.phase == "COMPLETE"

    @property
    def needs_reslot(self) -> bool:
        return self.phase == "RESLOT_TO_IQT2"

    def _batumi_runway(self, designator: str, telemetry: Telemetry) -> RunwayCatalogEntry:
        assert telemetry.position_m is not None
        try:
            entry, _ = select_runway(
                self.runway_catalog,
                north_m=telemetry.position_m.x,
                east_m=telemetry.position_m.z,
                airbase=BATUMI_AIRBASE,
                designator=designator,
            )
            return entry
        except ValueError:
            for e in _fallback_batumi_runways():
                if e.runway.designator == designator:
                    return e
            return _fallback_batumi_runways()[0]

    def _build_taxi(self, telemetry: Telemetry, runway: Runway) -> TaxiExecutor:
        assert telemetry.position_m is not None and telemetry.heading_deg is not None
        if self.surface_map is not None:
            route = plan_taxi_route(
                self.surface_map,
                start_north_m=telemetry.position_m.x,
                start_east_m=telemetry.position_m.z,
                start_heading_deg=telemetry.heading_deg,
                runway=runway,
            )
        else:
            hdg = runway.heading_rad
            ln = runway.threshold_x_m + 35.0 * math.cos(hdg)
            le = runway.threshold_z_m + 35.0 * math.sin(hdg)
            route = TaxiRoute(
                airbase=runway.airbase,
                runway_designator=runway.designator,
                waypoints=(TaxiWaypoint(ln, le, max_speed_kts=8.0, label="batumi_rwy31_lineup"),),
                total_distance_m=math.hypot(
                    ln - telemetry.position_m.x, le - telemetry.position_m.z
                ),
                already_on_runway=False,
            )
        return TaxiExecutor(route, runway, surface=self.surface_map, config=TaxiConfig())

    def _enter_phase(self, phase: str, telemetry: Telemetry, now: float) -> None:
        self.phase = phase
        self.substage = phase
        self._phase_entered_t = now
        self._engagement = None
        self._landing = None
        self._taxi = None
        self._takeoff = None
        self.setup_seq.clear()
        self.safe_seq.clear()

        if phase.startswith("S1_"):
            self.sortie = 1
        elif phase.startswith("S2_"):
            self.sortie = 2

        if phase in ("S1_TAXI", "S2_TAXI"):
            rwy = self._batumi_runway(BATUMI_RWY_TAKEOFF, telemetry).runway
            self._taxi = self._build_taxi(telemetry, rwy)
            self.reason = f"taxiing to {rwy.airbase} RWY {rwy.designator}"
        elif phase in ("S1_TAKEOFF", "S2_TAKEOFF"):
            rwy = self._batumi_runway(BATUMI_RWY_TAKEOFF, telemetry).runway
            self._takeoff = TakeoffExecutor(
                rwy,
                config=TakeoffConfig(
                    cruise_altitude_ft=14_000.0 if self.sortie == 1 else 15_000.0,
                    climb_airspeed_kts=340.0,
                    handoff_agl_ft=1_500.0,
                ),
            )
            self.reason = f"taking off {rwy.airbase} RWY {rwy.designator}"
        elif phase == "S1_DEPART_AND_SETUP":
            self._depart_leg = 0
            enqueue_sortie1_combat_setup(self.setup_seq)
            self.reason = (
                "climbing via WP1 -> WP3 (skipping WP2) and powering Sortie 1 combat avionics"
            )
        elif phase == "S1_OBJ1_HARM_RUK":
            self._engagement = HarmRukExecutor(self.spec, self.flight_controller)
            self.reason = "Objective 1: HARM RUK vs Clam Shell"
        elif phase == "S1_OBJ2_MK82SE":
            self._engagement = CcrpBombExecutor(
                self.spec,
                self.flight_controller,
                flag_id=FLAG_MK82SE,
                stpt=4,
                target_group="Target2",
                store_keywords=("MK-82", "MK_82", "MK82", "SNAKEYE"),
                attack_alt_ft=6_500.0,
                attack_speed_kts=365.0,
                drag_factor=0.40,
                ripple_presses=0,
                label="MK82SE",
            )
            self.reason = "Objective 2: Mk-82SE CCRP vs Trucks at WP4"
        elif phase == "S1_OBJ3_HARM_HTS":
            self._engagement = HarmHtsExecutor(self.spec, self.flight_controller)
            self.reason = "Objective 3: HARM HTS vs SA-2 Fan Song at WP5"
        elif phase == "S1_OBJ4_CBU87":
            self._engagement = CcrpBombExecutor(
                self.spec,
                self.flight_controller,
                flag_id=FLAG_CBU87,
                stpt=5,
                target_group="Target3",
                store_keywords=("CBU-87", "CBU_87", "CBU87"),
                attack_alt_ft=11_800.0,
                attack_speed_kts=365.0,
                drag_factor=0.24,
                ripple_presses=1,
                use_steerpoint_aim=True,
                label="CBU87",
            )
            self.reason = "Objective 4: CBU-87 CCRP >= 11,000 ft vs SA-2 Launchers at WP5"
        elif phase == "S1_OBJ5_A2A":
            self._engagement = A2AInterceptExecutor(self.spec, self.flight_controller)
            self.reason = "Objective 5: A2A FCR + AIM-120C vs MiG-29s"
        elif phase == "S1_OBJ6_TACAN":
            self._engagement = TacanInterceptExecutor(self.spec, self.flight_controller)
            self.reason = "Objective 6: Batumi TACAN 16X R299 >= 12 DME intercept"
        elif phase == "S1_OBJ7_LANDING_1":
            entry = self._batumi_runway(BATUMI_RWY_LAND, telemetry)
            # Sortie 1 follows TACAN 16X R299 straight down Batumi RWY 13 centerline (125.7T).
            self._landing = IqtLandingExecutor(
                entry.runway,
                self.spec,
                self.flight_controller,
                require_overhead_break=False,
            )
            self.reason = "Objective 7: Batumi RWY 13 straight-in landing to full stop (Zone 667)"
        elif phase == "RESLOT_TO_IQT2":
            self.reason = "Sortie 1 complete; ready to reslot to IQT-2 (Unit 65)"
        elif phase == "S2_CLIMB_AND_SETUP":
            enqueue_sortie2_combat_setup(self.setup_seq)
            self._s2_prepower = Sortie2PrepowerExecutor(self.spec, self.flight_controller)
            self.reason = "climbing toward WP9 and powering TGP, Laser, JDAM, and Maverick"
        elif phase == "S2_OBJ8_GBU12":
            self._engagement = Gbu12LgbExecutor(self.spec, self.flight_controller)
            self.reason = "Objective 8: TGP + Laser + GBU-12 vs moving BTR-80/82 at WP9"
        elif phase == "S2_OBJ9_GBU38":
            self._engagement = Gbu38JdamExecutor(self.spec, self.flight_controller)
            self.reason = "Objective 9: GBU-38 JDAM PRE vs NEBO EWR at WP10"
        elif phase == "S2_OBJ10_AGM65":
            self._engagement = Agm65MaverickExecutor(self.spec, self.flight_controller)
            self.reason = "Objective 10: TGP -> AGM-65G Maverick handoff vs Shilka at WP11"
        elif phase == "S2_RTB_TO_WP12":
            enqueue_safe_weapons(self.safe_seq)
            self.reason = "RTB via WP12 (12 NM NW of Batumi RWY 13) while safing weapons"
        elif phase == "S2_OBJ11_OVERHEAD_LANDING_2":
            enqueue_safe_weapons(self.safe_seq)
            self._overhead_safe_done = False
            entry = self._batumi_runway(BATUMI_RWY_LAND, telemetry)
            self._landing = IqtLandingExecutor(
                entry.runway,
                self.spec,
                self.flight_controller,
                require_overhead_break=True,
            )
            self.reason = (
                "Objective 11: Batumi RWY 13 Overhead Break (Zone 670) & Landing 2 (Zone 667)"
            )
        elif phase == "COMPLETE":
            self.reason = "93rd IQT checkride complete"

    def _initialize(
        self,
        telemetry: Telemetry,
        snapshot: IqtMissionSnapshot | None,
        now: float,
        *,
        force_sortie: int | None = None,
    ) -> None:
        if self._requested_start_phase is not None:
            self._enter_phase(self._requested_start_phase, telemetry, now)
            return

        # Auto-detect Sortie 1 vs Sortie 2 from force_sortie, ownship unit name, or sortie_mode.
        if force_sortie in (1, 2):
            self.sortie = force_sortie
        elif self.sortie_mode == "2" or (snapshot is not None and snapshot.ownship_unit == "IQT-2"):
            self.sortie = 2
        else:
            self.sortie = 1

        airborne = (telemetry.agl_m or 0.0) > 25.0 and (telemetry.ias_kts or 0.0) > 100.0
        if self.sortie == 1:
            if airborne:
                self._enter_phase("S1_DEPART_AND_SETUP", telemetry, now)
            else:
                rwy = self._batumi_runway(BATUMI_RWY_TAKEOFF, telemetry).runway
                tk = TakeoffExecutor(rwy)
                if tk.arming_failure(telemetry) is None:
                    self._enter_phase("S1_TAKEOFF", telemetry, now)
                else:
                    self._enter_phase("S1_TAXI", telemetry, now)
        else:
            if airborne:
                self._enter_phase("S2_CLIMB_AND_SETUP", telemetry, now)
            else:
                rwy = self._batumi_runway(BATUMI_RWY_TAKEOFF, telemetry).runway
                tk = TakeoffExecutor(rwy)
                if tk.arming_failure(telemetry) is None:
                    self._enter_phase("S2_TAKEOFF", telemetry, now)
                else:
                    self._enter_phase("S2_TAXI", telemetry, now)

    def notify_reslot_complete(self, telemetry: Telemetry) -> None:
        """Transition from RESLOT_TO_IQT2 into Sortie 2 after DCS spawns IQT-2."""
        self.sortie = 2
        self._requested_start_phase = None
        self.phase = "INIT"
        self._initialize(telemetry, None, telemetry.model_time, force_sortie=2)

    def update(
        self,
        telemetry: Telemetry,
        *,
        avionics: F16AvionicsState | None = None,
        snapshot: IqtMissionSnapshot | None = None,
        mission_state: MissionState | None = None,
        dt: float,
    ) -> AxisCommand:
        if telemetry.position_m is None or telemetry.heading_deg is None:
            raise ValueError("IqtDirector requires position and heading telemetry")
        now = telemetry.model_time
        if self.phase == "INIT":
            self._initialize(telemetry, snapshot, now)

        flags = dict(snapshot.flags) if snapshot is not None else {}

        # Ground & Takeoff phases
        if self.phase in ("S1_TAXI", "S2_TAXI"):
            assert self._taxi is not None
            cmd = self._taxi.update(telemetry, dt=dt)
            g = self._taxi.last_guidance
            self.substage = g.stage if g else "TAXI"
            self.reason = g.reason if g else "taxiing"
            if self._taxi.complete:
                self._enter_phase(
                    "S1_TAKEOFF" if self.sortie == 1 else "S2_TAKEOFF", telemetry, now
                )
            return self._record(cmd, flags)

        if self.phase in ("S1_TAKEOFF", "S2_TAKEOFF"):
            assert self._takeoff is not None
            cmd = self._takeoff.update(telemetry, dt=dt)
            g = self._takeoff.last_guidance
            self.substage = g.stage if g else "TAKEOFF"
            self.reason = g.reason if g else "taking off"
            if self._takeoff.complete:
                nxt = "S1_DEPART_AND_SETUP" if self.sortie == 1 else "S2_CLIMB_AND_SETUP"
                self._enter_phase(nxt, telemetry, now)
            return self._record(cmd, flags)

        # Sortie 1 departure: WP1 (STPT 1) -> WP3 south IP (5.0 NM S of WP3 on 353.5T line) -> WP3,
        # explicitly skipping WP2 (Zone 1000!) so the jet rolls out wings-level on 353.5T
        # right before WP3.
        if self.phase == "S1_DEPART_AND_SETUP":
            wp1 = self.spec.steerpoints[1]
            wp3 = self.spec.steerpoints[3]
            # 7.0 NM south-southeast of WP3 along the reciprocal of WP3->Clam Shell (173.5 deg)
            # so the turn onto 353.5T finishes wings-level (bank < 1 deg, hdg_err < 0.8 deg) by WP3!
            ip_rad = math.radians(173.5)
            wp3_ip_n = wp3.north_m + 7.0 * NM_M * math.cos(ip_rad)
            wp3_ip_e = wp3.east_m + 7.0 * NM_M * math.sin(ip_rad)
            if self._depart_leg == 0:
                tgt_n, tgt_e, tgt_lbl = wp1.north_m, wp1.east_m, "WP1"
            else:
                tgt_n, tgt_e, tgt_lbl = wp3_ip_n, wp3_ip_e, "WP3-IP"
            brg, rng_nm = bearing_and_range_nm(
                telemetry.position_m.x, telemetry.position_m.z, tgt_n, tgt_e
            )
            action = self.setup_seq.step(now)
            self.substage = f"LEG_{self._depart_leg + 1}"
            self.reason = (
                f"navigating to {tgt_lbl} ({rng_nm:.1f} NM); "
                f"avionics={self.setup_seq.last_label or 'ready'}"
            )
            cmd = safe_fly_directive(
                self.flight_controller,
                telemetry,
                self.spec,
                heading_deg=brg,
                altitude_ft=5_200.0,
                airspeed_kts=385.0,
                rationale=self.reason,
                dt=dt,
            )
            if action is not None:
                cmd = replace(cmd, cockpit_action=action)
            if self._depart_leg == 0 and rng_nm <= 2.5:
                self._depart_leg = 1
            elif self._depart_leg == 1 and rng_nm <= 2.5 and not self.setup_seq.busy:
                self._enter_phase("S1_OBJ1_HARM_RUK", telemetry, now)
            return self._record(cmd, flags)

        # Sortie 2 climb & pre-powering JDAM/Maverick/TGP en route to WP9 IP.
        if self.phase == "S2_CLIMB_AND_SETUP":
            wp9 = self.spec.steerpoints[9]
            brg, rng_nm = bearing_and_range_nm(
                telemetry.position_m.x, telemetry.position_m.z, wp9.north_m, wp9.east_m
            )
            if self.setup_seq.busy:
                action = self.setup_seq.step(now)
                prepower_done = False
                setup_lbl = self.setup_seq.last_label or "switches"
            elif self._s2_prepower is not None:
                prepower_done, action, setup_lbl = self._s2_prepower.step_prepower(avionics, now)
            else:
                action = None
                prepower_done = True
                setup_lbl = "ready"
            self.substage = (
                "SETUP" if self.setup_seq.busy else ("PREPOWER" if not prepower_done else "CLIMB")
            )
            self.reason = f"climbing toward WP9 ({rng_nm:.1f} NM); avionics={setup_lbl}"
            cmd = safe_fly_directive(
                self.flight_controller,
                telemetry,
                self.spec,
                heading_deg=brg,
                altitude_ft=15_000.0,
                airspeed_kts=360.0,
                rationale=self.reason,
                dt=dt,
            )
            if action is not None:
                cmd = replace(cmd, cockpit_action=action)
            if (
                prepower_done
                and not self.setup_seq.busy
                and (rng_nm <= 14.0 or (telemetry.altitude_ft or 0.0) >= 12_000.0)
            ):
                self._enter_phase("S2_OBJ8_GBU12", telemetry, now)
            return self._record(cmd, flags)

        # Combat / TACAN engagement phases
        next_phase_map = {
            "S1_OBJ1_HARM_RUK": "S1_OBJ2_MK82SE",
            "S1_OBJ2_MK82SE": "S1_OBJ3_HARM_HTS",
            "S1_OBJ3_HARM_HTS": "S1_OBJ4_CBU87",
            "S1_OBJ4_CBU87": "S1_OBJ5_A2A",
            "S1_OBJ5_A2A": "S1_OBJ6_TACAN",
            "S1_OBJ6_TACAN": "S1_OBJ7_LANDING_1",
            "S2_OBJ8_GBU12": "S2_OBJ9_GBU38",
            "S2_OBJ9_GBU38": "S2_OBJ10_AGM65",
            "S2_OBJ10_AGM65": "S2_RTB_TO_WP12",
        }
        if self.phase == "S2_RTB_TO_WP12":
            wp12 = self.spec.steerpoints[12]  # 12 NM NW of Batumi on RWY 13 extended centerline
            out_rad = math.radians(305.7)
            lead_n = wp12.north_m + 2.5 * NM_M * math.cos(out_rad)
            lead_e = wp12.east_m + 2.5 * NM_M * math.sin(out_rad)
            action = self.safe_seq.step(now) if self.safe_seq.busy else None
            if not self._overhead_safe_done:
                brg, rng_nm = bearing_and_range_nm(
                    telemetry.position_m.x, telemetry.position_m.z, lead_n, lead_e
                )
                self.substage = "RTB_LEAD"
                self.reason = f"RTB to Batumi RWY 13 14.5 NM NW alignment gate ({rng_nm:.1f} NM)"
                target_alt = 3_500.0 if rng_nm <= 18.0 else 8_000.0
                target_spd = 400.0 if rng_nm > 12.0 else 300.0
                if rng_nm <= 1.8:
                    self._overhead_safe_done = True
            else:
                brg, rng_nm = bearing_and_range_nm(
                    telemetry.position_m.x, telemetry.position_m.z, wp12.north_m, wp12.east_m
                )
                self.substage = "RTB_ALIGN"
                self.reason = f"aligning inbound 126T through WP12 ({rng_nm:.1f} NM)"
                target_alt = 2_000.0
                target_spd = 320.0
                if rng_nm <= 1.5 and not self.safe_seq.busy:
                    self._enter_phase("S2_OBJ11_OVERHEAD_LANDING_2", telemetry, now)
                    return self._record(
                        safe_fly_directive(
                            self.flight_controller,
                            telemetry,
                            self.spec,
                            heading_deg=125.7,
                            altitude_ft=2_000.0,
                            airspeed_kts=320.0,
                            rationale="entering Batumi RWY 13 overhead recovery",
                            dt=dt,
                        ),
                        flags,
                    )
            cmd = safe_fly_directive(
                self.flight_controller,
                telemetry,
                self.spec,
                heading_deg=brg,
                altitude_ft=target_alt,
                airspeed_kts=target_spd,
                rationale=self.reason,
                dt=dt,
            )
            if action is not None:
                cmd = replace(cmd, cockpit_action=action)
            return self._record(cmd, flags)

        if self.phase in next_phase_map and self._engagement is not None:
            res = self._engagement.update(telemetry, avionics, snapshot, dt=dt)  # type: ignore[attr-defined]
            self.substage = res.stage
            self.reason = res.reason
            if res.complete:
                self._enter_phase(next_phase_map[self.phase], telemetry, now)
            return self._record(res.command, flags)

        # Landing 1 (Sortie 1 straight-in) and Overhead Break + Landing 2 (Sortie 2)
        if self.phase in ("S1_OBJ7_LANDING_1", "S2_OBJ11_OVERHEAD_LANDING_2"):
            assert self._landing is not None
            action = self.safe_seq.step(now) if self.safe_seq.busy else None
            cmd = self._landing.update(telemetry, snapshot, dt=dt)
            if action is not None:
                cmd = replace(cmd, cockpit_action=action)
            stage_now = self._landing.stage
            self.substage = stage_now
            self.reason = self._landing.reason

            gs_kts = telemetry.ground_speed_kts or 0.0
            agl_m = telemetry.agl_m if telemetry.agl_m is not None else 999.0
            in_landing_zone = self.spec.landing_zone.contains(
                telemetry.position_m.x, telemetry.position_m.z
            )
            if self.phase == "S1_OBJ7_LANDING_1":
                s1_done = (snapshot is not None and snapshot.flag_passed(FLAG_LANDING_1)) or (
                    stage_now == "STOPPED" and in_landing_zone and gs_kts <= 10.0 and agl_m <= 25.0
                )
                if s1_done:
                    self._go_around_since_s = None
                    self._go_around_count = 0
                    nxt = "COMPLETE" if self.sortie_mode == "1" else "RESLOT_TO_IQT2"
                    self._enter_phase(nxt, telemetry, now)
            else:
                s2_done = (snapshot is not None and snapshot.flag_passed(FLAG_TIMER_STOP)) or (
                    stage_now == "STOPPED" and in_landing_zone and gs_kts <= 5.0 and agl_m <= 25.0
                )
                if s2_done:
                    self._go_around_since_s = None
                    self._go_around_count = 0
                    self._enter_phase("COMPLETE", telemetry, now)

            if stage_now == "GO_AROUND":
                if self._go_around_since_s is None:
                    self._go_around_since_s = now
                bank_deg = (
                    0.0 if telemetry.bank_rad is None else abs(math.degrees(telemetry.bank_rad))
                )
                if (
                    now - self._go_around_since_s >= 8.0
                    and agl_m >= 1_100.0 * FEET_TO_METERS
                    and (telemetry.ias_kts or 0.0) >= 190.0
                    and bank_deg <= 15.0
                    and self._go_around_count < 3
                ):
                    self._go_around_count += 1
                    self._go_around_since_s = None
                    if self.phase == "S2_OBJ11_OVERHEAD_LANDING_2":
                        self._overhead_safe_done = False
                        self._enter_phase("S2_RTB_TO_WP12", telemetry, now)
                    else:
                        self._enter_phase(self.phase, telemetry, now)
            else:
                self._go_around_since_s = None
            return self._record(cmd, flags)

        # RESLOT_TO_IQT2 or COMPLETE -> stationary brake hold.
        self.substage = self.phase
        return self._record(
            AxisCommand(
                pitch=0.0, roll=0.0, rudder=0.0, throttle=0.0, gear_down=True, wheel_brake=True
            ),
            flags,
        )

    def _record(self, cmd: AxisCommand, flags: dict[int, int]) -> AxisCommand:
        self.last_status = IqtDirectorStatus(
            sortie=self.sortie,
            phase=self.phase,
            substage=self.substage,
            reason=self.reason,
            flags=flags,
            needs_reslot=self.needs_reslot,
            complete=self.complete,
        )
        return cmd
