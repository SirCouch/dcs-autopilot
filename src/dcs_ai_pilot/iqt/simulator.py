"""Offline closed-loop flight, avionics, and 93rd-iqt-1.5.miz trigger simulator."""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from ..f16lt import angle_diff
from ..mission import FEET_TO_METERS
from ..models import (
    AxisCommand,
    CockpitAction,
    EngineState,
    StoreItem,
    Telemetry,
    Vec3,
    clamp,
)
from .cockpit import (
    CMD_HOTAS_DOGFIGHT,
    CMD_HOTAS_TMS_RIGHT,
    CMD_HOTAS_TMS_UP,
    CMD_HOTAS_TRIGGER_1,
    CMD_HOTAS_WPN_REL,
    CMD_MMC_MASTER_ARM,
    CMD_SMS_LASER_ARM,
    CMD_SMS_LEFT_HDPT,
    CMD_SMS_RIGHT_HDPT,
    DEV_HOTAS,
    DEV_MMC,
    DEV_SMS,
    F16AvionicsState,
)
from .director import IqtDirector
from .feed import IqtMissionSnapshot, IqtTargetUnit
from .mission_data import (
    FLAG_A2A,
    FLAG_AGM65,
    FLAG_CBU87,
    FLAG_GBU12,
    FLAG_GBU38,
    FLAG_HARM_HTS,
    FLAG_HARM_RUK,
    FLAG_LANDING_1,
    FLAG_LANDING_2,
    FLAG_MK82SE,
    FLAG_TACAN_INTERCEPT,
    FLAG_TIMER_START,
    FLAG_TIMER_STOP,
    IqtMissionSpec,
    bearing_and_range_nm,
    default_iqt_spec,
)


@dataclass
class IqtSimResult:
    flags: dict[int, int]
    exploded: bool
    phase: str
    elapsed_s: float
    phases_visited: list[str] = field(default_factory=list)
    events: list[str] = field(default_factory=list)

    @property
    def all_passed(self) -> bool:
        required = (
            FLAG_HARM_RUK,
            FLAG_MK82SE,
            FLAG_HARM_HTS,
            FLAG_CBU87,
            FLAG_A2A,
            FLAG_TACAN_INTERCEPT,
            FLAG_LANDING_1,
            FLAG_GBU12,
            FLAG_GBU38,
            FLAG_AGM65,
            FLAG_LANDING_2,
            FLAG_TIMER_STOP,
        )
        return not self.exploded and all(self.flags.get(fid, 0) == 1 for fid in required)


class IqtOfflineSimulator:
    """Closed-loop F-16C + 93rd-iqt-1.5.miz simulator verifying all 11 auto-scoring flags."""

    def __init__(self, spec: IqtMissionSpec | None = None) -> None:
        self.spec = spec or default_iqt_spec()
        self.flags: dict[int, int] = {
            fid: 0 for fid in (*range(10, 21), FLAG_TIMER_START, FLAG_TIMER_STOP)
        }
        self.exploded = False
        self.events: list[str] = []

        # Simulated aircraft state (airborne departure from Batumi RWY 31 or ground).
        self.ownship_unit = "IQT-1"
        self.north_m = -352_000.0
        self.east_m = 612_000.0
        self.alt_m = 1_500.0
        self.hdg_deg = 306.0
        self.pitch_deg = 2.0
        self.gamma_deg = 0.0
        self.bank_deg = 0.0
        self.roll_rate_rps = 0.0
        self.pitch_rate_rps = 0.0
        self.aoa_deg = 2.0
        self.ias_mps = 175.0
        self.vs_mps = 0.0
        self.gear_down = False
        self.fuel_internal = 0.90
        self.t = 0.0
        self.seq = 0

        # Cockpit state
        self.master_arm = 0.0
        self.laser_arm = 0.0
        self.left_hdpt = 0.0
        self.right_hdpt = 0.0
        self.dogfight_mode = 0.0
        self.fcr_locked = False
        self.tgp_point_track = False
        self.mav_handoff = False
        self.laser_firing = False
        self.wpn_rel_down = False

        # Weapon inventory
        self.stores: dict[str, int] = {}
        self._load_sortie_1()

        # Dynamic targets & weapons in flight
        self.migs_active = False
        self.mig_n = -306_530.1
        self.mig_e = 557_659.4
        self.mig_alt = 6_096.0
        self.btr_angle = 0.0
        self.pending_impacts: list[tuple[float, int, str]] = []

    def _load_sortie_1(self) -> None:
        self.ownship_unit = "IQT-1"
        self.north_m = -352_000.0
        self.east_m = 612_000.0
        self.alt_m = 1_500.0
        self.hdg_deg = 306.0
        self.pitch_deg = 2.0
        self.gamma_deg = 0.0
        self.bank_deg = 0.0
        self.ias_mps = 180.0
        self.vs_mps = 0.0
        self.gear_down = False
        self.fuel_internal = 0.90
        self.stores = {"AIM-120C": 2, "AIM-9X": 2, "AGM-88C": 2, "MK-82SE": 3, "CBU-87": 2}
        self.flags[FLAG_TIMER_START] = 1

    def _load_sortie_2(self) -> None:
        self.ownship_unit = "IQT-2"
        self.north_m = -350_000.0
        self.east_m = 620_000.0
        self.alt_m = 1_800.0
        self.hdg_deg = 25.0
        self.pitch_deg = 2.0
        self.gamma_deg = 0.0
        self.bank_deg = 0.0
        self.ias_mps = 180.0
        self.vs_mps = 0.0
        self.gear_down = False
        self.fuel_internal = 0.85
        self.master_arm = 0.0
        self.laser_arm = 0.0
        self.left_hdpt = 0.0
        self.right_hdpt = 0.0
        self.dogfight_mode = 0.0
        self.fcr_locked = False
        self.tgp_point_track = False
        self.mav_handoff = False
        self.laser_firing = False
        self.wpn_rel_down = False
        self.stores = {"AIM-120C": 2, "AIM-9X": 2, "GBU-12": 2, "GBU-38": 1, "AGM-65G": 1}

    def _telemetry(self) -> Telemetry:
        self.seq += 1
        hdg_r = math.radians(self.hdg_deg)
        vn = self.ias_mps * math.cos(hdg_r)
        ve = self.ias_mps * math.sin(hdg_r)
        agl_m = max(0.0, self.alt_m - 10.0)
        gear_val = 1.0 if self.gear_down else 0.0
        store_items = tuple(
            StoreItem(station=i + 1, name=k, count=float(v))
            for i, (k, v) in enumerate(self.stores.items())
            if v > 0
        )
        return Telemetry(
            sequence=self.seq,
            model_time=self.t,
            aircraft="F-16C_50",
            position_m=Vec3(self.north_m, self.alt_m, self.east_m),
            velocity_mps=Vec3(vn, self.vs_mps, ve),
            angular_velocity_rps=Vec3(self.roll_rate_rps, 0.0, self.pitch_rate_rps),
            heading_rad=hdg_r,
            pitch_rad=math.radians(self.pitch_deg),
            bank_rad=math.radians(self.bank_deg),
            ias_mps=self.ias_mps,
            tas_mps=self.ias_mps,
            vertical_speed_mps=self.vs_mps,
            aoa_rad=math.radians(self.aoa_deg),
            mach=self.ias_mps / 340.0,
            agl_m=agl_m,
            gear_nose=gear_val,
            gear_right=gear_val,
            gear_left=gear_val,
            fuel_internal=self.fuel_internal,
            wind_mps=Vec3(0.0, 0.0, 0.0),
            stores=store_items,
            engine=EngineState(rpm_pct=88.0, ftit_c=650.0, oil_pct=65.0),
        )

    def _avionics(self) -> F16AvionicsState:
        lmfd = "FCR_STT_Altitude=20\n" if self.fcr_locked else ""
        rmfd = ""
        if self.tgp_point_track:
            rmfd += "TGP_TrackStatus=POINT\n"
        if self.laser_firing:
            rmfd += "TGP_LaserStatus_label=L\n"
        if self.mav_handoff:
            rmfd += "SMS_AG_Mav7_Handoff=C\nMAV_WeaponStatus=RDY\n"
        return F16AvionicsState(
            master_arm=self.master_arm,
            laser_arm=self.laser_arm,
            left_hdpt=self.left_hdpt,
            right_hdpt=self.right_hdpt,
            fcr_pwr=1.0,
            rwr_pwr=1.0,
            cmds_mode=0.2,
            hmcs_int=0.8,
            st_sta=1.0,
            lmfd_raw=lmfd,
            rmfd_raw=rmfd,
        )

    def _snapshot(self) -> IqtMissionSnapshot:
        targets: list[IqtTargetUnit] = [
            IqtTargetUnit(
                "Objective-1",
                "Objective-1",
                "S-300PS 40B6MD sr",
                -299317.1,
                5.0,
                627936.3,
                life=0.0 if self.flags[FLAG_HARM_RUK] else 100.0,
            ),
            IqtTargetUnit(
                "Target2",
                "Target2-1-2",
                "Ural-375 ZU-23",
                -302484.2,
                5.0,
                628135.3,
                life=0.0 if self.flags[FLAG_MK82SE] else 100.0,
            ),
            IqtTargetUnit(
                "Target3",
                "Target3",
                "SNR_75V",
                -281599.7,
                13.0,
                647228.2,
                life=0.0 if self.flags[FLAG_HARM_HTS] else 100.0,
            ),
            IqtTargetUnit(
                "Target9",
                "Target9",
                "55G6 EWR",
                -299649.1,
                31.0,
                651117.4,
                life=0.0 if self.flags[FLAG_GBU38] else 100.0,
            ),
            IqtTargetUnit(
                "LGB-Target1",
                "LGB-Target1-1",
                "BTR-82A",
                -317750.0 + 180.0 * math.cos(self.btr_angle),
                18.0,
                635750.0 + 180.0 * math.sin(self.btr_angle),
                life=0.0 if self.flags[FLAG_GBU12] else 100.0,
            ),
            IqtTargetUnit(
                "Target10",
                "Target10",
                "ZSU-23-4 Shilka",
                -295675.2,
                60.0,
                666071.8,
                life=0.0 if self.flags[FLAG_AGM65] else 100.0,
            ),
        ]
        if self.migs_active and not self.flags[FLAG_A2A]:
            targets.append(
                IqtTargetUnit(
                    "Migs",
                    "Aerial-2-1",
                    "MiG-29A",
                    self.mig_n,
                    self.mig_alt,
                    self.mig_e,
                    vx_mps=65.0,
                    vz_mps=240.0,
                    life=100.0,
                )
            )
        return IqtMissionSnapshot(
            model_time=self.t,
            ownship_unit=self.ownship_unit,
            flags=dict(self.flags),
            targets=tuple(targets),
        )

    def _apply_cockpit_action(self, action: CockpitAction | None, director_phase: str) -> None:
        if action is None:
            return
        d, c, v = action.device, action.command, action.value
        if d == DEV_MMC and c == CMD_MMC_MASTER_ARM:
            self.master_arm = v
        elif d == DEV_SMS and c == CMD_SMS_LASER_ARM:
            self.laser_arm = v
        elif d == DEV_SMS and c == CMD_SMS_LEFT_HDPT:
            self.left_hdpt = v
        elif d == DEV_SMS and c == CMD_SMS_RIGHT_HDPT:
            self.right_hdpt = v
        elif d == DEV_HOTAS and c == CMD_HOTAS_DOGFIGHT:
            self.dogfight_mode = v
        elif d == DEV_HOTAS and c in (CMD_HOTAS_TMS_UP, CMD_HOTAS_TMS_RIGHT) and v >= 0.5:
            if director_phase == "S1_OBJ5_A2A" and self.migs_active:
                self.fcr_locked = True
            elif (
                c == CMD_HOTAS_TMS_UP
                and director_phase == "S2_OBJ8_GBU12"
                and self.right_hdpt >= 0.5
            ):
                self.tgp_point_track = True
            elif (
                c == CMD_HOTAS_TMS_UP
                and director_phase == "S2_OBJ10_AGM65"
                and self.right_hdpt >= 0.5
            ):
                self.tgp_point_track = True
                self.mav_handoff = True
        elif d == DEV_HOTAS and c == CMD_HOTAS_TRIGGER_1:
            self.laser_firing = v >= 0.5 and self.laser_arm >= 0.5
        elif d == DEV_HOTAS and c == CMD_HOTAS_WPN_REL:
            was_down = self.wpn_rel_down
            self.wpn_rel_down = v >= 0.5
            if self.wpn_rel_down and not was_down and self.master_arm >= 0.5:
                self._handle_weapon_release(director_phase)

    def _handle_weapon_release(self, phase: str) -> None:
        if phase == "S1_OBJ1_HARM_RUK" and self.stores.get("AGM-88C", 0) > 0:
            brg, rng = bearing_and_range_nm(self.north_m, self.east_m, -299317.1, 627936.3)
            if rng <= 22.0 and abs(angle_diff(brg, self.hdg_deg)) <= 15.0:
                self.stores["AGM-88C"] -= 1
                self.pending_impacts.append(
                    (self.t + 6.0, FLAG_HARM_RUK, "HARM RUK hit Clam Shell")
                )
        elif phase == "S1_OBJ2_MK82SE" and self.stores.get("MK-82SE", 0) > 0:
            brg, rng = bearing_and_range_nm(self.north_m, self.east_m, -302484.2, 628135.3)
            if rng <= 4.0 and abs(angle_diff(brg, self.hdg_deg)) <= 10.0:
                self.stores["MK-82SE"] = max(0, self.stores["MK-82SE"] - 3)
                self.pending_impacts.append(
                    (self.t + 8.0, FLAG_MK82SE, "Mk-82SE hit Trucks (SA-2 awakened)")
                )
        elif (
            phase == "S1_OBJ3_HARM_HTS"
            and self.stores.get("AGM-88C", 0) > 0
            and self.left_hdpt >= 0.5
            and self.flags[FLAG_MK82SE]
        ):
            brg, rng = bearing_and_range_nm(self.north_m, self.east_m, -281599.7, 647228.2)
            if rng <= 28.0 and abs(angle_diff(brg, self.hdg_deg)) <= 15.0:
                self.stores["AGM-88C"] -= 1
                self.pending_impacts.append(
                    (self.t + 7.0, FLAG_HARM_HTS, "HARM HTS hit SA-2 Fan Song")
                )
        elif (
            phase == "S1_OBJ4_CBU87"
            and self.stores.get("CBU-87", 0) > 0
            and self.flags[FLAG_HARM_HTS]
        ):
            brg, rng = bearing_and_range_nm(self.north_m, self.east_m, -281634.5, 647361.4)
            alt_ft = self.alt_m / FEET_TO_METERS
            if alt_ft >= 11_000.0 and rng <= 5.0 and abs(angle_diff(brg, self.hdg_deg)) <= 10.0:
                self.stores["CBU-87"] = max(0, self.stores["CBU-87"] - 2)
                self.pending_impacts.append(
                    (self.t + 8.0, FLAG_CBU87, "CBU-87 hit SA-2 Launchers (MiGs spawned)")
                )
        elif (
            phase == "S1_OBJ5_A2A"
            and self.stores.get("AIM-120C", 0) > 0
            and self.dogfight_mode <= -0.5
            and self.fcr_locked
        ):
            brg, rng = bearing_and_range_nm(self.north_m, self.east_m, self.mig_n, self.mig_e)
            if rng <= 22.0 and abs(angle_diff(brg, self.hdg_deg)) <= 15.0:
                self.stores["AIM-120C"] -= 1
                self.pending_impacts.append((self.t + 6.0, FLAG_A2A, "AIM-120C splashed MiG-29A"))
        elif (
            phase == "S2_OBJ8_GBU12"
            and self.stores.get("GBU-12", 0) > 0
            and self.right_hdpt >= 0.5
            and self.laser_arm >= 0.5
        ):
            brg, rng = bearing_and_range_nm(self.north_m, self.east_m, -317750.0, 635750.0)
            if rng <= 6.0 and abs(angle_diff(brg, self.hdg_deg)) <= 12.0:
                self.stores["GBU-12"] -= 1
                self.pending_impacts.append(
                    (self.t + 12.0, FLAG_GBU12, "GBU-12 LGB hit moving BTR-80/82")
                )
        elif phase == "S2_OBJ9_GBU38" and self.stores.get("GBU-38", 0) > 0:
            brg, rng = bearing_and_range_nm(self.north_m, self.east_m, -299649.1, 651117.4)
            if rng <= 8.0 and abs(angle_diff(brg, self.hdg_deg)) <= 15.0:
                self.stores["GBU-38"] -= 1
                self.pending_impacts.append((self.t + 10.0, FLAG_GBU38, "GBU-38 JDAM hit NEBO EWR"))
        elif (
            phase == "S2_OBJ10_AGM65"
            and self.stores.get("AGM-65G", 0) > 0
            and self.right_hdpt >= 0.5
            and self.mav_handoff
        ):
            brg, rng = bearing_and_range_nm(self.north_m, self.east_m, -295675.2, 666071.8)
            if rng <= 8.0 and abs(angle_diff(brg, self.hdg_deg)) <= 15.0:
                self.stores["AGM-65G"] -= 1
                self.pending_impacts.append(
                    (self.t + 6.0, FLAG_AGM65, "AGM-65G Maverick hit Shilka")
                )

    def _step_physics(self, cmd: AxisCommand, dt: float) -> None:
        if cmd.gear_down is not None:
            self.gear_down = cmd.gear_down
        on_ground = self.alt_m <= 10.5 and self.vs_mps <= 0.5
        if on_ground:
            self.alt_m = 10.0
            self.vs_mps = 0.0
            self.gamma_deg = 0.0
            self.bank_deg = 0.0
            self.roll_rate_rps = 0.0
            self.pitch_rate_rps = 0.0
            self.pitch_deg = max(0.0, self.pitch_deg - 4.0 * dt)
            self.aoa_deg = self.pitch_deg
            decel = 9.0 if cmd.wheel_brake else 2.5
            accel = (cmd.throttle * 12.0) - decel
            self.ias_mps = max(0.0, self.ias_mps + accel * dt)
            self.hdg_deg = (self.hdg_deg + cmd.rudder * 25.0 * dt) % 360.0
        else:
            # Coupled F-16C FLCS + lift/drag aerodynamics (148 KCAS @ 11 deg AoA = 1 G).
            self.roll_rate_rps = cmd.roll * math.radians(110.0)
            self.bank_deg = clamp(
                self.bank_deg + math.degrees(self.roll_rate_rps) * dt, -75.0, 75.0
            )

            self.pitch_rate_rps = cmd.pitch * math.radians(32.0)
            self.pitch_deg = clamp(
                self.pitch_deg + math.degrees(self.pitch_rate_rps) * dt, -20.0, 25.0
            )
            self.aoa_deg = clamp(self.pitch_deg - self.gamma_deg, -4.0, 18.0)

            lift_g = ((self.ias_mps / 76.0) ** 2) * (self.aoa_deg / 11.0)
            cos_bank = math.cos(math.radians(self.bank_deg))
            cos_gamma = math.cos(math.radians(self.gamma_deg))
            gamma_rate_rps = clamp(
                (lift_g * cos_bank - cos_gamma) * 9.80665 / max(55.0, self.ias_mps),
                -0.35,
                0.35,
            )
            self.gamma_deg = clamp(self.gamma_deg + math.degrees(gamma_rate_rps) * dt, -18.0, 22.0)

            turn_rate_dps = math.degrees(
                9.80665
                * math.tan(math.radians(self.bank_deg))
                / max(55.0, self.ias_mps * max(0.3, cos_gamma))
            )
            self.hdg_deg = (self.hdg_deg + turn_rate_dps * dt) % 360.0

            cd_para = 0.00018 * (self.ias_mps**2)
            cd_induced = 0.018 * (max(0.0, self.aoa_deg) ** 2)
            cd_gear = 2.0 if self.gear_down else 0.0
            thrust = cmd.throttle * 11.5
            accel = (
                thrust
                - cd_para
                - cd_induced
                - cd_gear
                - 9.80665 * math.sin(math.radians(self.gamma_deg))
            )
            self.ias_mps = clamp(self.ias_mps + accel * dt, 55.0, 340.0)
            self.vs_mps = self.ias_mps * math.sin(math.radians(self.gamma_deg))
            self.alt_m = max(10.0, self.alt_m + self.vs_mps * dt)

        hdg_r = math.radians(self.hdg_deg)
        horiz = (
            self.ias_mps * math.cos(math.radians(self.gamma_deg)) if not on_ground else self.ias_mps
        )
        self.north_m += horiz * math.cos(hdg_r) * dt
        self.east_m += horiz * math.sin(hdg_r) * dt
        self.fuel_internal = max(0.30, self.fuel_internal - 0.00055 * (0.25 + cmd.throttle) * dt)

        # Move dynamic red targets
        self.btr_angle += 0.03 * dt
        if self.migs_active and not self.flags[FLAG_A2A]:
            self.mig_n += 65.0 * dt
            self.mig_e += 240.0 * dt

    def _evaluate_triggers(self) -> None:
        # Explode Jet trigger (Unit 1 in Zone 1000, r=3000 m)
        if self.ownship_unit == "IQT-1" and self.spec.explode_zone.contains(
            self.north_m, self.east_m
        ):
            self.exploded = True
            self.events.append(f"t={self.t:.1f}s EXPLODE JET triggered in Zone 1000!")

        # Weapon impact timers
        remaining = []
        for imp_t, fid, msg in self.pending_impacts:
            if self.t >= imp_t:
                if fid == FLAG_GBU12 and not self.laser_firing:
                    # Wait for laser guidance before crediting GBU-12!
                    remaining.append((imp_t + 1.0, fid, msg))
                    continue
                self.flags[fid] = 1
                self.events.append(f"t={self.t:.1f}s Flag {fid}: {msg}")
                if fid == FLAG_CBU87:
                    self.migs_active = True
            else:
                remaining.append((imp_t, fid, msg))
        self.pending_impacts = remaining

        # Flag 15: TACAN Zone 502
        if (
            self.ownship_unit == "IQT-1"
            and not self.flags[FLAG_TACAN_INTERCEPT]
            and self.spec.tacan_zone.contains(self.north_m, self.east_m)
        ):
            self.flags[FLAG_TACAN_INTERCEPT] = 1
            self.events.append(f"t={self.t:.1f}s Flag 15: TACAN Intercept passed")

        # Flag 16: Landing 1 (Flag 15 + Zone 667 + speed < 10.28 m/s + alt < 100 m)
        if (
            self.ownship_unit == "IQT-1"
            and self.flags[FLAG_TACAN_INTERCEPT]
            and not self.flags[FLAG_LANDING_1]
            and self.spec.landing_zone.contains(self.north_m, self.east_m)
            and self.ias_mps < 10.28
            and self.alt_m < 100.0
        ):
            self.flags[FLAG_LANDING_1] = 1
            self.events.append(f"t={self.t:.1f}s Flag 16: Landing 1 passed (Sortie 1 complete)")

        # Flag 20: Overhead Break (Flag 19 + Unit 65 in Zone 670 + speed > 141.32 m/s + alt > 400 m)
        if (
            self.ownship_unit == "IQT-2"
            and self.flags[FLAG_AGM65]
            and not self.flags[FLAG_LANDING_2]
            and self.spec.overhead_zone.contains(self.north_m, self.east_m)
            and self.ias_mps > 141.32
            and self.alt_m > 400.0
        ):
            self.flags[FLAG_LANDING_2] = 1
            self.events.append(f"t={self.t:.1f}s Flag 20: Overhead break started")

        # Flag 1001: Timer End / Landing 2
        if (
            self.ownship_unit == "IQT-2"
            and self.flags[FLAG_LANDING_1]
            and self.flags[FLAG_LANDING_2]
            and not self.flags[FLAG_TIMER_STOP]
            and self.spec.landing_zone.contains(self.north_m, self.east_m)
            and self.ias_mps < 5.14
            and (self.alt_m - 10.0) < 25.0
        ):
            self.flags[FLAG_TIMER_STOP] = 1
            self.events.append(f"t={self.t:.1f}s Flag 1001: Sortie-2 Completed!")

    def run(
        self, director: IqtDirector, *, dt: float = 0.2, max_time_s: float = 2400.0
    ) -> IqtSimResult:
        """Run full closed-loop Sortie 1 -> Reslot -> Sortie 2 simulation."""
        visited: list[str] = []
        while self.t < max_time_s:
            step_dt = 0.05 if "LANDING" in director.phase else dt
            self.t += step_dt
            tel = self._telemetry()
            av = self._avionics()
            snap = self._snapshot()

            if director.needs_reslot:
                self._load_sortie_2()
                self.events.append(f"t={self.t:.1f}s Reslotted to IQT-2")
                director.notify_reslot_complete(self._telemetry())
                continue

            cmd = director.update(tel, avionics=av, snapshot=snap, dt=step_dt)
            if not visited or visited[-1] != director.phase:
                visited.append(director.phase)

            self._apply_cockpit_action(cmd.cockpit_action, director.phase)
            self._step_physics(cmd, step_dt)
            self._evaluate_triggers()

            if self.exploded or director.complete:
                break

        return IqtSimResult(
            flags=dict(self.flags),
            exploded=self.exploded,
            phase=director.phase,
            elapsed_s=self.t,
            phases_visited=visited,
            events=list(self.events),
        )
