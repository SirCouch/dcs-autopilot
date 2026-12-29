"""Deterministic F-16C combat & weapon-delivery sub-controllers for 93rd-iqt-1.5.miz.

Every sub-controller commands bounded flight directives through the deterministic
FlightController while operating real F-16C cockpit switches, ICP/DED, MFD OSBs,
and HOTAS controls via AvionicsSequencer.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

from ..control import ControllerConfig, FlightController
from ..f16lt import angle_diff
from ..mission import FEET_TO_METERS, NM_M
from ..models import MPS_TO_KNOTS, AxisCommand, CockpitAction, FlightDirective, Telemetry, clamp
from ..safety import SafetyGate
from .cockpit import (
    CMD_CMDS_CH_EXP,
    CMD_CMDS_FL_EXP,
    CMD_CMDS_JMR_SRC,
    CMD_CMDS_MODE,
    CMD_CMDS_PRGM,
    CMD_CMDS_RWR_SRC,
    CMD_FCR_PWR,
    CMD_HMCS_INT,
    CMD_HOTAS_ANT_ELEV_DOWN,
    CMD_HOTAS_ANT_ELEV_UP,
    CMD_HOTAS_CMS_LEFT,
    CMD_HOTAS_DMS_DOWN,
    CMD_HOTAS_DOGFIGHT,
    CMD_HOTAS_TMS_DOWN,
    CMD_HOTAS_TMS_RIGHT,
    CMD_HOTAS_TMS_UP,
    CMD_HOTAS_TRIGGER_1,
    CMD_HOTAS_UNCAGE,
    CMD_HOTAS_WPN_REL,
    CMD_ICP_AA,
    CMD_ICP_AG,
    CMD_MMC_MASTER_ARM,
    CMD_RWR_PWR,
    CMD_SMS_LASER_ARM,
    CMD_SMS_LEFT_HDPT,
    CMD_SMS_RIGHT_HDPT,
    CMD_SMS_ST_STA,
    DEV_CMDS,
    DEV_FCR,
    DEV_HMCS,
    DEV_HOTAS,
    DEV_MFD_LEFT,
    DEV_MFD_RIGHT,
    DEV_MMC,
    DEV_RWR,
    DEV_SMS,
    DEV_UFC,
    AvionicsSequencer,
    F16AvionicsState,
)
from .feed import IqtMissionSnapshot, IqtTargetUnit
from .mission_data import (
    BATUMI_R299_INBOUND_TRUE_DEG,
    BATUMI_R299_OUTBOUND_TRUE_DEG,
    BATUMI_TACAN_CHANNEL,
    FLAG_A2A,
    FLAG_AGM65,
    FLAG_GBU12,
    FLAG_GBU38,
    FLAG_HARM_HTS,
    FLAG_HARM_RUK,
    FLAG_TACAN_INTERCEPT,
    IqtMissionSpec,
    avoid_explode_zone,
    bearing_and_range_nm,
)

GRAVITY_MPS2 = 9.80665


@dataclass(frozen=True, slots=True)
class BallisticSolution:
    """Level-flight CCRP ballistic estimate used to window WPN REL hold."""

    horizontal_range_m: float
    release_range_m: float
    time_of_fall_s: float
    time_to_release_s: float


def ccrp_ballistics(
    *,
    own_north_m: float,
    own_east_m: float,
    own_alt_m: float,
    ground_speed_mps: float,
    target_north_m: float,
    target_east_m: float,
    target_alt_m: float,
    drag_factor: float = 0.08,
) -> BallisticSolution:
    """Compute level-flight CCRP release range and time-to-release.

    ``drag_factor`` captures forward trail reduction:
    ~0.08 for low-drag LGB (GBU-12), ~0.25 for CBU-87, ~0.42 for Mk-82SE Snakeye.
    """
    h_m = max(50.0, own_alt_m - target_alt_m)
    gs = max(80.0, ground_speed_mps)
    # Approximate ballistic TOF with drag-extended vertical fall and horizontal trail.
    tof_vac = math.sqrt(2.0 * h_m / GRAVITY_MPS2)
    tof_s = tof_vac * (1.0 + 0.35 * drag_factor)
    release_range_m = gs * tof_vac * max(0.35, 1.0 - drag_factor)
    horiz_m = math.hypot(target_north_m - own_north_m, target_east_m - own_east_m)
    ttr_s = (horiz_m - release_range_m) / gs
    return BallisticSolution(
        horizontal_range_m=horiz_m,
        release_range_m=release_range_m,
        time_of_fall_s=tof_s,
        time_to_release_s=ttr_s,
    )


def store_count_matching(telemetry: Telemetry, *keywords: str) -> int | None:
    """Sum loaded store counts whose DCS store name contains any keyword."""
    if telemetry.stores is None:
        return None
    needles = tuple(k.upper() for k in keywords)
    total = 0
    for item in telemetry.stores:
        name_u = item.name.upper()
        if any(n in name_u for n in needles):
            total += int(round(item.count))
    return total


def make_combat_flight_controller(safety: SafetyGate | None = None) -> FlightController:
    """Well-damped high-speed F-16C flight controller for 350-420 KCAS weapon runs."""
    return FlightController(
        ControllerConfig(
            max_bank_deg=52.0,
            max_roll_command=0.50,
            heading_bank_gain=1.45,
            roll_gain=0.85,
            roll_slew_per_s=0.60,
            max_climb_mps=42.0,
            max_descent_mps=26.0,
            vertical_speed_gain=0.050,
            pitch_gain=0.85,
            pitch_rate_damping=3.4,
            pitch_slew_per_s=0.70,
            throttle_trim=0.68,
            throttle_speed_gain=0.020,
            throttle_speed_integral_gain=0.0020,
            bank_pitch_feedforward=0.07,
        ),
        safety=safety or SafetyGate(max_bank_guard_deg=72.0),
    )


def safe_fly_directive(
    controller: FlightController,
    telemetry: Telemetry,
    spec: IqtMissionSpec,
    *,
    heading_deg: float,
    altitude_ft: float,
    airspeed_kts: float,
    rationale: str,
    dt: float,
    allow_afterburner: bool = False,
    max_bank_deg: float | None = None,
) -> AxisCommand:
    """Fly a bounded directive while strictly avoiding Zone 1000 (Explode Jet).

    Caps throttle at dry MIL power (0.80) by default so the F-16C preserves full
    Sortie 1/2 endurance; only A2A BVR enables afterburner.
    """
    assert telemetry.position_m is not None
    safe_hdg, deflected = avoid_explode_zone(
        telemetry.position_m.x,
        telemetry.position_m.z,
        heading_deg,
        spec.explode_zone,
    )
    alt_clamped = clamp(altitude_ft, 1_500.0, 35_000.0)
    spd_clamped = clamp(airspeed_kts, 200.0, 520.0)
    directive = FlightDirective(
        heading_deg=safe_hdg,
        altitude_ft=alt_clamped,
        airspeed_kts=spd_clamped,
        rationale=f"{rationale}{' [AVOID-WP2]' if deflected else ''}",
        source="iqt-combat",
    )
    cmd = controller.update(telemetry, directive, dt=dt, max_bank_deg=max_bank_deg)
    if not allow_afterburner and cmd.throttle > 0.80:
        cmd = replace(cmd, throttle=0.80)
    return cmd


def enqueue_sortie1_combat_setup(seq: AvionicsSequencer) -> None:
    """Power HMD, Left Hardpoint (HTS), FCR, RWR, CMDS, and Master Arm for Sortie 1."""
    seq.enqueue_switch("HMCS ON", DEV_HMCS, CMD_HMCS_INT, 0.8)
    seq.enqueue_switch("ST STA ON", DEV_SMS, CMD_SMS_ST_STA, 1.0)
    seq.enqueue_switch("LEFT HDPT ON (HTS)", DEV_SMS, CMD_SMS_LEFT_HDPT, 1.0)
    seq.enqueue_switch("FCR PWR ON", DEV_FCR, CMD_FCR_PWR, 1.0)
    seq.enqueue_switch("RWR PWR ON", DEV_RWR, CMD_RWR_PWR, 1.0)
    seq.enqueue_switch("CMDS RWR SRC ON", DEV_CMDS, CMD_CMDS_RWR_SRC, 1.0)
    seq.enqueue_switch("CMDS JMR SRC ON", DEV_CMDS, CMD_CMDS_JMR_SRC, 1.0)
    seq.enqueue_switch("CMDS CHAFF ON", DEV_CMDS, CMD_CMDS_CH_EXP, 1.0)
    seq.enqueue_switch("CMDS FLARE ON", DEV_CMDS, CMD_CMDS_FL_EXP, 1.0)
    seq.enqueue_switch("CMDS PRGM 1", DEV_CMDS, CMD_CMDS_PRGM, 0.1)
    seq.enqueue_switch("CMDS MODE MAN", DEV_CMDS, CMD_CMDS_MODE, 0.2)
    seq.enqueue_switch("MASTER ARM ON", DEV_MMC, CMD_MMC_MASTER_ARM, 1.0)


def enqueue_sortie2_combat_setup(seq: AvionicsSequencer) -> None:
    """Power HMD, Right Hardpoint (TGP), Laser Arm, FCR, RWR, CMDS, and Master Arm for Sortie 2.

    Smart-weapon power-on (GBU-38 JDAM GPS align & AGM-65G Maverick IR cooldown) is performed
    closed-loop on Right MFD SMS by Sortie2PrepowerExecutor right after these switches complete.
    """
    seq.enqueue_switch("HMCS ON", DEV_HMCS, CMD_HMCS_INT, 0.8)
    seq.enqueue_switch("ST STA ON", DEV_SMS, CMD_SMS_ST_STA, 1.0)
    seq.enqueue_switch("RIGHT HDPT ON (TGP)", DEV_SMS, CMD_SMS_RIGHT_HDPT, 1.0)
    seq.enqueue_switch("LASER ARM ON", DEV_SMS, CMD_SMS_LASER_ARM, 1.0)
    seq.enqueue_switch("FCR PWR ON", DEV_FCR, CMD_FCR_PWR, 1.0)
    seq.enqueue_switch("RWR PWR ON", DEV_RWR, CMD_RWR_PWR, 1.0)
    seq.enqueue_switch("CMDS RWR SRC ON", DEV_CMDS, CMD_CMDS_RWR_SRC, 1.0)
    seq.enqueue_switch("CMDS JMR SRC ON", DEV_CMDS, CMD_CMDS_JMR_SRC, 1.0)
    seq.enqueue_switch("CMDS CHAFF ON", DEV_CMDS, CMD_CMDS_CH_EXP, 1.0)
    seq.enqueue_switch("CMDS FLARE ON", DEV_CMDS, CMD_CMDS_FL_EXP, 1.0)
    seq.enqueue_switch("CMDS PRGM 1", DEV_CMDS, CMD_CMDS_PRGM, 0.1)
    seq.enqueue_switch("CMDS MODE MAN", DEV_CMDS, CMD_CMDS_MODE, 0.2)
    seq.enqueue_switch("MASTER ARM ON", DEV_MMC, CMD_MMC_MASTER_ARM, 1.0)


def enqueue_safe_weapons(seq: AvionicsSequencer) -> None:
    """Safe Master Arm, Laser Arm, and exit Dogfight/MRM override."""
    seq.enqueue_switch("EXIT MRM/DGFT", DEV_HOTAS, CMD_HOTAS_DOGFIGHT, 0.0)
    seq.enqueue_switch("WPN REL UP", DEV_HOTAS, CMD_HOTAS_WPN_REL, 0.0)
    seq.enqueue_switch("LASER TRIGGER UP", DEV_HOTAS, CMD_HOTAS_TRIGGER_1, 0.0)
    seq.enqueue_switch("LASER ARM OFF", DEV_SMS, CMD_SMS_LASER_ARM, 0.0)
    seq.enqueue_switch("MASTER ARM OFF", DEV_MMC, CMD_MMC_MASTER_ARM, 0.0)


@dataclass(slots=True)
class EngagementResult:
    command: AxisCommand
    stage: str
    reason: str
    complete: bool
    failed: bool = False


class _BaseEngagement:
    """Shared state and weapon-release helper for IQT combat phases."""

    def __init__(self, spec: IqtMissionSpec, controller: FlightController) -> None:
        self.spec = spec
        self.controller = controller
        self.seq = AvionicsSequencer()
        self.stage = "SETUP"
        self.reason = "initializing"
        self._entered_t: float | None = None
        self._stage_t: float | None = None
        self._wpn_rel_held = False
        self._trigger_held = False
        self._initial_stores: int | None = None
        self._sms_steps: int = 0
        self._sms_pwr_clicked: bool = False
        self._last_sms_step_t: float = -1e9
        self._mfd_steps: int = 0
        self._last_mfd_step_t: float = -1e9
        self._ag_click_sent: bool = False
        self._last_cm_t: float = -1e9
        self._cm_mode: str = ""  # "chaff" or "flare"

    def _defensive_countermeasure(
        self, snapshot: IqtMissionSnapshot | None, now: float
    ) -> tuple[bool, CockpitAction | None]:
        """Conservative threat-reactive CMDS: dispense ONLY when a missile is guiding on us.

        - IR-guided missile closing: Flares ONLY (CH_EXP=0, FL_EXP=1) via MAN 6 (CMS Left, 1 flare).
        - RF-guided missile closing: Chaff ONLY (CH_EXP=1, FL_EXP=0) via MAN 6 (CMS Left, 1 chaff).
        - No missile guiding: dispense nothing.
        Returns ``(ir_threat_active, cockpit_action)``.
        """
        if snapshot is None:
            return False, self.seq.step(now) if self.seq.busy else None
        ir_active = snapshot.ir_missile_guiding
        rf_active = snapshot.rf_missile_guiding
        if not ir_active and not rf_active:
            return False, self.seq.step(now) if self.seq.busy else None

        if not self.seq.busy:
            if ir_active and now - self._last_cm_t >= 1.2:
                self._last_cm_t = now
                if self._cm_mode != "flare":
                    self._cm_mode = "flare"
                    self.seq.enqueue_switch(
                        "CMDS CHAFF OFF (IR)", DEV_CMDS, CMD_CMDS_CH_EXP, 0.0, settle_s=0.10
                    )
                    self.seq.enqueue_switch(
                        "CMDS FLARE ON (IR)", DEV_CMDS, CMD_CMDS_FL_EXP, 1.0, settle_s=0.10
                    )
                self.seq.enqueue_click(
                    "CMS LEFT (1 Flare)",
                    DEV_HOTAS,
                    CMD_HOTAS_CMS_LEFT,
                    press_value=-1.0,
                    release_value=0.0,
                )
            elif rf_active and now - self._last_cm_t >= 2.0:
                self._last_cm_t = now
                if self._cm_mode != "chaff":
                    self._cm_mode = "chaff"
                    self.seq.enqueue_switch(
                        "CMDS FLARE OFF (RF)", DEV_CMDS, CMD_CMDS_FL_EXP, 0.0, settle_s=0.10
                    )
                    self.seq.enqueue_switch(
                        "CMDS CHAFF ON (RF)", DEV_CMDS, CMD_CMDS_CH_EXP, 1.0, settle_s=0.10
                    )
                self.seq.enqueue_click(
                    "CMS LEFT (1 Chaff)",
                    DEV_HOTAS,
                    CMD_HOTAS_CMS_LEFT,
                    press_value=-1.0,
                    release_value=0.0,
                )
        return ir_active, self.seq.step(now)

    def _set_stage(self, stage: str, reason: str, now: float) -> None:
        if stage != self.stage:
            self.stage = stage
            self._stage_t = now
        self.reason = reason

    def _ensure_ag_mode(
        self, avionics: F16AvionicsState | None, now: float
    ) -> tuple[bool, CockpitAction | None]:
        """Ensure A-G master mode without toggling out if already in A-G."""
        if self.seq.busy:
            return False, self.seq.step(now)
        if avionics is None or not (avionics.lmfd_raw or avionics.rmfd_raw):
            if not self._ag_click_sent:
                self._ag_click_sent = True
                self.seq.enqueue_click("ICP A-G", DEV_UFC, CMD_ICP_AG)
                return False, self.seq.step(now)
            return True, None
        if avionics.is_ag_mode:
            return True, None
        if not self._ag_click_sent or now - self._last_mfd_step_t >= 0.8:
            self._ag_click_sent = True
            self._last_mfd_step_t = now
            self.seq.enqueue_click("ICP A-G", DEV_UFC, CMD_ICP_AG)
            return False, self.seq.step(now)
        return False, None

    def _ensure_mfd_page(
        self,
        avionics: F16AvionicsState | None,
        now: float,
        *,
        mfd_device: int,
        page_name: str,
        menu_osb: int,
        page_markers: tuple[str, ...],
        exclude_markers: tuple[str, ...] = (),
    ) -> tuple[bool, CockpitAction | None]:
        """Closed-loop MFD page selector using live DCS indicator text."""
        if self.seq.busy:
            return False, self.seq.step(now)
        if avionics is None or not avionics.mfd_raw(mfd_device):
            if self._mfd_steps == 0:
                self._mfd_steps = 1
                self.seq.enqueue_mfd_page(mfd_device, menu_osb, page_name, tab_osb=14)
                return False, self.seq.step(now)
            return True, None

        raw_up = avionics.mfd_raw(mfd_device).upper()
        if (
            not avionics.mfd_is_menu(mfd_device)
            and any(m.upper() in raw_up for m in page_markers)
            and not any(ex.upper() in raw_up for ex in exclude_markers)
        ):
            return True, None

        if self._mfd_steps >= 6:
            return True, None
        if now - self._last_mfd_step_t < 0.95:
            return False, None

        self._last_mfd_step_t = now
        self._mfd_steps += 1
        if avionics.mfd_is_menu(mfd_device):
            self.seq.enqueue_mfd_osb(f"MFD MENU -> {page_name}", mfd_device, menu_osb, settle_s=0.3)
            return False, self.seq.step(now)

        # If currently on SMS INV (inventory subpage), press OSB 4 (INV) to return to SMS A-G.
        if page_name.upper() == "SMS" and "SMS_INV_" in raw_up:
            self.seq.enqueue_mfd_osb("SMS exit INV", mfd_device, 4, settle_s=0.3)
            return False, self.seq.step(now)

        existing_tab = avionics.mfd_tab_for_page(mfd_device, page_name)
        active_tab = avionics.mfd_active_tab_osb(mfd_device)
        if existing_tab is not None and existing_tab != active_tab:
            self.seq.enqueue_mfd_osb(
                f"MFD tab {page_name} (OSB {existing_tab})", mfd_device, existing_tab, settle_s=0.3
            )
            return False, self.seq.step(now)

        # Press currently highlighted bottom tab once to open MFD MENU.
        self.seq.enqueue_mfd_osb(
            f"MFD open MENU (OSB {active_tab})", mfd_device, active_tab, settle_s=0.3
        )
        return False, self.seq.step(now)

    def _ensure_sms_weapon(
        self,
        avionics: F16AvionicsState | None,
        now: float,
        *,
        mfd_tokens: tuple[str, ...],
        exclude_tokens: tuple[str, ...] = (),
        power_on: bool = False,
        mfd_device: int = DEV_MFD_RIGHT,
    ) -> tuple[bool, CockpitAction | None]:
        """Closed-loop SMS A-G weapon selection & optional PWR ON using live Right MFD text.

        DCS F-16C automatically opens SMS A-G on Right MFD when entering A-G mode.
        Never matches SMS_INV_Pylon lines from the Inventory subpage, and never
        toggles PWR OFF when Weapon_Status_Top=RDY is already active.
        """
        if self.seq.busy:
            return False, self.seq.step(now)
        if avionics is None or not avionics.mfd_raw(mfd_device):
            return True, None

        # First guarantee SMS A-G (not SMS INV and never TGP, which also contains Text=A-G!) is
        # open.
        sms_ok, act = self._ensure_mfd_page(
            avionics,
            now,
            mfd_device=mfd_device,
            page_name="SMS",
            menu_osb=6,
            page_markers=(
                "SMS_AG_",
                "SMS_WPN_",
                "TEXT=INV",
                "PB_MENU_LABEL_BLACK_PB_14=SMS",
                "PB_MENU_LABEL_BLACK_PB_13=SMS",
                "PB_MENU_LABEL_BLACK_PB_12=SMS",
            ),
            exclude_markers=("SMS_INV_", "TGP_ZOOMLEVEL", "TGP_RADARALTITUDE", "TGP_"),
        )
        if not sms_ok:
            return False, act

        if now - self._last_sms_step_t < 0.95:
            return False, None

        mfd_text = avionics.mfd_raw(mfd_device).upper()
        matched = any(tok.upper() in mfd_text for tok in mfd_tokens) and not any(
            ex.upper() in mfd_text for ex in exclude_tokens
        )
        if not matched and self._sms_steps < 5:
            self._last_sms_step_t = now
            self._sms_steps += 1
            self.seq.enqueue_mfd_osb(
                f"SMS cycle weapon ({mfd_tokens[0]})", mfd_device, 6, settle_s=0.35
            )
            return False, self.seq.step(now)

        # Power on smart weapon (HARM / JDAM / Maverick) via OSB 7 ONLY if NOT already powered/RDY!
        lmfd_up = (avionics.lmfd_raw if avionics else "").upper()
        already_ready = (
            "WEAPON_STATUS_TOP=RDY" in mfd_text
            or "WEAPON_STATUS_BOTTOM=RDY" in mfd_text
            or "PWR ON" in mfd_text
            or "ALN" in mfd_text
            or (
                "SMS_AG_HARM" in mfd_text and "WPN_AG_HARM" in lmfd_up and "WPN_OFF_" not in lmfd_up
            )
        )
        if (
            power_on
            and not already_ready
            and not self._sms_pwr_clicked
            and ("PWR" in mfd_text or "OFF" in mfd_text)
        ):
            self._last_sms_step_t = now
            self._sms_pwr_clicked = True
            self.seq.enqueue_mfd_osb("SMS PWR ON (OSB 7)", mfd_device, 7, settle_s=0.55)
            return False, self.seq.step(now)

        return True, None

    def _attach_action(self, axis: AxisCommand, action: CockpitAction | None) -> AxisCommand:
        return axis if action is None else replace(axis, cockpit_action=action)

    def _resolve_target(
        self,
        snapshot: IqtMissionSnapshot | None,
        group_name: str,
        *,
        preferred_type: str | None = None,
    ) -> tuple[float, float, float]:
        if snapshot is not None:
            unit = snapshot.primary_target(group_name, preferred_type=preferred_type)
            if unit is not None:
                return unit.north_m, unit.east_m, unit.alt_m
        anchor = self.spec.targets[group_name]
        return anchor.north_m, anchor.east_m, anchor.alt_m


class HarmRukExecutor(_BaseEngagement):
    """Objective 1 (Flag 10): AGM-88C HARM in POS/RUK mode against Clam Shell at WP4."""

    def update(
        self,
        telemetry: Telemetry,
        avionics: F16AvionicsState | None,
        snapshot: IqtMissionSnapshot | None,
        *,
        dt: float,
    ) -> EngagementResult:
        assert telemetry.position_m is not None and telemetry.heading_deg is not None
        now = telemetry.model_time
        if self._entered_t is None:
            self._entered_t = now
            self._stage_t = now

        if snapshot is not None and snapshot.flag_passed(FLAG_HARM_RUK):
            action = (
                CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 0.0) if self._wpn_rel_held else None
            )
            self._wpn_rel_held = False
            cmd = safe_fly_directive(
                self.controller,
                telemetry,
                self.spec,
                heading_deg=telemetry.heading_deg,
                altitude_ft=12_000.0,
                airspeed_kts=380.0,
                rationale="HARM RUK passed",
                dt=dt,
            )
            return EngagementResult(
                self._attach_action(cmd, action), "DONE", "Flag 10 HARM RUK passed", True
            )

        tn, te, _ = self._resolve_target(snapshot, "Objective-1")
        brg, rng_nm = bearing_and_range_nm(telemetry.position_m.x, telemetry.position_m.z, tn, te)
        action: CockpitAction | None = None

        if self.stage == "SETUP":
            self._initial_stores = store_count_matching(telemetry, "AGM-88", "AGM_88", "HARM")
            self._sms_steps = 0
            self._sms_pwr_clicked = False
            self._mfd_steps = 0
            self._ag_click_sent = False
            self.seq.clear()
            self.seq.enqueue_icp_steerpoint(4)  # STPT 4 == WP4 (1.7 NM S of Clam Shell)
            self.seq.enqueue_switch("MASTER ARM ON", DEV_MMC, CMD_MMC_MASTER_ARM, 1.0)
            self._set_stage("SELECT_SMS", "entering A-G & powering AGM-88C on Right MFD SMS", now)

        elif self.stage == "SELECT_SMS":
            if self.seq.busy:
                action = self.seq.step(now)
            else:
                ag_ok, action = self._ensure_ag_mode(avionics, now)
                if ag_ok:
                    done, action = self._ensure_sms_weapon(
                        avionics,
                        now,
                        mfd_tokens=("SMS_AG_HARM", "AG88", "HARM"),
                        power_on=True,
                        mfd_device=DEV_MFD_RIGHT,
                    )
                    if done:
                        self._mfd_steps = 0
                        self._set_stage("OPEN_WPN", "opening WPN page on Left MFD", now)

        elif self.stage == "OPEN_WPN":
            wpn_ok, action = self._ensure_mfd_page(
                avionics,
                now,
                mfd_device=DEV_MFD_LEFT,
                page_name="WPN",
                menu_osb=18,
                page_markers=(
                    "WPN_OFF_",
                    "HARM",
                    "PB_MENU_LABEL_BLACK_PB_14=WPN",
                    "PB_MENU_LABEL_BLACK_PB_13=WPN",
                    "PB_MENU_LABEL_BLACK_PB_12=WPN",
                ),
            )
            if wpn_ok:
                self._mfd_steps = 0
                self._set_stage("CONFIG", "configuring AGM-88C POS/RUK CS on STPT 4", now)

        elif self.stage == "CONFIG":
            # Closed-loop WPN HARM configuration using live LMFD text:
            # OSB 1 cycles/opens mode -> POS, OSB 2 cycles TBL1..3, OSB 3 directly cycles
            # EOM -> PB -> RUK (NOT a submenu!), OSB 18 selects CS in TBL1.
            if self.seq.busy:
                action = self.seq.step(now)
            elif avionics is None or not avionics.lmfd_raw:
                if self._mfd_steps == 0:
                    self._mfd_steps = 1
                    self.seq.enqueue_mfd_osb("HARM mode menu", DEV_MFD_LEFT, 1)
                    self.seq.enqueue_mfd_osb("HARM POS", DEV_MFD_LEFT, 20)
                    self.seq.enqueue_mfd_osb("HARM profile RUK", DEV_MFD_LEFT, 3)
                    self.seq.enqueue_mfd_osb("HARM select CS (TBL1 OSB 18)", DEV_MFD_LEFT, 18)
                    action = self.seq.step(now)
                else:
                    self._set_stage("INGRESS", f"aligning for HARM RUK shot ({rng_nm:.1f} NM)", now)
            else:
                lmfd_up = avionics.lmfd_raw.upper()
                has_pos = "TEXT=POS" in lmfd_up
                has_tbl1 = "TEXT=TBL1" in lmfd_up
                has_ruk = "TEXT=RUK" in lmfd_up
                has_cs = (
                    "BLACK TEXT=CS" in lmfd_up
                    or "PRELAUNCHSYMB_3=CS" in lmfd_up
                    or "PRELAUNCHSYMB_7=CS" in lmfd_up
                )
                if has_pos and has_tbl1 and has_ruk and has_cs or self._mfd_steps >= 10:
                    if rng_nm < 13.0:
                        self._set_stage(
                            "EXTEND", f"extending to WP3-IP standoff ({rng_nm:.1f} NM)", now
                        )
                    else:
                        self._set_stage(
                            "INGRESS", f"aligning for HARM RUK shot ({rng_nm:.1f} NM)", now
                        )
                elif now - self._last_mfd_step_t >= 0.85:
                    self._last_mfd_step_t = now
                    self._mfd_steps += 1
                    if not has_pos:
                        self.seq.enqueue_mfd_osb("HARM mode menu", DEV_MFD_LEFT, 1)
                        self.seq.enqueue_mfd_osb("HARM POS", DEV_MFD_LEFT, 20)
                    elif not has_tbl1:
                        self.seq.enqueue_mfd_osb("HARM cycle TBL", DEV_MFD_LEFT, 2)
                    elif not has_ruk:
                        self.seq.enqueue_mfd_osb("HARM cycle profile -> RUK", DEV_MFD_LEFT, 3)
                    elif not has_cs:
                        self.seq.enqueue_mfd_osb("HARM select CS (OSB 18)", DEV_MFD_LEFT, 18)
                    action = self.seq.step(now)

        elif self.stage == "EXTEND":
            # Fly to WP3-IP (7.0 NM south of WP3 along 173.5 deg) at 385 KCAS so the turn onto
            # 353.5 deg completes collinear with WP3 -> WP4 -> Clam Shell well before launch.
            wp3 = self.spec.steerpoints[3]
            ip_rad = math.radians(173.5)
            ip_n = wp3.north_m + 7.0 * NM_M * math.cos(ip_rad)
            ip_e = wp3.east_m + 7.0 * NM_M * math.sin(ip_rad)
            ip_brg, ip_rng = bearing_and_range_nm(
                telemetry.position_m.x, telemetry.position_m.z, ip_n, ip_e
            )
            self.reason = (
                f"extending to WP3-IP for HARM RUK ({rng_nm:.1f} NM from CS, {ip_rng:.1f} NM to IP)"
            )
            if ip_rng <= 1.8:
                self._set_stage("INGRESS", f"rolling in from WP3-IP ({rng_nm:.1f} NM)", now)
            cmd = safe_fly_directive(
                self.controller,
                telemetry,
                self.spec,
                heading_deg=ip_brg,
                altitude_ft=5_200.0,
                airspeed_kts=385.0,
                rationale=f"HARM RUK EXTEND ({rng_nm:.1f} NM)",
                dt=dt,
            )
            return EngagementResult(
                self._attach_action(cmd, action), self.stage, self.reason, False
            )

        elif self.stage == "INGRESS":
            hdg_err = abs(angle_diff(brg, telemetry.heading_deg))
            bank_deg = (
                abs(math.degrees(telemetry.bank_rad)) if telemetry.bank_rad is not None else 0.0
            )
            ready = avionics.harm_ready if (avionics is not None and avionics.lmfd_raw) else True
            stpt_ok = (
                avionics.active_steerpoint == 4
                if (avionics is not None and avionics.ded_raw)
                else True
            )
            self.reason = (
                f"aligning HARM RUK ({rng_nm:.1f} NM, hdg_err={hdg_err:.1f}, "
                f"bank={bank_deg:.1f}, rdy={ready}, stpt_ok={stpt_ok})"
            )
            if not stpt_ok and not self.seq.busy:
                self.seq.enqueue_icp_steerpoint(4)
            if self.seq.busy:
                action = self.seq.step(now)
            # Launch dead wings-level right at WP3 (13.5-15.0 NM from Clam Shell = 11.8-13.3 NM from
            # WP4)
            # at 5,200 ft (shallow -4 deg RUK glide keeps seeker looking level over WP4 straight at
            # Clam Shell 3.2 km beyond WP4!) and 400 KCAS with tight 0.8 deg / 1.2 deg wings-level
            # gate!
            elif (
                13.5 <= rng_nm <= 15.0 and hdg_err <= 0.8 and bank_deg <= 1.2 and ready and stpt_ok
            ):
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 1.0)
                self._wpn_rel_held = True
                self._set_stage("FIRE", f"Magnum HARM RUK at {rng_nm:.1f} NM (STPT 4)", now)
            elif rng_nm < 13.2:
                self._set_stage("EXTEND", f"too close ({rng_nm:.1f} NM); extending to WP3-IP", now)

        elif self.stage == "FIRE":
            elapsed = now - (self._stage_t or now)
            cur_harms = store_count_matching(telemetry, "AGM-88", "AGM_88", "HARM")
            released = (
                self._initial_stores is not None
                and cur_harms is not None
                and cur_harms < self._initial_stores
            )
            if released or elapsed >= 1.4:
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 0.0)
                self._wpn_rel_held = False
                self._set_stage("TRACKING", "HARM RUK in flight; monitoring Flag 10", now)

        # Fly gentle 30 deg offset if close while HARM flies ~45-55s to Clam Shell
        # (exits immediately on Flag 10).
        elif self.stage == "TRACKING" and now - (self._stage_t or now) >= 65.0:
            self._set_stage("DONE", "HARM RUK flight window elapsed", now)

        if self.stage == "TRACKING" and rng_nm < 11.0:
            desired_hdg = (brg + 35.0) % 360.0
        elif self.stage == "INGRESS":
            signed_err = angle_diff(brg, telemetry.heading_deg)
            prop = 1.6 * clamp(signed_err, -4.0, 4.0) if abs(signed_err) <= 8.0 else 0.0
            desired_hdg = (brg + prop) % 360.0
        else:
            desired_hdg = brg
        cmd = safe_fly_directive(
            self.controller,
            telemetry,
            self.spec,
            heading_deg=desired_hdg,
            altitude_ft=5_200.0,
            airspeed_kts=400.0,
            rationale=f"HARM RUK {self.stage} ({rng_nm:.1f} NM)",
            dt=dt,
        )
        return EngagementResult(
            self._attach_action(cmd, action),
            self.stage,
            self.reason,
            self.stage == "DONE",
        )


class CcrpBombExecutor(_BaseEngagement):
    """CCRP delivery controller for Mk-82SE (Obj 2, Flag 11) and CBU-87 (Obj 4, Flag 13)."""

    def __init__(
        self,
        spec: IqtMissionSpec,
        controller: FlightController,
        *,
        flag_id: int,
        stpt: int,
        target_group: str,
        store_keywords: tuple[str, ...],
        attack_alt_ft: float,
        attack_speed_kts: float,
        drag_factor: float,
        ripple_presses: int = 1,
        use_steerpoint_aim: bool = False,
        label: str = "CCRP",
    ) -> None:
        super().__init__(spec, controller)
        self.flag_id = flag_id
        self.stpt = stpt
        self.target_group = target_group
        self.store_keywords = store_keywords
        self.attack_alt_ft = attack_alt_ft
        self.attack_speed_kts = attack_speed_kts
        self.drag_factor = drag_factor
        self.ripple_presses = ripple_presses
        self.use_steerpoint_aim = use_steerpoint_aim
        self.label = label
        self._attempts = 0
        self._ip_north: float = 0.0
        self._ip_east: float = 0.0
        self._min_target_dist_m: float = 1e9
        self._hdg_trim_deg: float = 0.0

    def update(
        self,
        telemetry: Telemetry,
        avionics: F16AvionicsState | None,
        snapshot: IqtMissionSnapshot | None,
        *,
        dt: float,
    ) -> EngagementResult:
        assert telemetry.position_m is not None and telemetry.heading_deg is not None
        now = telemetry.model_time
        if self._entered_t is None:
            self._entered_t = now
            self._stage_t = now

        if snapshot is not None and snapshot.flag_passed(self.flag_id):
            action = (
                CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 0.0) if self._wpn_rel_held else None
            )
            self._wpn_rel_held = False
            cmd = safe_fly_directive(
                self.controller,
                telemetry,
                self.spec,
                heading_deg=telemetry.heading_deg,
                altitude_ft=self.attack_alt_ft,
                airspeed_kts=self.attack_speed_kts,
                rationale=f"{self.label} passed",
                dt=dt,
            )
            return EngagementResult(
                self._attach_action(cmd, action),
                "DONE",
                f"Flag {self.flag_id} {self.label} passed",
                True,
            )

        if self.use_steerpoint_aim and self.stpt in self.spec.steerpoints:
            sp = self.spec.steerpoints[self.stpt]
            tn, te, talt = sp.north_m, sp.east_m, sp.alt_m
        else:
            tn, te, talt = self._resolve_target(snapshot, self.target_group)
        brg, rng_nm = bearing_and_range_nm(telemetry.position_m.x, telemetry.position_m.z, tn, te)
        # Use inertial ground track when available so CCRP aligns velocity vector directly on SPI.
        if (
            telemetry.velocity_mps is not None
            and math.hypot(telemetry.velocity_mps.x, telemetry.velocity_mps.z) > 30.0
        ):
            track_deg = (
                math.degrees(math.atan2(telemetry.velocity_mps.z, telemetry.velocity_mps.x)) % 360.0
            )
        else:
            track_deg = telemetry.heading_deg
        track_err = angle_diff(brg, track_deg)
        gs_mps = (telemetry.ground_speed_kts or self.attack_speed_kts) / MPS_TO_KNOTS
        sol = ccrp_ballistics(
            own_north_m=telemetry.position_m.x,
            own_east_m=telemetry.position_m.z,
            own_alt_m=telemetry.position_m.y,
            ground_speed_mps=gs_mps,
            target_north_m=tn,
            target_east_m=te,
            target_alt_m=talt,
            drag_factor=self.drag_factor,
        )
        action: CockpitAction | None = None
        desired_hdg = brg

        if self.stage == "SETUP":
            self._initial_stores = store_count_matching(telemetry, *self.store_keywords)
            self._sms_steps = 0
            self._sms_pwr_clicked = False
            self._mfd_steps = 0
            self._ag_click_sent = False
            self._hdg_trim_deg = 0.0
            self.seq.clear()
            self.seq.enqueue_icp_steerpoint(self.stpt)
            self.seq.enqueue_switch("MASTER ARM ON", DEV_MMC, CMD_MMC_MASTER_ARM, 1.0)
            self._set_stage("SELECT_SMS", f"selecting {self.label} on Right MFD SMS", now)

        elif self.stage == "SELECT_SMS":
            if self.seq.busy:
                action = self.seq.step(now)
            else:
                ag_ok, action = self._ensure_ag_mode(avionics, now)
                if ag_ok:
                    if "82" in self.label:
                        mfd_tokens = ("HI DRAG", "3M82", "2M82", "1M82", "B82", "MK82", "82SE")
                        exclude_tokens = ("AG88", "CB87", "C87")
                    else:
                        mfd_tokens = ("CB87", "CBU87", "C87", "2C87", "4C87", "BURST_ALTITUDE")
                        exclude_tokens = ("HI DRAG", "M82", "AG88")
                    done, action = self._ensure_sms_weapon(
                        avionics,
                        now,
                        mfd_tokens=mfd_tokens,
                        exclude_tokens=exclude_tokens,
                        power_on=False,
                        mfd_device=DEV_MFD_RIGHT,
                    )
                    if done:
                        rmfd_up = (avionics.rmfd_raw if avionics else "").upper()
                        # Never press OSB 10 (RP) because it opens the MFD numeric keypad!
                        if "CCRP" not in rmfd_up:
                            self.seq.enqueue_mfd_osb(f"{self.label} mode menu", DEV_MFD_RIGHT, 2)
                            self.seq.enqueue_mfd_osb(f"{self.label} CCRP", DEV_MFD_RIGHT, 19)
                        if self.ripple_presses >= 1 and "SGL" in rmfd_up:
                            self.seq.enqueue_mfd_osb(f"{self.label} PAIR (OSB 8)", DEV_MFD_RIGHT, 8)
                        self._set_stage(
                            "CONFIG", f"configuring {self.label} CCRP on STPT {self.stpt}", now
                        )

        elif self.stage == "CONFIG":
            action = self.seq.step(now)
            if not self.seq.busy:
                alt_err_ft = abs((telemetry.altitude_ft or self.attack_alt_ft) - self.attack_alt_ft)
                if (
                    rng_nm < 6.0
                    or (rng_nm < 9.0 and alt_err_ft > 1_500.0)
                    or (rng_nm < 8.0 and abs(track_err) > 20.0)
                ):
                    # Extend out to a 9.5 NM IP so the jet rolls in wings-level on altitude & ASL.
                    opp_rad = math.radians((brg + 180.0) % 360.0)
                    self._ip_north = tn + 9.5 * NM_M * math.cos(opp_rad)
                    self._ip_east = te + 9.5 * NM_M * math.sin(opp_rad)
                    self._set_stage("REPOSITION", f"extending to 9.5 NM IP for {self.label}", now)
                else:
                    self._hdg_trim_deg = 0.0
                    self._set_stage("RUN_IN", f"aligning CCRP ASL ({rng_nm:.1f} NM)", now)

        elif self.stage == "REPOSITION":
            ip_brg, ip_rng = bearing_and_range_nm(
                telemetry.position_m.x, telemetry.position_m.z, self._ip_north, self._ip_east
            )
            desired_hdg = ip_brg
            if ip_rng <= 1.2 or rng_nm >= 9.0:
                self._hdg_trim_deg = 0.0
                self._set_stage("RUN_IN", f"rolling in on {self.label} ASL", now)

        elif self.stage == "RUN_IN":
            # Critically-damped (zeta~0.86) wings-level PI track trim zeroes steady-state
            # azimuth bias from asymmetric wing stores without turn-in windup or overshoot.
            bank_deg = (
                abs(math.degrees(telemetry.bank_rad)) if telemetry.bank_rad is not None else 0.0
            )
            if abs(track_err) <= 3.0 and bank_deg <= 5.0 and rng_nm <= 14.0:
                self._hdg_trim_deg = clamp(
                    self._hdg_trim_deg + clamp(track_err, -2.5, 2.5) * 0.10 * dt,
                    -3.5,
                    3.5,
                )
            prop_boost = 1.5 * clamp(track_err, -4.0, 4.0) if abs(track_err) <= 8.0 else 0.0
            desired_hdg = (brg + prop_boost + self._hdg_trim_deg) % 360.0
            hdg_err = abs(track_err)
            stpt_ok = (
                avionics.active_steerpoint == self.stpt
                if (avionics is not None and avionics.ded_raw)
                else True
            )
            if not stpt_ok and not self.seq.busy:
                self.seq.enqueue_icp_steerpoint(self.stpt)
            if self.seq.busy:
                action = self.seq.step(now)
            self.reason = (
                f"aligning {self.label} ASL ({rng_nm:.1f} NM, TTR={sol.time_to_release_s:.1f}s, "
                f"trk_err={track_err:+.2f}, trim={self._hdg_trim_deg:+.2f}, stpt_ok={stpt_ok})"
            )
            # Hold WPN REL early (TTR <= 14s or <= 3.5 NM) and hold ALL THE WAY TO TARGET CPA
            # so the F-16C's own exact DCS CCRP computer releases high-drag Mk-82SE and CBU-87 on
            # target!
            if (
                not self.seq.busy
                and stpt_ok
                and (sol.time_to_release_s <= 14.0 or rng_nm <= 3.5)
                and (hdg_err <= 1.5 or (sol.time_to_release_s <= 5.0 and hdg_err <= 5.0))
            ):
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 1.0)
                self._wpn_rel_held = True
                self._min_target_dist_m = rng_nm * NM_M
                self._set_stage(
                    "PICKLE_HOLD",
                    f"holding WPN REL ({rng_nm:.1f} NM, TTR {sol.time_to_release_s:.1f}s)",
                    now,
                )
            elif rng_nm < 0.8 and hdg_err > 15.0:
                # Overshot without aligned release -> reposition for re-attack.
                opp_rad = math.radians((brg + 180.0) % 360.0)
                self._ip_north = tn + 9.5 * NM_M * math.cos(opp_rad)
                self._ip_east = te + 9.5 * NM_M * math.sin(opp_rad)
                self._set_stage("REPOSITION", f"overshot {self.label}; repositioning to IP", now)

        elif self.stage == "PICKLE_HOLD":
            bank_deg = (
                abs(math.degrees(telemetry.bank_rad)) if telemetry.bank_rad is not None else 0.0
            )
            if abs(track_err) <= 3.0 and bank_deg <= 5.0:
                self._hdg_trim_deg = clamp(
                    self._hdg_trim_deg + clamp(track_err, -2.5, 2.5) * 0.10 * dt,
                    -3.5,
                    3.5,
                )
            prop_boost = 1.5 * clamp(track_err, -4.0, 4.0) if abs(track_err) <= 8.0 else 0.0
            desired_hdg = (brg + prop_boost + self._hdg_trim_deg) % 360.0
            dist_m = rng_nm * NM_M
            if dist_m < self._min_target_dist_m:
                self._min_target_dist_m = dist_m
            past_cpa = (
                self._min_target_dist_m < 1_800.0 and dist_m > self._min_target_dist_m + 180.0
            )
            cur_count = store_count_matching(telemetry, *self.store_keywords)
            dropped = (
                self._initial_stores is not None
                and cur_count is not None
                and cur_count < self._initial_stores
            )
            self.reason = (
                f"holding WPN REL ({rng_nm:.2f} NM, trk_err={track_err:+.2f}, "
                f"trim={self._hdg_trim_deg:+.2f}, stores={cur_count})"
            )
            if dropped or past_cpa or (now - (self._stage_t or now)) >= 38.0:
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 0.0)
                self._wpn_rel_held = False
                self._attempts += 1
                self._initial_stores = cur_count
                self._set_stage(
                    "IMPACT_WAIT",
                    f"{self.label} {'away' if dropped else 'CPA'}; waiting for impact",
                    now,
                )

        elif self.stage == "IMPACT_WAIT":
            # Pull gently 35 deg right of target while bombs fall.
            desired_hdg = (brg + 35.0) % 360.0
            wait_s = max(32.0, sol.time_of_fall_s + 16.0)
            if now - (self._stage_t or now) >= wait_s:
                cur_count = store_count_matching(telemetry, *self.store_keywords)
                if self._attempts < 2 and (cur_count is None or cur_count > 0):
                    opp_rad = math.radians((brg + 180.0) % 360.0)
                    self._ip_north = tn + 7.5 * NM_M * math.cos(opp_rad)
                    self._ip_east = te + 7.5 * NM_M * math.sin(opp_rad)
                    self._set_stage(
                        "REPOSITION", f"{self.label} flag not set; setting up re-attack", now
                    )
                else:
                    self._set_stage("DONE", f"{self.label} delivery window complete", now)

        cmd = safe_fly_directive(
            self.controller,
            telemetry,
            self.spec,
            heading_deg=desired_hdg,
            altitude_ft=self.attack_alt_ft,
            airspeed_kts=self.attack_speed_kts,
            rationale=f"{self.label} {self.stage} (TTR {sol.time_to_release_s:.1f}s)",
            dt=dt,
        )
        return EngagementResult(
            self._attach_action(cmd, action),
            self.stage,
            self.reason,
            self.stage == "DONE",
        )


class HarmHtsExecutor(_BaseEngagement):
    """Objective 3 (Flag 12): AGM-88C HARM via HTS HAD (POS/EOM TBL3 backup) vs SA-2 Fan Song."""

    def update(
        self,
        telemetry: Telemetry,
        avionics: F16AvionicsState | None,
        snapshot: IqtMissionSnapshot | None,
        *,
        dt: float,
    ) -> EngagementResult:
        assert telemetry.position_m is not None and telemetry.heading_deg is not None
        now = telemetry.model_time
        if self._entered_t is None:
            self._entered_t = now
            self._stage_t = now

        if snapshot is not None and snapshot.flag_passed(FLAG_HARM_HTS):
            action = (
                CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 0.0) if self._wpn_rel_held else None
            )
            self._wpn_rel_held = False
            cmd = safe_fly_directive(
                self.controller,
                telemetry,
                self.spec,
                heading_deg=telemetry.heading_deg,
                altitude_ft=15_000.0,
                airspeed_kts=380.0,
                rationale="HARM HTS passed",
                dt=dt,
            )
            return EngagementResult(
                self._attach_action(cmd, action), "DONE", "Flag 12 HARM HTS passed", True
            )

        tn, te, _ = self._resolve_target(snapshot, "Target3", preferred_type="SNR_75V")
        brg, rng_nm = bearing_and_range_nm(telemetry.position_m.x, telemetry.position_m.z, tn, te)
        action: CockpitAction | None = None
        desired_hdg = brg

        if self.stage == "SETUP":
            self._initial_stores = store_count_matching(telemetry, "AGM-88", "AGM_88", "HARM")
            self._sms_steps = 0
            self._sms_pwr_clicked = False
            self._mfd_steps = 0
            self._ag_click_sent = False
            self.seq.clear()
            self.seq.enqueue_icp_steerpoint(5)  # STPT 5 == WP5 (139 m from SA-2 Fan Song)
            self.seq.enqueue_switch("LEFT HDPT ON (HTS)", DEV_SMS, CMD_SMS_LEFT_HDPT, 1.0)
            self.seq.enqueue_switch("MASTER ARM ON", DEV_MMC, CMD_MMC_MASTER_ARM, 1.0)
            self._set_stage(
                "SELECT_SMS", "selecting & powering AGM-88C on Right MFD SMS for HTS", now
            )

        elif self.stage == "SELECT_SMS":
            if self.seq.busy:
                action = self.seq.step(now)
            else:
                ag_ok, action = self._ensure_ag_mode(avionics, now)
                if ag_ok:
                    done, action = self._ensure_sms_weapon(
                        avionics,
                        now,
                        mfd_tokens=("SMS_AG_HARM", "AG88", "HARM"),
                        power_on=True,
                        mfd_device=DEV_MFD_RIGHT,
                    )
                    if done:
                        self._mfd_steps = 0
                        self._set_stage(
                            "OPEN_WPN", "opening WPN page on Left MFD for EOM TBL3", now
                        )

        elif self.stage == "OPEN_WPN":
            wpn_ok, action = self._ensure_mfd_page(
                avionics,
                now,
                mfd_device=DEV_MFD_LEFT,
                page_name="WPN",
                menu_osb=18,
                page_markers=(
                    "WPN_OFF_",
                    "HARM",
                    "PB_MENU_LABEL_BLACK_PB_14=WPN",
                    "PB_MENU_LABEL_BLACK_PB_13=WPN",
                    "PB_MENU_LABEL_BLACK_PB_12=WPN",
                ),
            )
            if wpn_ok:
                self._mfd_steps = 0
                self._set_stage("CONFIG_WPN", "configuring HARM POS/EOM TBL3 SA-2 on STPT 5", now)

        elif self.stage == "CONFIG_WPN":
            if self.seq.busy:
                action = self.seq.step(now)
            elif avionics is None or not avionics.lmfd_raw:
                if self._mfd_steps == 0:
                    self._mfd_steps = 1
                    self.seq.enqueue_mfd_osb("HARM mode menu", DEV_MFD_LEFT, 1)
                    self.seq.enqueue_mfd_osb("HARM POS", DEV_MFD_LEFT, 20)
                    self.seq.enqueue_mfd_osb("HARM TBL2", DEV_MFD_LEFT, 2)
                    self.seq.enqueue_mfd_osb("HARM TBL3", DEV_MFD_LEFT, 2)
                    # Live DCS F-16C TBL3 layout: OSB20=3, OSB19=S, OSB18=6, OSB17=2 (SA-2!),
                    # OSB16=13.
                    self.seq.enqueue_mfd_osb("HARM select SA-2 (OSB 17)", DEV_MFD_LEFT, 17)
                    action = self.seq.step(now)
                else:
                    self._mfd_steps = 0
                    self._set_stage("OPEN_HAD", "opening HAD on Right MFD", now)
            else:
                lmfd_up = avionics.lmfd_raw.upper()
                has_pos = "TEXT=POS" in lmfd_up
                has_tbl3 = "TEXT=TBL3" in lmfd_up
                has_eom = "TEXT=EOM" in lmfd_up
                has_sa2 = (
                    "BLACK TEXT=2" in lmfd_up
                    or "PRELAUNCHSYMB_7=2" in lmfd_up
                    or "PRELAUNCHSYMB_3=2" in lmfd_up
                )
                if (has_pos and has_tbl3 and has_eom and has_sa2) or self._mfd_steps >= 10:
                    self._mfd_steps = 0
                    self._set_stage("OPEN_HAD", "opening HAD on Right MFD", now)
                elif now - self._last_mfd_step_t >= 0.85:
                    self._last_mfd_step_t = now
                    self._mfd_steps += 1
                    if not has_pos:
                        self.seq.enqueue_mfd_osb("HARM mode menu", DEV_MFD_LEFT, 1)
                        self.seq.enqueue_mfd_osb("HARM POS", DEV_MFD_LEFT, 20)
                    elif not has_tbl3:
                        self.seq.enqueue_mfd_osb("HARM cycle TBL -> TBL3", DEV_MFD_LEFT, 2)
                    elif not has_eom:
                        self.seq.enqueue_mfd_osb("HARM cycle profile -> EOM", DEV_MFD_LEFT, 3)
                    elif not has_sa2:
                        # Live DCS F-16C TBL3: OSB 17 is SA-2 ('2').
                        self.seq.enqueue_mfd_osb("HARM select SA-2 (OSB 17)", DEV_MFD_LEFT, 17)
                    action = self.seq.step(now)

        elif self.stage == "OPEN_HAD":
            if self.seq.busy:
                action = self.seq.step(now)
            else:
                had_ok, action = self._ensure_mfd_page(
                    avionics,
                    now,
                    mfd_device=DEV_MFD_RIGHT,
                    page_name="HAD",
                    menu_osb=2,
                    page_markers=(
                        "HAD",
                        "PB_MENU_LABEL_BLACK_PB_14=HAD",
                        "PB_MENU_LABEL_BLACK_PB_13=HAD",
                        "PB_MENU_LABEL_BLACK_PB_12=HAD",
                    ),
                )
                if had_ok:
                    # Make Right MFD (HAD) SOI and command TMS Up to lock SA-2 emitter on HTS.
                    self.seq.enqueue_click(
                        "DMS Down (HAD SOI)", DEV_HOTAS, CMD_HOTAS_DMS_DOWN, press_value=-1.0
                    )
                    self.seq.enqueue_click(
                        "HAD TMS Up (lock SA-2)", DEV_HOTAS, CMD_HOTAS_TMS_UP, press_value=1.0
                    )
                    self._set_stage("CONFIG", "locking SA-2 emitter on HTS HAD", now)

        elif self.stage == "CONFIG":
            action = self.seq.step(now)
            if not self.seq.busy:
                if rng_nm < 19.0:
                    self._set_stage("EXTEND", f"extending outside SA-2 WEZ ({rng_nm:.1f} NM)", now)
                else:
                    self._set_stage("INGRESS", f"approaching SA-2 standoff ({rng_nm:.1f} NM)", now)

        elif self.stage == "EXTEND":
            desired_hdg = (brg + 180.0) % 360.0
            self.reason = f"extending outside SA-2 WEZ ({rng_nm:.1f} NM)"
            if rng_nm >= 24.5:
                self._set_stage("INGRESS", f"turning in for HARM HTS shot ({rng_nm:.1f} NM)", now)

        elif self.stage == "INGRESS":
            hdg_err = abs(angle_diff(brg, telemetry.heading_deg))
            ready = avionics.harm_ready if (avionics is not None and avionics.lmfd_raw) else True
            stpt_ok = (
                avionics.active_steerpoint == 5
                if (avionics is not None and avionics.ded_raw)
                else True
            )
            self.reason = (
                f"aligning HARM HTS ({rng_nm:.1f} NM, hdg_err={hdg_err:.1f}, "
                f"rdy={ready}, stpt_ok={stpt_ok})"
            )
            if not stpt_ok and not self.seq.busy:
                self.seq.enqueue_icp_steerpoint(5)
            if self.seq.busy:
                action = self.seq.step(now)
            # Fire safely outside SA-2 lethal WEZ (~19.0-26.0 NM at 20,000 ft).
            elif (
                18.5 <= rng_nm <= 26.5
                and hdg_err <= 8.0
                and ready
                and stpt_ok
                and (now - (self._entered_t or now)) >= 5.0
            ):
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 1.0)
                self._wpn_rel_held = True
                self._set_stage("FIRE", f"Magnum HARM HTS at {rng_nm:.1f} NM (STPT 5)", now)
            elif rng_nm < 18.5:
                self._set_stage(
                    "EXTEND", f"inside 18.5 NM of SA-2 ({rng_nm:.1f} NM); extending", now
                )

        elif self.stage == "FIRE":
            elapsed = now - (self._stage_t or now)
            cur_harms = store_count_matching(telemetry, "AGM-88", "AGM_88", "HARM")
            released = (
                self._initial_stores is not None
                and cur_harms is not None
                and cur_harms < self._initial_stores
            )
            if released or elapsed >= 1.4:
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 0.0)
                self._wpn_rel_held = False
                self._set_stage("STANDOFF", "HARM HTS in flight; pumping away from SA-2 WEZ", now)

        elif self.stage == "STANDOFF":
            # Immediately pump 180 deg away; dispense chaff ONLY if an RF missile is actually
            # guiding on us.
            desired_hdg = (brg + 180.0) % 360.0 if rng_nm < 25.0 else (brg + 120.0) % 360.0
            _, action = self._defensive_countermeasure(snapshot, now)
            if now - (self._stage_t or now) >= 80.0:
                self._set_stage("DONE", "HARM HTS standoff timeout", now)

        cmd = safe_fly_directive(
            self.controller,
            telemetry,
            self.spec,
            heading_deg=desired_hdg,
            altitude_ft=19_000.0,
            airspeed_kts=370.0,
            rationale=f"HARM HTS {self.stage} ({rng_nm:.1f} NM)",
            dt=dt,
        )
        return EngagementResult(
            self._attach_action(cmd, action),
            self.stage,
            self.reason,
            self.stage == "DONE",
        )


class A2AInterceptExecutor(_BaseEngagement):
    """Objective 5 (Flag 14): FCR + AIM-120C BVR intercept vs 2x MiG-29A."""

    def __init__(self, spec: IqtMissionSpec, controller: FlightController) -> None:
        super().__init__(spec, controller)
        self._last_tms_t: float = -1e9
        self._last_cms_t: float = -1e9
        self._last_elev_t: float = -1e9
        self._shots_fired: int = 0
        self._salvo_stepped: bool = False
        self._first_bug_sig: str = ""
        self._probe_base_sig: str = ""
        self._probe_sent_t: float = -1e9
        self._dtt_hooked: bool = False
        self._dtt_probe_sent: bool = False
        self._dtt_reset_done: bool = False
        self._dtt_reset_count: int = 0
        self._dtt_reopen_until: float = -1e9
        self._shot1_bug_sig: str = ""

    @staticmethod
    def _bug_signature(avionics: F16AvionicsState | None) -> str:
        """Return 'alt|brg|rng' track identity for the currently bugged FCR TOI."""
        if avionics is None or not avionics.lmfd:
            return ""
        alt = avionics.lmfd.get("FCR_STT_Altitude", "").strip()
        brg_rng = avionics.lmfd.get("FCR_Bearing_range", "").strip().split()
        brg = brg_rng[0] if len(brg_rng) >= 1 else ""
        rng = brg_rng[1] if len(brg_rng) >= 2 else ""
        if not alt and not brg:
            return ""
        return f"{alt}|{brg}|{rng}"

    @staticmethod
    def _bugs_differ(sig_a: str, sig_b: str) -> bool:
        """True when two bug signatures represent distinct targets (alt, bearing, or range)."""
        if not sig_a or not sig_b:
            return False
        pa = sig_a.split("|")
        pb = sig_b.split("|")
        alt_a, alt_b = pa[0], pb[0]
        if alt_a and alt_b:
            try:
                if abs(int(float(alt_a)) - int(float(alt_b))) >= 2:
                    return True
            except ValueError:
                if alt_a != alt_b:
                    return True
        if len(pa) >= 2 and len(pb) >= 2 and pa[1] and pb[1]:
            try:
                if abs(angle_diff(float(pa[1]), float(pb[1]))) >= 2.0:
                    return True
            except ValueError:
                pass
        if len(pa) >= 3 and len(pb) >= 3 and pa[2] and pb[2]:
            try:
                if abs(int(float(pa[2])) - int(float(pb[2]))) >= 3:
                    return True
            except ValueError:
                pass
        return False

    def _alive_migs(self, snapshot: IqtMissionSnapshot | None) -> list[IqtTargetUnit]:
        if snapshot is None:
            return []
        return snapshot.targets_in_group("Migs", alive_only=True)

    def _nearest_mig(
        self, telemetry: Telemetry, snapshot: IqtMissionSnapshot | None
    ) -> IqtTargetUnit | None:
        if snapshot is None or telemetry.position_m is None:
            return None
        migs = snapshot.targets_in_group("Migs", alive_only=True)
        if not migs:
            return None
        return min(
            migs,
            key=lambda u: math.hypot(
                u.north_m - telemetry.position_m.x, u.east_m - telemetry.position_m.z
            ),
        )

    def update(
        self,
        telemetry: Telemetry,
        avionics: F16AvionicsState | None,
        snapshot: IqtMissionSnapshot | None,
        *,
        dt: float,
    ) -> EngagementResult:
        assert telemetry.position_m is not None and telemetry.heading_deg is not None
        now = telemetry.model_time
        if self._entered_t is None:
            self._entered_t = now
            self._stage_t = now

        mig = self._nearest_mig(telemetry, snapshot)
        alive_migs = self._alive_migs(snapshot)
        flag_ok = snapshot is not None and snapshot.flag_passed(FLAG_A2A)
        if mig is not None:
            tn, te, talt = mig.north_m, mig.east_m, mig.alt_m
        else:
            tn, te, talt = self._resolve_target(snapshot, "Migs")
        # Vertical & azimuth midpoint covers BOTH MiG-29As (lead + offset wingman) cleanly inside
        # A3!
        if alive_migs:
            mid_mig_alt_m = 0.5 * (
                min(u.alt_m for u in alive_migs) + max(u.alt_m for u in alive_migs)
            )
            mid_n = sum(u.north_m for u in alive_migs) / len(alive_migs)
            mid_e = sum(u.east_m for u in alive_migs) / len(alive_migs)
            mid_brg, _ = bearing_and_range_nm(
                telemetry.position_m.x, telemetry.position_m.z, mid_n, mid_e
            )
        else:
            mid_mig_alt_m = talt
            mid_brg = None
        brg, rng_nm = bearing_and_range_nm(telemetry.position_m.x, telemetry.position_m.z, tn, te)

        # Once Flag 14 passes, turn cold smoothly at 55 deg bank and extend HIGH (28,000 ft, 540
        # KCAS,
        # Mach 1.5+ full AB -> 850+ kt TAS!) so no surviving MiG-29A can ever close on us.
        if flag_ok:
            if mig is None or rng_nm >= 30.0:
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_DOGFIGHT, 0.0)
                self._wpn_rel_held = False
                cmd = safe_fly_directive(
                    self.controller,
                    telemetry,
                    self.spec,
                    heading_deg=225.0,
                    altitude_ft=18_000.0,
                    airspeed_kts=380.0,
                    rationale="A2A clear; egressing SW to Batumi TACAN",
                    dt=dt,
                )
                return EngagementResult(
                    self._attach_action(cmd, action),
                    "DONE",
                    "Flag 14 A2A passed (clear of wingman)",
                    True,
                )
            self._wpn_rel_held = False
            egress_hdg = (brg + 180.0) % 360.0
            turn_rem = abs(angle_diff(egress_hdg, telemetry.heading_deg))
            ir_threat, action = self._defensive_countermeasure(snapshot, now)
            self._set_stage(
                "EGRESS",
                f"Flag 14 passed; extending cold from MiG-29 wingman ({rng_nm:.1f} NM)",
                now,
            )
            # Stay high (28,000 ft) at full AB (540 KCAS -> Mach 1.5+ TAS) unless flaring an IR
            # missile!
            spd_egress = 360.0 if ir_threat else 540.0
            alt_egress = 28_000.0
            cmd = safe_fly_directive(
                self.controller,
                telemetry,
                self.spec,
                heading_deg=egress_hdg,
                altitude_ft=alt_egress,
                airspeed_kts=spd_egress,
                rationale=f"A2A EGRESS cold ({rng_nm:.1f} NM)",
                dt=dt,
                allow_afterburner=(not ir_threat),
                max_bank_deg=55.0 if turn_rem > 15.0 else None,
            )
            return EngagementResult(self._attach_action(cmd, action), "EGRESS", self.reason, False)

        action: CockpitAction | None = None
        desired_hdg = mid_brg if (mid_brg is not None and self.stage == "INTERCEPT") else brg
        # Climb co-altitude with high-climbing MiG-29A (30,000-32,000 ft) at 460 KCAS (Mach 1.25+)
        # so AIM-120C dominates R-27R kinematically from 25-27 NM!
        desired_alt_ft = clamp(talt / FEET_TO_METERS + 1_000.0, 29_000.0, 32_000.0)

        if self.stage == "SETUP":
            self._initial_stores = store_count_matching(telemetry, "AIM-120", "AIM_120", "AMRAAM")
            self.seq.clear()
            self.seq.enqueue_switch("MASTER ARM ON", DEV_MMC, CMD_MMC_MASTER_ARM, 1.0)
            self.seq.enqueue_click("ICP A-A", DEV_UFC, CMD_ICP_AA)
            # MRM Override instantly selects AIM-120C + A-A FCR!
            self.seq.enqueue_switch("HOTAS MRM OVERRIDE", DEV_HOTAS, CMD_HOTAS_DOGFIGHT, -1.0)
            self.seq.enqueue_mfd_osb("FCR TWS mode", DEV_MFD_LEFT, 2)
            self._set_stage("INTERCEPT", f"MRM active; intercepting MiG-29s ({rng_nm:.1f} NM)", now)

        elif self.stage == "INTERCEPT":
            # Long-range BVR Dual Target Track in CRM TWS (ED F-16C Guide pp. 381-384):
            # 1) Select TWS via OSB 2 (closed-loop) and set 40 NM scale once <= 38 NM (80 NM if > 39
            # NM).
            # 2) Narrow azimuth filter from A6 -> A3 (±30 deg via OSB 18) once nose-hot (hdg_err <=
            # 22 deg,
            #    <= 44 NM) to DOUBLE radar revisit rate while holding both offset MiGs in beam.
            # 3) Center antenna elevation on midpoint altitude of ALL alive MiGs.
            # 4) Hook BOTH MiGs via TMS Right Short; if only 1 MiG had a Track File when TMS Right
            # ran,
            #    ED Guide p. 384 requires TWO TMS Down presses (1st rejects bug, 2nd downgrades
            # System Track
            #    -> Track Target so 0 System Tracks remain!), 2.0s clean A3 sweep, then TWO TMS
            # Right presses
            #    (1st upgrades ALL Track Targets — BOTH MiGs — to System Tracks, 2nd bugs closest!).
            # 5) Once DTT verified (_dtt_hooked=True), shoot AIM-120C #1 + #2 at <= 27.5 NM!
            lmfd_up = (avionics.lmfd_raw if avionics is not None else "").upper()
            locked = (
                avionics.fcr_locked
                if avionics is not None
                else (rng_nm <= 26.5 and abs(angle_diff(brg, telemetry.heading_deg)) <= 8.0)
            )
            hdg_err = abs(angle_diff(desired_hdg, telemetry.heading_deg))
            bug_sig = self._bug_signature(avionics)
            if locked and bug_sig:
                if not self._first_bug_sig:
                    self._first_bug_sig = bug_sig
                # Only confirm DTT when a recent (<= 3.0s) TMS Right probe actually jumped the bug
                # onto a different target — never let normal range closure on 1 target fake DTT!
                if (
                    self._probe_base_sig
                    and (now - self._probe_sent_t) <= 3.0
                    and self._bugs_differ(self._probe_base_sig, bug_sig)
                ):
                    self._dtt_hooked = True

            in_non_tws = (
                "TEXT=RWS" in lmfd_up or "TEXT=VSR" in lmfd_up
            ) and "TEXT=TWS" not in lmfd_up
            range_too_short = False
            range_too_long = False
            if avionics is not None and avionics.lmfd:
                try:
                    cur_rng_scale = float(avionics.lmfd.get("Range_Scale_Value", "40"))
                    if cur_rng_scale < 40.0 or (rng_nm > 39.0 and cur_rng_scale < 80.0):
                        range_too_short = True
                    elif (not locked) and rng_nm <= 37.5 and cur_rng_scale >= 80.0:
                        range_too_long = True
                except ValueError:
                    pass
            # Filter azimuth to A3 (±30 deg) once nose-hot (hdg_err <= 22 deg, <= 44 NM) for 2x
            # track refresh!
            want_a3_filter = (
                (not locked)
                and hdg_err <= 22.0
                and rng_nm <= 44.0
                and ("A=6" in lmfd_up or "A=1" in lmfd_up)
                and "A=3" not in lmfd_up
            )
            if not self.seq.busy and in_non_tws and now - self._last_mfd_step_t >= 1.1:
                self._last_mfd_step_t = now
                self.seq.enqueue_mfd_osb("FCR cycle -> TWS", DEV_MFD_LEFT, 2)
            elif not self.seq.busy and range_too_short and now - self._last_mfd_step_t >= 1.1:
                self._last_mfd_step_t = now
                self.seq.enqueue_mfd_osb("FCR range scale UP (OSB 20)", DEV_MFD_LEFT, 20)
            elif not self.seq.busy and range_too_long and now - self._last_mfd_step_t >= 1.1:
                self._last_mfd_step_t = now
                self.seq.enqueue_mfd_osb("FCR range scale 80->40 (OSB 19)", DEV_MFD_LEFT, 19)
            elif not self.seq.busy and want_a3_filter and now - self._last_mfd_step_t >= 1.1:
                # Filter azimuth to A3 (±30 deg) for 2x faster TWS track build on both MiGs at 30-40
                # NM!
                self._last_mfd_step_t = now
                self.seq.enqueue_mfd_osb("FCR azimuth filter -> A3 (OSB 18)", DEV_MFD_LEFT, 18)
            elif not self.seq.busy:
                elev_cmd: int | None = None
                if avionics is not None and avionics.lmfd:
                    try:
                        min_k = float(avionics.lmfd.get("Min_Search_Altitude", ""))
                        max_k = float(avionics.lmfd.get("Max_Search_Altitude", ""))
                        # Center scan on midpoint of ALL alive MiGs so both lead & wingman stay in
                        # beam!
                        tgt_k = mid_mig_alt_m / FEET_TO_METERS / 1000.0
                        mid_k = 0.5 * (min_k + max_k)
                        if tgt_k > max_k - 3.0 or mid_k < tgt_k - 5.0:
                            elev_cmd = CMD_HOTAS_ANT_ELEV_UP
                        elif tgt_k < min_k + 3.0 or mid_k > tgt_k + 5.0:
                            elev_cmd = CMD_HOTAS_ANT_ELEV_DOWN
                    except ValueError:
                        elev_cmd = None
                if elev_cmd is not None and now - self._last_elev_t >= 0.9:
                    self._last_elev_t = now
                    self.seq.enqueue_click(
                        "ANT ELEV (center both MiGs)",
                        DEV_HOTAS,
                        elev_cmd,
                        press_value=0.3 if elev_cmd == CMD_HOTAS_ANT_ELEV_UP else -0.3,
                        release_value=0.0,
                    )
                elif (
                    not locked
                    and rng_nm <= 36.5
                    and hdg_err <= 20.0
                    and now >= self._dtt_reopen_until
                    and now - self._last_tms_t >= 1.8
                ):
                    # Upgrade all current Track Targets -> System Tracks & bug closest (ED Guide p.
                    # 384).
                    self._last_tms_t = now
                    self._dtt_probe_sent = False
                    self._probe_base_sig = ""
                    self.seq.enqueue_click(
                        "FCR TMS Right (TWS upgrade all tracks)", DEV_HOTAS, CMD_HOTAS_TMS_RIGHT
                    )
                    self.seq.enqueue_wait("TWS upgrade settle", 0.35)
                    self.seq.enqueue_click(
                        "FCR TMS Right (TWS bug closest)", DEV_HOTAS, CMD_HOTAS_TMS_RIGHT
                    )
                elif (
                    locked
                    and not self._dtt_hooked
                    and len(alive_migs) >= 2
                    and 21.5 < rng_nm <= 36.5
                    and now - self._last_tms_t >= 1.6
                ):
                    # Verify BOTH MiGs are System Track Targets BEFORE shooting.
                    # Per ED Guide p. 384: if TMS Right doesn't step to MiG #2, press TMS Down TWICE
                    # (1st rejects Bugged Target -> 2nd downgrades ALL System Tracks back to Track
                    # Targets!)
                    # then wait 2.2s in A3 scan so next TMS Right upgrades BOTH Lead and Wingman!
                    self._last_tms_t = now
                    if not self._dtt_probe_sent:
                        self._dtt_probe_sent = True
                        self._probe_base_sig = bug_sig
                        self._probe_sent_t = now
                        self.seq.enqueue_click(
                            "FCR TMS Right (TWS DTT verify #2)", DEV_HOTAS, CMD_HOTAS_TMS_RIGHT
                        )
                    elif self._dtt_reset_count < 3:
                        self._dtt_reset_done = True
                        self._dtt_reset_count += 1
                        self._dtt_probe_sent = False
                        self._first_bug_sig = ""
                        self._probe_base_sig = ""
                        self._dtt_reopen_until = now + 2.4
                        self.seq.enqueue_click(
                            "FCR TMS Down #1 (reject bug -> A3 scan)",
                            DEV_HOTAS,
                            CMD_HOTAS_TMS_DOWN,
                            press_value=-1.0,
                            release_value=0.0,
                        )
                        self.seq.enqueue_wait("TWS reject settle", 0.35)
                        self.seq.enqueue_click(
                            "FCR TMS Down #2 (downgrade System Tracks -> Track Targets)",
                            DEV_HOTAS,
                            CMD_HOTAS_TMS_DOWN,
                            press_value=-1.0,
                            release_value=0.0,
                        )
                    else:
                        self._probe_base_sig = bug_sig
                        self._probe_sent_t = now
                        self.seq.enqueue_click(
                            "FCR TMS Right (TWS DTT probe #2)", DEV_HOTAS, CMD_HOTAS_TMS_RIGHT
                        )
            if self.seq.busy:
                action = self.seq.step(now)
            else:
                _, action = self._defensive_countermeasure(snapshot, now)

            self.reason = (
                f"intercepting MiG-29 TWS-DTT ({rng_nm:.1f} NM, hdg_err={hdg_err:.1f}, "
                f"locked={locked}, dtt={self._dtt_hooked})"
            )
            # Exploit AIM-120C BVR advantage over R-27R: launch at <= 27.5 NM once BOTH MiGs are
            # hooked
            # in TWS (dtt=True), or <= 21.5 NM fallback if only 1 track built.
            dtt_ready_to_shoot = self._dtt_hooked or len(alive_migs) <= 1 or rng_nm <= 21.5
            if (
                not self.seq.busy
                and rng_nm <= 27.5
                and hdg_err <= 10.0
                and locked
                and dtt_ready_to_shoot
            ):
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 1.0)
                self._wpn_rel_held = True
                self._salvo_stepped = False
                self._shot1_bug_sig = bug_sig
                self._initial_stores = store_count_matching(
                    telemetry, "AIM-120", "AIM_120", "AMRAAM"
                )
                self._set_stage(
                    "FOX3",
                    f"Fox 3 #{self._shots_fired + 1} AIM-120C (TWS DTT #1) at {rng_nm:.1f} NM",
                    now,
                )

        elif self.stage == "FOX3":
            elapsed = now - (self._stage_t or now)
            cur_120 = store_count_matching(telemetry, "AIM-120", "AIM_120", "AMRAAM")
            fired = (
                self._initial_stores is not None
                and cur_120 is not None
                and cur_120 < self._initial_stores
            )
            if (fired and elapsed >= 0.4) or elapsed >= 1.5:
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 0.0)
                self._wpn_rel_held = False
                self._shots_fired += 1
                self._initial_stores = cur_120
                if self._shots_fired == 1 and (cur_120 is None or cur_120 > 0):
                    self._salvo_stepped = False
                    self._last_tms_t = -1e9
                    self._set_stage(
                        "SALVO_WAIT",
                        f"Fox 3 #1 away; stepping TWS DTT bug to MiG #2 ({rng_nm:.1f} NM)",
                        now,
                    )
                else:
                    self._set_stage(
                        "CRANK",
                        f"cranking 22 deg inside TWS cone after Fox 3 #{self._shots_fired}",
                        now,
                    )

        elif self.stage == "SALVO_WAIT":
            # Step TWS bug to MiG #2 with TMS Right Short; detect switch via altitude, bearing, OR
            # range jump!
            elapsed = now - (self._stage_t or now)
            cur_sig = self._bug_signature(avionics)
            bug_switched = bool(
                self._salvo_stepped and self._bugs_differ(self._shot1_bug_sig, cur_sig)
            )
            if not self.seq.busy and not self._salvo_stepped and elapsed >= 0.3:
                self._salvo_stepped = True
                self._last_tms_t = now
                self.seq.enqueue_click(
                    "FCR TMS Right (TWS DTT step -> MiG #2)", DEV_HOTAS, CMD_HOTAS_TMS_RIGHT
                )
            elif (
                not self.seq.busy
                and self._salvo_stepped
                and not bug_switched
                and elapsed >= 1.2
                and now - self._last_tms_t >= 1.0
            ):
                self._last_tms_t = now
                self.seq.enqueue_click(
                    "FCR TMS Right (TWS DTT retry -> MiG #2)", DEV_HOTAS, CMD_HOTAS_TMS_RIGHT
                )
            action = self.seq.step(now)
            self.reason = (
                f"stepping TWS DTT bug to MiG #2 ({rng_nm:.1f} NM, stepped={self._salvo_stepped}, "
                f"switched={bug_switched}, t={elapsed:.1f}s)"
            )
            if (
                self._salvo_stepped
                and not self.seq.busy
                and ((bug_switched and elapsed >= 0.8) or elapsed >= 4.0)
            ):
                locked = avionics.fcr_locked if avionics is not None else True
                if (
                    locked
                    and rng_nm <= 28.0
                    and (bug_switched or rng_nm <= 18.0 or avionics is None)
                ):
                    action = CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 1.0)
                    self._wpn_rel_held = True
                    self._initial_stores = store_count_matching(
                        telemetry, "AIM-120", "AIM_120", "AMRAAM"
                    )
                    self._set_stage(
                        "FOX3", f"Fox 3 #2 AIM-120C (TWS DTT MiG #2) at {rng_nm:.1f} NM", now
                    )
                else:
                    self._set_stage(
                        "CRANK",
                        f"cranking 22 deg inside TWS cone after Fox 3 #{self._shots_fired}",
                        now,
                    )

        elif self.stage == "CRANK":
            # Hold 22 deg right crank (stays INSIDE F-16C TWS A2 ±25 deg azimuth scan so BOTH
            # AIM-120Cs get continuous midcourse datalink to BOTH MiG-29As until Pitbull!).
            # Pump cold as soon as Pitbull OR incoming RF missile <= 12 km OR 22s OR rng <= 14.5 NM!
            desired_hdg = (brg + 22.0) % 360.0
            _, action = self._defensive_countermeasure(snapshot, now)
            tof_str = (
                (avionics.lmfd.get("DLZ_PostLaunchTOF", "") if avionics is not None else "")
                .strip()
                .upper()
            )
            pitbull = tof_str.startswith("T")
            rf_close = snapshot is not None and any(
                t.guidance == "rf" and t.dist_m <= 12_000.0 for t in snapshot.threats
            )
            elapsed = now - (self._stage_t or now)
            self.reason = (
                f"cranking 22 deg after Fox 3 #{self._shots_fired} "
                f"({rng_nm:.1f} NM, tof={tof_str or '?'}, t={elapsed:.0f}s)"
            )
            if (
                (pitbull and elapsed >= 6.0)
                or (rf_close and elapsed >= 8.0)
                or elapsed >= 22.0
                or rng_nm <= 14.5
            ):
                self._set_stage(
                    "PUMP",
                    f"AIM-120Cs Pitbull/defend ({tof_str or 'rf'}); pumping cold ({rng_nm:.1f} NM)",
                    now,
                )

        elif self.stage == "PUMP":
            # Smooth 55-deg bank cold turn at full AB to defeat any R-27R while Pitbull AIM-120Cs
            # finish both MiGs; NEVER hand off to slower TACAN turn while a surviving MiG is < 30
            # NM!
            elapsed = now - (self._stage_t or now)
            desired_hdg = (brg + 160.0) % 360.0
            ir_threat, action = self._defensive_countermeasure(snapshot, now)
            self.reason = f"pumping cold while Fox 3 #{self._shots_fired} tracks ({rng_nm:.1f} NM)"
            if elapsed >= 25.0:
                cur_120 = store_count_matching(telemetry, "AIM-120", "AIM_120", "AMRAAM")
                if not flag_ok and self._shots_fired < 4 and (cur_120 is None or cur_120 > 0):
                    self._set_stage(
                        "INTERCEPT", "re-committing from BVR for follow-up AIM-120C shot", now
                    )
                elif mig is not None and rng_nm < 30.0 and elapsed < 120.0:
                    desired_hdg = (brg + 180.0) % 360.0
                    self.reason = (
                        f"extending supersonic cold from surviving MiG-29A ({rng_nm:.1f} NM)"
                    )
                else:
                    self._set_stage(
                        "DONE", "A2A engagement window complete (clear of bandits)", now
                    )

        ir_guiding = snapshot is not None and snapshot.ir_missile_guiding
        turn_rem_a2a = abs(angle_diff(desired_hdg, telemetry.heading_deg))
        # Smooth 55-deg combat bank on turn-in and cold PUMP without stalling energy at 28,000 ft.
        combat_bank = (
            55.0 if (self.stage in ("INTERCEPT", "PUMP") and turn_rem_a2a > 20.0) else None
        )
        pump_extending = self.stage == "PUMP" and (now - (self._stage_t or now)) >= 25.0
        target_a2a_spd = 360.0 if ir_guiding else (540.0 if pump_extending else 460.0)
        cmd = safe_fly_directive(
            self.controller,
            telemetry,
            self.spec,
            heading_deg=desired_hdg,
            altitude_ft=desired_alt_ft,
            airspeed_kts=target_a2a_spd,
            rationale=f"A2A {self.stage} ({rng_nm:.1f} NM)",
            dt=dt,
            allow_afterburner=(not ir_guiding),
            max_bank_deg=combat_bank,
        )
        return EngagementResult(
            self._attach_action(cmd, action),
            self.stage,
            self.reason,
            self.stage == "DONE",
        )


class TacanInterceptExecutor(_BaseEngagement):
    """Objective 6 (Flag 15): Tune Batumi TACAN 16X and intercept R299 >= 12 DME."""

    def update(
        self,
        telemetry: Telemetry,
        avionics: F16AvionicsState | None,
        snapshot: IqtMissionSnapshot | None,
        *,
        dt: float,
    ) -> EngagementResult:
        assert telemetry.position_m is not None and telemetry.heading_deg is not None
        now = telemetry.model_time
        if self._entered_t is None:
            self._entered_t = now
            self._stage_t = now

        if snapshot is not None and snapshot.flag_passed(FLAG_TACAN_INTERCEPT):
            cmd = safe_fly_directive(
                self.controller,
                telemetry,
                self.spec,
                heading_deg=BATUMI_R299_INBOUND_TRUE_DEG,
                altitude_ft=3_000.0,
                airspeed_kts=260.0,
                rationale="TACAN 16X R299 intercept passed",
                dt=dt,
            )
            return EngagementResult(cmd, "DONE", "Flag 15 TACAN Intercept passed", True)

        zone = self.spec.tacan_zone
        action: CockpitAction | None = None

        if self.stage == "SETUP":
            self.seq.clear()
            enqueue_safe_weapons(self.seq)
            self.seq.enqueue_icp_tacan(BATUMI_TACAN_CHANNEL)
            self.seq.enqueue_icp_steerpoint(7)  # STPT 7 == WP7 (center of TACAN Zone 502)
            self._set_stage("TUNE", "tuning Batumi TACAN 16X and safing weapons", now)

        elif self.stage == "TUNE":
            action = self.seq.step(now)
            if not self.seq.busy:
                self._set_stage("INTERCEPT_LEAD", "flying to R299 @ 14.5 DME entry", now)

        # Entry point 2.5 NM further NW along the 299 radial so we cross Zone 502 inbound on RWY 13
        # heading.
        out_rad = math.radians(BATUMI_R299_OUTBOUND_TRUE_DEG)
        lead_n = zone.north_m + 2.5 * NM_M * math.cos(out_rad)
        lead_e = zone.east_m + 2.5 * NM_M * math.sin(out_rad)

        if self.stage == "INTERCEPT_LEAD":
            brg, rng_nm = bearing_and_range_nm(
                telemetry.position_m.x, telemetry.position_m.z, lead_n, lead_e
            )
            alt_ft_now = telemetry.altitude_ft or 4_500.0
            if rng_nm <= 1.8 and alt_ft_now <= 4_800.0:
                self._set_stage(
                    "INBOUND_RADIAL", "turning inbound R299 (126T) through Zone 502", now
                )
            desired_hdg, alt_ft, spd_kts = brg, 2_400.0, (340.0 if rng_nm > 12.0 else 280.0)
        else:
            brg, rng_nm = bearing_and_range_nm(
                telemetry.position_m.x, telemetry.position_m.z, zone.north_m, zone.east_m
            )
            desired_hdg, alt_ft, spd_kts = brg, 2_200.0, 290.0
            if zone.contains(telemetry.position_m.x, telemetry.position_m.z):
                self._set_stage("DONE", "crossed TACAN Zone 502 inbound on R299", now)

        cmd = safe_fly_directive(
            self.controller,
            telemetry,
            self.spec,
            heading_deg=desired_hdg,
            altitude_ft=alt_ft,
            airspeed_kts=spd_kts,
            rationale=f"TACAN 16X {self.stage} ({rng_nm:.1f} NM)",
            dt=dt,
        )
        return EngagementResult(
            self._attach_action(cmd, action),
            self.stage,
            self.reason,
            self.stage == "DONE",
        )


class Sortie2PrepowerExecutor(_BaseEngagement):
    """Closed-loop Right-MFD SMS pre-power for GBU-38 JDAM (GPS) and AGM-65G Maverick (IR)."""

    def step_prepower(
        self,
        avionics: F16AvionicsState | None,
        now: float,
    ) -> tuple[bool, CockpitAction | None, str]:
        if self._entered_t is None:
            self._entered_t = now
            self._stage_t = now
            self.stage = "POWER_JDAM"

        if self.stage == "POWER_JDAM":
            ag_ok, act = self._ensure_ag_mode(avionics, now)
            if not ag_ok:
                return False, act, "entering A-G for Sortie 2 smart-weapon power-on"
            done, act = self._ensure_sms_weapon(
                avionics,
                now,
                mfd_tokens=("GB38", "GBU-38", "GBU38", "SMS_AG_JDAM"),
                power_on=True,
                mfd_device=DEV_MFD_RIGHT,
            )
            if not done:
                return False, act, "powering GBU-38 JDAM on Right MFD SMS (GPS align)"
            self._sms_steps = 0
            self._sms_pwr_clicked = False
            self._mfd_steps = 0
            self.stage = "POWER_MAV"
            self._stage_t = now
            return False, None, "GBU-38 powered; selecting AGM-65G Maverick"

        if self.stage == "POWER_MAV":
            done, act = self._ensure_sms_weapon(
                avionics,
                now,
                mfd_tokens=("AG65", "AGM-65", "MAV", "SMS_AG_MAV"),
                power_on=True,
                mfd_device=DEV_MFD_RIGHT,
            )
            if not done:
                return False, act, "powering AGM-65G Maverick on Right MFD SMS (IR cooldown)"
            self.stage = "DONE"
            self._stage_t = now
            return True, None, "GBU-38 & AGM-65G pre-powered"

        return True, None, "Sortie 2 smart-weapon pre-power complete"


class Gbu12LgbExecutor(_BaseEngagement):
    """Objective 8 (Flag 17): Litening TGP Point Track + Laser + GBU-12 vs moving BTR at WP9."""

    def __init__(self, spec: IqtMissionSpec, controller: FlightController) -> None:
        super().__init__(spec, controller)
        self._attempts = 0
        self._last_slew_t = -1e9
        self._ip_north = 0.0
        self._ip_east = 0.0
        self._track_trim_deg = 0.0
        self._tgp_ag_steps = 0
        self._tgp_cz_sent = False
        self._slew_n = 0.0
        self._slew_e = 0.0
        self._slew_pulses = 0
        self._ccrp_set = False
        self._stpt9_lat: float | None = None
        self._stpt9_lon: float | None = None
        self._release_hdg: float = 0.0
        self._naro_set = False
        self._stpt_updated = False
        self._soi_toggled = False
        self._aim_n: float | None = None
        self._aim_e: float | None = None

    def update(
        self,
        telemetry: Telemetry,
        avionics: F16AvionicsState | None,
        snapshot: IqtMissionSnapshot | None,
        *,
        dt: float,
    ) -> EngagementResult:
        assert telemetry.position_m is not None and telemetry.heading_deg is not None
        now = telemetry.model_time
        if self._entered_t is None:
            self._entered_t = now
            self._stage_t = now

        if snapshot is not None and snapshot.flag_passed(FLAG_GBU12):
            action: CockpitAction | None = None
            if self._trigger_held:
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_TRIGGER_1, 0.0)
                self._trigger_held = False
            elif self._wpn_rel_held:
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 0.0)
                self._wpn_rel_held = False
            cmd = safe_fly_directive(
                self.controller,
                telemetry,
                self.spec,
                heading_deg=telemetry.heading_deg,
                altitude_ft=15_000.0,
                airspeed_kts=360.0,
                rationale="GBU-12 passed",
                dt=dt,
            )
            return EngagementResult(
                self._attach_action(cmd, action), "DONE", "Flag 17 GBU-12 passed", True
            )

        tn, te, talt = self._resolve_target(snapshot, "LGB-Target1")
        brg, rng_nm = bearing_and_range_nm(telemetry.position_m.x, telemetry.position_m.z, tn, te)
        gs_mps = (telemetry.ground_speed_kts or 350.0) / MPS_TO_KNOTS
        sol = ccrp_ballistics(
            own_north_m=telemetry.position_m.x,
            own_east_m=telemetry.position_m.z,
            own_alt_m=telemetry.position_m.y,
            ground_speed_mps=gs_mps,
            target_north_m=tn,
            target_east_m=te,
            target_alt_m=talt,
            drag_factor=0.06,
        )
        action = None
        desired_hdg = brg

        if self.stage == "SETUP":
            self._initial_stores = store_count_matching(telemetry, "GBU-12", "GBU_12")
            self._sms_steps = 0
            self._sms_pwr_clicked = False
            self._mfd_steps = 0
            self._ag_click_sent = False
            self._tgp_ag_steps = 0
            self._tgp_cz_sent = False
            self._track_trim_deg = 0.0
            self._slew_n = 0.0
            self._slew_e = 0.0
            self._slew_pulses = 0
            self._ccrp_set = False
            self._stpt9_lat = None
            self._stpt9_lon = None
            self._naro_set = False
            self._stpt_updated = False
            self._soi_toggled = False
            self._aim_n = None
            self._aim_e = None
            self.seq.clear()
            self.seq.enqueue_icp_steerpoint(9)  # STPT 9 == WP9 (center of BTR-80/82 loop)
            self.seq.enqueue_switch("RIGHT HDPT ON (TGP)", DEV_SMS, CMD_SMS_RIGHT_HDPT, 1.0)
            self.seq.enqueue_switch("LASER ARM ON", DEV_SMS, CMD_SMS_LASER_ARM, 1.0)
            self.seq.enqueue_switch("MASTER ARM ON", DEV_MMC, CMD_MMC_MASTER_ARM, 1.0)
            self._set_stage(
                "SELECT_SMS", "entering A-G & selecting GBU-12 on Right MFD SMS (STPT 9)", now
            )

        elif self.stage == "SELECT_SMS":
            if self.seq.busy:
                action = self.seq.step(now)
            else:
                ag_ok, action = self._ensure_ag_mode(avionics, now)
                if ag_ok:
                    done, action = self._ensure_sms_weapon(
                        avionics,
                        now,
                        mfd_tokens=("GB12", "GBU-12", "GBU12"),
                        exclude_tokens=("GB38", "GBU-38", "GBU38"),
                        power_on=False,
                        mfd_device=DEV_MFD_RIGHT,
                    )
                    if done:
                        rmfd_up = (avionics.rmfd_raw if avionics is not None else "").upper()
                        # GBU-12 defaults to CCIP on DCS F-16C! Must switch OSB 2 -> OSB 19 (CCRP).
                        if rmfd_up and "CCRP" not in rmfd_up and not self._ccrp_set:
                            self._ccrp_set = True
                            self.seq.enqueue_mfd_osb(
                                "GBU-12 mode menu (OSB 2)", DEV_MFD_RIGHT, 2, settle_s=0.35
                            )
                            self.seq.enqueue_mfd_osb(
                                "GBU-12 CCRP (OSB 19)", DEV_MFD_RIGHT, 19, settle_s=0.45
                            )
                            action = self.seq.step(now)
                        else:
                            self._mfd_steps = 0
                            self._set_stage("OPEN_TGP", "opening Litening TGP on Right MFD", now)

        elif self.stage == "OPEN_TGP":
            tgp_ok, action = self._ensure_mfd_page(
                avionics,
                now,
                mfd_device=DEV_MFD_RIGHT,
                page_name="TGP",
                menu_osb=19,
                page_markers=(
                    "TGP_",
                    "STBY",
                    "PB_MENU_LABEL_BLACK_PB_14=TGP",
                    "PB_MENU_LABEL_BLACK_PB_13=TGP",
                    "PB_MENU_LABEL_BLACK_PB_12=TGP",
                ),
            )
            if tgp_ok:
                self._set_stage("CONFIG_TGP", "switching TGP to A-G, CZ, and SOI", now)

        elif self.stage == "CONFIG_TGP":
            if self.seq.busy:
                action = self.seq.step(now)
            else:
                rmfd_up = (avionics.rmfd_raw if avionics is not None else "").upper()
                in_stby = ("STBY" in rmfd_up or "TEXT=OFF" in rmfd_up) and "TEXT=A-G" not in rmfd_up
                if in_stby and self._tgp_ag_steps < 3 and now - self._last_mfd_step_t >= 1.1:
                    self._last_mfd_step_t = now
                    self._tgp_ag_steps += 1
                    self.seq.enqueue_mfd_osb("TGP mode menu", DEV_MFD_RIGHT, 1, settle_s=0.3)
                    self.seq.enqueue_mfd_osb("TGP A-G", DEV_MFD_RIGHT, 6, settle_s=0.35)
                    action = self.seq.step(now)
                elif not self._tgp_cz_sent:
                    self._tgp_cz_sent = True
                    self.seq.enqueue_mfd_osb(
                        "TGP CZ (snap to STPT 9)", DEV_MFD_RIGHT, 9, settle_s=0.35
                    )
                    if "WIDE" in rmfd_up and "NARO" not in rmfd_up:
                        self.seq.enqueue_mfd_osb(
                            "TGP NARO FOV (OSB 3)", DEV_MFD_RIGHT, 3, settle_s=0.35
                        )
                        self._naro_set = True
                    self.seq.enqueue_click(
                        "DMS Down (TGP SOI)",
                        DEV_HOTAS,
                        CMD_HOTAS_DMS_DOWN,
                        press_value=-1.0,
                        release_value=0.0,
                    )
                    action = self.seq.step(now)
                else:
                    if (
                        avionics is not None
                        and avionics.tgp_latlon is not None
                        and self._stpt9_lat is None
                    ):
                        self._stpt9_lat, self._stpt9_lon = avionics.tgp_latlon
                    if rng_nm < 6.5:
                        opp = math.radians((brg + 180.0) % 360.0)
                        self._ip_north = tn + 9.5 * NM_M * math.cos(opp)
                        self._ip_east = te + 9.5 * NM_M * math.sin(opp)
                        self._set_stage("REPOSITION", "extending to 9.5 NM IP for GBU-12", now)
                    else:
                        self._set_stage(
                            "TRACK_RUN_IN", f"acquiring BTR-80/82 on TGP ({rng_nm:.1f} NM)", now
                        )

        elif self.stage == "REPOSITION":
            ip_brg, ip_rng = bearing_and_range_nm(
                telemetry.position_m.x, telemetry.position_m.z, self._ip_north, self._ip_east
            )
            desired_hdg = ip_brg
            self._track_trim_deg = 0.0
            if self.seq.busy:
                action = self.seq.step(now)
            if ip_rng <= 1.2 or rng_nm >= 9.0:
                self._set_stage("TRACK_RUN_IN", "rolling in on BTR-80/82 with TGP", now)

        elif self.stage == "TRACK_RUN_IN":
            # Program live BTR-82A predicted coordinates into STPT 9 at close range (<= 6.8 NM, ~20s
            # pre-release)
            # so TGP NARO FOV gets a crystal-clear close-range POINT track AND SPI stays collinear
            # with ASL!
            btr = snapshot.primary_target("LGB-Target1") if snapshot is not None else None
            pt_trk = bool(avionics and avionics.tgp_is_point_track)
            if self.seq.busy:
                action = self.seq.step(now)
            elif not self._stpt_updated and rng_nm <= 6.8 and btr is not None:
                # Predict BTR-82A position 6.0s ahead (ICP typing ~5.3s + CZ + TMS Up).
                pred_n = btr.north_m + btr.vx_mps * 6.0
                pred_e = btr.east_m + btr.vz_mps * 6.0
                self._aim_n, self._aim_e = pred_n, pred_e
                # Verified Caucasus local projection at WP9 (< 2 m error across entire BTR loop).
                lat0, lon0, n0, e0 = 41.9319272, 41.8634836, -317_737.25, 635_627.06
                dn = pred_n - n0
                de = pred_e - e0
                ca, sa = math.cos(math.radians(5.92)), math.sin(math.radians(5.92))
                dn_geo = dn * ca - de * sa
                de_geo = dn * sa + de * ca
                pred_lat = lat0 + dn_geo / 111_132.0
                pred_lon = lon0 + de_geo / (111_320.0 * math.cos(math.radians(lat0)))
                self._stpt_updated = True
                self._last_slew_t = now
                self.seq.clear()
                self.seq.enqueue_icp_steerpoint_coords(9, pred_lat, pred_lon)
                self.seq.enqueue_mfd_osb(
                    "TGP CZ (snap onto live BTR)", DEV_MFD_RIGHT, 9, settle_s=0.35
                )
                self.seq.enqueue_click(
                    "TGP TMS Up (Point Track BTR)",
                    DEV_HOTAS,
                    CMD_HOTAS_TMS_UP,
                    press_value=1.0,
                    release_value=0.0,
                )
                action = self.seq.step(now)
            elif (
                self._stpt_updated
                and not pt_trk
                and rng_nm <= 5.8
                and now - self._last_slew_t >= 1.4
            ):
                self._last_slew_t = now
                if not self._soi_toggled:
                    self._soi_toggled = True
                    self.seq.enqueue_click(
                        "DMS Down (ensure TGP SOI)",
                        DEV_HOTAS,
                        CMD_HOTAS_DMS_DOWN,
                        press_value=-1.0,
                        release_value=0.0,
                    )
                self.seq.enqueue_click(
                    "TGP TMS Up (Point Track retry)",
                    DEV_HOTAS,
                    CMD_HOTAS_TMS_UP,
                    press_value=1.0,
                    release_value=0.0,
                )
                action = self.seq.step(now)

            # Aim CCRP ground track directly at the active SPI (live BTR when POINT-tracked, else
            # typed STPT 9)
            # with high-precision anti-windup PI trim so FPM sits inside the +/-0.28 deg CCRP ASL
            # release gate!
            aim_n = tn if (pt_trk or self._aim_n is None) else self._aim_n
            aim_e = te if (pt_trk or self._aim_e is None) else self._aim_e
            aim_brg, _ = bearing_and_range_nm(
                telemetry.position_m.x, telemetry.position_m.z, aim_n, aim_e
            )
            if (
                telemetry.velocity_mps is not None
                and math.hypot(telemetry.velocity_mps.x, telemetry.velocity_mps.z) > 30.0
            ):
                actual_trk = (
                    math.degrees(math.atan2(telemetry.velocity_mps.z, telemetry.velocity_mps.x))
                    % 360.0
                )
            else:
                actual_trk = telemetry.heading_deg
            trk_err = angle_diff(aim_brg, actual_trk)
            bank_deg = (
                abs(math.degrees(telemetry.bank_rad)) if telemetry.bank_rad is not None else 0.0
            )
            if rng_nm <= 12.0 and abs(trk_err) <= 3.0 and bank_deg <= 5.0:
                self._track_trim_deg = clamp(self._track_trim_deg + 0.12 * trk_err * dt, -3.5, 3.5)
            desired_hdg = (aim_brg + self._track_trim_deg + clamp(1.5 * trk_err, -2.5, 2.5)) % 360.0

            hdg_err = abs(angle_diff(aim_brg, actual_trk))
            self.reason = (
                f"aligning GBU-12 TGP ({rng_nm:.1f} NM, TTR={sol.time_to_release_s:.1f}s, "
                f"trk_err={trk_err:+.2f}, pt={pt_trk}, stpt_upd={self._stpt_updated})"
            )
            if not self.seq.busy and sol.time_to_release_s <= 7.0 and hdg_err <= 5.0:
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 1.0)
                self._wpn_rel_held = True
                self._release_hdg = telemetry.heading_deg
                self._initial_stores = store_count_matching(telemetry, "GBU-12", "GBU_12")
                self._set_stage(
                    "PICKLE_HOLD",
                    f"holding WPN REL for GBU-12 (TTR {sol.time_to_release_s:.1f}s)",
                    now,
                )

        elif self.stage == "PICKLE_HOLD":
            pt_trk = bool(avionics and avionics.tgp_is_point_track)
            aim_n = tn if (pt_trk or self._aim_n is None) else self._aim_n
            aim_e = te if (pt_trk or self._aim_e is None) else self._aim_e
            aim_brg, _ = bearing_and_range_nm(
                telemetry.position_m.x, telemetry.position_m.z, aim_n, aim_e
            )
            if (
                telemetry.velocity_mps is not None
                and math.hypot(telemetry.velocity_mps.x, telemetry.velocity_mps.z) > 30.0
            ):
                actual_trk = (
                    math.degrees(math.atan2(telemetry.velocity_mps.z, telemetry.velocity_mps.x))
                    % 360.0
                )
            else:
                actual_trk = telemetry.heading_deg
            trk_err = angle_diff(aim_brg, actual_trk)
            desired_hdg = (aim_brg + self._track_trim_deg + clamp(1.5 * trk_err, -2.5, 2.5)) % 360.0
            cur_gbu = store_count_matching(telemetry, "GBU-12", "GBU_12")
            dropped = (
                self._initial_stores is not None
                and cur_gbu is not None
                and cur_gbu < self._initial_stores
            )
            if dropped or sol.time_to_release_s <= -8.0 or (now - (self._stage_t or now)) >= 16.0:
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 0.0)
                self._wpn_rel_held = False
                self._attempts += 1
                self._initial_stores = cur_gbu
                self._set_stage(
                    "LASING",
                    f"GBU-12 away; left 35 deg unmasked lasing ({sol.time_of_fall_s:.0f}s TOF)",
                    now,
                )

        elif self.stage == "LASING":
            # Turn 35 deg LEFT after release and hold wings-level at 290 KCAS so the target stays
            # +35..+95 deg off our RIGHT side — zero masking for the Station 5R Right-Chin TGP!
            desired_hdg = (self._release_hdg - 35.0) % 360.0
            elapsed = now - (self._stage_t or now)
            lase_start = max(2.0, sol.time_of_fall_s - 20.0)
            if elapsed >= lase_start and not self._trigger_held:
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_TRIGGER_1, 1.0)
                self._trigger_held = True
            if elapsed >= sol.time_of_fall_s + 10.0:
                if self._trigger_held:
                    action = CockpitAction(DEV_HOTAS, CMD_HOTAS_TRIGGER_1, 0.0)
                    self._trigger_held = False
                cur_gbu = store_count_matching(telemetry, "GBU-12", "GBU_12")
                if self._attempts < 2 and (cur_gbu is None or cur_gbu > 0):
                    opp = math.radians((brg + 180.0) % 360.0)
                    self._ip_north = tn + 9.5 * NM_M * math.cos(opp)
                    self._ip_east = te + 9.5 * NM_M * math.sin(opp)
                    self._slew_n = 0.0
                    self._slew_e = 0.0
                    self._slew_pulses = 0
                    self._stpt_updated = False
                    self._soi_toggled = False
                    self.seq.clear()
                    self.seq.enqueue_click(
                        "TGP TMS Down (reset for pass 2)",
                        DEV_HOTAS,
                        CMD_HOTAS_TMS_DOWN,
                        press_value=-1.0,
                        release_value=0.0,
                    )
                    self.seq.enqueue_mfd_osb(
                        "TGP CZ (reset to STPT 9)", DEV_MFD_RIGHT, 9, settle_s=0.35
                    )
                    self._set_stage(
                        "REPOSITION",
                        "Flag 17 not set; resetting TGP & re-attacking with 2nd GBU-12",
                        now,
                    )
                else:
                    self._set_stage("DONE", "GBU-12 laser guidance window complete", now)

        cmd = safe_fly_directive(
            self.controller,
            telemetry,
            self.spec,
            heading_deg=desired_hdg,
            altitude_ft=15_000.0,
            airspeed_kts=295.0 if self.stage == "LASING" else 340.0,
            rationale=f"GBU-12 {self.stage} ({rng_nm:.1f} NM)",
            dt=dt,
        )
        return EngagementResult(
            self._attach_action(cmd, action),
            self.stage,
            self.reason,
            self.stage == "DONE",
        )


class Gbu38JdamExecutor(_BaseEngagement):
    """Objective 9 (Flag 18): GBU-38 JDAM PRE release on NEBO EWR at WP10 (STPT 10)."""

    def __init__(self, spec: IqtMissionSpec, controller: FlightController) -> None:
        super().__init__(spec, controller)
        self._cz_sent = False

    def update(
        self,
        telemetry: Telemetry,
        avionics: F16AvionicsState | None,
        snapshot: IqtMissionSnapshot | None,
        *,
        dt: float,
    ) -> EngagementResult:
        assert telemetry.position_m is not None and telemetry.heading_deg is not None
        now = telemetry.model_time
        if self._entered_t is None:
            self._entered_t = now
            self._stage_t = now

        if snapshot is not None and snapshot.flag_passed(FLAG_GBU38):
            action = (
                CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 0.0) if self._wpn_rel_held else None
            )
            self._wpn_rel_held = False
            cmd = safe_fly_directive(
                self.controller,
                telemetry,
                self.spec,
                heading_deg=telemetry.heading_deg,
                altitude_ft=15_000.0,
                airspeed_kts=360.0,
                rationale="GBU-38 passed",
                dt=dt,
            )
            return EngagementResult(
                self._attach_action(cmd, action), "DONE", "Flag 18 GBU-38 JDAM passed", True
            )

        tn, te, _ = self._resolve_target(snapshot, "Target9")
        brg, rng_nm = bearing_and_range_nm(telemetry.position_m.x, telemetry.position_m.z, tn, te)
        action: CockpitAction | None = None
        desired_hdg = brg

        if self.stage == "SETUP":
            self._initial_stores = store_count_matching(telemetry, "GBU-38", "GBU_38")
            self._sms_steps = 0
            self._sms_pwr_clicked = False
            self._mfd_steps = 0
            self._ag_click_sent = False
            self._cz_sent = False
            self.seq.clear()
            self.seq.enqueue_icp_steerpoint(10)  # STPT 10 == WP10 (3.4 m from NEBO EWR!)
            self.seq.enqueue_switch("MASTER ARM ON", DEV_MMC, CMD_MMC_MASTER_ARM, 1.0)
            # If TGP is currently open on Right MFD from GBU-12, snap CZ to clear any BTR slew
            # offset!
            if avionics is not None and "TGP_" in avionics.rmfd_raw.upper():
                self.seq.enqueue_mfd_osb(
                    "TGP CZ (snap SPI to STPT 10)", DEV_MFD_RIGHT, 9, settle_s=0.3
                )
                self._cz_sent = True
            self._set_stage(
                "SELECT_SMS",
                "selecting & verifying GBU-38 JDAM RDY on Right MFD SMS (STPT 10)",
                now,
            )

        elif self.stage == "SELECT_SMS":
            if self.seq.busy:
                action = self.seq.step(now)
            else:
                ag_ok, action = self._ensure_ag_mode(avionics, now)
                if ag_ok:
                    done, action = self._ensure_sms_weapon(
                        avionics,
                        now,
                        mfd_tokens=("GB38", "GBU-38", "GBU38", "SMS_AG_JDAM"),
                        power_on=True,
                        mfd_device=DEV_MFD_RIGHT,
                    )
                    if done:
                        self._set_stage(
                            "INGRESS", f"flying into GBU-38 PRE LAR ({rng_nm:.1f} NM)", now
                        )

        elif self.stage == "INGRESS":
            rmfd_up = (avionics.rmfd_raw if avionics is not None else "").upper()
            jdam_ready = (
                True
                if (avionics is None or not avionics.rmfd_raw)
                else (
                    "WEAPON_STATUS_TOP=RDY" in rmfd_up
                    or "WEAPON_STATUS_BOTTOM=RDY" in rmfd_up
                    or ("ALN" not in rmfd_up and "NOT RDY" not in rmfd_up and "OFF" not in rmfd_up)
                )
            )
            stpt_ok = (
                avionics.active_steerpoint == 10
                if (avionics is not None and avionics.ded_raw)
                else True
            )
            if not stpt_ok and not self.seq.busy:
                self.seq.enqueue_icp_steerpoint(10)
            if self.seq.busy:
                action = self.seq.step(now)
            hdg_err = abs(angle_diff(brg, telemetry.heading_deg))
            self.reason = (
                f"flying into GBU-38 PRE LAR ({rng_nm:.1f} NM, rdy={jdam_ready}, stpt_ok={stpt_ok})"
            )
            # Orbit outside LAR if JDAM is still finishing GPS alignment (< 45s cap).
            if not jdam_ready and rng_nm < 7.0 and (now - (self._stage_t or now)) < 45.0:
                desired_hdg = (brg + 120.0) % 360.0
            # At 16,000 ft / 380 KCAS, GBU-38 PRE LAR is ~7.5 NM -> 1.5 NM.
            elif not self.seq.busy and rng_nm <= 6.2 and hdg_err <= 8.0 and stpt_ok:
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 1.0)
                self._wpn_rel_held = True
                self._initial_stores = store_count_matching(telemetry, "GBU-38", "GBU_38")
                self._set_stage("RELEASE", f"releasing GBU-38 JDAM at {rng_nm:.1f} NM", now)

        elif self.stage == "RELEASE":
            elapsed = now - (self._stage_t or now)
            cur_38 = store_count_matching(telemetry, "GBU-38", "GBU_38")
            dropped = (
                self._initial_stores is not None
                and cur_38 is not None
                and cur_38 < self._initial_stores
            )
            if dropped or elapsed >= 3.5:
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 0.0)
                self._wpn_rel_held = False
                self._set_stage(
                    "IMPACT_WAIT", "GBU-38 gliding to NEBO EWR; monitoring Flag 18", now
                )

        elif self.stage == "IMPACT_WAIT" and now - (self._stage_t or now) >= 45.0:
            self._set_stage("DONE", "GBU-38 impact window elapsed", now)

        cmd = safe_fly_directive(
            self.controller,
            telemetry,
            self.spec,
            heading_deg=desired_hdg,
            altitude_ft=16_000.0,
            airspeed_kts=380.0,
            rationale=f"GBU-38 {self.stage} ({rng_nm:.1f} NM)",
            dt=dt,
        )
        return EngagementResult(
            self._attach_action(cmd, action),
            self.stage,
            self.reason,
            self.stage == "DONE",
        )


class Agm65MaverickExecutor(_BaseEngagement):
    """Objective 10 (Flag 19): PRE WPN-SOI AGM-65G (HOC -> AREA Force Correlate) vs Shilka WP11."""

    def __init__(self, spec: IqtMissionSpec, controller: FlightController) -> None:
        super().__init__(spec, controller)
        self._last_lock_t = -1e9
        self._last_soi_t = -1e9
        self._rifle_cooldown_t = -1e9
        self._uncage_sent = False
        self._fov_zoomed = False
        self._area_clicks = 0
        self._attempts = 0
        self._hdg_trim_deg = 0.0
        self._stpt11_updated = False
        self._ip_north = 0.0
        self._ip_east = 0.0

    def update(
        self,
        telemetry: Telemetry,
        avionics: F16AvionicsState | None,
        snapshot: IqtMissionSnapshot | None,
        *,
        dt: float,
    ) -> EngagementResult:
        assert telemetry.position_m is not None and telemetry.heading_deg is not None
        now = telemetry.model_time
        if self._entered_t is None:
            self._entered_t = now
            self._stage_t = now

        if snapshot is not None and snapshot.flag_passed(FLAG_AGM65):
            action = (
                CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 0.0) if self._wpn_rel_held else None
            )
            self._wpn_rel_held = False
            cmd = safe_fly_directive(
                self.controller,
                telemetry,
                self.spec,
                heading_deg=220.0,
                altitude_ft=12_000.0,
                airspeed_kts=360.0,
                rationale="AGM-65 passed",
                dt=dt,
            )
            return EngagementResult(
                self._attach_action(cmd, action), "DONE", "Flag 19 AGM-65 Maverick passed", True
            )

        tn, te, _ = self._resolve_target(snapshot, "Target10")
        brg, rng_nm = bearing_and_range_nm(telemetry.position_m.x, telemetry.position_m.z, tn, te)
        alt_ft = telemetry.altitude_ft or 8_000.0
        action: CockpitAction | None = None
        desired_hdg = brg

        if self.stage == "SETUP":
            self._initial_stores = store_count_matching(telemetry, "AGM-65", "AGM_65", "MAV")
            self._sms_steps = 0
            self._sms_pwr_clicked = False
            self._mfd_steps = 0
            self._ag_click_sent = False
            self._uncage_sent = False
            self._fov_zoomed = False
            self._area_clicks = 0
            self._attempts = 0
            self._last_lock_t = -1e9
            self._last_soi_t = -1e9
            self._rifle_cooldown_t = -1e9
            self._stpt11_updated = False
            self.seq.clear()
            self.seq.enqueue_icp_steerpoint(11)  # STPT 11 == WP11 (4.3 m from stationary Shilka)
            self.seq.enqueue_switch("MASTER ARM ON", DEV_MMC, CMD_MMC_MASTER_ARM, 1.0)
            self._set_stage(
                "SELECT_SMS", "selecting & powering AGM-65G on Right MFD SMS (STPT 11)", now
            )

        elif self.stage == "SELECT_SMS":
            if self.seq.busy:
                action = self.seq.step(now)
            else:
                ag_ok, action = self._ensure_ag_mode(avionics, now)
                if ag_ok:
                    # Do NOT blindly toggle OSB 7 (PWR) here — Sortie2PrepowerExecutor already
                    # powered
                    # AGM-65G ON and clicking OSB 7 during 3-min cooldown toggles power back OFF!
                    # Instead, we verify real seeker power closed-loop on the Left MFD WPN page
                    # below.
                    done, action = self._ensure_sms_weapon(
                        avionics,
                        now,
                        mfd_tokens=("AG65", "AGM-65", "MAV", "SMS_AG_MAV"),
                        power_on=False,
                        mfd_device=DEV_MFD_RIGHT,
                    )
                    if done:
                        rmfd_up = (avionics.rmfd_raw if avionics is not None else "").upper()
                        # AGM-65G defaults to VIS on DCS F-16C! Must switch OSB 2 -> PRE so seeker
                        # slaves to STPT 11.
                        if (
                            rmfd_up
                            and ("TEXT=VIS" in rmfd_up or "TEXT=BORE" in rmfd_up)
                            and "TEXT=PRE" not in rmfd_up
                            and self._mfd_steps < 3
                        ):
                            if now - self._last_mfd_step_t >= 0.9:
                                self._last_mfd_step_t = now
                                self._mfd_steps += 1
                                self.seq.enqueue_mfd_osb(
                                    "AGM-65G cycle -> PRE (OSB 2)", DEV_MFD_RIGHT, 2, settle_s=0.35
                                )
                                action = self.seq.step(now)
                        else:
                            self._mfd_steps = 0
                            self._set_stage(
                                "OPEN_WPN", "opening WPN Maverick page on Left MFD", now
                            )

        elif self.stage == "OPEN_WPN":
            wpn_ok, action = self._ensure_mfd_page(
                avionics,
                now,
                mfd_device=DEV_MFD_LEFT,
                page_name="WPN",
                menu_osb=18,
                page_markers=(
                    "MAV_",
                    "NOT TIMED OUT",
                    "WPN_OFF_",
                    "PB_MENU_LABEL_BLACK_PB_14=WPN",
                    "PB_MENU_LABEL_BLACK_PB_13=WPN",
                    "PB_MENU_LABEL_BLACK_PB_12=WPN",
                ),
            )
            if wpn_ok:
                self._mfd_steps = 0
                self.seq.clear()
                self.seq.enqueue_click(
                    "Uncage AGM-65G",
                    DEV_HOTAS,
                    CMD_HOTAS_UNCAGE,
                    press_value=1.0,
                    release_value=0.0,
                )
                # Per ED F-16C Manual pp. 622 & 631: PRE mode slaves seeker directly to STPT 11;
                # make Left MFD (WPN) SOI so TMS Up locks target directly without TGP boresight
                # error.
                lmfd_up = (avionics.lmfd_raw if avionics is not None else "").upper()
                if not lmfd_up or "NOT SOI" in lmfd_up:
                    self.seq.enqueue_click(
                        "DMS Down (WPN SOI)",
                        DEV_HOTAS,
                        CMD_HOTAS_DMS_DOWN,
                        press_value=-1.0,
                        release_value=0.0,
                    )
                self._uncage_sent = True
                self._set_stage(
                    "CONFIG", "uncaging AGM-65G & setting WPN SOI in PRE mode on STPT 11", now
                )

        elif self.stage == "CONFIG":
            action = self.seq.step(now)
            if not self.seq.busy:
                # Must be level near 8,000 ft with >= 7.8 NM run-in (after GBU-38 at 16,000 ft we
                # are too high!).
                if rng_nm < 7.8 or (rng_nm < 12.0 and alt_ft > 10_500.0):
                    opp = math.radians((brg + 180.0) % 360.0)
                    self._ip_north = tn + 10.5 * NM_M * math.cos(opp)
                    self._ip_east = te + 10.5 * NM_M * math.sin(opp)
                    self._set_stage(
                        "REPOSITION",
                        (
                            "extending to 10.5 NM IP & descending to 8,000 ft "
                            f"({rng_nm:.1f} NM, {alt_ft:.0f} ft)"
                        ),
                        now,
                    )
                else:
                    self._set_stage(
                        "HANDOFF",
                        f"rolling in on Shilka for AGM-65G PRE lock ({rng_nm:.1f} NM)",
                        now,
                    )

        elif self.stage == "REPOSITION":
            lmfd_up = (avionics.lmfd_raw if avionics is not None else "").upper()
            rmfd_up = (avionics.rmfd_raw if avionics is not None else "").upper()
            wpn_off = "WPN_OFF_" in lmfd_up or "LABEL_OFF=OFF" in lmfd_up
            cooling = "NOT TIMED OUT" in lmfd_up
            if self.seq.busy:
                action = self.seq.step(now)
            elif (
                wpn_off
                and ("AG65" in rmfd_up or "SMS_AG_MAV" in rmfd_up)
                and now - self._last_mfd_step_t >= 2.2
            ):
                self._last_mfd_step_t = now
                self.seq.enqueue_mfd_osb(
                    "AGM-65G PWR ON (Right MFD OSB 7)", DEV_MFD_RIGHT, 7, settle_s=0.4
                )
                action = self.seq.step(now)
            ip_brg, ip_rng = bearing_and_range_nm(
                telemetry.position_m.x, telemetry.position_m.z, self._ip_north, self._ip_east
            )
            desired_hdg = ip_brg
            self.reason = (
                f"extending to 10.5 NM IP ({rng_nm:.1f} NM, {alt_ft:.0f} ft -> 8,000 ft, "
                f"wpn_off={wpn_off}, cooling={cooling})"
            )
            if (
                (ip_rng <= 1.2 or rng_nm >= 9.8)
                and alt_ft <= 9_500.0
                and not wpn_off
                and not cooling
            ):
                self._set_stage(
                    "HANDOFF", "rolling in on Shilka at 8,000 ft for AGM-65G PRE lock", now
                )

        elif self.stage == "HANDOFF":
            lmfd_up = (avionics.lmfd_raw if avionics is not None else "").upper()
            rmfd_up = (avionics.rmfd_raw if avionics is not None else "").upper()
            wpn_off = "WPN_OFF_" in lmfd_up or "LABEL_OFF=OFF" in lmfd_up
            cooling = "NOT TIMED OUT" in lmfd_up
            wpn_is_soi = (not lmfd_up) or (not wpn_off and "NOT SOI" not in lmfd_up)
            in_area_mode = "TEXT=AREA" in lmfd_up
            signed_hdg_err = angle_diff(brg, telemetry.heading_deg)
            hdg_err = abs(signed_hdg_err)
            # Slowly trim out Sortie 2's right-wing asymmetry (GBU-12 + AGM-65G = ~1,210 lbs) so the
            # nose
            # centers on STPT 11 well before 6.8 NM and HOC centroid lock fires on the very first
            # pass!
            if hdg_err <= 22.0:
                self._hdg_trim_deg = clamp(
                    self._hdg_trim_deg + clamp(signed_hdg_err, -8.0, 8.0) * 0.18 * dt,
                    -14.0,
                    14.0,
                )
            desired_hdg = (brg + self._hdg_trim_deg) % 360.0

            if (wpn_off or cooling) and rng_nm < 7.5:
                opp = math.radians((brg + 180.0) % 360.0)
                self._ip_north = tn + 10.5 * NM_M * math.cos(opp)
                self._ip_east = te + 10.5 * NM_M * math.sin(opp)
                self._set_stage(
                    "REPOSITION",
                    (
                        f"AGM-65G warming up (wpn_off={wpn_off}, cooling={cooling}); "
                        "holding at 10.5 NM IP"
                    ),
                    now,
                )
            elif rng_nm < 4.0:
                self._attempts += 1
                self._area_clicks = 0
                self._last_lock_t = -1e9
                if self._attempts >= 3:
                    self._set_stage("DONE", "AGM-65G max passes reached", now)
                else:
                    opp = math.radians((brg + 180.0) % 360.0)
                    self._ip_north = tn + 10.5 * NM_M * math.cos(opp)
                    self._ip_east = te + 10.5 * NM_M * math.sin(opp)
                    self._set_stage(
                        "REPOSITION",
                        (
                            f"inside min range without launch (pass {self._attempts}); "
                            "re-extending to 10.5 NM IP"
                        ),
                        now,
                    )
            elif self.seq.busy:
                action = self.seq.step(now)
            elif (
                wpn_off
                and ("AG65" in rmfd_up or "SMS_AG_MAV" in rmfd_up)
                and now - self._last_mfd_step_t >= 2.2
            ):
                self._last_mfd_step_t = now
                self.seq.enqueue_mfd_osb(
                    "AGM-65G PWR ON (Right MFD OSB 7)", DEV_MFD_RIGHT, 7, settle_s=0.4
                )
                action = self.seq.step(now)
            elif not wpn_off and not cooling and not wpn_is_soi and now - self._last_soi_t >= 1.2:
                self._last_soi_t = now
                self.seq.enqueue_click(
                    "DMS Down (make WPN SOI)",
                    DEV_HOTAS,
                    CMD_HOTAS_DMS_DOWN,
                    press_value=-1.0,
                    release_value=0.0,
                )
                action = self.seq.step(now)
            elif (
                not self._stpt11_updated
                and not wpn_off
                and not cooling
                and 5.0 <= rng_nm <= 9.5
                and snapshot is not None
            ):
                shilka = snapshot.primary_target("Target10")
                stpt11 = self.spec.steerpoints[11]
                if (
                    shilka is not None
                    and math.hypot(shilka.north_m - stpt11.north_m, shilka.east_m - stpt11.east_m)
                    > 25.0
                ):
                    pred_n = shilka.north_m + shilka.vx_mps * 6.0
                    pred_e = shilka.east_m + shilka.vz_mps * 6.0
                    lat0, lon0, n0, e0 = 42.0782931, 42.0710334, -299_649.1, 651_117.4
                    dn, de = pred_n - n0, pred_e - e0
                    ca, sa = math.cos(math.radians(5.92)), math.sin(math.radians(5.92))
                    pred_lat = lat0 + (dn * ca - de * sa) / 111_132.0
                    pred_lon = lon0 + (dn * sa + de * ca) / (
                        111_320.0 * math.cos(math.radians(lat0))
                    )
                    self._stpt11_updated = True
                    self.seq.clear()
                    self.seq.enqueue_icp_steerpoint_coords(11, pred_lat, pred_lon)
                    action = self.seq.step(now)
                else:
                    self._stpt11_updated = True
            elif (
                not self._fov_zoomed
                and not wpn_off
                and not cooling
                and wpn_is_soi
                and rng_nm <= 9.0
            ):
                self._fov_zoomed = True
                self.seq.enqueue_mfd_osb("WPN narrow FOV (OSB 3)", DEV_MFD_LEFT, 3, settle_s=0.35)
                action = self.seq.step(now)
            elif (
                not wpn_off
                and not cooling
                and wpn_is_soi
                and rng_nm <= 4.5
                and not in_area_mode
                and self._area_clicks < 3
                and now - self._last_mfd_step_t >= 0.9
            ):
                # Per ED F-16C Manual p. 631: reserve AREA Force Correlate as last-resort fallback
                # below 4.5 NM
                # so HOC vehicle centroid lock gets full priority from 6.8 NM down to 4.6 NM!
                self._last_mfd_step_t = now
                self._area_clicks += 1
                self._last_lock_t = -1e9
                self.seq.enqueue_mfd_osb(
                    "WPN Polarity -> AREA Force Correlate (OSB 7)", DEV_MFD_LEFT, 7, settle_s=0.35
                )
                action = self.seq.step(now)
            elif (
                not wpn_off
                and not cooling
                and wpn_is_soi
                and 4.1 <= rng_nm <= 6.8
                and hdg_err <= 14.0
                and now - self._last_lock_t >= 1.6
            ):
                self._last_lock_t = now
                self.seq.enqueue_click(
                    "WPN TMS Up (lock AGM-65G seeker)",
                    DEV_HOTAS,
                    CMD_HOTAS_TMS_UP,
                    press_value=1.0,
                    release_value=0.0,
                )
                action = self.seq.step(now)
            elif (
                not wpn_off
                and not cooling
                and wpn_is_soi
                and 4.1 <= rng_nm <= 6.8
                and hdg_err <= 14.0
                and self._last_lock_t > 0.0
                and now - self._last_lock_t >= 0.45
                and now - self._rifle_cooldown_t >= 1.6
            ):
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 1.0)
                self._wpn_rel_held = True
                self._initial_stores = store_count_matching(telemetry, "AGM-65", "AGM_65", "MAV")
                self._set_stage(
                    "RIFLE",
                    f"Rifle AGM-65G at {rng_nm:.1f} NM (alt={alt_ft:.0f} ft, area={in_area_mode})",
                    now,
                )

            if self.stage == "HANDOFF":
                self.reason = (
                    f"AGM-65G PRE lock ({rng_nm:.1f} NM, alt={alt_ft:.0f} ft, "
                    f"wpn_off={wpn_off}, cool={cooling}, soi={wpn_is_soi}, "
                    f"area={in_area_mode}, hdg_err={hdg_err:.1f})"
                )

        elif self.stage == "RIFLE":
            elapsed = now - (self._stage_t or now)
            cur_mav = store_count_matching(telemetry, "AGM-65", "AGM_65", "MAV")
            fired = (
                self._initial_stores is not None
                and cur_mav is not None
                and cur_mav < self._initial_stores
            )
            offline_sim = self._initial_stores is None and elapsed >= 0.6
            if fired or offline_sim:
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 0.0)
                self._wpn_rel_held = False
                self._set_stage(
                    "EGRESS", "AGM-65G away (rail cleared); breaking SW toward Batumi", now
                )
            elif elapsed >= 1.1:
                # Missile stayed on rail (no seeker lock yet) — release WPN REL and retry lock/AREA!
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 0.0)
                self._wpn_rel_held = False
                self._rifle_cooldown_t = now
                self._last_lock_t = -1e9
                self._set_stage(
                    "HANDOFF", f"AGM-65G still on rail at {rng_nm:.1f} NM; retrying lock", now
                )

        elif self.stage == "EGRESS":
            desired_hdg = 220.0
            if now - (self._stage_t or now) >= 35.0:
                self._set_stage("DONE", "AGM-65G impact window elapsed", now)

        # 8,000 ft puts the Shilka at ~-12 deg depression at 6 NM (center of Maverick's gimbal
        # keyhole).
        cmd = safe_fly_directive(
            self.controller,
            telemetry,
            self.spec,
            heading_deg=desired_hdg,
            altitude_ft=8_000.0,
            airspeed_kts=330.0,
            rationale=f"AGM-65 {self.stage} ({rng_nm:.1f} NM)",
            dt=dt,
        )
        return EngagementResult(
            self._attach_action(cmd, action),
            self.stage,
            self.reason,
            self.stage == "DONE",
        )
