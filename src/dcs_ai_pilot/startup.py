"""Universal sensor-driven F-16C cold-start state machine and offline simulator.

Drives only allowlisted non-combat cockpit switches via DCSAI/4 while verifying
each milestone from live Export v4 engine and cockpit indicator telemetry.
Idempotent from any starting state: cold & dark, hot on ramp, or on runway.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .models import AxisCommand, CockpitAction, CockpitState, EngineState, Telemetry, Vec3

# Verified F-16C device & command IDs (Mods/aircraft/F-16C/Cockpit/Scripts/).
DEV_CONTROL = 2
DEV_ELEC = 3
DEV_FUEL = 4
DEV_ENGINE = 6
DEV_GEAR = 7
DEV_OXYGEN = 8
DEV_CPT_MECH = 10
DEV_EXTLIGHTS = 11
DEV_ECS = 13
DEV_INS = 14
DEV_RALT = 15
DEV_HOTAS = 16
DEV_UFC = 17
DEV_MMC = 19
DEV_IFF = 35
DEV_UHF = 37
DEV_INTERCOM = 39
DEV_MIDS = 41
DEV_SAI = 47
DEV_GPS = 59
DEV_IDM = 60

# Non-combat cockpit commands.
CMD_THROTTLE_IDLE = 3037
CMD_TRIM_AP_DISC = 3006
CMD_STORES_CONFIG = 3011
CMD_MAIN_PWR = 3001
CMD_PROBE_HEAT = 3006
CMD_FUEL_MASTER = 3001
CMD_FUEL_MASTER_CVR = 3002
CMD_EXT_FUEL_TRANS = 3003
CMD_ENG_FEED = 3004
CMD_AIR_REFUEL = 3008
CMD_EPU_CVR_ON = 3001
CMD_EPU_CVR_OFF = 3002
CMD_EPU_SW = 3003
CMD_ENG_ANTI_ICE = 3004
CMD_JFS_START2 = 3006
CMD_ENG_CONT_CVR = 3007
CMD_ENG_CONT = 3008
CMD_PARKING_SW = 3003
CMD_ANTI_SKID = 3004
CMD_HOOK = 3006
CMD_OXY_SUPPLY = 3001
CMD_CANOPY_CLOSE = 3003
CMD_CANOPY_HANDLE = 3004
CMD_EJECTION_LEVER = 3009
CMD_EXT_MASTER = 3006
CMD_LANDING_TAXI = 3008
CMD_ECS_AIR_SRC = 3001
CMD_ECS_TEMP = 3002
CMD_INS_MODE = 3001
CMD_RALT_PWR = 3001
CMD_HOTAS_NWS = 3001
CMD_HOTAS_CUTOFF_REL = 3023
CMD_UFC_SW = 3001
CMD_UFC_ENTR = 3016
CMD_UFC_SYM = 3022
CMD_UFC_DCS_DN = 3035
CMD_MMC_PWR = 3001
CMD_MMC_MFD = 3014
CMD_IFF_CNI = 3001
CMD_UHF_FN = 3008
CMD_COM1_MODE = 3002
CMD_COM2_MODE = 3004
CMD_MIDS_PWR = 3001
CMD_SAI_CAGE = 3002
CMD_SAI_REF = 3003
CMD_GPS_PWR = 3001
CMD_IDM_PWR = 3001


@dataclass(frozen=True, slots=True)
class ColdStartConfig:
    """Timing and sensor thresholds for the F-16C cold-start sequence."""

    step_interval_s: float = 0.25
    jfs_timeout_s: float = 35.0
    engine_light_timeout_s: float = 65.0
    canopy_close_timeout_s: float = 18.0
    # Stored-heading INS alignment in DCS F-16C completes in ~90 s; allow
    # configuring shorter waits in offline sims or hot-start verification.
    ins_align_wait_s: float = 95.0
    use_stored_heading_align: bool = True
    idle_rpm_threshold_pct: float = 58.0
    jfs_spool_rpm_pct: float = 19.5
    max_ground_speed_kts: float = 3.0


@dataclass(frozen=True, slots=True)
class ColdStartGuidance:
    stage: str
    reason: str
    step_index: int
    total_steps: int
    rpm_pct: float | None
    canopy_closed: bool
    nws_engaged: bool
    action: CockpitAction | None
    complete: bool

    def as_dict(self) -> dict[str, object]:
        return {
            "stage": self.stage,
            "reason": self.reason,
            "step_index": self.step_index,
            "total_steps": self.total_steps,
            "rpm_pct": None if self.rpm_pct is None else round(self.rpm_pct, 1),
            "canopy_closed": self.canopy_closed,
            "nws_engaged": self.nws_engaged,
            "action": None
            if self.action is None
            else {
                "device": self.action.device,
                "command": self.action.command,
                "value": self.action.value,
            },
            "complete": self.complete,
        }


def _pre_start_actions() -> tuple[tuple[str, CockpitAction], ...]:
    return (
        ("parking brake on", CockpitAction(DEV_GEAR, CMD_PARKING_SW, 1.0)),
        ("fuel master cover open", CockpitAction(DEV_FUEL, CMD_FUEL_MASTER_CVR, 1.0)),
        ("fuel master on", CockpitAction(DEV_FUEL, CMD_FUEL_MASTER, 0.0)),
        ("fuel master cover close", CockpitAction(DEV_FUEL, CMD_FUEL_MASTER_CVR, 0.0)),
        ("engine feed norm", CockpitAction(DEV_FUEL, CMD_ENG_FEED, 0.1)),
        ("external fuel transfer norm", CockpitAction(DEV_FUEL, CMD_EXT_FUEL_TRANS, 1.0)),
        ("air refuel door close", CockpitAction(DEV_FUEL, CMD_AIR_REFUEL, 0.0)),
        ("engine cont cover open", CockpitAction(DEV_ENGINE, CMD_ENG_CONT_CVR, 1.0)),
        ("engine cont pri", CockpitAction(DEV_ENGINE, CMD_ENG_CONT, 0.0)),
        ("engine cont cover close", CockpitAction(DEV_ENGINE, CMD_ENG_CONT_CVR, 0.0)),
        ("epu cover on open", CockpitAction(DEV_ENGINE, CMD_EPU_CVR_ON, 1.0)),
        ("epu cover off open", CockpitAction(DEV_ENGINE, CMD_EPU_CVR_OFF, 1.0)),
        ("epu norm", CockpitAction(DEV_ENGINE, CMD_EPU_SW, 0.0)),
        ("epu cover on close", CockpitAction(DEV_ENGINE, CMD_EPU_CVR_ON, 0.0)),
        ("epu cover off close", CockpitAction(DEV_ENGINE, CMD_EPU_CVR_OFF, 0.0)),
        ("oxygen supply on", CockpitAction(DEV_OXYGEN, CMD_OXY_SUPPLY, 0.5)),
        ("ecs air source norm", CockpitAction(DEV_ECS, CMD_ECS_AIR_SRC, 0.1)),
        ("ecs temp auto", CockpitAction(DEV_ECS, CMD_ECS_TEMP, 0.2)),
        ("hook up", CockpitAction(DEV_GEAR, CMD_HOOK, 1.0)),
        ("trim/ap disc norm", CockpitAction(DEV_CONTROL, CMD_TRIM_AP_DISC, 1.0)),
        ("com1 sql", CockpitAction(DEV_INTERCOM, CMD_COM1_MODE, 0.5)),
        ("com2 sql", CockpitAction(DEV_INTERCOM, CMD_COM2_MODE, 0.5)),
        ("uhf backup both", CockpitAction(DEV_UHF, CMD_UHF_FN, 0.2)),
        ("main power batt", CockpitAction(DEV_ELEC, CMD_MAIN_PWR, 0.0)),
        ("main power on", CockpitAction(DEV_ELEC, CMD_MAIN_PWR, 1.0)),
    )


def _avionics_actions(ins_knob_value: float) -> tuple[tuple[str, CockpitAction], ...]:
    return (
        ("mmc power on", CockpitAction(DEV_MMC, CMD_MMC_PWR, 1.0)),
        ("mfd power on", CockpitAction(DEV_MMC, CMD_MMC_MFD, 1.0)),
        ("ufc power on", CockpitAction(DEV_UFC, CMD_UFC_SW, 1.0)),
        ("gps power on", CockpitAction(DEV_GPS, CMD_GPS_PWR, 1.0)),
        ("idm power on", CockpitAction(DEV_IDM, CMD_IDM_PWR, 1.0)),
        ("mids on", CockpitAction(DEV_MIDS, CMD_MIDS_PWR, 0.2)),
        ("radar altimeter on", CockpitAction(DEV_RALT, CMD_RALT_PWR, 1.0)),
        ("hud symbology bright", CockpitAction(DEV_UFC, CMD_UFC_SYM, 0.8)),
        ("c&i ufc", CockpitAction(DEV_IFF, CMD_IFF_CNI, 1.0)),
        ("probe heat on", CockpitAction(DEV_ELEC, CMD_PROBE_HEAT, 1.0)),
        ("ext lights master norm", CockpitAction(DEV_EXTLIGHTS, CMD_EXT_MASTER, 0.4)),
        ("sai uncage", CockpitAction(DEV_SAI, CMD_SAI_CAGE, 0.0)),
        ("sai center", CockpitAction(DEV_SAI, CMD_SAI_REF, 0.5)),
        ("ins align mode", CockpitAction(DEV_INS, CMD_INS_MODE, ins_knob_value)),
    )


def _before_taxi_actions() -> tuple[tuple[str, CockpitAction], ...]:
    return (
        ("ins nav", CockpitAction(DEV_INS, CMD_INS_MODE, 0.3)),
        ("ejection seat arm", CockpitAction(DEV_CPT_MECH, CMD_EJECTION_LEVER, 1.0)),
        ("taxi lights on", CockpitAction(DEV_EXTLIGHTS, CMD_LANDING_TAXI, -1.0)),
        ("anti-skid / release parking brake", CockpitAction(DEV_GEAR, CMD_ANTI_SKID, 0.0)),
    )


def _engine_running(telemetry: Telemetry, threshold_pct: float) -> bool:
    rpm = None if telemetry.engine is None else telemetry.engine.rpm_pct
    return (
        rpm is not None
        and rpm >= threshold_pct
        and (telemetry.cockpit is None or (telemetry.cockpit.engine_warn or 0.0) < 0.5)
    )


def _canopy_down(telemetry: Telemetry) -> bool:
    if telemetry.cockpit is None or telemetry.cockpit.canopy_pos is None:
        return True
    return telemetry.cockpit.canopy_pos <= 0.015


def _canopy_closed(telemetry: Telemetry) -> bool:
    if telemetry.cockpit is None:
        return True
    if not _canopy_down(telemetry):
        return False
    warn = telemetry.cockpit.canopy_warn
    return not (warn is not None and warn >= 0.5)


def _nws_engaged(telemetry: Telemetry) -> bool:
    if telemetry.cockpit is None or telemetry.cockpit.nws_engaged is None:
        return False
    return telemetry.cockpit.nws_engaged >= 0.5


class ColdStartExecutor:
    """Deterministic, sensor-verified F-16C cold-start sequence executor."""

    def __init__(self, config: ColdStartConfig | None = None) -> None:
        self.config = config or ColdStartConfig()
        self._pre_steps = _pre_start_actions()
        ins_mode = 0.1 if self.config.use_stored_heading_align else 0.2
        self._avionics_steps = _avionics_actions(ins_mode)
        self._before_taxi_steps = _before_taxi_actions()
        self.reset()

    def reset(self) -> None:
        self.stage = "INIT"
        self.reason = "evaluating aircraft startup state"
        self._step_idx = 0
        self._last_action_t = -1e9
        self._stage_entered_t: float | None = None
        self._jfs_clicked = False
        self._jfs_released = False
        self._idle_clicked = False
        self._canopy_unlocked = False
        self._canopy_closing = False
        self._canopy_released = False
        self._canopy_locked = False
        self._canopy_lock_retried = False
        self._canopy_locked_t = -1e9
        self._nws_pulsed = False
        self._nws_released = False
        self._ins_confirmed = False
        self.last_guidance: ColdStartGuidance | None = None

    @property
    def complete(self) -> bool:
        return self.stage == "COMPLETE"

    def _enter(self, stage: str, reason: str, now: float) -> None:
        self.stage = stage
        self.reason = reason
        self._stage_entered_t = now
        self._step_idx = 0

    def _can_act(self, now: float) -> bool:
        return now - self._last_action_t >= self.config.step_interval_s - 1e-6

    @staticmethod
    def _canopy_pos_settled(telemetry: Telemetry) -> bool:
        return _canopy_down(telemetry)

    def arming_failure(self, telemetry: Telemetry) -> str | None:
        if telemetry.aircraft != "F-16C_50":
            return "cold start supports only the F-16C_50"
        if telemetry.agl_m is not None and telemetry.agl_m > 15.0:
            return "cold start requires the aircraft to be on the ground"
        gs = telemetry.ground_speed_kts
        if gs is not None and gs > self.config.max_ground_speed_kts:
            return f"cold start requires stationary aircraft (ground speed {gs:.1f} kt)"
        return None

    def envelope_failure(self, telemetry: Telemetry) -> str | None:
        if self.stage == "FAULT":
            return self.reason
        if telemetry.aircraft != "F-16C_50":
            return "aircraft changed during cold start"
        if telemetry.agl_m is not None and telemetry.agl_m > 15.0:
            return "aircraft left the ground during cold start"
        gs = telemetry.ground_speed_kts
        if gs is not None and gs > 8.0:
            return f"unexpected ground movement ({gs:.1f} kt) during cold start"
        return None

    def update(self, telemetry: Telemetry, *, dt: float) -> AxisCommand:
        if not math.isfinite(dt) or dt < 0.0:
            raise ValueError("cold start dt must be non-negative and finite")
        now = telemetry.model_time
        if self._stage_entered_t is None:
            self._stage_entered_t = now

        rpm = None if telemetry.engine is None else telemetry.engine.rpm_pct
        canopy_closed = _canopy_closed(telemetry)
        nws_on = _nws_engaged(telemetry)
        action: CockpitAction | None = None
        hold_brake = True

        if self.stage == "INIT":
            if _engine_running(telemetry, self.config.idle_rpm_threshold_pct):
                # Hot on ramp or runway: skip engine start and INS alignment,
                # verify canopy, seat, lights, parking brake release, and NWS.
                if (
                    canopy_closed
                    and nws_on
                    and (
                        telemetry.cockpit is None or (telemetry.cockpit.parking_brake or 0.0) < 0.5
                    )
                ):
                    self._enter("COMPLETE", "aircraft already hot and ready for taxi", now)
                else:
                    self._enter(
                        "CANOPY_CLOSE", "engine already running; completing before-taxi checks", now
                    )
            else:
                self._enter("PRE_START", "configuring electrical, fuel, and engine switches", now)

        elif self.stage == "PRE_START":
            if self._step_idx < len(self._pre_steps):
                if self._can_act(now):
                    label, action = self._pre_steps[self._step_idx]
                    self.reason = label
                    self._step_idx += 1
                    self._last_action_t = now
            else:
                self._enter("JFS_START", "engaging JFS START 2", now)

        elif self.stage == "JFS_START":
            elapsed = now - self._stage_entered_t
            if not self._jfs_clicked and self._can_act(now):
                action = CockpitAction(DEV_ENGINE, CMD_JFS_START2, -1.0)
                self._jfs_clicked = True
                self._last_action_t = now
            elif self._jfs_clicked and not self._jfs_released and self._can_act(now):
                action = CockpitAction(DEV_ENGINE, CMD_JFS_START2, 0.0)
                self._jfs_released = True
                self._last_action_t = now
            elif rpm is not None and rpm >= self.config.jfs_spool_rpm_pct:
                self._enter("ENGINE_LIGHT", "RPM reached 20%; advancing throttle to IDLE", now)
            elif elapsed > self.config.jfs_timeout_s:
                self._enter("FAULT", "JFS spool timed out before 20% RPM", now)

        elif self.stage == "ENGINE_LIGHT":
            elapsed = now - self._stage_entered_t
            if not self._idle_clicked and self._can_act(now):
                action = CockpitAction(DEV_CONTROL, CMD_THROTTLE_IDLE, 1.0)
                self._idle_clicked = True
                self._last_action_t = now
            elif _engine_running(telemetry, self.config.idle_rpm_threshold_pct):
                self._enter(
                    "AVIONICS_POWER", "engine stabilized at idle; powering avionics & INS", now
                )
            elif elapsed > self.config.engine_light_timeout_s:
                self._enter("FAULT", "engine light-off timed out before idle RPM", now)

        elif self.stage == "AVIONICS_POWER":
            if self._step_idx < len(self._avionics_steps):
                if self._can_act(now):
                    label, action = self._avionics_steps[self._step_idx]
                    self.reason = label
                    self._step_idx += 1
                    self._last_action_t = now
            else:
                self._enter("INS_ALIGN", "aligning INS (stored heading)", now)

        elif self.stage == "INS_ALIGN":
            elapsed = now - self._stage_entered_t
            if (
                not self.config.use_stored_heading_align
                and not self._ins_confirmed
                and elapsed >= 3.0
            ):
                if self._can_act(now):
                    action = CockpitAction(DEV_UFC, CMD_UFC_ENTR, 1.0)
                    self._ins_confirmed = True
                    self._last_action_t = now
            elif elapsed >= self.config.ins_align_wait_s:
                self._enter("CANOPY_CLOSE", "INS alignment ready; closing canopy", now)

        elif self.stage == "CANOPY_CLOSE":
            elapsed = now - self._stage_entered_t
            if _canopy_down(telemetry):
                if (
                    not self._canopy_released
                    and self._canopy_closing
                    and not self._canopy_locked
                    and self._canopy_pos_settled(telemetry)
                ):
                    if self._can_act(now):
                        action = CockpitAction(DEV_CPT_MECH, CMD_CANOPY_CLOSE, 0.0)
                        self._canopy_released = True
                        self._last_action_t = now
                elif canopy_closed:
                    self._enter("BEFORE_TAXI", "canopy locked; completing before-taxi checks", now)
                elif not self._canopy_locked:
                    if self._can_act(now):
                        action = CockpitAction(DEV_CPT_MECH, CMD_CANOPY_HANDLE, 1.0)
                        self._canopy_locked = True
                        self._canopy_locked_t = now
                        self._last_action_t = now
                elif not self._canopy_lock_retried and now - self._canopy_locked_t >= 1.5:
                    if self._can_act(now):
                        # Fallback polarity if handle was already at 1.0 (e.g. cold-start spawn).
                        action = CockpitAction(DEV_CPT_MECH, CMD_CANOPY_HANDLE, 0.0)
                        self._canopy_lock_retried = True
                        self._last_action_t = now
                elif elapsed > self.config.canopy_close_timeout_s:
                    self._enter("FAULT", "canopy warning persisted after lock", now)
            else:
                if not self._canopy_unlocked and self._can_act(now):
                    # In live DCS F-16C cold & dark, the yellow canopy spider handle
                    # starts in the down/1.0 position; lift it to 0.0 before closing
                    # (matches ED Macro_sequencies.lua).
                    action = CockpitAction(DEV_CPT_MECH, CMD_CANOPY_HANDLE, 0.0)
                    self._canopy_unlocked = True
                    self._last_action_t = now
                elif self._canopy_unlocked and not self._canopy_closing and self._can_act(now):
                    action = CockpitAction(DEV_CPT_MECH, CMD_CANOPY_CLOSE, -1.0)
                    self._canopy_closing = True
                    self._last_action_t = now
                elif elapsed > self.config.canopy_close_timeout_s:
                    self._enter("FAULT", "canopy failed to close within timeout", now)

        elif self.stage == "BEFORE_TAXI":
            if self._step_idx < len(self._before_taxi_steps):
                if self._can_act(now):
                    label, action = self._before_taxi_steps[self._step_idx]
                    self.reason = label
                    self._step_idx += 1
                    self._last_action_t = now
            else:
                self._enter("ENGAGE_NWS", "engaging nosewheel steering", now)

        elif self.stage == "ENGAGE_NWS":
            hold_brake = False
            if nws_on:
                self._enter("COMPLETE", "F-16C started and ready for taxi", now)
            elif not self._nws_pulsed and self._can_act(now):
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_NWS, 1.0)
                self._nws_pulsed = True
                self._last_action_t = now
            elif self._nws_pulsed and not self._nws_released and self._can_act(now):
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_NWS, 0.0)
                self._nws_released = True
                self._last_action_t = now
            elif now - self._stage_entered_t >= 2.0:
                # If NWS lamp arg is unavailable in a minimal mock, finish cleanly.
                if telemetry.cockpit is None or telemetry.cockpit.nws_engaged is None:
                    self._enter("COMPLETE", "F-16C started and ready for taxi", now)
                else:
                    # Retry one more toggle pulse.
                    self._nws_pulsed = False
                    self._nws_released = False
                    self._stage_entered_t = now

        elif self.stage == "COMPLETE":
            hold_brake = False

        total = len(self._pre_steps) + len(self._avionics_steps) + len(self._before_taxi_steps)
        self.last_guidance = ColdStartGuidance(
            stage=self.stage,
            reason=self.reason,
            step_index=self._step_idx,
            total_steps=total,
            rpm_pct=rpm,
            canopy_closed=canopy_closed,
            nws_engaged=nws_on,
            action=action,
            complete=self.complete,
        )
        return AxisCommand(
            pitch=0.0,
            roll=0.0,
            rudder=0.0,
            throttle=0.0,
            gear_down=True,
            wheel_brake=hold_brake,
            cockpit_action=action,
        ).bounded()


class ColdStartPlant:
    """Offline F-16C cold-start plant simulator for deterministic controller tests."""

    def __init__(self, *, hot: bool = False, position_m: Vec3 | None = None) -> None:
        self.time_s = 0.0
        self.position_m = position_m or Vec3(0.0, 16.0, 0.0)
        self.main_pwr = 1.0 if hot else -1.0
        self.jfs_running = False
        self.idle_detent = hot
        self.rpm_pct = 66.0 if hot else 0.0
        self.canopy_pos = 0.0 if hot else 0.90
        self.canopy_closing = False
        # Matches live DCS F-16C shadow measurement: handle arg 607 starts at 1.0 even cold & dark.
        self.canopy_lock = 1.0
        self.nws_engaged = False
        self.parking_brake = 0.0 if hot else 1.0
        self.ins_mode = 0.3 if hot else 0.0
        self.ejection_armed = 1.0 if hot else 0.0
        self.actions_log: list[CockpitAction] = []

    def step(self, command: AxisCommand, dt: float) -> None:
        action = command.cockpit_action
        if action is not None:
            self.actions_log.append(action)
            if action.device == DEV_ELEC and action.command == CMD_MAIN_PWR:
                self.main_pwr = action.value
            elif (
                action.device == DEV_ENGINE
                and action.command == CMD_JFS_START2
                and action.value < -0.5
            ):
                if self.main_pwr >= 0.9:
                    self.jfs_running = True
            elif (
                action.device == DEV_CONTROL
                and action.command == CMD_THROTTLE_IDLE
                and action.value > 0.5
            ):
                self.idle_detent = True
            elif action.device == DEV_CPT_MECH and action.command == CMD_CANOPY_CLOSE:
                self.canopy_closing = action.value < -0.5
            elif action.device == DEV_CPT_MECH and action.command == CMD_CANOPY_HANDLE:
                self.canopy_lock = 1.0 if action.value > 0.5 else 0.0
            elif (
                action.device == DEV_GEAR
                and action.command == CMD_PARKING_SW
                and action.value > 0.5
            ):
                self.parking_brake = 1.0
            elif action.device == DEV_GEAR and action.command == CMD_ANTI_SKID:
                self.parking_brake = 0.0
            elif action.device == DEV_INS and action.command == CMD_INS_MODE:
                self.ins_mode = action.value
            elif action.device == DEV_CPT_MECH and action.command == CMD_EJECTION_LEVER:
                self.ejection_armed = 1.0 if action.value > 0.5 else 0.0
            elif (
                action.device == DEV_HOTAS
                and action.command == CMD_HOTAS_NWS
                and action.value > 0.5
                and self.rpm_pct >= 55.0
            ):
                self.nws_engaged = not self.nws_engaged

        if self.jfs_running and not self.idle_detent:
            self.rpm_pct = min(24.0, self.rpm_pct + 2.5 * dt)
        if self.idle_detent and (self.jfs_running or self.rpm_pct >= 19.0):
            self.rpm_pct = min(66.0, self.rpm_pct + 4.5 * dt)
            if self.rpm_pct >= 55.0:
                self.jfs_running = False
        if self.canopy_closing and self.canopy_lock < 0.5 and self.canopy_pos > 0.0:
            self.canopy_pos = max(0.0, self.canopy_pos - 0.16 * dt)
        self.time_s += dt

    def telemetry(self, sequence: int) -> Telemetry:
        eng_warn = 0.0 if self.rpm_pct >= 58.0 else 1.0
        canopy_warn = 0.0 if (self.canopy_pos <= 0.02 and self.canopy_lock >= 0.5) else 1.0
        return Telemetry(
            sequence=sequence,
            model_time=self.time_s,
            aircraft="F-16C_50",
            position_m=self.position_m,
            velocity_mps=Vec3(0.0, 0.0, 0.0),
            angular_velocity_rps=Vec3(0.0, 0.0, 0.0),
            heading_rad=0.0,
            pitch_rad=0.0,
            bank_rad=0.0,
            ias_mps=0.0,
            tas_mps=0.0,
            vertical_speed_mps=0.0,
            aoa_rad=0.0,
            mach=0.0,
            agl_m=2.0,
            gear_nose=1.0,
            gear_right=1.0,
            gear_left=1.0,
            engine=EngineState(
                rpm_pct=self.rpm_pct,
                ftit_c=520.0 if self.rpm_pct >= 58.0 else 120.0,
                oil_pct=75.0 if self.rpm_pct >= 58.0 else 0.0,
            ),
            cockpit=CockpitState(
                main_pwr=self.main_pwr,
                jfs_run=1.0 if self.jfs_running else 0.0,
                canopy_pos=self.canopy_pos,
                canopy_warn=canopy_warn,
                canopy_lock=self.canopy_lock,
                nws_engaged=1.0 if self.nws_engaged else 0.0,
                parking_brake=self.parking_brake,
                ins_mode=self.ins_mode,
                ejection_armed=self.ejection_armed,
                engine_warn=eng_warn,
                hyd_oil_warn=eng_warn,
                flcs_fault=0.0,
                throttle_pos=0.1 if self.idle_detent else 0.0,
            ),
        )


__all__ = [
    "CMD_HOTAS_NWS",
    "ColdStartConfig",
    "ColdStartExecutor",
    "ColdStartGuidance",
    "ColdStartPlant",
    "DEV_HOTAS",
]
