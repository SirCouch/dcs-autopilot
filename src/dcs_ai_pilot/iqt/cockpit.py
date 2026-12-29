"""Verified DCS F-16C combat avionics IDs, DCSAI/5 encoder, indicator parser, and sequencer.

All device IDs, command IDs, and press/release polarities are verified directly
against DCS World Open Beta F-16C Cockpit/Scripts/{devices,command_defs,clickabledata}.lua
and Input/F-16C/joystick/default.lua.
"""

from __future__ import annotations

import json
import math
import re
from collections import deque
from collections.abc import Mapping
from dataclasses import dataclass

from ..config import MAX_COMMAND_TTL_S
from ..models import AxisCommand, CockpitAction

IQT_COMMAND_VERSION = 5

# Verified F-16C device IDs (devices.lua).
DEV_HOTAS = 16
DEV_UFC = 17
DEV_MMC = 19
DEV_SMS = 22
DEV_MFD_LEFT = 24
DEV_MFD_RIGHT = 25
DEV_HMCS = 30
DEV_FCR = 31
DEV_CMDS = 32
DEV_RWR = 33
DEV_TACAN = 56

# HOTAS commands (dev=16) and press values (Input/F-16C/joystick/default.lua).
CMD_HOTAS_NWS_STEP = 3001  # +1.0
CMD_HOTAS_DMS_UP = 3006  # +1.0
CMD_HOTAS_DMS_DOWN = 3007  # -1.0
CMD_HOTAS_DMS_LEFT = 3008  # -1.0
CMD_HOTAS_DMS_RIGHT = 3009  # +1.0
CMD_HOTAS_TMS_UP = 3010  # +1.0
CMD_HOTAS_TMS_DOWN = 3011  # -1.0
CMD_HOTAS_TMS_LEFT = 3012  # -1.0
CMD_HOTAS_TMS_RIGHT = 3013  # +1.0
CMD_HOTAS_CMS_FWD = 3014  # +1.0
CMD_HOTAS_CMS_AFT = 3015  # -1.0
CMD_HOTAS_CMS_LEFT = 3016  # -1.0
CMD_HOTAS_CMS_RIGHT = 3017  # +1.0
CMD_HOTAS_EXPAND_FOV = 3018  # +1.0
CMD_HOTAS_TRIGGER_1 = 3020  # +1.0 (Laser fire)
CMD_HOTAS_TRIGGER_2 = 3021  # +1.0
CMD_HOTAS_WPN_REL = 3022  # +1.0 (Pickle / Weapon Release)
CMD_HOTAS_UNCAGE = 3029  # +1.0
CMD_HOTAS_DOGFIGHT = 3030  # +1.0=DGFT, 0.0=CENTER, -1.0=MRM
CMD_HOTAS_SPEED_BRAKE = 3031  # -1.0=EXTEND, 0.0=OFF, +1.0=RETRACT
CMD_HOTAS_ANT_ELEV_UP = 3033  # +0.3
CMD_HOTAS_ANT_ELEV_DOWN = 3034  # -0.3
CMD_HOTAS_CURSOR_UP = 3035  # +1.0
CMD_HOTAS_CURSOR_DOWN = 3036  # +1.0
CMD_HOTAS_CURSOR_LEFT = 3037  # +1.0
CMD_HOTAS_CURSOR_RIGHT = 3038  # +1.0
CMD_HOTAS_ENABLE = 3039  # +1.0

# UFC / ICP commands (dev=17).
CMD_ICP_0 = 3002
CMD_ICP_1 = 3003  # T-ILS
CMD_ICP_2 = 3004  # ALOW
CMD_ICP_3 = 3005
CMD_ICP_4 = 3006  # STPT
CMD_ICP_5 = 3007  # CRUS
CMD_ICP_6 = 3008  # TIME
CMD_ICP_7 = 3009  # MARK
CMD_ICP_8 = 3010  # FIX
CMD_ICP_9 = 3011  # A-CAL
CMD_ICP_LIST = 3015
CMD_ICP_ENTR = 3016
CMD_ICP_RCL = 3017
CMD_ICP_AA = 3018
CMD_ICP_AG = 3019
CMD_ICP_DED_INC = 3030  # +1.0
CMD_ICP_DED_DEC = 3031  # -1.0
CMD_ICP_DCS_RTN = 3032  # -1.0
CMD_ICP_DCS_SEQ = 3033  # +1.0
CMD_ICP_DCS_UP = 3034  # +1.0
CMD_ICP_DCS_DOWN = 3035  # -1.0

ICP_DIGIT_CMDS: dict[str, int] = {
    "0": CMD_ICP_0,
    "1": CMD_ICP_1,
    "2": CMD_ICP_2,
    "3": CMD_ICP_3,
    "4": CMD_ICP_4,
    "5": CMD_ICP_5,
    "6": CMD_ICP_6,
    "7": CMD_ICP_7,
    "8": CMD_ICP_8,
    "9": CMD_ICP_9,
}

# MMC (dev=19), SMS (dev=22), FCR (dev=31), HMCS (dev=30), RWR (dev=33), CMDS (dev=32).
CMD_MMC_MASTER_ARM = 3002  # 1.0=ARM, 0.0=OFF, -1.0=SIM
CMD_SMS_ST_STA = 3001  # 1.0=ON
CMD_SMS_LEFT_HDPT = 3002  # 1.0=ON (HTS)
CMD_SMS_RIGHT_HDPT = 3003  # 1.0=ON (TGP)
CMD_SMS_LASER_ARM = 3004  # 1.0=ARM, 0.0=OFF
CMD_FCR_PWR = 3001  # 1.0=ON
CMD_HMCS_INT = 3001  # 0.8=ON
CMD_RWR_PWR = 3011  # 1.0=ON
CMD_RWR_SEARCH = 3009  # 1.0
CMD_CMDS_RWR_SRC = 3001  # 1.0=ON
CMD_CMDS_JMR_SRC = 3002  # 1.0=ON
CMD_CMDS_CH_EXP = 3007  # 1.0=ON
CMD_CMDS_FL_EXP = 3008  # 1.0=ON
CMD_CMDS_PRGM = 3009  # 0.1=PRGM 1
CMD_CMDS_MODE = 3010  # 0.2=MAN, 0.3=SEMI, 0.4=AUTO


def mfd_osb_cmd(osb: int) -> int:
    """Return command ID (3001..3020) for MFD OSB 1..20."""
    if not 1 <= osb <= 20:
        raise ValueError(f"MFD OSB must be 1..20, got {osb}")
    return 3000 + osb


def encode_iqt_command(
    command: AxisCommand,
    *,
    session_id: str,
    sequence: int,
    model_time: float,
    expires_model_time: float,
    armed: bool,
    combat_action: CockpitAction | None = None,
) -> bytes:
    """Encode a guarded DCSAI/5 command for closed-test 93rd IQT/MQT runs."""
    if not session_id or not all(ch in "0123456789abcdef" for ch in session_id):
        raise ValueError("session_id must contain lowercase hexadecimal characters")
    if isinstance(sequence, bool) or not isinstance(sequence, int) or sequence < 0:
        raise ValueError("sequence must be a non-negative integer")
    if not math.isfinite(model_time) or not math.isfinite(expires_model_time):
        raise ValueError("command times must be finite")
    ttl = expires_model_time - model_time
    if not 0.0 < ttl <= MAX_COMMAND_TTL_S + 1e-6:
        raise ValueError(f"command expiry must be within {MAX_COMMAND_TTL_S} seconds")

    bounded = command.bounded()
    gear_code = -1 if bounded.gear_down is None else int(bounded.gear_down)
    action = combat_action or bounded.cockpit_action
    dev, cmd, val = (
        (0, 0, 0.0)
        if action is None
        else (
            action.bounded().device,
            action.bounded().command,
            action.bounded().value,
        )
    )
    return (
        f"DCSAI/{IQT_COMMAND_VERSION}|{session_id}|{sequence}|"
        f"{expires_model_time:.6f}|{1 if armed else 0}|{bounded.pitch:.6f}|"
        f"{bounded.roll:.6f}|{bounded.rudder:.6f}|{bounded.throttle:.6f}|"
        f"{gear_code}|{1 if bounded.wheel_brake else 0}|"
        f"{dev}|{cmd}|{val:.4f}"
    ).encode("ascii")


def parse_indication_pairs(raw: str | None) -> dict[str, str]:
    """Parse compact key=value entries separated by '|' or newline from Export v5."""
    if not raw:
        return {}
    pairs: dict[str, str] = {}
    for entry in re.split(r"[\r\n|]+", raw):
        if "=" in entry:
            key, val = entry.split("=", 1)
            key = key.strip()
            if key:
                pairs[key] = val.strip()
    return pairs


def _parse_ddm_latlon(text: str) -> tuple[float, float] | None:
    """Parse F-16 TGP lat/lon text like 'N 41 37.123 E 041 36.456' into decimal degrees."""
    matches = re.findall(r"([NSEW])?\s*(\d{2,3})[°\s]+(\d{2}\.\d+)", text)
    if len(matches) < 2:
        return None
    vals: list[float] = []
    for hemi, deg_s, min_s in matches[:2]:
        deg = float(deg_s) + float(min_s) / 60.0
        if hemi in ("S", "W"):
            deg = -deg
        vals.append(deg)
    return vals[0], vals[1]


@dataclass(frozen=True, slots=True)
class F16AvionicsState:
    """Parsed 4 Hz F-16C combat switch & MFD/DED/HUD state from Export v5."""

    master_arm: float | None = None
    laser_arm: float | None = None
    left_hdpt: float | None = None
    right_hdpt: float | None = None
    fcr_pwr: float | None = None
    rwr_pwr: float | None = None
    cmds_mode: float | None = None
    hmcs_int: float | None = None
    st_sta: float | None = None
    hud_raw: str = ""
    lmfd_raw: str = ""
    rmfd_raw: str = ""
    ded_raw: str = ""
    rwr_raw: str = ""
    hud: Mapping[str, str] = None  # type: ignore[assignment]
    lmfd: Mapping[str, str] = None  # type: ignore[assignment]
    rmfd: Mapping[str, str] = None  # type: ignore[assignment]
    ded: Mapping[str, str] = None  # type: ignore[assignment]

    def __post_init__(self) -> None:
        if self.hud is None:
            object.__setattr__(self, "hud", parse_indication_pairs(self.hud_raw))
        if self.lmfd is None:
            object.__setattr__(self, "lmfd", parse_indication_pairs(self.lmfd_raw))
        if self.rmfd is None:
            object.__setattr__(self, "rmfd", parse_indication_pairs(self.rmfd_raw))
        if self.ded is None:
            object.__setattr__(self, "ded", parse_indication_pairs(self.ded_raw))

    @property
    def is_master_arm_on(self) -> bool:
        return self.master_arm is not None and self.master_arm >= 0.5

    @property
    def is_laser_armed(self) -> bool:
        return self.laser_arm is not None and self.laser_arm >= 0.5

    @property
    def is_left_hdpt_on(self) -> bool:
        return self.left_hdpt is not None and self.left_hdpt >= 0.5

    @property
    def is_right_hdpt_on(self) -> bool:
        return self.right_hdpt is not None and self.right_hdpt >= 0.5

    @property
    def is_rwr_on(self) -> bool:
        return self.rwr_pwr is not None and self.rwr_pwr >= 0.5

    @property
    def is_ag_mode(self) -> bool:
        """True when MFD or HUD indicators confirm A-G master mode is active."""
        combined = (self.lmfd_raw + "\n" + self.rmfd_raw + "\n" + self.hud_raw).upper()
        return any(
            tok in combined
            for tok in (
                "TEXT=A-G",
                "SMS_AG_",
                "WPN_OFF_",
                "WPN_AG_HARM",
                "PRELAUNCHSYMB",
                "SMS_WPN_HARM",
                "MAV_WEAPONSTATUS",
                "TGP_TRACKSTATUS",
                "CCRP",
                "CCIP",
                "DTOS",
                "LADD",
            )
        )

    def mfd_raw(self, mfd_device: int) -> str:
        return self.lmfd_raw if mfd_device == DEV_MFD_LEFT else self.rmfd_raw

    def mfd_is_menu(self, mfd_device: int) -> bool:
        raw = self.mfd_raw(mfd_device).upper()
        return "RCCE" in raw and "RESET" in raw

    def mfd_active_tab_osb(self, mfd_device: int) -> int:
        raw = self.mfd_raw(mfd_device)
        for osb in (14, 13, 12):
            if f"PB_Menu_Label_Black_PB_{osb}=" in raw:
                return osb
        return 14

    def mfd_tab_for_page(self, mfd_device: int, page_name: str) -> int | None:
        raw = self.mfd_raw(mfd_device).upper()
        target = page_name.upper()
        for osb in (14, 13, 12):
            if (
                f"PB_MENU_LABEL_{osb}={target}" in raw
                or f"PB_MENU_LABEL_BLACK_PB_{osb}={target}" in raw
            ):
                return osb
        return None

    @property
    def active_steerpoint(self) -> int | None:
        for text in (self.ded_raw, self.hud_raw):
            m = re.search(r"Selected Steerpoint=\s*(\d{1,2})", text)
            if m:
                return int(m.group(1))
            m = re.search(r"(?:STPT|B)\s*(\d{1,2})\b", text)
            if m:
                return int(m.group(1))
        for k, v in self.ded.items():
            if "steerpoint" in k.lower() or "stpt" in k.lower():
                m = re.search(r"(\d{1,2})", v)
                if m:
                    return int(m.group(1))
        return None

    @property
    def fcr_locked(self) -> bool:
        for key in ("FCR_STT_Altitude", "FCR_STT_ClosureRate", "HUD_AA_DLZ_TgtClosureRate"):
            if self.lmfd.get(key) or self.rmfd.get(key) or self.hud.get(key):
                return True
        return False

    @property
    def tgp_track_status(self) -> str:
        return (self.rmfd.get("TGP_TrackStatus") or self.lmfd.get("TGP_TrackStatus") or "").strip()

    @property
    def tgp_is_point_track(self) -> bool:
        return "POINT" in self.tgp_track_status.upper()

    @property
    def tgp_is_lasing(self) -> bool:
        return bool(
            self.rmfd.get("TGP_LaserStatus_label") or self.lmfd.get("TGP_LaserStatus_label")
        )

    @property
    def tgp_is_masked(self) -> bool:
        return bool(self.rmfd.get("TGP_MaskStatus_label") or self.lmfd.get("TGP_MaskStatus_label"))

    @property
    def tgp_not_timed_out(self) -> bool:
        return "NOT TIMED OUT" in (self.rmfd_raw + self.lmfd_raw).upper()

    @property
    def tgp_latlon(self) -> tuple[float, float] | None:
        raw = (
            self.rmfd.get("TGP_coordinates_lat_lon")
            or self.lmfd.get("TGP_coordinates_lat_lon")
            or ""
        )
        return _parse_ddm_latlon(raw)

    @property
    def mav_ready(self) -> bool:
        text = (self.lmfd_raw + "\n" + self.rmfd_raw).upper()
        if "NOT TIMED OUT" in text and "MAV" in text:
            return False
        status = (
            self.lmfd.get("MAV_WeaponStatus") or self.rmfd.get("MAV_WeaponStatus") or ""
        ).upper()
        return "RDY" in status

    @property
    def mav_handoff_complete(self) -> bool:
        for d in (self.lmfd, self.rmfd):
            for k, v in d.items():
                if "Mav" in k and "Handoff" in k and v.strip().upper() == "C":
                    return True
        return False

    @property
    def harm_ready(self) -> bool:
        status = (
            self.lmfd.get("SMS_WPN_HARM_Weapon_Status")
            or self.rmfd.get("SMS_WPN_HARM_Weapon_Status")
            or ""
        ).upper()
        return "RDY" in status

    @property
    def mfd_contains(self) -> str:
        return (self.lmfd_raw + "\n" + self.rmfd_raw).upper()


def parse_avionics_from_datagram(datagram: bytes) -> F16AvionicsState | None:
    """Extract optional Export v5 'avionics' block from a telemetry UDP datagram."""
    try:
        payload = json.loads(datagram.decode("utf-8"))
    except (UnicodeDecodeError, ValueError):
        return None
    if not isinstance(payload, Mapping):
        return None
    raw = payload.get("avionics")
    if not isinstance(raw, Mapping):
        return None

    def _opt_float(key: str) -> float | None:
        val = raw.get(key)
        if isinstance(val, (int, float)) and not isinstance(val, bool) and math.isfinite(val):
            return float(val)
        return None

    return F16AvionicsState(
        master_arm=_opt_float("master_arm"),
        laser_arm=_opt_float("laser_arm"),
        left_hdpt=_opt_float("left_hdpt"),
        right_hdpt=_opt_float("right_hdpt"),
        fcr_pwr=_opt_float("fcr_pwr"),
        rwr_pwr=_opt_float("rwr_pwr"),
        cmds_mode=_opt_float("cmds_mode"),
        hmcs_int=_opt_float("hmcs_int"),
        st_sta=_opt_float("st_sta"),
        hud_raw=str(raw.get("hud") or ""),
        lmfd_raw=str(raw.get("lmfd") or ""),
        rmfd_raw=str(raw.get("rmfd") or ""),
        ded_raw=str(raw.get("ded") or ""),
        rwr_raw=str(raw.get("rwr") or ""),
    )


@dataclass(frozen=True, slots=True)
class ActionStep:
    """One timed cockpit command in an AvionicsSequencer queue."""

    label: str
    action: CockpitAction | None
    dwell_s: float = 0.15


class AvionicsSequencer:
    """Deterministic, non-blocking cockpit button/switch sequencer."""

    def __init__(self) -> None:
        self._queue: deque[ActionStep] = deque()
        self._active: ActionStep | None = None
        self._active_started_t: float | None = None
        self._sent_for_active: bool = False
        self.last_label: str = ""

    @property
    def busy(self) -> bool:
        return self._active is not None or bool(self._queue)

    def clear(self) -> None:
        self._queue.clear()
        self._active = None
        self._active_started_t = None
        self._sent_for_active = False

    def enqueue_switch(
        self, label: str, device: int, command: int, value: float, *, settle_s: float = 0.15
    ) -> None:
        self._queue.append(
            ActionStep(label=label, action=CockpitAction(device, command, value), dwell_s=settle_s)
        )

    def enqueue_click(
        self,
        label: str,
        device: int,
        command: int,
        *,
        press_value: float = 1.0,
        release_value: float = 0.0,
        hold_s: float = 0.15,
        settle_s: float = 0.15,
    ) -> None:
        self._queue.append(
            ActionStep(
                label=f"{label} (press)",
                action=CockpitAction(device, command, press_value),
                dwell_s=hold_s,
            )
        )
        self._queue.append(
            ActionStep(
                label=f"{label} (release)",
                action=CockpitAction(device, command, release_value),
                dwell_s=settle_s,
            )
        )

    def enqueue_wait(self, label: str, seconds: float) -> None:
        self._queue.append(ActionStep(label=label, action=None, dwell_s=max(0.05, seconds)))

    def enqueue_mfd_osb(
        self, label: str, mfd_device: int, osb: int, *, hold_s: float = 0.15, settle_s: float = 0.2
    ) -> None:
        self.enqueue_click(label, mfd_device, mfd_osb_cmd(osb), hold_s=hold_s, settle_s=settle_s)

    def enqueue_icp_steerpoint(self, stpt: int) -> None:
        """Select exact 1-based steerpoint via ICP: RTN -> 4(STPT) -> digits -> ENTR -> RTN."""
        self.enqueue_click("ICP RTN", DEV_UFC, CMD_ICP_DCS_RTN, press_value=-1.0)
        self.enqueue_click("ICP STPT (4)", DEV_UFC, CMD_ICP_4)
        for ch in str(int(stpt)):
            self.enqueue_click(f"ICP {ch}", DEV_UFC, ICP_DIGIT_CMDS[ch])
        self.enqueue_click("ICP ENTR", DEV_UFC, CMD_ICP_ENTR)
        self.enqueue_click("ICP RTN", DEV_UFC, CMD_ICP_DCS_RTN, press_value=-1.0)

    def enqueue_icp_steerpoint_coords(self, stpt: int, lat_deg: float, lon_deg: float) -> None:
        """Program exact DDM lat/lon into a steerpoint on DED STPT page (Chuck's Guide p.696)."""

        def _ddm_digits(val: float, deg_width: int) -> str:
            aval = abs(val)
            deg = int(aval)
            mins = (aval - deg) * 60.0
            m_int = int(mins)
            m_thou = int(round((mins - m_int) * 1000.0))
            if m_thou >= 1000:
                m_thou -= 1000
                m_int += 1
            if m_int >= 60:
                m_int -= 60
                deg += 1
            return f"{deg:0{deg_width}d}{m_int:02d}{m_thou:03d}"

        lat_hem = "2" if lat_deg >= 0.0 else "8"  # 2=N, 8=S
        lon_hem = "6" if lon_deg >= 0.0 else "4"  # 6=E, 4=W
        lat_str = _ddm_digits(lat_deg, 2)
        lon_str = _ddm_digits(lon_deg, 3)

        self.enqueue_click(
            "ICP RTN", DEV_UFC, CMD_ICP_DCS_RTN, press_value=-1.0, hold_s=0.10, settle_s=0.10
        )
        self.enqueue_click("ICP STPT (4)", DEV_UFC, CMD_ICP_4, hold_s=0.10, settle_s=0.10)
        for ch in str(int(stpt)):
            self.enqueue_click(f"ICP {ch}", DEV_UFC, ICP_DIGIT_CMDS[ch], hold_s=0.10, settle_s=0.10)
        self.enqueue_click("ICP ENTR", DEV_UFC, CMD_ICP_ENTR, hold_s=0.10, settle_s=0.10)
        # DCS F-16C DED STPT field order: STPT NUMBER -> SEQUENCE (*MAN*) -> LAT -> LNG.
        # Two DCS DOWN clicks advance from STPT NUMBER past *MAN* directly onto *LAT*.
        self.enqueue_click(
            "ICP DCS DOWN (STPT->MAN)",
            DEV_UFC,
            CMD_ICP_DCS_DOWN,
            press_value=-1.0,
            hold_s=0.10,
            settle_s=0.10,
        )
        self.enqueue_click(
            "ICP DCS DOWN (MAN->LAT)",
            DEV_UFC,
            CMD_ICP_DCS_DOWN,
            press_value=-1.0,
            hold_s=0.10,
            settle_s=0.10,
        )
        self.enqueue_click(
            f"ICP LAT {lat_hem}", DEV_UFC, ICP_DIGIT_CMDS[lat_hem], hold_s=0.10, settle_s=0.10
        )
        for ch in lat_str:
            self.enqueue_click(f"ICP {ch}", DEV_UFC, ICP_DIGIT_CMDS[ch], hold_s=0.10, settle_s=0.10)
        self.enqueue_click("ICP ENTR (LAT)", DEV_UFC, CMD_ICP_ENTR, hold_s=0.10, settle_s=0.12)
        self.enqueue_click(
            "ICP DCS DOWN (LAT->LNG)",
            DEV_UFC,
            CMD_ICP_DCS_DOWN,
            press_value=-1.0,
            hold_s=0.10,
            settle_s=0.10,
        )
        self.enqueue_click(
            f"ICP LNG {lon_hem}", DEV_UFC, ICP_DIGIT_CMDS[lon_hem], hold_s=0.10, settle_s=0.10
        )
        for ch in lon_str:
            self.enqueue_click(f"ICP {ch}", DEV_UFC, ICP_DIGIT_CMDS[ch], hold_s=0.10, settle_s=0.10)
        self.enqueue_click("ICP ENTR (LNG)", DEV_UFC, CMD_ICP_ENTR, hold_s=0.10, settle_s=0.12)
        # Return DED STPT cursor from *LNG* back to *STPT NUMBER* (*LNG*->*LAT*->*MAN*->*STPT*)
        # so subsequent enqueue_icp_steerpoint(10/11) calls open directly on STPT NUMBER!
        self.enqueue_click(
            "ICP DCS UP (LNG->LAT)",
            DEV_UFC,
            CMD_ICP_DCS_UP,
            press_value=1.0,
            hold_s=0.10,
            settle_s=0.10,
        )
        self.enqueue_click(
            "ICP DCS UP (LAT->MAN)",
            DEV_UFC,
            CMD_ICP_DCS_UP,
            press_value=1.0,
            hold_s=0.10,
            settle_s=0.10,
        )
        self.enqueue_click(
            "ICP DCS UP (MAN->STPT)",
            DEV_UFC,
            CMD_ICP_DCS_UP,
            press_value=1.0,
            hold_s=0.10,
            settle_s=0.10,
        )
        self.enqueue_click(
            "ICP RTN", DEV_UFC, CMD_ICP_DCS_RTN, press_value=-1.0, hold_s=0.10, settle_s=0.10
        )

    def enqueue_icp_tacan(self, channel: int) -> None:
        """Tune TACAN channel on ICP T-ILS page (X band): RTN -> 1 -> digits -> ENTR -> RTN."""
        self.enqueue_click("ICP RTN", DEV_UFC, CMD_ICP_DCS_RTN, press_value=-1.0)
        self.enqueue_click("ICP T-ILS (1)", DEV_UFC, CMD_ICP_1)
        for ch in str(int(channel)):
            self.enqueue_click(f"ICP {ch}", DEV_UFC, ICP_DIGIT_CMDS[ch])
        self.enqueue_click("ICP ENTR", DEV_UFC, CMD_ICP_ENTR)
        self.enqueue_click("ICP RTN", DEV_UFC, CMD_ICP_DCS_RTN, press_value=-1.0)

    def enqueue_mfd_page(
        self, mfd_device: int, menu_osb: int, page_name: str, tab_osb: int = 14
    ) -> None:
        """Open MFD MENU via bottom tab OSB twice if needed, then select target page OSB."""
        self.enqueue_mfd_osb(f"MFD menu ({page_name})", mfd_device, tab_osb, settle_s=0.25)
        self.enqueue_mfd_osb(f"MFD select {page_name}", mfd_device, menu_osb, settle_s=0.25)

    def step(self, model_time: float) -> CockpitAction | None:
        """Advance sequencer; returns CockpitAction once per step when dispatched."""
        if (
            self._active is not None
            and self._active_started_t is not None
            and model_time - self._active_started_t >= self._active.dwell_s
        ):
            self._active = None
            self._active_started_t = None
            self._sent_for_active = False

        if self._active is None and self._queue:
            self._active = self._queue.popleft()
            self._active_started_t = model_time
            self._sent_for_active = False
            self.last_label = self._active.label

        if self._active is not None and not self._sent_for_active:
            self._sent_for_active = True
            return self._active.action
        return None
