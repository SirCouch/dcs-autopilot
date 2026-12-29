"""Parsed geometry, steerpoints, zones, and scoring specification for 93rd-iqt-1.5.miz."""

from __future__ import annotations

import math
import re
import zipfile
from dataclasses import dataclass
from pathlib import Path

from ..mission import FEET_TO_METERS, NM_M

DEFAULT_IQT_MIZ = Path("Test_data/93rd-iqt-1.5.miz")

# Exact IQT flag IDs from l10n/DEFAULT/93-IQT-Script.lua.
FLAG_TIMER_START = 1000
FLAG_TIMER_STOP = 1001
FLAG_HARM_RUK = 10
FLAG_MK82SE = 11
FLAG_HARM_HTS = 12
FLAG_CBU87 = 13
FLAG_A2A = 14
FLAG_TACAN_INTERCEPT = 15
FLAG_LANDING_1 = 16
FLAG_GBU12 = 17
FLAG_GBU38 = 18
FLAG_AGM65 = 19
FLAG_LANDING_2 = 20

IQT_FLAG_LABELS: dict[int, str] = {
    FLAG_HARM_RUK: "HARM RUK",
    FLAG_MK82SE: "MK82SE",
    FLAG_HARM_HTS: "HARM HTS",
    FLAG_CBU87: "CBU87",
    FLAG_A2A: "A2A",
    FLAG_TACAN_INTERCEPT: "TACAN Intercept",
    FLAG_LANDING_1: "Landing 1",
    FLAG_GBU12: "GBU-12",
    FLAG_GBU38: "GBU-38",
    FLAG_AGM65: "AGM-65",
    FLAG_LANDING_2: "Landing 2",
}

SORTIE_1_FLAGS = (
    FLAG_HARM_RUK,
    FLAG_MK82SE,
    FLAG_HARM_HTS,
    FLAG_CBU87,
    FLAG_A2A,
    FLAG_TACAN_INTERCEPT,
    FLAG_LANDING_1,
)
SORTIE_2_FLAGS = (
    FLAG_GBU12,
    FLAG_GBU38,
    FLAG_AGM65,
    FLAG_LANDING_2,
)

# Batumi (Caucasus) TACAN & runway reference.
BATUMI_AIRBASE = "Batumi"
BATUMI_TACAN_CHANNEL = 16
BATUMI_TACAN_BAND = "X"
BATUMI_RWY_LAND = "13"
BATUMI_RWY_TAKEOFF = "31"
# Caucasus Batumi magnetic variation (~6 deg E): R299M ~= 305.7T outbound / 125.7T inbound.
BATUMI_R299_INBOUND_TRUE_DEG = 125.7
BATUMI_R299_OUTBOUND_TRUE_DEG = 305.7

# Safety buffer added outside Zone 1000 (WYPT2 "Explode Jet", r=3000 m).
EXPLODE_ZONE_BUFFER_M = 1_500.0


@dataclass(frozen=True, slots=True)
class IqtSteerpoint:
    """One F-16C steerpoint (DCS F-16C skips WP0 parking; STPT k == DCS WP k)."""

    stpt: int
    dcs_wp: int
    north_m: float
    east_m: float
    alt_m: float
    wp_type: str = ""

    @property
    def alt_ft(self) -> float:
        return self.alt_m / FEET_TO_METERS


@dataclass(frozen=True, slots=True)
class IqtZone:
    """One circular trigger zone from the mission file."""

    zone_id: int
    name: str
    north_m: float
    east_m: float
    radius_m: float

    def distance_m(self, north_m: float, east_m: float) -> float:
        return math.hypot(north_m - self.north_m, east_m - self.east_m)

    def contains(self, north_m: float, east_m: float, *, margin_m: float = 0.0) -> bool:
        return self.distance_m(north_m, east_m) <= (self.radius_m + margin_m)


@dataclass(frozen=True, slots=True)
class IqtTargetAnchor:
    """Initial mission-file anchor for a red target group."""

    group_name: str
    unit_name: str
    unit_type: str
    north_m: float
    east_m: float
    alt_m: float
    late_activation: bool = False
    moving: bool = False


@dataclass(frozen=True, slots=True)
class IqtMissionSpec:
    """Immutable geometry and objective map for 93rd-iqt-1.5.miz."""

    theatre: str
    iqt1_unit_id: str
    iqt2_unit_id: str
    steerpoints: dict[int, IqtSteerpoint]
    zones: dict[int, IqtZone]
    targets: dict[str, IqtTargetAnchor]

    @property
    def explode_zone(self) -> IqtZone:
        return self.zones[1000]

    @property
    def tacan_zone(self) -> IqtZone:
        return self.zones[502]

    @property
    def landing_zone(self) -> IqtZone:
        return self.zones[667]

    @property
    def overhead_zone(self) -> IqtZone:
        return self.zones[670]


class _LuaTableParser:
    """Minimal pure-Python parser for DCS Lua mission tables (dependency-free)."""

    def __init__(self, source: str) -> None:
        self.s = source
        self.i = 0
        self.n = len(source)

    def _skip_ws(self) -> None:
        while self.i < self.n:
            ch = self.s[self.i]
            if ch in " \t\r\n":
                self.i += 1
            elif self.s[self.i : self.i + 2] == "--":
                nl = self.s.find("\n", self.i)
                self.i = self.n if nl == -1 else nl + 1
            else:
                break

    def _parse_str(self) -> str:
        quote = self.s[self.i]
        self.i += 1
        out: list[str] = []
        while self.i < self.n:
            ch = self.s[self.i]
            if ch == "\\":
                self.i += 1
                if self.i < self.n:
                    nc = self.s[self.i]
                    out.append(
                        {"n": "\n", "r": "\r", "t": "\t", "\\": "\\", '"': '"', "'": "'"}.get(
                            nc, nc
                        )
                    )
                    self.i += 1
            elif ch == quote:
                self.i += 1
                break
            else:
                out.append(ch)
                self.i += 1
        return "".join(out)

    def parse_value(self) -> object:
        self._skip_ws()
        ch = self.s[self.i]
        if ch == "{":
            return self._parse_table()
        if ch in "\"'":
            return self._parse_str()
        if self.s.startswith("true", self.i) and not self.s[self.i + 4 : self.i + 5].isalnum():
            self.i += 4
            return True
        if self.s.startswith("false", self.i) and not self.s[self.i + 5 : self.i + 6].isalnum():
            self.i += 5
            return False
        if self.s.startswith("nil", self.i) and not self.s[self.i + 3 : self.i + 4].isalnum():
            self.i += 3
            return None
        match = re.match(r"[+-]?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?", self.s[self.i :])
        if match:
            self.i += len(match.group(0))
            token = match.group(0)
            return float(token) if ("." in token or "e" in token or "E" in token) else int(token)
        raise ValueError(
            f"unexpected Lua token at offset {self.i}: {self.s[self.i : self.i + 32]!r}"
        )

    def _parse_table(self) -> dict[object, object]:
        self.i += 1  # '{'
        result: dict[object, object] = {}
        seq = 1
        while True:
            self._skip_ws()
            if self.s[self.i] == "}":
                self.i += 1
                return result
            if self.s[self.i] == "[":
                self.i += 1
                key = self.parse_value()
                self._skip_ws()
                if self.s[self.i] != "]":
                    raise ValueError(f"expected ']' at offset {self.i}")
                self.i += 1
                self._skip_ws()
                if self.s[self.i] != "=":
                    raise ValueError(f"expected '=' at offset {self.i}")
                self.i += 1
                result[key] = self.parse_value()
            else:
                result[seq] = self.parse_value()
                seq += 1
            self._skip_ws()
            if self.s[self.i] in ",;":
                self.i += 1


def load_iqt_mission(miz_path: Path = DEFAULT_IQT_MIZ) -> IqtMissionSpec:
    """Parse 93rd-iqt-1.5.miz into an immutable IqtMissionSpec."""
    with zipfile.ZipFile(miz_path, "r") as archive:
        theatre = archive.read("theatre").decode("utf-8", "replace").strip()
        mission_text = archive.read("mission").decode("utf-8", "replace")

    root = _LuaTableParser(mission_text[mission_text.index("{") :]).parse_value()
    assert isinstance(root, dict)

    zones: dict[int, IqtZone] = {}
    raw_zones = root.get("triggers", {}).get("zones", {})  # type: ignore[union-attr]
    for z in raw_zones.values():
        zid = int(z["zoneId"])
        zones[zid] = IqtZone(
            zone_id=zid,
            name=str(z.get("name", "")),
            north_m=float(z["x"]),
            east_m=float(z["y"]),
            radius_m=float(z["radius"]),
        )

    steerpoints: dict[int, IqtSteerpoint] = {}
    iqt1_unit_id = "1"
    iqt2_unit_id = "65"
    targets: dict[str, IqtTargetAnchor] = {}

    coalition = root.get("coalition", {})
    assert isinstance(coalition, dict)
    for side_name, side in coalition.items():
        if not isinstance(side, dict):
            continue
        for country in side.get("country", {}).values():
            if not isinstance(country, dict):
                continue
            for category in ("plane", "vehicle"):
                groups = country.get(category, {}).get("group", {})
                if not isinstance(groups, dict):
                    continue
                for group in groups.values():
                    gname = str(group.get("name", ""))
                    units = group.get("units", {})
                    if side_name == "blue" and gname == "IQT":
                        for unit in units.values():
                            if unit.get("name") == "IQT-1":
                                iqt1_unit_id = str(unit["unitId"])
                            elif unit.get("name") == "IQT-2":
                                iqt2_unit_id = str(unit["unitId"])
                        points = group.get("route", {}).get("points", {})
                        for idx, pt in sorted(points.items()):
                            dcs_wp = int(idx) - 1
                            # DCS F-16C skips points[1] (TakeOffParkingHot, dcs_wp=0)
                            # and maps DCS WP k directly to DED STPT k (1..13).
                            stpt = dcs_wp
                            steerpoints[stpt] = IqtSteerpoint(
                                stpt=stpt,
                                dcs_wp=dcs_wp,
                                north_m=float(pt["x"]),
                                east_m=float(pt["y"]),
                                alt_m=float(pt.get("alt", 0.0)),
                                wp_type=str(pt.get("type", "")),
                            )
                    elif side_name == "red" and units:
                        # Prefer the primary radar/lead unit for each red group.
                        ordered = sorted(units.items())
                        lead = ordered[0][1]
                        for _, candidate in ordered:
                            if candidate.get("type") == "SNR_75V":
                                lead = candidate
                                break
                        pts = group.get("route", {}).get("points", {})
                        moving = len(pts) > 1 or any(
                            float(p.get("speed", 0.0)) > 0.5 for p in pts.values()
                        )
                        targets[gname] = IqtTargetAnchor(
                            group_name=gname,
                            unit_name=str(lead.get("name", "")),
                            unit_type=str(lead.get("type", "")),
                            north_m=float(lead["x"]),
                            east_m=float(lead["y"]),
                            alt_m=float(lead.get("alt", 0.0)),
                            late_activation=bool(group.get("lateActivation", False)),
                            moving=moving,
                        )

    return IqtMissionSpec(
        theatre=theatre,
        iqt1_unit_id=iqt1_unit_id,
        iqt2_unit_id=iqt2_unit_id,
        steerpoints=steerpoints,
        zones=zones,
        targets=targets,
    )


def default_iqt_spec() -> IqtMissionSpec:
    """Built-in fallback matching 93rd-iqt-1.5.miz when the .miz file is absent."""
    if DEFAULT_IQT_MIZ.is_file():
        return load_iqt_mission(DEFAULT_IQT_MIZ)
    steerpoints = {
        0: IqtSteerpoint(0, 0, -355962.6, 618097.1, 10.0, "TakeOffParkingHot"),
        1: IqtSteerpoint(1, 1, -347960.8, 606772.1, 2000.0, "Turning Point"),
        2: IqtSteerpoint(2, 2, -366430.7, 600735.5, 2000.0, "Turning Point"),
        3: IqtSteerpoint(3, 3, -328302.8, 631212.0, 2000.0, "Turning Point"),
        4: IqtSteerpoint(4, 4, -302499.8, 628130.7, 5.0, "Turning Point"),
        5: IqtSteerpoint(5, 5, -281634.6, 647362.6, 13.1, "Turning Point"),
        6: IqtSteerpoint(6, 6, -297041.2, 591614.3, 7620.0, "Turning Point"),
        7: IqtSteerpoint(7, 7, -342897.1, 599334.5, 7620.0, "Turning Point"),
        8: IqtSteerpoint(8, 8, -355810.7, 617386.2, 2000.0, "Turning Point"),
        9: IqtSteerpoint(9, 9, -317793.0, 635777.8, 18.0, "Turning Point"),
        10: IqtSteerpoint(10, 10, -299652.5, 651117.4, 41.0, "Turning Point"),
        11: IqtSteerpoint(11, 11, -295672.5, 666071.5, 60.0, "Turning Point"),
        12: IqtSteerpoint(12, 12, -342897.1, 599334.5, 60.0, "Turning Point"),
        13: IqtSteerpoint(13, 13, -355810.7, 617386.2, 10.0, "Land"),
    }
    zones = {
        332: IqtZone(332, "Objective-4", -281634.5, 647361.4, 152.4),
        497: IqtZone(497, "Objective-1", -299381.8, 627918.3, 304.8),
        499: IqtZone(499, "Objective-2", -302493.1, 628125.4, 152.4),
        500: IqtZone(500, "Objective-3", -281599.4, 647227.8, 304.8),
        502: IqtZone(502, "Objective-6", -342881.3, 599376.0, 1828.8),
        667: IqtZone(667, "Objective-7", -355825.9, 617412.2, 1224.1),
        670: IqtZone(670, "Overhead", -355401.4, 616810.4, 724.2),
        835: IqtZone(835, "JDAM Detection", -299712.7, 651034.6, 3000.0),
        1000: IqtZone(1000, "WYPT2", -366398.9, 600746.5, 3000.0),
    }
    targets = {
        "Objective-1": IqtTargetAnchor(
            "Objective-1", "Objective-1", "S-300PS 40B6MD sr", -299317.1, 627936.3, 5.0
        ),
        "Target2": IqtTargetAnchor(
            "Target2", "Target2-1-2", "Ural-375 ZU-23", -302484.2, 628135.3, 5.0
        ),
        "Target3": IqtTargetAnchor("Target3", "Target3", "SNR_75V", -281599.7, 647228.2, 13.0),
        "Migs": IqtTargetAnchor(
            "Migs",
            "Aerial-2-1",
            "MiG-29A",
            -306530.1,
            557659.4,
            6096.0,
            late_activation=True,
            moving=True,
        ),
        "LGB-Target1": IqtTargetAnchor(
            "LGB-Target1", "LGB-Target1-1", "BTR-82A", -317737.3, 635627.1, 18.0, moving=True
        ),
        "Target9": IqtTargetAnchor("Target9", "Target9", "55G6 EWR", -299649.1, 651117.4, 31.0),
        "Target10": IqtTargetAnchor(
            "Target10",
            "Target10",
            "ZSU-23-4 Shilka",
            -296247.2,
            663318.7,
            35.0,
            late_activation=True,
            moving=True,
        ),
    }
    return IqtMissionSpec(
        theatre="Caucasus",
        iqt1_unit_id="1",
        iqt2_unit_id="65",
        steerpoints=steerpoints,
        zones=zones,
        targets=targets,
    )


def bearing_and_range_nm(
    from_north_m: float, from_east_m: float, to_north_m: float, to_east_m: float
) -> tuple[float, float]:
    """True bearing (deg 0..360) and 2D range in nautical miles."""
    dn = to_north_m - from_north_m
    de = to_east_m - from_east_m
    dist_m = math.hypot(dn, de)
    bearing_deg = math.degrees(math.atan2(de, dn)) % 360.0
    return bearing_deg, dist_m / NM_M


def avoid_explode_zone(
    own_north_m: float,
    own_east_m: float,
    desired_heading_deg: float,
    explode_zone: IqtZone,
    *,
    buffer_m: float = EXPLODE_ZONE_BUFFER_M,
) -> tuple[float, bool]:
    """Deflect a desired heading cleanly around Zone 1000 (WYPT2 Explode Jet).

    Returns ``(safe_heading_deg, deflected)``.
    """
    keepout_r = explode_zone.radius_m + buffer_m
    dn = explode_zone.north_m - own_north_m
    de = explode_zone.east_m - own_east_m
    dist = math.hypot(dn, de)
    if dist < 1.0:
        return (desired_heading_deg % 360.0), True

    brg_to_zone = math.degrees(math.atan2(de, dn)) % 360.0
    if dist <= keepout_r:
        # Inside safety buffer: turn directly away from zone center.
        return (brg_to_zone + 180.0) % 360.0, True

    # Project ray along desired_heading_deg up to 12 NM ahead.
    hdg_rad = math.radians(desired_heading_deg)
    ux, uz = math.cos(hdg_rad), math.sin(hdg_rad)
    along = dn * ux + de * uz
    if along <= 0.0 or along > 12.0 * NM_M:
        return desired_heading_deg % 360.0, False

    perp = abs(-dn * uz + de * ux)
    if perp >= keepout_r:
        return desired_heading_deg % 360.0, False

    # Tangent angle around keepout circle; pick side closer to desired heading.
    tangent_half_deg = math.degrees(math.asin(min(1.0, keepout_r / dist))) + 5.0
    cand_left = (brg_to_zone - tangent_half_deg) % 360.0
    cand_right = (brg_to_zone + tangent_half_deg) % 360.0

    def _ang_abs(a: float, b: float) -> float:
        return abs((a - b + 180.0) % 360.0 - 180.0)

    safe = (
        cand_left
        if _ang_abs(cand_left, desired_heading_deg) <= _ang_abs(cand_right, desired_heading_deg)
        else cand_right
    )
    return safe, True
