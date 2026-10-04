"""Measure the F-16/KC-135 contact offset from independently captured contact.

Read-only: parses paired native frames (from a trial capture or ``dcs.log``),
never opens a socket or touches the aircraft. A typical source is a manually
flown contact with the capture hook installed. The controller's built-in
``contact_m`` is synthetic; only an accepted calibration file may replace it.
"""

from __future__ import annotations

import hashlib
import json
import math
import zipfile
from bisect import bisect_left, bisect_right
from contextlib import suppress
from dataclasses import replace
from pathlib import Path
from statistics import median

from .models import Vec3
from .refueling import norm, relative_state, sub
from .refueling_control import RefuelingConfig
from .refueling_feed import parse_frame
from .refueling_shadow import RELAY_MARKER

CALIBRATION_SCHEMA = "DCSAI_REFUEL_CONTACT_CALIBRATION/1"
# A boom contact outside this box is not a plausible KC-135 receptacle position
# for an F-16 unit origin; reject rather than steer toward it.
CONTACT_BOUNDS_M = {"x": (-45.0, -12.0), "y": (-16.0, -3.5), "z": (-4.0, 4.0)}
MIN_STEADY_SAMPLES = 40          # about two seconds of 20 Hz paired frames
MIN_INTERVAL_S = 2.0
MAX_STEADY_SPEED_MPS = 1.0
SETTLE_S = 0.5                   # discard the capture transient after contact onset
MAX_SPREAD_M = 3.0               # per-axis 10th..90th percentile width
MAX_GAP_S = 0.15


def _percentile(values: list[float], fraction: float) -> float:
    ordered = sorted(values)
    position = (len(ordered)-1) * fraction
    low, high = math.floor(position), math.ceil(position)
    return ordered[low] + (ordered[high]-ordered[low]) * (position-low)


def calibrate_contact(lines: list[str], *, tanker_id: str) -> dict:
    """Return contact statistics and an accepted ``contact_m`` or the reasons not."""
    if not isinstance(tanker_id, str) or not tanker_id.strip():
        raise ValueError("an exact tanker unit name is required")
    samples, errors = [], []
    identity = None
    for line in lines:
        if RELAY_MARKER not in line:
            continue
        try:
            frame = parse_frame(line.split(RELAY_MARKER, 1)[1].strip(), 0)
        except (ValueError, TypeError, KeyError) as exc:
            errors.append(str(exc))
            continue
        obs = frame.observation
        if obs.tanker.unit_id != tanker_id:
            continue
        current = (obs.mission_id, obs.receiver_id, obs.tanker.unit_id, obs.tanker.aircraft)
        if identity is not None and current != identity:
            errors.append("capture changed mission, receiver or tanker")
            continue
        identity = current
        state = relative_state(frame.ownship, obs.tanker)
        samples.append({"time": obs.model_time, "contact": obs.contact is True,
                        "door_open": obs.door_open is True,
                        "position": state.position_m, "speed": norm(state.velocity_mps)})
    samples.sort(key=lambda sample: sample["time"])
    intervals, current = [], []
    for sample in samples:
        engaged = sample["contact"] and sample["door_open"]
        if engaged and current and sample["time"]-current[-1]["time"] <= MAX_GAP_S:
            current.append(sample)
            continue
        if current:
            intervals.append(current)
        current = [sample] if engaged else []
    if current:
        intervals.append(current)
    steady = []
    for interval in intervals:
        onset = interval[0]["time"]
        steady.extend(sample for sample in interval
                      if sample["time"] >= onset+SETTLE_S
                      and sample["speed"] <= MAX_STEADY_SPEED_MPS)
    longest = max((interval[-1]["time"]-interval[0]["time"] for interval in intervals),
                  default=0.0)
    reasons = []
    if identity is None or identity[3] != "KC-135":
        reasons.append("no paired frames for a KC-135 tanker with this unit name")
    if errors:
        reasons.append(f"{len(errors)} capture frames failed to parse")
    return {
        "schema": CALIBRATION_SCHEMA, "source_kind": "native_capture", "scope": "tanker_unit",
        "tanker_id": tanker_id, "tanker_type": "KC-135", "receiver_type": "F-16C_50",
        "identity": None if identity is None else list(identity),
        "frames": len(samples), "contact_intervals": len(intervals),
        **_summarize([sample["position"] for sample in steady], longest, reasons),
        "errors": errors[:20],
    }


def _summarize(steady: list[Vec3], longest: float, reasons: list[str]) -> dict:
    """Shared statistics and acceptance criteria for every calibration source."""
    reasons = list(reasons)
    axes = {}
    for name in ("x", "y", "z"):
        values = [getattr(position, name) for position in steady]
        axes[name] = None if not values else {
            "median": median(values), "p10": _percentile(values, .1),
            "p90": _percentile(values, .9), "minimum": min(values), "maximum": max(values)}
    if len(steady) < MIN_STEADY_SAMPLES:
        reasons.append(f"{len(steady)} steady contact samples; {MIN_STEADY_SAMPLES} required")
    if longest < MIN_INTERVAL_S:
        reasons.append(f"longest continuous contact {longest:.2f} s; {MIN_INTERVAL_S} s required")
    contact_m = None
    if all(axes.values()):
        contact_m = Vec3(axes["x"]["median"], axes["y"]["median"], axes["z"]["median"])
        for name, (low, high) in CONTACT_BOUNDS_M.items():
            value = getattr(contact_m, name)
            if not low <= value <= high:
                reasons.append(f"median contact {name}={value:.2f} m outside [{low}, {high}]")
            spread = axes[name]["p90"]-axes[name]["p10"]
            if spread > MAX_SPREAD_M:
                reasons.append(f"contact {name} spread {spread:.2f} m exceeds {MAX_SPREAD_M} m")
        try:
            replace(RefuelingConfig(), contact_m=contact_m)
        except ValueError as exc:
            reasons.append(f"incompatible with the precontact/separation stations: {exc}")
    return {
        "accepted": not reasons, "longest_contact_s": round(longest, 3),
        "steady_samples": len(steady), "axes_m": axes,
        "contact_m": None if contact_m is None else
        {"x": contact_m.x, "y": contact_m.y, "z": contact_m.z},
        "criteria": {"bounds_m": CONTACT_BOUNDS_M, "min_steady_samples": MIN_STEADY_SAMPLES,
                     "min_interval_s": MIN_INTERVAL_S, "settle_s": SETTLE_S,
                     "max_steady_speed_mps": MAX_STEADY_SPEED_MPS,
                     "max_spread_m": MAX_SPREAD_M},
        "reasons": reasons,
        "note": "Unit-origin offset in the tanker frame (forward, up, right); "
                "valid only for this aircraft pair and loadout.",
    }


# --- Tacview (ACMI 2.x) source -------------------------------------------------
# A Tacview recording of a contact (for example a local replay of a multiplayer
# track) gives the receiver/tanker geometry when no native capture exists. The
# frame convention was validated against a native paired capture of the V6 live
# trial: 341 samples, median error 0.33/0.07/0.02 m (forward/up/right).
EARTH_RADIUS_M = 6378137.0
# ACMI ``T=`` arity: position; position+U/V; position+attitude; everything.
_ACMI_SLOTS = {3: (0, 1, 2), 5: (0, 1, 2, 6, 7), 6: (0, 1, 2, 3, 4, 5),
               9: (0, 1, 2, 3, 4, 5, 6, 7, 8)}
TACVIEW_MIN_TRANSFER_KGPS = 5.0   # boom transfer was ~22 kg/s; burn is about -0.7
TACVIEW_RATE_WINDOW_S = 2.0
TACVIEW_MAX_TANKER_RANGE_M = 60.0
TACVIEW_MAX_INTERPOLATION_GAP_S = 1.0
TACVIEW_MIN_ALTITUDE_M = 1000.0


def _acmi_text(path: Path) -> str:
    if zipfile.is_zipfile(path):
        with zipfile.ZipFile(path) as archive:
            return archive.read(archive.namelist()[0]).decode("utf-8-sig", errors="replace")
    return path.read_text(encoding="utf-8-sig", errors="replace")


def read_acmi(path: Path, *, include_ai: bool = False,
              ) -> tuple[float, float, dict[str, dict], dict[str, list]]:
    """Series for KC-135 tankers and the local F-16C (Importance=1), or every
    F-16C_50 when ``include_ai`` (AI receivers carry no fuel data).

    Each series row is ``(time, [lon, lat, alt, roll, pitch, yaw, u, v, heading],
    fuel_kg or None)``; empty ACMI fields keep the previous value.
    """
    lon0 = lat0 = 0.0
    time = 0.0
    props: dict[str, dict] = {}
    state: dict[str, list] = {}
    series: dict[str, list] = {}
    pending = ""
    for raw in _acmi_text(path).splitlines():
        if raw.endswith(chr(92)):          # ACMI line continuation backslash
            pending += raw[:-1] + " "
            continue
        line, pending = pending + raw, ""
        if line.startswith("#"):
            with suppress(ValueError):
                time = float(line[1:])
            continue
        if line.startswith("0,"):
            for part in line[2:].split(","):
                key, _, value = part.partition("=")
                if key == "ReferenceLongitude":
                    lon0 = float(value)
                elif key == "ReferenceLatitude":
                    lat0 = float(value)
            continue
        if not line or line[0] in "-/F":
            continue
        object_id, _, rest = line.partition(",")
        fields = dict(part.partition("=")[::2] for part in rest.split(","))
        known = props.setdefault(object_id, {})
        for key in ("Name", "Pilot", "Importance", "Type"):
            if key in fields:
                known[key] = fields[key]
        name = known.get("Name")
        if name != "KC-135" and not (name == "F-16C_50" and (
                include_ai or known.get("Importance") == "1")):
            continue
        current = state.setdefault(object_id, [None]*9)
        moved = False
        if "T" in fields:
            parts = fields["T"].split("|")
            slots = _ACMI_SLOTS.get(len(parts))
            if slots is not None:
                for slot, value in zip(slots, parts, strict=True):
                    if value != "":
                        current[slot] = float(value)
                moved = True
        fuel = None
        if "FuelWeight" in fields:
            try:
                fuel = float(fields["FuelWeight"])
            except ValueError:
                fuel = None
        if (moved or fuel is not None) and None not in current[:3]:
            series.setdefault(object_id, []).append((time, list(current), fuel))
    return lon0, lat0, props, series


def _interpolate(rows: list, times: list[float], at: float) -> list[float] | None:
    index = bisect_left(times, at)
    if index == 0 or index >= len(rows):
        return None
    (t0, a, _), (t1, b, _) = rows[index-1], rows[index]
    if t1-t0 > TACVIEW_MAX_INTERPOLATION_GAP_S or t1 <= t0:
        return None
    weight = (at-t0)/(t1-t0)
    result = []
    for slot in range(6):
        x = 0.0 if a[slot] is None else a[slot]
        y = x if b[slot] is None else b[slot]
        delta = ((y-x+180) % 360-180) if slot >= 3 else y-x
        result.append(x+weight*delta)
    return result


def tanker_frame_offset(tanker: list[float], receiver: list[float], lat0: float) -> Vec3:
    """Receiver origin in the tanker body frame (forward, up, right), metres.

    ``tanker``/``receiver`` are ACMI [lon, lat, alt, roll, pitch, yaw] offsets from
    the recording's reference point; yaw is true heading, roll right-wing-down.
    """
    lon, lat, alt, roll, pitch, yaw = (tanker[i] or 0.0 for i in range(6))
    north = math.radians(receiver[1]-lat) * EARTH_RADIUS_M
    east = math.radians(receiver[0]-lon) * EARTH_RADIUS_M * math.cos(math.radians(lat0+lat))
    down = -(receiver[2]-alt)
    psi, theta, phi = math.radians(yaw), math.radians(pitch), math.radians(roll)
    forward = (math.cos(theta)*math.cos(psi), math.cos(theta)*math.sin(psi), -math.sin(theta))
    right = (math.sin(phi)*math.sin(theta)*math.cos(psi)-math.cos(phi)*math.sin(psi),
             math.sin(phi)*math.sin(theta)*math.sin(psi)+math.cos(phi)*math.cos(psi),
             math.sin(phi)*math.cos(theta))
    body_down = (math.cos(phi)*math.sin(theta)*math.cos(psi)+math.sin(phi)*math.sin(psi),
                 math.cos(phi)*math.sin(theta)*math.sin(psi)-math.sin(phi)*math.cos(psi),
                 math.cos(phi)*math.cos(theta))
    displacement = (north, east, down)

    def project(axis: tuple[float, float, float]) -> float:
        return sum(a*b for a, b in zip(displacement, axis, strict=True))

    return Vec3(project(forward), -project(body_down), project(right))


def tacview_contacts(path: Path) -> tuple[list[list[dict]], dict]:
    """Contact intervals: sustained receiver fuel gain beside one KC-135."""
    _, lat0, props, series = read_acmi(path)
    tankers = {oid: (rows, [row[0] for row in rows]) for oid, rows in series.items()
               if props[oid].get("Name") == "KC-135"}
    intervals: list[list[dict]] = []
    for oid, rows in series.items():
        if props[oid].get("Name") != "F-16C_50":
            continue
        fuel = [(row[0], row[2]) for row in rows if row[2] is not None]
        fuel_times = [time for time, _ in fuel]
        current: list[dict] = []
        for time, own, _ in rows:
            low = bisect_left(fuel_times, time-TACVIEW_RATE_WINDOW_S/2)
            high = bisect_right(fuel_times, time+TACVIEW_RATE_WINDOW_S/2)-1
            span = fuel_times[high]-fuel_times[low] if 0 <= low < high else 0.0
            rate = (fuel[high][1]-fuel[low][1])/span if span >= TACVIEW_RATE_WINDOW_S*.75 else None
            sample = None
            if (rate is not None and rate >= TACVIEW_MIN_TRANSFER_KGPS
                    and own[2] >= TACVIEW_MIN_ALTITUDE_M):
                for tanker_id, (tanker_rows, times) in tankers.items():
                    tanker = _interpolate(tanker_rows, times, time)
                    if tanker is None:
                        continue
                    offset = tanker_frame_offset(tanker, own, lat0)
                    if norm(offset) <= TACVIEW_MAX_TANKER_RANGE_M and (
                            sample is None or norm(offset) < norm(sample["position"])):
                        sample = {"time": time, "position": offset, "tanker": tanker_id,
                                  "receiver": oid, "rate_kgps": rate}
            if sample is not None and current and (
                    sample["time"]-current[-1]["time"] > TACVIEW_MAX_INTERPOLATION_GAP_S
                    or sample["tanker"] != current[-1]["tanker"]):
                intervals.append(current)
                current = []
            if sample is not None:
                current.append(sample)
            elif current:
                intervals.append(current)
                current = []
        if current:
            intervals.append(current)
    meta = {"tankers": {oid: props[oid].get("Pilot") for oid in tankers},
            "receivers": {oid: props[oid].get("Pilot") for oid in series
                          if props[oid].get("Name") == "F-16C_50"}}
    return intervals, meta


def calibrate_contact_tacview(paths: list[Path]) -> dict:
    """Aircraft-pair calibration from Tacview contacts (KC-135 boom, F-16C_50)."""
    if not paths:
        raise ValueError("at least one Tacview recording is required")
    steady: list[Vec3] = []
    longest = 0.0
    sources = []
    for path in paths:
        intervals, meta = tacview_contacts(path)
        used = 0
        for interval in intervals:
            onset, end = interval[0]["time"], interval[-1]["time"]
            longest = max(longest, end-onset)
            for previous, sample in zip(interval, interval[1:], strict=False):
                dt = sample["time"]-previous["time"]
                if dt <= 0 or sample["time"] < onset+SETTLE_S or sample["time"] > end-SETTLE_S:
                    continue
                speed = norm(sub(sample["position"], previous["position"]))/dt
                if speed <= MAX_STEADY_SPEED_MPS:
                    steady.append(sample["position"])
                    used += 1
        sources.append({"path": str(path.resolve()),
                        "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                        "contact_intervals": len(intervals), "steady_samples": used,
                        "interval_spans_s": [[round(i[0]["time"], 2), round(i[-1]["time"], 2)]
                                             for i in intervals],
                        **meta})
    return {
        "schema": CALIBRATION_SCHEMA, "source_kind": "tacview", "scope": "aircraft_pair",
        "tanker_id": None, "tanker_type": "KC-135", "receiver_type": "F-16C_50",
        "contact_detection": {"min_transfer_kgps": TACVIEW_MIN_TRANSFER_KGPS,
                              "rate_window_s": TACVIEW_RATE_WINDOW_S,
                              "max_tanker_range_m": TACVIEW_MAX_TANKER_RANGE_M,
                              "min_altitude_m": TACVIEW_MIN_ALTITUDE_M},
        "contact_intervals": sum(source["contact_intervals"] for source in sources),
        "sources": sources,
        **_summarize(steady, longest, []),
    }


AI_MIN_HOLD_S = 10.0          # AI boom holds lasted ~50 s; precontact pauses are brief
AI_MAX_HOLD_SPEED_MPS = 0.3
AI_MAX_RECEIVER_DISAGREEMENT_M = 1.0


def tacview_ai_holds(path: Path) -> tuple[list[list[dict]], dict]:
    """Steady AI F-16C_50 holds inside the boom box behind one KC-135.

    AI receivers have no recorded fuel, so this is geometric: DCS flies an AI
    receiver to its refuelling point and holds there during transfer.
    """
    _, lat0, props, series = read_acmi(path, include_ai=True)
    tankers = {oid: (rows, [row[0] for row in rows]) for oid, rows in series.items()
               if props[oid].get("Name") == "KC-135"}
    holds: list[list[dict]] = []
    for oid, rows in series.items():
        if props[oid].get("Name") != "F-16C_50" or props[oid].get("Importance") == "1":
            continue
        current: list[dict] = []
        previous = None
        for time, own, _ in rows:
            sample = None
            for tanker_id, (tanker_rows, times) in tankers.items():
                tanker = _interpolate(tanker_rows, times, time)
                if tanker is None:
                    continue
                offset = tanker_frame_offset(tanker, own, lat0)
                if all(low <= getattr(offset, axis) <= high
                       for axis, (low, high) in CONTACT_BOUNDS_M.items()):
                    sample = {"time": time, "position": offset, "tanker": tanker_id,
                              "receiver": oid}
            steady = bool(sample and previous and previous["tanker"] == sample["tanker"]
                          and 0 < sample["time"]-previous["time"] <= TACVIEW_MAX_INTERPOLATION_GAP_S
                          and norm(sub(sample["position"], previous["position"]))
                          / (sample["time"]-previous["time"]) <= AI_MAX_HOLD_SPEED_MPS)
            if steady:
                if not current:
                    current.append(previous)
                current.append(sample)
            elif current:
                holds.append(current)
                current = []
            previous = sample
        if current:
            holds.append(current)
    holds = [hold for hold in holds if hold[-1]["time"]-hold[0]["time"] >= AI_MIN_HOLD_S]
    meta = {"tankers": {oid: props[oid].get("Pilot") for oid in tankers},
            "ai_receivers": sorted({hold[0]["receiver"] for hold in holds})}
    return holds, meta


def calibrate_contact_tacview_ai(paths: list[Path]) -> dict:
    """Aircraft-pair calibration from AI F-16C_50 refuelling holds (weaker evidence)."""
    if not paths:
        raise ValueError("at least one Tacview recording is required")
    steady: list[Vec3] = []
    medians: list[Vec3] = []
    longest = 0.0
    sources = []
    for path in paths:
        holds, meta = tacview_ai_holds(path)
        for hold in holds:
            longest = max(longest, hold[-1]["time"]-hold[0]["time"])
            inner = [sample["position"] for sample in hold
                     if hold[0]["time"]+SETTLE_S <= sample["time"] <= hold[-1]["time"]-SETTLE_S]
            steady.extend(inner)
            if inner:
                medians.append(Vec3(*(median(getattr(v, axis) for v in inner)
                                      for axis in ("x", "y", "z"))))
        sources.append({"path": str(path.resolve()),
                        "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                        "holds": len(holds),
                        "hold_spans_s": [[round(h[0]["time"], 2), round(h[-1]["time"], 2)]
                                         for h in holds], **meta})
    reasons = []
    if len(medians) < 2:
        reasons.append(f"{len(medians)} AI refuelling holds; 2 required for consistency")
    summary = _summarize(steady, longest, reasons)
    if summary["contact_m"] is not None:
        centre = Vec3(**summary["contact_m"])
        worst = max((norm(sub(m, centre)) for m in medians), default=0.0)
        summary["max_hold_disagreement_m"] = round(worst, 3)
        if worst > AI_MAX_RECEIVER_DISAGREEMENT_M:
            summary["reasons"].append(
                f"AI holds disagree by {worst:.2f} m (> {AI_MAX_RECEIVER_DISAGREEMENT_M} m)")
            summary["accepted"] = False
    return {
        "schema": CALIBRATION_SCHEMA, "source_kind": "tacview_ai_receiver",
        "scope": "aircraft_pair", "tanker_id": None, "tanker_type": "KC-135",
        "receiver_type": "F-16C_50",
        "evidence_note": "Geometric: DCS AI F-16C_50 refuelling holds inside the boom box. "
                         "Assumes the AI refuelling point equals the player's boom contact "
                         "geometry; a player contact capture supersedes this.",
        "contact_detection": {"min_hold_s": AI_MIN_HOLD_S,
                              "max_hold_speed_mps": AI_MAX_HOLD_SPEED_MPS,
                              "max_receiver_disagreement_m": AI_MAX_RECEIVER_DISAGREEMENT_M,
                              "box_m": CONTACT_BOUNDS_M},
        "holds": len(medians), "sources": sources, **summary,
    }


def write_tacview_calibration(paths: list[Path], output: Path, *, ai: bool = False) -> dict:
    result = calibrate_contact_tacview_ai(paths) if ai else calibrate_contact_tacview(paths)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("x", encoding="utf-8") as stream:
        stream.write(json.dumps(result, indent=2, allow_nan=False) + "\n")
    return result


def write_calibration(source: Path, output: Path, *, tanker_id: str) -> dict:
    data = source.read_bytes()
    result = calibrate_contact(data.decode("utf-8", errors="replace").splitlines(),
                               tanker_id=tanker_id)
    result["source"] = {"path": str(source.resolve()),
                        "sha256": hashlib.sha256(data).hexdigest()}
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("x", encoding="utf-8") as stream:
        stream.write(json.dumps(result, indent=2, allow_nan=False) + "\n")
    return result


def load_contact_calibration(path: Path, *, tanker_id: str) -> tuple[Vec3, dict]:
    """Return an accepted, revalidated contact offset and the file's provenance."""
    data = path.read_bytes()
    try:
        record = json.loads(data)
    except json.JSONDecodeError as exc:
        raise ValueError("contact calibration is not valid JSON") from exc
    if not isinstance(record, dict) or record.get("schema") != CALIBRATION_SCHEMA:
        raise ValueError("unsupported contact calibration schema")
    if record.get("accepted") is not True or record.get("reasons"):
        raise ValueError("contact calibration was not accepted")
    pair = (record.get("scope") == "aircraft_pair" and record.get("tanker_type") == "KC-135"
            and record.get("receiver_type") == "F-16C_50")
    if record.get("tanker_id") != tanker_id and not pair:
        raise ValueError("contact calibration was measured for a different tanker")
    offset = record.get("contact_m")
    if not isinstance(offset, dict):
        raise ValueError("contact calibration has no contact offset")
    contact = Vec3.from_mapping(offset, "contact_m")
    for name, (low, high) in CONTACT_BOUNDS_M.items():
        if not low <= getattr(contact, name) <= high:
            raise ValueError(f"calibrated contact {name} is outside the plausible boom envelope")
    replace(RefuelingConfig(), contact_m=contact)  # station ordering
    return contact, {"path": str(path.resolve()), "sha256": hashlib.sha256(data).hexdigest(),
                     "contact_m": {"x": contact.x, "y": contact.y, "z": contact.z},
                     "steady_samples": record.get("steady_samples")}
