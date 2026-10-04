"""Read-only refueling capture: no command transport and no arming API."""

from __future__ import annotations

import json
import statistics
import time
from pathlib import Path

from .protocol import parse_telemetry
from .refueling import parse_refueling, relative_state
from .refueling_timing import TIMING_MARKER, analyze_export_timing

RELAY_MARKER = "DCS_AI_PILOT_REFUEL|"
DIAGNOSTIC_MARKER = "DCS_AI_PILOT_REFUEL_DIAG|"
RADIO_MARKER = "DCS_AI_PILOT_REFUEL_RADIO|"
HOOK_SOURCE = Path(__file__).resolve().parents[2] / "dcs" / "DCSAIPilotRefuelingHook.lua"


def install_refueling_hook(variant: Path, *, dry_run: bool = False) -> list[str]:
    from .installer import _atomic_write, _backup

    source = HOOK_SOURCE.read_bytes()
    destination = variant / "Scripts" / "Hooks" / HOOK_SOURCE.name
    current = destination.read_bytes() if destination.exists() else None
    if current == source:
        return [f"refueling hook already current at {destination}"]
    if dry_run:
        return [f"would install read-only refueling hook at {destination}"]
    messages = []
    if current is not None:
        messages.append(f"backed up refueling hook to {_backup(destination)}")
    _atomic_write(destination, source)
    return messages + [f"installed read-only refueling hook at {destination}"]


def analyze_capture(lines: list[str], *, tanker_id: str | None = None) -> dict:
    samples: list[dict] = []
    contact_offsets: list[tuple[float, float, float]] = []
    errors: list[str] = []
    ids: set[str] = set()
    seen: set[tuple[str, str, int]] = set()
    last: dict[str, tuple[float, int]] = {}
    gaps: list[float] = []
    diagnostics: set[str] = set()
    radio_states: set[str] = set()
    hook_versions: set[int] = set()
    radio_events: list[dict] = []
    for line in lines:
        if RADIO_MARKER in line:
            try:
                event = json.loads(line.split(RADIO_MARKER, 1)[1].strip())
                if isinstance(event, dict) and len(radio_events) < 200:
                    radio_events.append(event)
            except ValueError:
                errors.append("invalid radio callback JSON")
            continue
        if DIAGNOSTIC_MARKER in line:
            diagnostics.add(line.split(DIAGNOSTIC_MARKER, 1)[1].strip()[:300])
            continue
        if RELAY_MARKER in line:
            line = line.split(RELAY_MARKER, 1)[1].strip()
        elif not (line.lstrip().startswith("{") and '"DCSAI_REFUEL/1"' in line):
            continue
        try:
            obs = parse_refueling(line)
            if tanker_id is not None and obs.tanker.unit_id != tanker_id:
                continue
            raw = json.loads(line)
            if isinstance(raw.get("hook_version"), int):
                hook_versions.add(raw["hook_version"])
            if obs.ready_precontact:
                radio_states.add(obs.clearance)
            own = parse_telemetry(json.dumps(raw.get("ownship")).encode())
            if not obs.offline or obs.receiver_type != "F-16C_50" or own.aircraft != "F-16C_50":
                raise ValueError("capture requires an offline F-16 receiver")
            if abs(own.model_time - obs.model_time) > 0.01:
                raise ValueError("ownship and tanker observations are not synchronized")
            key = (obs.mission_id, obs.tanker.unit_id, obs.sequence)
            if key in seen:
                continue
            seen.add(key)
            stream = obs.mission_id + ":" + obs.tanker.unit_id
            previous = last.get(stream)
            if previous:
                if obs.model_time <= previous[0] or obs.sequence <= previous[1]:
                    raise ValueError("reordered refueling capture")
                gaps.append(obs.model_time - previous[0])
            last[stream] = (obs.model_time, obs.sequence)
            relative = relative_state(own, obs.tanker)
            p = relative.position_m
            ids.add(obs.tanker.unit_id)
            if obs.contact:
                contact_offsets.append((p.x, p.y, p.z))
            samples.append(
                {
                    "model_time": obs.model_time,
                    "tanker_id": obs.tanker.unit_id,
                    "fuel_fraction": obs.fuel_fraction,
                    "contact": obs.contact,
                    "door_open": obs.door_open,
                    "ready_precontact": obs.ready_precontact,
                    "clearance": obs.clearance,
                    "position_m": {"x": p.x, "y": p.y, "z": p.z},
                    "velocity_mps": {"x": relative.velocity_mps.x,
                                     "y": relative.velocity_mps.y,
                                     "z": relative.velocity_mps.z},
                    "radio_observer_available": raw.get("radio_observer_available") is True,
                }
            )
        except (TypeError, ValueError) as exc:
            if len(errors) < 20:
                errors.append(str(exc))
    blockers = [
        "Live Cleared Contact observation has not been qualified",
        "Contact offsets and axis response have not been qualified in DCS",
        "Live refueling session and disconnect behavior are not qualified",
    ]
    if not samples:
        blockers.insert(0, "No valid live refueling frames captured")
    if len(ids) > 1:
        blockers.insert(0, "Select one tanker explicitly before deriving contact geometry")
    offsets = None
    if contact_offsets and len(ids) == 1:
        offsets = {
            name: {"median": statistics.median(values), "min": min(values), "max": max(values)}
            for name, values in zip(
                ("forward_m", "up_m", "right_m"), zip(*contact_offsets, strict=True), strict=True
            )
        }
    return {
        "mode": "read_only_refueling_capture",
        "armed": False,
        "live_dcs_qualified": False,
        "samples": len(samples),
        "tankers": sorted(ids),
        "contact_samples": len(contact_offsets),
        "door_open_samples": sum(sample["door_open"] is True for sample in samples),
        "ready_precontact_samples": sum(sample["ready_precontact"] for sample in samples),
        "cleared_contact_samples": sum(sample["clearance"] == "cleared" for sample in samples),
        "observed_contact_offsets": offsets,
        "max_sample_gap_s": max(gaps, default=None),
        "errors": errors,
        "hook_diagnostics": sorted(diagnostics),
        "hook_versions": sorted(hook_versions),
        "export_timing": analyze_export_timing(lines),
        "observed_radio_states_after_ready": sorted(radio_states),
        "radio_callback_events": radio_events,
        "blockers": blockers,
        "first_sample": samples[0] if samples else None,
        "last_sample": samples[-1] if samples else None,
    }


def capture(
    log_path: Path,
    output: Path,
    *,
    duration_s: float = 15,
    tanker_id: str | None = None,
    replay: bool = False,
) -> dict:
    if not 0 < duration_s <= 3600:
        raise ValueError("capture duration must be between 0 and 3600 seconds")
    if output.suffix.lower() == ".ndjson":
        raise ValueError("capture report must use a different suffix than its .ndjson sidecar")
    output.parent.mkdir(parents=True, exist_ok=True)
    records: list[str] = []
    if replay:
        records = log_path.read_text(encoding="utf-8", errors="replace").splitlines()
    else:
        deadline = time.monotonic() + duration_s
        # Tail from the end: historical contact must never look like live evidence.
        with log_path.open("r", encoding="utf-8", errors="replace") as stream:
            stream.seek(0, 2)
            offset = stream.tell()
            carry = ""
            while time.monotonic() < deadline:
                if log_path.stat().st_size < offset:
                    raise ValueError("DCS log rotated during capture; start a new capture")
                chunk = stream.read()
                offset = stream.tell()
                lines = (carry + chunk).splitlines(keepends=True)
                carry = ""
                if lines and not lines[-1].endswith(("\n", "\r")):
                    carry = lines.pop()
                records.extend(line.strip() for line in lines
                               if any(marker in line for marker in
                                      (RELAY_MARKER, DIAGNOSTIC_MARKER, RADIO_MARKER,
                                       TIMING_MARKER)))
                time.sleep(0.05)
    report = analyze_capture(records, tanker_id=tanker_id)
    report["replay"] = replay
    output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    output.with_suffix(".ndjson").write_text(
        "\n".join(
            line.split(RELAY_MARKER, 1)[-1]
            for line in records
            if RELAY_MARKER in line or DIAGNOSTIC_MARKER in line or RADIO_MARKER in line
            or TIMING_MARKER in line
            or (line.lstrip().startswith("{") and '"DCSAI_REFUEL/1"' in line)
        )
        + "\n",
        encoding="utf-8",
    )
    return report
