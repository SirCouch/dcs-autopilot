"""Read-only full-flight scoring from native observations and control receipts.

Controller stage names never establish contact, fuel flow, turns or separation.
This assesses one recorded experiment; even a pass is not aircraft qualification.
"""

from __future__ import annotations

import json
import math
from bisect import bisect_left, bisect_right
from statistics import median

from .config import MAX_COMMAND_TTL_S
from .models import wrap_radians
from .refueling import norm, relative_state, sub
from .refueling_control import (
    MAX_CONTROL_INTERVAL_S,
    MINIMUM_FUEL_WINDOW_GAIN,
    RefuelingConfig,
    safely_separated,
)
from .refueling_feed import parse_frame
from .refueling_shadow import RELAY_MARKER

_MAX_GAP = .15            # native Ready/decision timing uncertainty
# Continuity matches the longest feed interval the runtime controller accepts;
# acknowledgements must fall within half of the bridge command lifetime.
_OBS_GAP = MAX_CONTROL_INTERVAL_S
_ACK_NEAR = MAX_COMMAND_TTL_S/2
_EPS = 1e-8
_COMPLETE = "refueling separation complete; control released"
_NORMAL_REASONS = {_COMPLETE, "flight envelope exceeded: "+_COMPLETE}


def _time(row: dict) -> float | None:
    value = (row.get("telemetry") or {}).get("model_time_s")
    return (float(value) if isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value) and value >= 0 else None)


def _acknowledged(row: dict) -> bool:
    proof = row.get("control_proof") or {}
    return (row.get("armed") is True and row.get("control_active") is True
            and proof.get("acknowledged") is True and proof.get("session_matches") is True)


def _authority(rows: list[dict]) -> tuple[list[dict], list[str], dict | None]:
    acknowledgements, errors = [], []
    started = controlling = released = False
    previous_time = None
    session_suffix = None
    terminal = None
    for row in rows:
        if not started and row.get("armed") is not True:
            continue  # Disarmed preparation may reject a frame before the actual reset.
        started = True
        timestamp = _time(row)
        if timestamp is None or (previous_time is not None and timestamp < previous_time):
            errors.append("invalid or reversed session timeline")
        if timestamp is not None:
            previous_time = timestamp
        profile = row.get("refueling_profile") or {}
        if row.get("last_error") or profile.get("feed_error"):
            errors.append("session reported a flight fault")
        if profile.get("stage") in {"FAULT", "BREAKAWAY"}:
            errors.append("fault or breakaway cannot count as a refueling completion")
        if (profile.get("automatic_radio") or {}).get("error"):
            errors.append("native radio dispatch failed")
        if row.get("armed") is True:
            if released:
                errors.append("flight control re-armed after release")
            if _acknowledged(row) and timestamp is not None:
                suffix = row["control_proof"].get("session_suffix")
                if not isinstance(suffix, str) or not suffix.strip():
                    errors.append("acknowledged control session identity is missing")
                elif session_suffix is not None and suffix != session_suffix:
                    errors.append("acknowledged control session identity changed")
                session_suffix = suffix
                acknowledgements.append(row)
                controlling = True
            elif controlling:
                errors.append("acknowledged flight control was lost")
        elif row.get("armed") is False:
            released = True
            terminal = row
            if (row.get("control_active") is not False
                    or row.get("last_disarm_reason") not in _NORMAL_REASONS
                    or profile.get("stage") != "COMPLETE"
                    or profile.get("released") is not True):
                errors.append("flight control did not release through normal completion")
        else:
            errors.append("session authority state is missing")
    return acknowledgements, list(dict.fromkeys(errors)), terminal


def _dwell(samples: list[dict], predicate) -> tuple[float, float]:
    longest = current = 0.0
    previous = None
    for sample in samples:
        stable = predicate(sample)
        gap = sample["time"]-previous["time"] if previous else None
        if (stable and previous is not None and predicate(previous)
                and gap is not None and 0 < gap <= _OBS_GAP+_EPS):
            current += gap
        else:
            current = 0.0
        longest = max(longest, current)
        previous = sample
    return longest, current


def _fuel_windows(contact: list[dict]) -> tuple[list[dict], bool]:
    """Use three half-second medians across two seconds of continuous contact.

    Both halves must rise. A single spike, step or a discontinuous sensor reset
    cannot demonstrate sustained transfer or satisfy the filtered fuel target.
    """
    windows = []
    continuous = all(abs(b["fuel"]-a["fuel"]) <= .02+_EPS
                     for a, b in zip(contact, contact[1:], strict=False))
    times = [sample["time"] for sample in contact]
    for end, sample in enumerate(contact):
        start = bisect_right(times, sample["time"]-2+_EPS)-1
        if start < 0 or sample["time"]-times[start] > 2+_OBS_GAP+_EPS:
            continue
        window = contact[start:end+1]
        if any(b["time"]-a["time"] > _OBS_GAP+_EPS
               for a, b in zip(window, window[1:], strict=False)):
            continue
        first, last = window[0]["time"], sample["time"]
        groups = ([s for s in window if s["time"] <= first+.5+_EPS],
                  [s for s in window if first+.75-_EPS <= s["time"] <= first+1.25+_EPS],
                  [s for s in window if s["time"] >= last-.5-_EPS])
        if any(len(group) < 3 or group[-1]["time"]-group[0]["time"] < .4-_EPS
               for group in groups):
            continue
        early, middle, late = (median(s["fuel"] for s in group) for group in groups)
        if late-early >= .001-_EPS and middle-early >= .00025-_EPS \
                and late-middle >= .00025-_EPS:
            windows.append({"start": first, "end": last, "gain": late-early,
                            "filtered_fuel_fraction": late, "first_index": start,
                            "last_index": end})
    return windows, continuous


def _turn_extent(contact: list[dict], windows: list[dict]) -> float:
    """Heading excursion only within connected, positive-transfer intervals."""
    covered = set()
    for window in windows:
        covered.update(range(window["first_index"], window["last_index"]+1))
    largest = 0.0
    previous = None
    heading = low = high = 0.0
    for index in sorted(covered):
        sample = contact[index]
        if (previous is None or index != previous+1
                or sample["time"]-contact[previous]["time"] > _OBS_GAP+_EPS):
            heading = low = high = sample["heading"]
        else:
            heading += wrap_radians(sample["heading"]-contact[previous]["heading"])
            low, high = min(low, heading), max(high, heading)
            largest = max(largest, high-low)
        previous = index
    return math.degrees(largest)


def assess_flight(capture_lines: list[str], session_rows: list[dict], *, tanker_id: str,
                  config: RefuelingConfig | None = None) -> dict:
    """Independently require the complete acknowledged native refueling sequence.

    Station offsets and the fuel target come from the trial's own controller
    configuration, so a calibrated contact station is scored as flown.
    """
    config = config or RefuelingConfig()
    acknowledgements, authority_errors, terminal = _authority(session_rows)
    ack_times = [_time(row) for row in acknowledgements]
    errors, samples = [], []
    identity = previous = None
    native_hook = True
    missing_ack = 0
    for line in capture_lines:
        if RELAY_MARKER not in line:
            continue
        try:
            packet = line.split(RELAY_MARKER, 1)[1]
            frame = parse_frame(packet, 0)
            obs = frame.observation
            if obs.tanker.unit_id != tanker_id:
                continue
            current_identity = (obs.mission_id, obs.receiver_id, obs.tanker.unit_id)
            if identity is not None and identity != current_identity:
                raise ValueError("capture changed mission, receiver or selected tanker")
            identity = current_identity
            if previous is not None and (obs.sequence <= previous.sequence
                                         or obs.model_time <= previous.model_time):
                raise ValueError("capture sequence or time did not advance")
            previous = obs
            if not ack_times or not ack_times[0]-_EPS <= obs.model_time <= ack_times[-1]+_ACK_NEAR:
                continue
            begin = bisect_left(ack_times, obs.model_time-_ACK_NEAR-_EPS)
            end = bisect_right(ack_times, obs.model_time+_ACK_NEAR+_EPS)
            if begin == end:
                missing_ack += 1
            raw = json.loads(packet)
            version = raw.get("hook_version")
            native_hook = native_hook and (
                isinstance(version, int)
                and not isinstance(version, bool)
                and version >= 5
                and obs.source == "DCS_refueling_hook"
            )
            state = relative_state(frame.ownship, obs.tanker)
            p, v = state.position_m, state.velocity_mps
            samples.append({"time": obs.model_time, "position": p, "speed": norm(v),
                            "precontact_error": norm(sub(p, config.precontact_m)),
                            "separation_error": norm(sub(p, config.separation_m)),
                            "fuel": obs.fuel_fraction, "contact": obs.contact,
                            "door_open": obs.door_open, "ready": obs.ready_precontact,
                            "clearance": obs.clearance, "clearance_time": obs.clearance_time,
                            "radio_observer_available": raw.get("radio_observer_available") is True,
                            "heading": math.atan2(obs.tanker.forward.z, obs.tanker.forward.x)})
        except (ValueError, TypeError, KeyError) as exc:
            errors.append(str(exc))

    ready = next((s for s in samples if s["ready"]), None)
    closure_rows = [row for row in acknowledgements
                    if (row.get("refueling_profile") or {}).get("stage") == "CLOSURE"]
    closure_at = _time(closure_rows[0]) if closure_rows else None
    decision_at = closure_at
    if closure_rows:
        observation = (closure_rows[0].get("refueling_profile") or {}).get("observation")
        if observation is not None:
            observed_at = observation.get("model_time") if isinstance(observation, dict) else None
            if (isinstance(observed_at, (int, float)) and not isinstance(observed_at, bool)
                    and math.isfinite(observed_at) and closure_at is not None
                    and observed_at >= 0 and abs(observed_at-closure_at) <= _MAX_GAP+_EPS):
                decision_at = observed_at
            else:
                errors.append("closure decision observation timestamp is invalid")
    contact = [s for s in samples if s["contact"] is True]
    first_contact = contact[0]["time"] if contact else None
    disconnect_rows = [row for row in acknowledgements if (
        (row.get("refueling_profile") or {}).get("stage") == "DISCONNECT"
        and ((row.get("refueling_profile") or {}).get("guidance") or {}).get(
            "disconnect_requested") is True)]
    disconnect_at = _time(disconnect_rows[0]) if disconnect_rows else None
    # The actual native Ready call can precede its first captured frame. Do not
    # count that bounded observation delay as pre-call station dwell.
    precontact = [s for s in samples if ready and s["time"] <= ready["time"]]
    _, observed_precontact_dwell = _dwell(
        precontact, lambda s: s["precontact_error"] < 2 and s["speed"] < .4)
    precontact_dwell = max(0, observed_precontact_dwell-_MAX_GAP)
    clearance = [s for s in samples if ready and decision_at is not None
                 and decision_at-_MAX_GAP-_EPS <= s["time"] <= decision_at+_MAX_GAP+_EPS
                 and s["ready"] and s["clearance"] == "cleared"
                 and s["clearance_time"] is not None
                 and ready["time"]-_MAX_GAP-_EPS <= s["clearance_time"] <= decision_at+_EPS
                 and 0 <= s["time"]-s["clearance_time"] <= 120]
    permitted_approach = True
    for sample in samples:
        if sample["position"].x <= config.precontact_m.x+5 or (first_contact is not None
                                          and sample["time"] >= first_contact):
            continue
        if (not ready or ready["time"] > sample["time"]+_MAX_GAP+_EPS
                or not sample["ready"] or sample["clearance"] != "cleared"
                or sample["clearance_time"] is None
                or not ready["time"]-_MAX_GAP-_EPS <= sample["clearance_time"] <= sample["time"]
                or sample["time"]-sample["clearance_time"] > 120):
            permitted_approach = False
    between_contact_disconnect = [s for s in samples if first_contact is not None
                                  and disconnect_at is not None
                                  and first_contact <= s["time"] <= disconnect_at]
    transfer = [s for s in contact if disconnect_at is not None
                and s["time"] <= disconnect_at+_EPS]
    windows, fuel_continuous = _fuel_windows(transfer)
    turn = _turn_extent(transfer, windows)
    def reached(window: dict) -> bool:
        gain = window["filtered_fuel_fraction"]-transfer[0]["fuel"]
        if gain < MINIMUM_FUEL_WINDOW_GAIN-_EPS:
            return False
        if config.target_fuel_gain is not None:
            return gain >= config.target_fuel_gain-_EPS
        return window["filtered_fuel_fraction"] >= config.target_fuel_fraction-_EPS
    target_windows = [w for w in windows if transfer and reached(w)]
    separated = [s for s in samples if disconnect_at is not None and s["time"] >= disconnect_at
                 and s["contact"] is False and s["door_open"] is False]
    separation_at = separated[0]["time"] if separated else None
    separation_samples = [s for s in samples if separation_at is not None
                          and s["time"] >= separation_at]
    _, separation_dwell = _dwell(separation_samples, lambda s: (
        s["contact"] is False and s["door_open"] is False
        and safely_separated(s["position"], s["speed"], config.separation_m)))
    terminal_time = _time(terminal) if terminal else None
    complete = bool(terminal and not terminal.get("last_error")
                    and terminal.get("armed") is False and terminal.get("control_active") is False
                    and terminal.get("last_disarm_reason") in _NORMAL_REASONS
                    and (terminal.get("refueling_profile") or {}).get("stage") == "COMPLETE"
                    and (terminal.get("refueling_profile") or {}).get("released") is True
                    and terminal_time is not None and samples
                    # The last scored frame may follow the terminal row by up to
                    # the acknowledgement window; it must not trail it by more.
                    and -_ACK_NEAR-_EPS <= terminal_time-samples[-1]["time"]
                    <= _OBS_GAP+_EPS)
    # On a fresh generation-1 DCS launch, RadioCommandDialogsPanel is loaded
    # lazily on the first radio interaction (before Ready Precontact). Require
    # the native hook v5+ on every frame and radio_observer_available on every
    # frame from Ready Precontact (or any non-unknown clearance) onward.
    radio_frames = [
        s for s in samples
        if (ready is not None and s["time"] >= ready["time"] - _EPS)
        or s["ready"]
        or s["clearance"] != "unknown"
    ]
    native = bool(
        samples
        and native_hook
        and radio_frames
        and all(s["radio_observer_available"] for s in radio_frames)
    )
    checks = {
        "valid_independent_capture": bool(samples) and not errors,
        "native_bound_radio_evidence": native,
        "continuous_acknowledged_control": bool(acknowledgements) and not authority_errors
            and missing_ack == 0,
        "continuous_observations": bool(samples) and all(
            0 < b["time"]-a["time"] <= _OBS_GAP+_EPS
            for a, b in zip(samples, samples[1:], strict=False)),
        "stable_precontact_before_ready": bool(ready) and precontact_dwell >= 3-_EPS,
        "native_ready_and_fresh_clearance_before_closure": bool(
            ready and clearance and decision_at is not None
            and ready["time"] <= decision_at+_MAX_GAP+_EPS),
        "no_forward_approach_without_permission": permitted_approach,
        "contact_after_cleared_approach": bool(first_contact is not None and closure_at is not None
            and first_contact > closure_at and contact[0]["ready"]
            and contact[0]["clearance"] == "cleared"
            and contact[0]["clearance_time"] is not None
            and 0 <= first_contact-contact[0]["clearance_time"] <= 120),
        "continuous_contact_through_transfer": bool(between_contact_disconnect) and all(
            s["contact"] is True and s["door_open"] is True
            for s in between_contact_disconnect),
        "sustained_fuel_gain": bool(windows) and fuel_continuous,
        "filtered_fuel_target_before_disconnect": bool(target_windows),
        "fuel_transfer_during_tanker_turn": turn >= 5-_EPS,
        "acknowledged_dedicated_disconnect": bool(
            disconnect_at is not None and first_contact is not None
            and disconnect_at > first_contact),
        "native_disconnect_and_closed_door": bool(
            separation_at is not None and disconnect_at is not None
            and separation_at > disconnect_at),
        "stable_separation_ends_flight": separation_dwell >= 3-_EPS,
        "no_native_breakaway_or_return": not any(
            s["clearance"] in {"breakaway", "return_precontact"} for s in samples),
        "normal_complete_and_released": complete,
    }
    offsets = {}
    for name in ("x", "y", "z"):
        values = [getattr(s["position"], name) for s in transfer]
        offsets[name] = {"minimum": min(values) if values else None,
                         "median": median(values) if values else None,
                         "maximum": max(values) if values else None}
    return {"passed": all(checks.values()),
            "straight_sequence_passed": all(value for key, value in checks.items()
                                             if key != "fuel_transfer_during_tanker_turn"),
            "live_refueling_qualified": False, "checks": checks,
            "evidence": {"acknowledged_samples": len(acknowledgements),
                         "independent_samples": len(samples), "missing_ack_samples": missing_ack,
                         "identity": identity, "errors": list(dict.fromkeys(errors)),
                         "authority_errors": authority_errors,
                         "ready_time_s": ready["time"] if ready else None,
                         "closure_time_s": closure_at, "first_contact_time_s": first_contact,
                         "disconnect_intent_time_s": disconnect_at,
                         "native_disconnect_time_s": separation_at,
                         "precontact_dwell_s": precontact_dwell,
                         "observed_precontact_dwell_s": observed_precontact_dwell,
                         "precontact_dwell_lower_bound_s": precontact_dwell,
                         "ready_observation_uncertainty_s": _MAX_GAP,
                         "ready_timing_note": (
                             "Ready is first observed in a bound native frame, not at its exact "
                             "radio event time. The dwell lower bound subtracts 0.150 s; a valid "
                             "hold close to three seconds may conservatively fail this check."),
                         "ending_separation_dwell_s": separation_dwell,
                         "fuel_flow_windows": len(windows),
                         "maximum_filtered_fuel_fraction": max(
                             (w["filtered_fuel_fraction"] for w in windows), default=None),
                         "heading_change_during_transfer_deg": turn,
                         "contact_offset_m": offsets,
                         "contact_offset_is_calibration": False,
                         "scored_stations_m": {
                             "precontact": [config.precontact_m.x, config.precontact_m.y,
                                            config.precontact_m.z],
                             "contact": [config.contact_m.x, config.contact_m.y,
                                         config.contact_m.z],
                             "separation": [config.separation_m.x, config.separation_m.y,
                                            config.separation_m.z]},
                         "fuel_target": ({"gain": config.target_fuel_gain}
                                         if config.target_fuel_gain is not None
                                         else {"fraction": config.target_fuel_fraction})}}
