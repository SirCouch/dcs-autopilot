"""Automatic reset/resume/capture/pause trials in an already loaded offline DCS mission.

Exclusive FlightSession ownership prevents resetting another controller's flight.
Repeated shadow trials have no arm path. A separate single station trial can
request at most one arm with the existing exact confirmation. Unknown lifecycle
state stops either runner; no blind reset, retry or re-arm follows a failure.
"""

from __future__ import annotations

import hashlib
import json
import math
import time
from pathlib import Path

from .config import runtime_config_from_environment
from .practice import PracticeClient, PracticeError
from .refueling_control import RefuelingConfig
from .refueling_hook_timing import TIMING_MARKER as HOOK_TIMING_MARKER
from .refueling_hook_timing import analyze_hook_timing
from .refueling_loop import replay_capture, write_json
from .refueling_radio import RefuelingRadioSequence
from .refueling_setup import SetupError
from .refueling_shadow import DIAGNOSTIC_MARKER, RADIO_MARKER, RELAY_MARKER
from .refueling_station import assess_station
from .refueling_timing import TIMING_MARKER, analyze_export_timing
from .session import ARM_CONFIRMATION, FlightSession, FlightSessionError

MAX_STATION_DURATION_S = 60
CAPTURE_MARKERS = (
    RELAY_MARKER, RADIO_MARKER, DIAGNOSTIC_MARKER, TIMING_MARKER, HOOK_TIMING_MARKER,
    "DCS_AI_PILOT_SETUP_DIAG|", "DCS_AI_PILOT_SETUP_GUI_DIAG|",
    "DCS_AI_PILOT_SETUP_NATIVE_DIAG|",
)


def _read_tail(source, log: Path, identity: int, carry: bytes) -> tuple[list[str], bytes]:
    state = log.stat()
    if state.st_ino != identity or state.st_size < source.tell():
        raise ValueError("DCS log rotated during the trial")
    if state.st_size-source.tell() > 262_144:
        raise ValueError("DCS shadow capture backlog exceeded limit")
    lines = (carry + source.read(262_144)).split(b"\n")
    carry = lines.pop()
    if len(carry) > 16_384:
        raise ValueError("oversized partial DCS log line")
    return [line.decode("utf-8", errors="strict").strip() for line in lines], carry


def assess_setup(result: dict, *, prepare_cockpit: bool, call_ready: bool) -> dict:
    """Score observed switch/radio state, never a successful dispatch alone."""
    capture = result["capture"]
    checks = {}
    if prepare_cockpit:
        checks["air_refuel_open_observed"] = capture["door_open_samples"] > 0
    if call_ready:
        # The independent hook binds this state to the occupied receiver and
        # exact tanker using the preceding addressed Intent-to-Refuel exchange.
        checks["ready_precontact_observed"] = capture["ready_precontact_samples"] > 0
    return {"requested": bool(checks), "passed": all(checks.values()), "checks": checks}


def run_shadow_trials(
    output: Path, *, log: Path, mission: Path, tanker_id: str,
    attempts: int = 3, duration_s: float = 5,
    wait_ready_s: float = 0,
    prepare_cockpit: bool = False, call_ready: bool = False,
    session: FlightSession | None = None, client: PracticeClient | None = None,
) -> dict:
    return _run_trials(
        output, log=log, mission=mission, tanker_id=tanker_id, attempts=attempts,
        duration_s=duration_s, wait_ready_s=wait_ready_s, prepare_cockpit=prepare_cockpit,
        call_ready=call_ready, session=session, client=client,
    )


def run_station_trial(
    output: Path, *, log: Path, mission: Path, tanker_id: str,
    duration_s: float = 10, wait_ready_s: float = 0, confirmation: str | None = None,
    max_tanker_angular_rate_rps: float = .035,
    session: FlightSession | None = None, client: PracticeClient | None = None,
) -> dict:
    """One precontact-only trial, shadow by default, with no automatic re-arm."""
    if (isinstance(duration_s, bool) or not math.isfinite(duration_s)
            or not 1 <= duration_s <= MAX_STATION_DURATION_S):
        raise ValueError(f"station control duration must be 1..{MAX_STATION_DURATION_S} seconds")
    if confirmation is not None and confirmation != ARM_CONFIRMATION:
        raise ValueError("live station trial requires the exact arming confirmation")
    RefuelingConfig(max_tanker_angular_rate_rps=max_tanker_angular_rate_rps)
    return _run_trials(
        output, log=log, mission=mission, tanker_id=tanker_id, attempts=1,
        # A disarmed rehearsal checks fresh arming gates and the exact profile;
        # longer uncontrolled coasting cannot validate a hypothetical hold.
        duration_s=duration_s+5 if confirmation else min(duration_s+5, 15),
        wait_ready_s=wait_ready_s, prepare_cockpit=True,
        call_ready=False, session=session, client=client, station_duration_s=duration_s,
        confirmation=confirmation,
        max_tanker_angular_rate_rps=max_tanker_angular_rate_rps,
    )


def _run_trials(
    output: Path, *, log: Path, mission: Path, tanker_id: str,
    attempts: int, duration_s: float, wait_ready_s: float,
    prepare_cockpit: bool, call_ready: bool,
    session: FlightSession | None, client: PracticeClient | None,
    station_duration_s: float | None = None, confirmation: str | None = None,
    max_tanker_angular_rate_rps: float = .035,
) -> dict:
    # Native speech can exceed 15 seconds before Ready is legal to send.
    # The longer window is available only to disarmed radio shadow trials.
    duration_limit_s = (MAX_STATION_DURATION_S+5 if station_duration_s is not None
                        else 60 if call_ready else 15)
    if (isinstance(attempts, bool) or not isinstance(attempts, int) or not 1 <= attempts <= 20
            or not math.isfinite(duration_s) or not 1 <= duration_s <= duration_limit_s
            or not math.isfinite(wait_ready_s) or not 0 <= wait_ready_s <= 180):
        raise ValueError(f"shadow trials require 1..20 attempts of 1..{duration_limit_s} seconds")
    if not tanker_id.strip() or not log.is_file() or not mission.is_file():
        raise ValueError("existing DCS log, mission and exact tanker name required")
    if call_ready and not prepare_cockpit:
        raise ValueError("native Ready call requires explicit cockpit preparation")
    if confirmation is not None and (confirmation != ARM_CONFIRMATION
                                     or station_duration_s is None or attempts != 1):
        raise ValueError("control requires a single bounded station trial and exact confirmation")
    metadata_path = mission.with_suffix(".json")
    metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    digest = hashlib.sha256(mission.read_bytes()).hexdigest()
    if metadata.get("output_sha256") != digest:
        raise ValueError("mission hash differs from its setup sidecar")
    output.mkdir(parents=True, exist_ok=False)
    mode = "precontact_station_trial" if station_duration_s else "automated_dcs_shadow_trials"
    source_dir = Path(__file__).parent
    hooks_dir = log.resolve().parent.parent/"Scripts"/"Hooks"
    write_json(output/"setup.json", {
        "mode": mode, "mission": str(mission.resolve()),
        "mission_sha256": digest, "metadata": metadata, "tanker_id": tanker_id,
        "attempts": attempts, "duration_s": duration_s,
        "prepare_cockpit": prepare_cockpit, "call_ready": call_ready,
        "armed": False, "live_dcs_qualified": False,
        "control_requested": confirmation is not None,
        "maximum_control_duration_s": station_duration_s,
        "max_tanker_angular_rate_rps": max_tanker_angular_rate_rps,
        "maximum_arm_attempts": 1 if confirmation else 0,
        "python_sha256": {name: hashlib.sha256((source_dir/name).read_bytes()).hexdigest()
                          for name in ("refueling_trials.py", "refueling_control.py",
                                       "refueling_profile.py", "refueling_feed.py", "session.py",
                                       "refueling.py", "protocol.py", "models.py", "control.py",
                                       "refueling_station.py", "refueling_setup.py",
                                       "refueling_radio.py", "refueling_timing.py",
                                       "refueling_hook_timing.py")},
        "installed_export_sha256": hashlib.sha256(
            (hooks_dir.parent/"DCSAIPilot"/"DCSAIPilotExport.lua").read_bytes()).hexdigest()
        if (hooks_dir.parent/"DCSAIPilot"/"DCSAIPilotExport.lua").is_file() else None,
        "installed_hook_sha256": {
            name: hashlib.sha256((hooks_dir/name).read_bytes()).hexdigest()
            if (hooks_dir/name).is_file() else None
            for name in ("DCSAIPilotRefuelingHook.lua", "DCSAIPilotRefuelingSetupHook.lua",
                         "DCSAIPilotPracticeHook.lua")},
    })
    active = session or FlightSession(config=runtime_config_from_environment())
    practice = client or PracticeClient()
    rows, error, pause_error = [], None, None
    owns_session, mutated, arm_attempted = False, False, False
    final_practice = None
    expected = str(mission.resolve()).replace("\\", "/").casefold()

    def verify(state: dict, *, occupied: bool = False) -> None:
        actual = state["mission"].replace("\\", "/").casefold()
        if not state["offline"] or state["loading"] or expected != actual:
            raise ValueError("expected the verified offline mission before trials")
        if occupied and (not state["aircraft_present"] or not state["player_unit"]):
            raise ValueError("expected occupied F-16 before trials")

    try:
        active.start()  # Exclusive UDP bind; never stop or steal another owner.
        owns_session = True
        deadline = time.monotonic() + wait_ready_s
        while True:
            try:
                before = practice.request()
                verify(before, occupied=True)
                break
            except (OSError, ValueError, PracticeError):
                if time.monotonic() >= deadline:
                    raise
                time.sleep(.25)
        generation = before["generation"]
        for index in range(attempts):
            if active.status()["armed"]:
                raise ValueError("shadow runner encountered armed control; stopping")
            before = practice.request()
            verify(before, occupied=True)
            if before["generation"] != generation:
                raise ValueError("mission generation changed outside the trial loop")
            mutated = True  # Dispatch may succeed even if its acknowledgement is lost.
            reset = active.practice_action("reset", client=practice)["practice"]
            verify(reset)
            if not reset["paused"] or reset["generation"] <= generation:
                raise ValueError("reset did not yield a fresh paused mission")
            generation = reset["generation"]
            setup, intent, ready, arm_result = None, None, None, None
            radio_sequence = RefuelingRadioSequence(str(reset["player_unit"]))
            flight_rows = []
            last_flight_signature = None
            if prepare_cockpit:
                active.status()
                setup = active.refueling_setup("open", mission=str(mission.resolve()))
            path = output/f"attempt-{index+1:03d}.ndjson"
            with (
                log.open("rb") as source,
                path.open("x", encoding="utf-8") as capture,
                (output/f"attempt-{index+1:03d}-session.ndjson").open(
                    "x", encoding="utf-8") as flight_log,
            ):
                source.seek(0, 2)
                identity = log.stat().st_ino
                active.status()  # Read before each lifecycle state change.
                resumed = active.practice_action("resume", client=practice)["practice"]
                verify(resumed, occupied=True)
                if station_duration_s is not None:
                    # Resume invalidates old profiles. Consume the new mission's
                    # first UDP packet before preparing its EOF-tailed log feed.
                    if not active.wait_for_fresh_telemetry(.75):
                        raise ValueError("fresh post-resume telemetry required")
                    active.prepare_refueling_profile(
                        tanker_id, str(log), precontact_only=True,
                        maximum_duration_s=station_duration_s,
                        max_tanker_angular_rate_rps=max_tanker_angular_rate_rps)
                deadline = time.monotonic() + duration_s
                carry = b""
                while time.monotonic() < deadline:
                    lines, carry = _read_tail(source, log, identity, carry)
                    for text in lines:
                        if any(marker in text for marker in CAPTURE_MARKERS):
                            capture.write(text + "\n")
                        if call_ready and RADIO_MARKER in text:
                            radio_sequence.observe(json.loads(text.split(RADIO_MARKER, 1)[1]))
                        if call_ready and ready is None and RELAY_MARKER in text:
                            frame = json.loads(text.split(RELAY_MARKER, 1)[1])
                            if (frame.get("model_time", 0) >= 1.25
                                    and frame.get("door_open") is True
                                    and frame.get("tanker", {}).get("unit_id") == tanker_id):
                                if intent is None:
                                    active.status()
                                    intent = active.refueling_setup(
                                        "intent", mission=str(mission.resolve()),
                                        tanker_id=tanker_id)
                                    radio_sequence.intent_dispatched_at = frame["model_time"]
                                elif radio_sequence.can_call_ready(frame["model_time"]):
                                    active.status()
                                    ready = active.refueling_setup(
                                        "ready", mission=str(mission.resolve()),
                                        tanker_id=tanker_id)
                    capture.flush()
                    flight = active.status()
                    if station_duration_s is not None:
                        if flight["refueling_profile"] is None:
                            raise ValueError("station profile was invalidated; stopping")
                        readiness = active.refueling_readiness()
                        if confirmation is not None and not arm_attempted and readiness["ready"]:
                            arm_attempted = True  # Never retry even after a failed arm.
                            arm_result = active.arm(confirmation)
                            flight = arm_result
                        telemetry = flight.get("telemetry") or {}
                        sequence = telemetry.get("model_time_s")
                        row = {key: flight[key] for key in (
                            "armed", "control_active", "telemetry", "simulation_timing",
                            "last_axes", "control_proof", "refueling_profile",
                            "last_error", "last_disarm_reason")}
                        row["arming_check"] = readiness
                        row["recorded_monotonic_s"] = time.monotonic()
                        row["telemetry_age_s"] = flight.get("telemetry_age_s")
                        signature = (sequence, flight["armed"], flight["control_active"],
                                     flight["last_error"], flight["last_disarm_reason"],
                                     readiness["ready"], readiness["reason"])
                        if signature != last_flight_signature:
                            flight_log.write(json.dumps(row, allow_nan=False)+"\n")
                            flight_log.flush()
                            flight_rows.append(row)
                            last_flight_signature = signature
                        if arm_attempted and not flight["armed"]:
                            break  # Duration, fault or external disarm; never re-arm.
                    if flight["armed"] and not arm_attempted:
                        raise ValueError("shadow runner encountered armed control; stopping")
                    time.sleep(.02)
                active.status()
                final_practice = active.practice_action("pause", client=practice)["practice"]
                # The stalled frame can finish after Python has already faulted.
                # Pause first, then retain that diagnostic tail without waiting,
                # resuming, extending authority, or dispatching more radio calls.
                lines, carry = _read_tail(source, log, identity, carry)
                for text in lines:
                    if any(marker in text for marker in CAPTURE_MARKERS):
                        capture.write(text + "\n")
            result = replay_capture(path, tanker_id=tanker_id, config=RefuelingConfig(
                max_tanker_angular_rate_rps=max_tanker_angular_rate_rps))
            setup_check = assess_setup(result, prepare_cockpit=prepare_cockpit,
                                       call_ready=call_ready)
            row = {"attempt": index+1, "generation": reset["generation"],
                   "result": result, "setup_dispatch": setup, "intent_dispatch": intent,
                   "ready_dispatch": ready,
                   "radio_sequence": {"intent_observed_at": radio_sequence.intent_observed_at,
                                      "ready_after": radio_sequence.ready_after},
                   "setup_check": setup_check, "final_practice": final_practice}
            capture_lines = path.read_text(encoding="utf-8").splitlines()
            row["timing"] = analyze_export_timing(capture_lines, flight_rows)
            row["hook_timing"] = analyze_hook_timing(capture_lines)
            if station_duration_s is not None:
                qualified = [entry for entry in flight_rows if entry["arming_check"]["ready"]]
                row["station"] = {
                    "mode": "live" if confirmation else "shadow", "precontact_only": True,
                    "arm_attempted": arm_attempted, "arm_result": arm_result,
                    "arming_ready_samples": len(qualified),
                    "first_ready_model_time": (qualified[0]["telemetry"]["model_time_s"]
                                               if qualified else None),
                    "last_ready_model_time": (qualified[-1]["telemetry"]["model_time_s"]
                                              if qualified else None),
                    "control_acknowledged_samples": sum(entry["control_active"]
                                                        for entry in flight_rows),
                    "session_samples": len(flight_rows),
                    "last_session": flight_rows[-1] if flight_rows else None,
                    "station_holding": assess_station(
                        path.read_text(encoding="utf-8").splitlines(), flight_rows,
                        tanker_id=tanker_id),
                }
            write_json(output/f"attempt-{index+1:03d}.json", row)
            rows.append(row)
            with (output/"attempts.ndjson").open("a", encoding="utf-8") as journal:
                journal.write(json.dumps(row, allow_nan=False) + "\n")
            if result["result"] != "capture_valid":
                raise ValueError("shadow capture invalid; stopping instead of retrying blindly")
            if not setup_check["passed"]:
                missing = ", ".join(
                    key for key, passed in setup_check["checks"].items() if not passed)
                raise ValueError(f"setup not independently observed: {missing}; stopping")
            if station_duration_s is not None:
                station = row["station"]
                if confirmation is None and not station["arming_ready_samples"]:
                    raise ValueError("no sample passed all station arming gates")
                if confirmation is not None and (
                    not station["control_acknowledged_samples"]
                    or "trial duration reached" not in (
                        (station["last_session"] or {}).get("last_disarm_reason") or "")
                ):
                    raise ValueError("station trial stopped before verified control completion")
    except (OSError, ValueError, PracticeError, FlightSessionError, SetupError) as exc:
        error = str(exc)
    finally:
        if owns_session:
            active.disarm("automated refueling shadow trials finished")
            if mutated:
                try:
                    active.status()
                    verify(practice.request())
                    final_practice = active.practice_action("pause", client=practice)["practice"]
                except (OSError, ValueError, PracticeError, FlightSessionError) as exc:
                    pause_error = str(exc)
            active.stop()
    passed_status = ("trial_completed" if confirmation else "shadow_ready") if station_duration_s \
        else "capture_passed"
    control_completed = bool(confirmation and error is None and pause_error is None)
    station_passed = bool(rows and station_duration_s and
                          rows[-1]["station"]["station_holding"]["passed"])
    if control_completed and not station_passed:
        passed_status = "control_completed_station_failed"
    report = {
        "mode": mode, "armed": False, "live_dcs_qualified": False,
        "arm_attempted": arm_attempted,
        "control_duration_completed": control_completed,
        "station_holding_passed": station_passed,
        "status": passed_status if error is None and pause_error is None else "blocked",
        "attempts_completed": len(rows), "attempts_requested": attempts,
        "capture_valid": bool(rows) and all(
            row["result"]["result"] == "capture_valid" for row in rows),
        "setup_passed": bool(rows) and all(row["setup_check"]["passed"] for row in rows),
        "error": error, "pause_error": pause_error, "final_practice": final_practice,
        "attempts": rows,
    }
    write_json(output/"report.json", report)
    return report
