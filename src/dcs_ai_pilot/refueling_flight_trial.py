"""One bounded full-sequence DCS experiment, disarmed unless exactly confirmed.

The session owns all control and guarded native radio dispatch. This runner only
coordinates the verified offline fixture, captures independent evidence and
pauses after one attempt. A time limit is never a successful refueling outcome.
"""

from __future__ import annotations

import hashlib
import json
import math
import time
from dataclasses import asdict, replace
from pathlib import Path

from .config import runtime_config_from_environment
from .practice import PracticeClient, PracticeError
from .refueling import _text as _validate_refueling_text
from .refueling_calibration import load_contact_calibration
from .refueling_control import RefuelingConfig
from .refueling_flight_assessment import assess_flight
from .refueling_hook_timing import analyze_hook_timing
from .refueling_loop import replay_capture, write_json
from .refueling_setup import SetupError
from .refueling_timing import TIMING_MARKER, analyze_export_timing, parse_export_timing
from .refueling_trials import CAPTURE_MARKERS, _read_tail, assess_setup
from .session import ARM_CONFIRMATION, FlightSession, FlightSessionError

# A full internal-plus-external refuel (about 5 t at ~22 kg/s) needs roughly
# eight minutes end to end. One arm, command expiry, freshness, envelope and
# fault latches are unchanged; this bounds a single attempt.
MAX_FLIGHT_DURATION_S = 600
COMPLETE_REASON = "refueling separation complete; control released"
COMPLETE_REASONS = {COMPLETE_REASON, "flight envelope exceeded: "+COMPLETE_REASON}


def run_flight_trial(
    output: Path, *, log: Path, mission: Path, tanker_id: str,
    duration_s: float = 180, wait_ready_s: float = 0, confirmation: str | None = None,
    max_tanker_angular_rate_rps: float = .035,
    max_tanker_roll_rate_rps: float | None = None,
    session: FlightSession | None = None, client: PracticeClient | None = None,
    contact_calibration: Path | None = None, target_fuel_gain: float | None = None,
    require_turn: bool = True, target_fuel_fraction: float | None = None,
    throttle_trim: float | None = None,
) -> dict:
    """Capture one full-profile rehearsal or one explicitly armed flight.

    Rehearsals last at most fifteen seconds. The requested control duration is
    fixed before arming; there is no retry, duration extension or re-arm path.
    """
    if (isinstance(duration_s, bool) or not math.isfinite(duration_s)
            or not 1 <= duration_s <= MAX_FLIGHT_DURATION_S):
        raise ValueError(f"flight control duration must be 1..{MAX_FLIGHT_DURATION_S} seconds")
    if (isinstance(wait_ready_s, bool) or not math.isfinite(wait_ready_s)
            or not 0 <= wait_ready_s <= 180):
        raise ValueError("flight readiness wait must be 0..180 seconds")
    if confirmation is not None and confirmation != ARM_CONFIRMATION:
        raise ValueError("live flight trial requires the exact arming confirmation")
    if not isinstance(require_turn, bool):
        raise ValueError("require_turn must be a boolean")
    if not tanker_id.strip() or not log.is_file() or not mission.is_file():
        raise ValueError("existing DCS log, mission and exact tanker name required")
    if target_fuel_gain is not None and target_fuel_fraction is not None:
        raise ValueError("choose either a relative fuel gain or an absolute fuel target")
    config = RefuelingConfig(await_ready_precontact=True,
                             max_tanker_angular_rate_rps=max_tanker_angular_rate_rps,
                             max_tanker_roll_rate_rps=max_tanker_roll_rate_rps,
                             target_fuel_gain=target_fuel_gain)
    if target_fuel_fraction is not None:
        config = replace(config, target_fuel_fraction=target_fuel_fraction)
    if throttle_trim is not None:
        config = replace(config, throttle_trim=throttle_trim)
    calibration = None
    if contact_calibration is not None:
        contact_m, calibration = load_contact_calibration(contact_calibration,
                                                          tanker_id=tanker_id)
        config = replace(config, contact_m=contact_m)
    metadata = json.loads(mission.with_suffix(".json").read_text(encoding="utf-8"))
    digest = hashlib.sha256(mission.read_bytes()).hexdigest()
    if metadata.get("output_sha256") != digest:
        raise ValueError("mission hash differs from its setup sidecar")
    active = session or FlightSession(config=runtime_config_from_environment())
    runtime_config = asdict(active.config)
    output.mkdir(parents=True, exist_ok=False)
    source_dir = Path(__file__).parent
    scripts_dir = log.resolve().parent.parent/"Scripts"
    capture_duration_s = duration_s+5 if confirmation else min(duration_s+5, 15)
    write_json(output/"setup.json", {
        "mode": "full_refueling_flight_trial", "mission": str(mission.resolve()),
        "mission_sha256": digest, "metadata": metadata, "tanker_id": tanker_id,
        "attempts": 1, "duration_s": capture_duration_s,
        "maximum_control_duration_s": duration_s, "precontact_only": False,
        "automatic_radio": "session guarded stable hold and addressed native replies",
        "control_requested": confirmation is not None,
        "maximum_arm_attempts": int(confirmation is not None),
        "max_tanker_angular_rate_rps": max_tanker_angular_rate_rps,
        "controller_config": asdict(config), "contact_calibration": calibration,
        "contact_geometry": "calibrated" if calibration else "synthetic (uncalibrated)",
        "require_tanker_turn": require_turn,
        "armed": False, "live_refueling_qualified": False,
        "runtime_config": runtime_config,
        "python_sha256": {
            name: hashlib.sha256((source_dir/name).read_bytes()).hexdigest()
            for name in ("refueling_flight_trial.py", "refueling_flight_assessment.py",
                         "refueling_trials.py", "cli.py",
                         "refueling_control.py", "refueling_profile.py", "refueling_feed.py",
                         "session.py", "refueling.py", "protocol.py", "models.py", "control.py",
                         "refueling_setup.py", "refueling_radio.py", "refueling_timing.py",
                         "refueling_hook_timing.py", "refueling_calibration.py")},
        "installed_export_sha256": _optional_digest(
            scripts_dir/"DCSAIPilot"/"DCSAIPilotExport.lua"),
        "installed_hook_sha256": {
            name: _optional_digest(scripts_dir/"Hooks"/name)
            for name in ("DCSAIPilotRefuelingHook.lua", "DCSAIPilotRefuelingSetupHook.lua",
                         "DCSAIPilotPracticeHook.lua")},
    })
    practice = client or PracticeClient()
    expected = str(mission.resolve()).replace("\\", "/").casefold()
    path = output/"attempt-001.ndjson"
    flight_rows: list[dict] = []
    owns_session = mutated = arm_attempted = False
    error = pause_error = final_practice = arm_result = setup_dispatch = None
    release_check = None
    generation = None
    termination = "not_started"

    def verify(state: dict, *, occupied: bool = False) -> None:
        actual = state["mission"].replace("\\", "/").casefold()
        if not state["offline"] or state["loading"] or expected != actual:
            raise ValueError("expected the verified offline mission before flight trial")
        if occupied and (not state["aircraft_present"] or not state["player_unit"]):
            raise ValueError("expected occupied F-16 before flight trial")

    try:
        active.start()  # An exclusive bind must succeed before touching DCS.
        owns_session = True
        deadline = time.monotonic()+wait_ready_s
        while True:
            try:
                before = practice.request()
                verify(before, occupied=True)
                break
            except (OSError, ValueError, PracticeError):
                if time.monotonic() >= deadline:
                    raise
                time.sleep(.25)
        if active.status()["armed"]:
            raise ValueError("flight runner encountered armed control; stopping")
        if not before["paused"]:
            raise ValueError("expected a paused offline mission before flight trial")
        generation = before["generation"]
        before = practice.request()
        verify(before, occupied=True)
        if before["generation"] != generation or not before["paused"]:
            raise ValueError("mission lifecycle changed before flight trial")
        _validate_native_mission_id(before["mission"], generation, pending_reset=True)
        mutated = True  # The reset can succeed even if its response is lost.
        reset = active.practice_action("reset", client=practice)["practice"]
        verify(reset)
        _validate_native_mission_id(reset["mission"], reset["generation"])
        if not reset["paused"] or reset["generation"] <= generation:
            raise ValueError("reset did not yield a fresh paused mission")
        generation = reset["generation"]
        active.status()
        setup_dispatch = active.refueling_setup("open", mission=str(mission.resolve()))
        with (
            log.open("rb") as source,
            path.open("x", encoding="utf-8") as capture,
            (output/"attempt-001-session.ndjson").open("x", encoding="utf-8") as flight_log,
        ):
            source.seek(0, 2)
            identity = log.stat().st_ino
            active.status()
            resumed = active.practice_action("resume", client=practice)["practice"]
            verify(resumed, occupied=True)
            if resumed["generation"] != generation or resumed["paused"]:
                raise ValueError("resume did not preserve the verified mission generation")
            if not active.wait_for_fresh_telemetry(.75):
                raise ValueError("fresh post-resume telemetry required")
            active.prepare_refueling_profile(
                tanker_id, str(log), precontact_only=False,
                maximum_duration_s=duration_s,
                max_tanker_angular_rate_rps=max_tanker_angular_rate_rps,
                max_tanker_roll_rate_rps=max_tanker_roll_rate_rps,
                radio_mission=str(mission.resolve()), contact_m=config.contact_m,
                target_fuel_gain=target_fuel_gain, target_fuel_fraction=target_fuel_fraction,
                throttle_trim=throttle_trim,
            )
            deadline = time.monotonic()+capture_duration_s
            carry = b""
            last_signature = None
            termination = "capture_time_expired"
            try:
                while time.monotonic() < deadline:
                    lines, carry = _read_tail(source, log, identity, carry)
                    _capture_lines(capture, lines)
                    flight = active.status()
                    if flight.get("refueling_profile") is None:
                        raise ValueError("full refueling profile was invalidated; stopping")
                    # Readiness only matters before the single arm attempt. Once
                    # armed it would take the session lock and poll the log every
                    # 20 ms, contending with the radio worker's 250 ms dispatch.
                    readiness = (
                        {"ready": None, "reason": "not polled after the arm attempt",
                         "armed": flight["armed"]}
                        if arm_attempted else active.refueling_readiness())
                    if confirmation is not None and not arm_attempted and readiness["ready"]:
                        arm_attempted = True  # Set before dispatch: never retry a lost response.
                        arm_result = active.arm(confirmation)
                        flight = arm_result
                    if arm_attempted and flight["armed"] and _ready_declined(flight, tanker_id):
                        # A receiver-bound rejection while still at precontact
                        # ends this attempt. Do not reissue Ready, or interrupt
                        # an already active approach/breakaway with this rule.
                        active.disarm("tanker returned receiver to precontact; new trial required")
                        flight = active.status()
                        termination = "ready_declined"
                    row = {key: flight.get(key) for key in (
                        "armed", "control_active", "telemetry", "simulation_timing",
                        "last_axes", "control_proof", "refueling_profile", "last_error",
                        "last_disarm_reason", "telemetry_age_s")}
                    row["arming_check"] = readiness
                    row["recorded_monotonic_s"] = time.monotonic()
                    signature = json.dumps({key: value for key, value in row.items()
                                            if key != "recorded_monotonic_s"}, sort_keys=True)
                    if signature != last_signature:
                        flight_log.write(json.dumps(row, allow_nan=False)+"\n")
                        flight_log.flush()
                        flight_rows.append(row)
                        last_signature = signature
                    if arm_attempted and not flight["armed"]:
                        if termination != "ready_declined":
                            termination = _termination(flight)
                        break
                    if flight["armed"] and not arm_attempted:
                        raise ValueError("shadow runner encountered armed control; stopping")
                    time.sleep(.02)
            finally:
                # Stop authority before a potentially slow pause or log read.
                # Normal completion/fault has already latched the session off.
                if active.status()["armed"]:
                    active.disarm("bounded refueling flight capture ended")
                release_status = active.status()
                # practice_action waits (bounded) for DCS to apply its breakaway
                # release before pausing; the pause closes the profile.
                paused = active.practice_action("pause", client=practice)
                final_practice = paused["practice"]
                release_check = _release_check(release_status, paused.get("bridge_release"))
                verify(final_practice)
                if not final_practice["paused"]:
                    raise ValueError("flight trial pause was not observed")
                # Retain a stalled frame only after pause; never resume to collect it.
                lines, carry = _read_tail(source, log, identity, carry)
                _capture_lines(capture, lines)
    except (OSError, ValueError, PracticeError, FlightSessionError, SetupError) as exc:
        error = str(exc)
    finally:
        if owns_session:
            try:
                active.disarm("bounded refueling flight trial finished")
            finally:
                try:
                    if mutated:
                        active.status()
                        verify(practice.request())
                        final_practice = active.practice_action(
                            "pause", client=practice)["practice"]
                        verify(final_practice)
                        if not final_practice["paused"]:
                            raise ValueError("flight trial pause was not observed")
                except (OSError, ValueError, PracticeError, FlightSessionError) as exc:
                    pause_error = str(exc)
                finally:
                    active.stop()

    result = setup_check = assessment = None
    capture_lines = path.read_text(encoding="utf-8").splitlines() if path.exists() else []
    if path.exists():
        try:
            result = replay_capture(path, tanker_id=tanker_id, config=config)
            setup_check = assess_setup(result, prepare_cockpit=True, call_ready=False)
            assessment = assess_flight(capture_lines, flight_rows, tanker_id=tanker_id,
                                       config=config)
        except (OSError, ValueError) as exc:
            error = error or str(exc)
    ready = [row for row in flight_rows if row["arming_check"]["ready"]]
    acknowledgements = sum(bool(row["control_active"]) for row in flight_rows)
    capture_valid = bool(result and result["result"] == "capture_valid")
    setup_passed = bool(setup_check and setup_check["passed"])
    complete = termination == "complete"
    if release_check is not None and not release_check["passed"] and error is None:
        error = release_check["reason"]
    sequence_passed = bool(assessment and (
        assessment["passed"] if require_turn else assessment["straight_sequence_passed"]))
    flight_passed = bool(confirmation and complete and acknowledgements and sequence_passed
                         and capture_valid and setup_passed
                         and error is None and pause_error is None)
    shadow_freshness = (assess_shadow_freshness(
        flight_rows, max_sample_age_s=config.max_feed_wall_age_s)
        if confirmation is None else None)
    shadow_native_timing = (assess_shadow_native_timing(
        capture_lines, max_sample_age_s=config.max_feed_wall_age_s)
        if confirmation is None else None)
    shadow_ready = bool(confirmation is None and ready and capture_valid and setup_passed
                        and shadow_freshness["passed"] and shadow_native_timing["passed"]
                        and error is None and pause_error is None)
    if not flight_passed and not shadow_ready and error is None:
        if not capture_valid:
            error = "independent flight capture invalid"
        elif not setup_passed:
            error = "AIR REFUEL open was not independently observed"
        elif confirmation is None:
            error = ("no sample passed all full-profile arming gates" if not ready
                     else shadow_freshness["reason"] or shadow_native_timing["reason"])
        elif not complete:
            error = f"full refueling did not complete: {termination}"
        elif not acknowledgements:
            error = "no acknowledged live control"
        else:
            error = "independent full-refueling assessment failed"
    flight = {
        "mode": "live" if confirmation else "shadow", "precontact_only": False,
        "arm_attempted": arm_attempted, "arm_result": arm_result,
        "arming_ready_samples": len(ready),
        "control_acknowledged_samples": acknowledgements,
        "session_samples": len(flight_rows),
        "last_session": flight_rows[-1] if flight_rows else None,
        "termination": termination, "normal_completion": complete,
        "assessment": assessment,
    }
    report = {
        "mode": "full_refueling_flight_trial", "armed": False,
        "live_refueling_qualified": False, "live_dcs_qualified": False,
        "arm_attempted": arm_attempted, "maximum_arm_attempts": int(confirmation is not None),
        "flight_passed": flight_passed, "shadow_ready": shadow_ready,
        "status": ("flight_passed" if flight_passed else
                   "shadow_ready" if shadow_ready else "blocked"),
        "attempts_requested": 1, "attempts_completed": int(path.exists()),
        "generation": generation, "setup_dispatch": setup_dispatch,
        "capture_valid": capture_valid, "setup_passed": setup_passed,
        "result": result, "setup_check": setup_check, "flight": flight,
        "shadow_freshness": shadow_freshness,
        "shadow_native_timing": shadow_native_timing,
        "timing": analyze_export_timing(capture_lines, flight_rows),
        "hook_timing": analyze_hook_timing(capture_lines),
        "release_check": release_check,
        "error": error, "pause_error": pause_error, "final_practice": final_practice,
    }
    write_json(output/"report.json", report)
    return report


SAFE_RELEASE_OUTCOMES = frozenset({"disconnected", "not_in_contact", "door_closed"})


def _release_check(status: dict, bridge_release: dict | None) -> dict:
    """Require a confirmed bridge disconnect when authority ended in contact."""
    context = (status.get("refueling_profile") or {}).get("release")
    if not context or not context.get("contact_observed"):
        return {"required": False, "passed": True, "context": context,
                "bridge_release": bridge_release, "reason": None}
    outcome = (bridge_release or {}).get("refueling_release")
    passed = bool(bridge_release and bridge_release.get("acknowledged") is True
                  and outcome in SAFE_RELEASE_OUTCOMES)
    return {"required": True, "passed": passed, "context": context,
            "bridge_release": bridge_release,
            "reason": None if passed else
            f"authority ended in boom contact without a confirmed disconnect ({outcome}); "
            "the receiver may remain attached"}


def _validate_native_mission_id(
    mission: str, generation: int, *, pending_reset: bool = False,
) -> None:
    """Preflight the unchanged observation limit before a lifecycle mutation.

    Practice counts load beginnings; the refueling hook counts completions.
    The practice generation is therefore a conservative prefix-length bound,
    including an additional digit if this reset crosses a decimal boundary.
    """
    if isinstance(generation, bool) or not isinstance(generation, int) or generation < 0:
        raise ValueError("a nonnegative integer mission generation is required before refueling")
    if not isinstance(mission, str) or not mission:
        raise ValueError("the exact native mission filename is required before refueling")
    identifier = f"{generation + int(pending_reset)}:{mission}"
    try:
        _validate_refueling_text(identifier, "mission_id")
    except ValueError as exc:
        raise ValueError(f"shorten the mission path before refueling: {exc}") from exc


def _validate_shadow_limit(max_sample_age_s: float) -> None:
    if (isinstance(max_sample_age_s, bool) or not isinstance(max_sample_age_s, (int, float))
            or not math.isfinite(max_sample_age_s) or max_sample_age_s <= 0):
        raise ValueError("shadow freshness limit must be positive and finite")


def assess_shadow_native_timing(lines: list[str], *, max_sample_age_s: float) -> dict:
    """Reject native stalls that a delayed host status read could miss.

    Timing records carry interval maxima, not the exact time of each peak. Grade
    the whole post-resume capture conservatively, including initial settling;
    do not silently discard a peak from an interval crossing initial readiness.
    """
    _validate_shadow_limit(max_sample_age_s)
    maxima = dict.fromkeys(("frame_gap_s", "frame_work_s"))
    records = invalid = incomplete = stalled = 0
    errors = []
    first_stall = None
    for line in lines:
        if TIMING_MARKER not in line:
            continue
        try:
            record = parse_export_timing(line.split(TIMING_MARKER, 1)[1])
        except (ValueError, TypeError) as exc:
            invalid += 1
            if len(errors) < 20:
                errors.append(str(exc))
            continue
        records += 1
        incomplete += int(record["frame_work_s"] is None)
        exceeded = {}
        for name in maxima:
            value = record[name]
            if value is None:
                continue
            maxima[name] = value if maxima[name] is None else max(maxima[name], value)
            if value > max_sample_age_s:
                exceeded[name] = value
        if exceeded:
            stalled += 1
            if first_stall is None:
                first_stall = {"model_time_s": record["model_time_s"],
                               "wall_time_s": record["wall_time_s"], "exceeded_s": exceeded}
    passed = bool(records and not invalid and not incomplete and not stalled)
    reason = (None if passed else
              "native shadow timing evidence is missing" if not records and not invalid else
              "native shadow timing evidence is invalid or incomplete" if invalid or incomplete else
              "native frame timing exceeded the refueling freshness limit during shadow")
    return {
        "mode": "read_only_shadow_native_timing", "authority": False, "passed": passed,
        "reason": reason, "max_sample_age_s": max_sample_age_s,
        "scope": "all post-resume native timing records, including initial settling",
        "valid_records": records, "invalid_records": invalid,
        "incomplete_frame_work_records": incomplete, "stalled_records": stalled,
        "maxima_s": maxima, "errors": errors, "first_stall": first_stall,
    }


def assess_shadow_freshness(rows: list[dict], *, max_sample_age_s: float) -> dict:
    """Qualify recorded pre-pause ages independently of uncontrolled geometry.

    Initial settling ends at the first arming-ready sample. From that sample
    onward, later geometry faults must not hide stale UDP or paired observations.
    This grades recorded evidence; it cannot prove freshness between samples.
    """
    _validate_shadow_limit(max_sample_age_s)
    first = next((index for index, row in enumerate(rows)
                  if (row.get("arming_check") or {}).get("ready") is True), None)
    fields = ("telemetry_age_s", "feed_age_s")
    failures = {name: {"invalid": 0, "stale": 0} for name in fields}
    maxima = dict.fromkeys(fields)
    first_failure = None
    failed_rows = checked = 0
    for index in range(first if first is not None else len(rows), len(rows)):
        row = rows[index]
        checked += 1
        failed = False
        ages = (row.get("telemetry_age_s"),
                (row.get("refueling_profile") or {}).get("feed_age_s"))
        for name, age in zip(fields, ages, strict=True):
            valid = (not isinstance(age, bool) and isinstance(age, (int, float))
                     and math.isfinite(age) and age >= 0)
            if valid:
                maxima[name] = age if maxima[name] is None else max(maxima[name], age)
            failure = "invalid" if not valid else "stale" if age > max_sample_age_s else None
            if failure:
                failures[name][failure] += 1
                failed = True
                if first_failure is None:
                    first_failure = {
                        "row_index": index, "field": name, "kind": failure,
                        "observed_age_s": age if valid else None,
                        "invalid_value": repr(age)[:80] if not valid else None,
                    }
        failed_rows += int(failed)
    passed = first is not None and failed_rows == 0
    reason = (None if passed else
              "no arming-ready sample starts shadow freshness qualification" if first is None else
              "recorded telemetry was stale or invalid after initial shadow readiness")
    return {
        "mode": "read_only_shadow_freshness", "authority": False, "passed": passed,
        "reason": reason, "max_sample_age_s": max_sample_age_s,
        "scope": "recorded pre-pause rows from first arming-ready sample onward",
        "first_arming_ready_row": first, "rows_checked": checked,
        "initial_rows_excluded": first if first is not None else len(rows),
        "failed_rows": failed_rows, "age_failures": failures,
        "maxima_s": maxima, "first_failure": first_failure,
    }


def _optional_digest(path: Path) -> str | None:
    return hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else None


def _capture_lines(capture, lines: list[str]) -> None:
    for text in lines:
        if any(marker in text for marker in CAPTURE_MARKERS):
            capture.write(text+"\n")
    capture.flush()


def _termination(flight: dict) -> str:
    reason = flight.get("last_disarm_reason") or ""
    if (reason in COMPLETE_REASONS and not flight.get("last_error")
            and (flight.get("refueling_profile") or {}).get("stage") == "COMPLETE"):
        return "complete"
    if "trial duration reached" in reason:
        return "control_time_expired"
    return "fault_or_external_disarm"


def _ready_declined(flight: dict, tanker_id: str) -> bool:
    """Recognize only a current native rejection before the contact approach."""
    profile = flight.get("refueling_profile") or {}
    observation = profile.get("observation") or {}
    radio = profile.get("automatic_radio") or {}
    if (profile.get("stage") not in {"STABILIZE", "WAIT_CLEARANCE"}
            or radio.get("enabled") is not True
            or observation.get("ready_precontact") is not True
            or observation.get("contact") is not False
            or observation.get("clearance") != "return_precontact"
            or (observation.get("tanker") or {}).get("unit_id") != tanker_id):
        return False
    sent = (radio.get("attempts") or {}).get("ready")
    when, now = observation.get("clearance_time"), observation.get("model_time")
    if any(isinstance(value, bool) or not isinstance(value, (int, float))
           or not math.isfinite(value) for value in (sent, when, now)):
        return False
    return 0 <= sent <= when <= now and now-when <= 120
