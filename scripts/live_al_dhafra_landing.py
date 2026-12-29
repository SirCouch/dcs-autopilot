"""Legacy script name; airport selection now uses the shared live-runway recovery."""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

from dcs_ai_pilot.config import runtime_config_from_environment
from dcs_ai_pilot.practice import PracticeClient, PracticeError
from dcs_ai_pilot.session import ARM_CONFIRMATION, FlightSession, FlightSessionError

STATUS_LOG = Path.cwd() / "logs" / "live_landing_status.ndjson"
TRACE_LOG = Path.cwd() / "logs" / "live_landing_trace.ndjson"
# Appending to one ever-growing log (155 MB status, 90 MB trace on
# 2026-10-06) invites slow writes; archive a large one before each run.
LOG_ROTATE_BYTES = 20_000_000


def rotate_large_log(path: Path, limit_bytes: int = LOG_ROTATE_BYTES) -> Path | None:
    """Move ``path`` aside under a timestamped name once it exceeds the limit."""
    try:
        if path.stat().st_size <= limit_bytes:
            return None
    except OSError:
        return None
    archive = path.with_name(f"{path.stem}_{time.strftime('%Y%m%d_%H%M%S')}{path.suffix}")
    path.rename(archive)
    return archive


def emit(event: str, payload: object) -> None:
    line = json.dumps({"event": event, "time": time.time(), "payload": payload})
    print(line, flush=True)
    STATUS_LOG.parent.mkdir(parents=True, exist_ok=True)
    with STATUS_LOG.open("a", encoding="utf-8") as stream:
        stream.write(line + "\n")


def trace_status(status: dict) -> None:
    """Record the monitor's 10-Hz samples without duplicating runway catalogs."""
    recovery = (status.get("overhead_recovery") or {}).get("guidance") or {}
    landing = recovery.get("pattern_guidance") or {}
    relative = recovery.get("runway_relative") or {}
    foreground_pid = None
    if sys.platform == "win32":
        import ctypes

        owner = ctypes.c_ulong()
        user32 = ctypes.windll.user32
        user32.GetForegroundWindow.restype = ctypes.c_void_p
        user32.GetWindowThreadProcessId.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_ulong)]
        user32.GetWindowThreadProcessId(user32.GetForegroundWindow(), ctypes.byref(owner))
        foreground_pid = owner.value
    record = {
        "time": time.time(),
        "armed": status.get("armed"),
        "telemetry": status.get("telemetry"),
        "advisory_context": landing.get("advisory_context"),
        "axes": status.get("last_axes"),
        "control_timing": status.get("control_timing"),
        "proof": status.get("control_proof"),
        "foreground_process_id": foreground_pid,
        "stage": recovery.get("control_stage"),
        "target": recovery.get("target"),
        "target_agl_ft": landing.get("target_agl_ft"),
        "maximum_bank_deg": recovery.get("maximum_bank_deg"),
        "relative": {key: relative.get(key) for key in (
            "along_nm", "lateral_nm", "lineup_deg", "glidepath_deg", "motion",
        )},
    }
    TRACE_LOG.parent.mkdir(parents=True, exist_ok=True)
    with TRACE_LOG.open("a", encoding="utf-8") as stream:
        stream.write(json.dumps(record) + "\n")


def break_probe_ready(status: dict) -> bool:
    guidance = (status.get("overhead_recovery") or {}).get("guidance") or {}
    if guidance.get("control_stage") != "DOWNWIND" or not status.get("dcs_control_acknowledged"):
        return False
    telemetry = status.get("telemetry") or {}
    runway = (status.get("runway_relative") or {}).get("runway") or {}
    names = ("heading_deg", "bank_deg", "pitch_deg", "altitude_ft_agl",
             "vertical_speed_fpm", "airspeed_kts")
    if any(not isinstance(telemetry.get(name), (int, float))
           or not math.isfinite(telemetry[name]) for name in names):
        return False
    if not isinstance(runway.get("heading_deg"), (int, float)):
        return False
    error = (telemetry["heading_deg"] - runway["heading_deg"] - 180 + 180) % 360 - 180
    return (
        abs(error) <= 15 and abs(telemetry["bank_deg"]) <= 30
        and abs(telemetry["pitch_deg"]) <= 15
        and telemetry["altitude_ft_agl"] >= 1000
        and abs(telemetry["vertical_speed_fpm"]) <= 1200
        and 180 <= telemetry["airspeed_kts"] <= 260
    )


def run(
    arm: bool,
    confirmation: str | None = None,
    *,
    airbase: str = "",
    runway: str = "",
    traffic_side: str = "auto",
    reset_after: bool = False,
    resume_before: bool = False,
    trace: bool = False,
    break_only: bool = False,
) -> int:
    for log in (STATUS_LOG, TRACE_LOG):
        rotate_large_log(log)
    if arm and confirmation != ARM_CONFIRMATION:
        emit("REFUSED", f"live control requires exact confirmation: {ARM_CONFIRMATION}")
        return 2
    session = FlightSession(config=runtime_config_from_environment())
    attempt_started = False
    resume_requested = False
    interrupted = False
    break_seen = False
    break_probe_completed = False
    exit_code = 2
    try:
        session.start()
        # Check the reset hook before resuming: the air start dives about
        # 1,000 fpm/s, and this round trip after resume (0.9 s live on
        # 2026-10-06) pushed the arm request past the 2,360-fpm limit.
        reset_preflight = None
        if arm and reset_after:
            reset_preflight = PracticeClient().request()
            if (
                not reset_preflight["offline"] or reset_preflight["loading"]
                or not reset_preflight["mission"] or not reset_preflight["reset_available"]
            ):
                raise PracticeError("a ready offline practice reset hook is required")
        if resume_before:
            practice = PracticeClient().request()
            if (
                not practice["offline"] or practice["loading"] or not practice["mission"]
                or not practice["paused"] or not practice["aircraft_present"]
                or not practice["player_unit"] or practice["reset_state"] != "idle"
            ):
                raise PracticeError(
                    "resume-before requires a paused, restored offline F-16 cockpit"
                )
            resume_requested = True
            emit("RESUMED", session.practice_action("resume"))
        ready_deadline = time.monotonic() + 5.0
        while time.monotonic() < ready_deadline:
            status = session.status()
            mission = status.get("mission") or {}
            catalog = mission.get("nearby_runway_catalog") or {}
            directory = (status.get("navigation") or {}).get("airfield_directory") or {}
            if (
                status["telemetry_fresh"]
                and status["telemetry_controllable"]
                and status["aircraft"] == "F-16C_50"
                and status["mission_state_fresh"]
                and (
                    mission.get("runway") is not None
                    or catalog.get("count", 0) > 0
                    or directory.get("runway_direction_count", 0) > 0
                )
                and status["simulation_timing"]["compatible_with_control"]
            ):
                break
            time.sleep(0.05)
        else:
            raise FlightSessionError(
                "occupied F-16 cockpit, fresh controllable telemetry, populated runway geometry, "
                "and 1x timing required"
            )

        if not arm:
            emit("PREPARED", session.prepare_overhead_recovery(airbase, runway, traffic_side))
            return 0
        arm_result = session.land_at_airport(
            confirmation or "", airbase, runway, traffic_side
        )
        if reset_preflight is not None:
            emit("RESET_PREFLIGHT", reset_preflight)
        emit("ARM_REQUESTED", arm_result)
        attempt_started = True
        ack_deadline = time.monotonic() + 1.5
        deadline = time.monotonic() + (5 if break_only else 16) * 60
        acknowledged = False
        next_log_at = 0.0
        while time.monotonic() < deadline:
            status = session.status()
            if trace:
                trace_status(status)
            if status["dcs_control_acknowledged"]:
                acknowledged = True
            if not status["armed"]:
                emit("DISARMED", status)
                exit_code = 0 if "completed" in (status["last_disarm_reason"] or "") else 2
                break
            if not acknowledged and time.monotonic() > ack_deadline:
                raise FlightSessionError("DCS did not acknowledge control within 1.5 seconds")
            stage = ((status.get("overhead_recovery") or {}).get("guidance") or {}).get(
                "control_stage"
            )
            break_seen = break_seen or stage in {"BREAK_ENTRY", "CLOSED_BREAK_ENTRY", "BREAK"}
            if break_only and break_seen and break_probe_ready(status):
                session.disarm("break probe completed")
                emit("BREAK_PROBE_COMPLETE", status)
                break_probe_completed = True
                exit_code = 0
                break
            if time.monotonic() >= next_log_at:
                emit("STATUS", status)
                next_log_at = time.monotonic() + 1.0
            # FlightSession alone decides when the go-around is stabilized.
            # Never replace its altitude/attitude/rate checks with an 800-ft gate.
            time.sleep(0.1)
        else:
            raise FlightSessionError("live landing monitor timed out")
    except KeyboardInterrupt:
        interrupted = True
        raise
    except (FlightSessionError, PracticeError, OSError, ValueError) as exc:
        session.disarm(f"landing runner stopped: {exc}")
        emit("REFUSED", str(exc))
    finally:
        try:
            if (
                reset_after and attempt_started and not interrupted
                and (exit_code != 0 or break_probe_completed)
            ):
                emit("RESET_REQUESTED", {"reason": "landing attempt ended"})
                try:
                    emit("RESET_READY", session.practice_action("reset"))
                except (PracticeError, OSError, ValueError) as exc:
                    emit("RESET_FAILED", str(exc))
                    exit_code = 2
        finally:
            try:
                if resume_requested:
                    try:
                        emit("PAUSED", session.practice_action("pause"))
                    except (PracticeError, OSError, ValueError) as exc:
                        emit("PAUSE_FAILED", str(exc))
                        exit_code = 2
            finally:
                session.stop()
    return exit_code


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Prepare or fly an F-16 airport recovery.")
    parser.add_argument("--arm", action="store_true")
    parser.add_argument("--confirmation")
    parser.add_argument("--airbase", default="")
    parser.add_argument("--runway", default="")
    parser.add_argument("--traffic-side", choices=("auto", "left", "right"), default="auto")
    parser.add_argument(
        "--resume-before", action="store_true",
        help="resume a restored paused cockpit locally, then pause again when the runner ends",
    )
    parser.add_argument(
        "--reset-after", action="store_true",
        help="after an unsuccessful attempt, restore the start; preserve a completed landing",
    )
    parser.add_argument("--trace", action="store_true", help="record compact 10-Hz flight samples")
    parser.add_argument(
        "--break-only", action="store_true",
        help="measure the overhead break, then disarm on established downwind; reset if requested",
    )
    args = parser.parse_args()
    raise SystemExit(run(
        args.arm, args.confirmation,
        airbase=args.airbase, runway=args.runway, traffic_side=args.traffic_side,
        reset_after=args.reset_after, resume_before=args.resume_before, trace=args.trace,
        break_only=args.break_only,
    ))
