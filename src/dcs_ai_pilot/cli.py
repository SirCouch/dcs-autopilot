"""Command-line interface for live and simulated flight."""

from __future__ import annotations

import argparse
import importlib.util
import json
import os
import socket
from datetime import UTC, datetime
from pathlib import Path

from .installer import EXPORTER_SOURCE
from .logging_config import configure_logging
from .models import FlightDirective
from .planner import DEFAULT_MODEL, OpenAIPlanner, PlannerError
from .practice import PracticeClient, PracticeError
from .refueling_setup import SetupError
from .runtime import PilotRuntime, RuntimeConfig
from .safety import SafetyGate, SafetyViolation
from .session import FlightSession, FlightSessionError
from .simulator import simulate


def _targets(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--heading", type=float, default=90.0, help="target true heading in degrees"
    )
    parser.add_argument("--altitude-ft", type=float, default=15_000.0, help="target MSL altitude")
    parser.add_argument(
        "--airspeed-kts", type=float, default=300.0, help="target indicated airspeed"
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="dcs-ai-pilot",
        description="Guarded AI flight control for DCS World (flight only; no weapons).",
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    run = subparsers.add_parser("run", help="receive DCS telemetry and run the controller")
    _targets(run)
    run.add_argument("--arm", action="store_true", help="actually send live axis commands")
    run.add_argument("--confirmation", help="exact arming phrase, required with --arm")
    run.add_argument("--planner", choices=("hold", "openai"), default="hold")
    run.add_argument("--model", default=os.environ.get("OPENAI_MODEL", DEFAULT_MODEL))
    run.add_argument(
        "--objective",
        default="Maintain stable flight near the current directive.",
        help="flight-only objective supplied to the OpenAI planner",
    )
    run.add_argument("--planner-interval", type=float, default=5.0)
    run.add_argument("--telemetry-port", type=int, default=34390)
    run.add_argument("--command-port", type=int, default=34391)

    subparsers.add_parser("land", help="open the F-16 airport landing control panel")

    mission_cmd = subparsers.add_parser(
        "mission",
        help="universal gate-to-gate mission: start -> taxi -> takeoff -> nav -> refuel -> land",
    )
    mission_cmd.add_argument("--departure", default="", help="departure airbase (default: nearest)")
    mission_cmd.add_argument(
        "--departure-runway", default="", help="departure runway (default: into wind)"
    )
    mission_cmd.add_argument(
        "--tanker", default="", help="optional tanker unit_id for rendezvous & refueling"
    )
    mission_cmd.add_argument(
        "--destination", default="", help="destination airbase (default: departure)"
    )
    mission_cmd.add_argument(
        "--destination-runway", default="", help="destination runway (default: into wind)"
    )
    mission_cmd.add_argument("--traffic-side", choices=("auto", "left", "right"), default="auto")
    mission_cmd.add_argument("--cruise-altitude-ft", type=float, default=18_000.0)
    mission_cmd.add_argument("--cruise-airspeed-kts", type=float, default=340.0)
    mission_cmd.add_argument("--fuel-target", type=float, default=0.95)
    mission_cmd.add_argument("--skip-cold-start", action="store_true")
    mission_cmd.add_argument("--skip-taxi", action="store_true")
    mission_cmd.add_argument("--skip-takeoff", action="store_true")
    mission_cmd.add_argument("--skip-landing", action="store_true")
    mission_cmd.add_argument("--log", type=Path, default=None, help="optional dcs.log path")
    mission_cmd.add_argument("--contact-calibration", type=Path, default=None)
    mission_cmd.add_argument(
        "--duration", type=float, default=3600.0, help="monitor timeout seconds"
    )
    mission_cmd.add_argument(
        "--arm", action="store_true", help="arm live control (requires --confirmation)"
    )
    mission_cmd.add_argument("--confirmation", help="exact arming phrase, required with --arm")

    refuel = subparsers.add_parser("refuel", help="experimental F-16 refueling validation")
    refuel_actions = refuel.add_subparsers(dest="refuel_action", required=True)
    refuel_benchmark = refuel_actions.add_parser("benchmark", help="offline synthetic benchmark")
    refuel_benchmark.add_argument("--output", type=Path,
                                 default=Path("logs/refueling_benchmark.json"))
    refuel_loop = refuel_actions.add_parser(
        "test-loop", help="automatic offline parameter search, held-out tests and DCS replay"
    )
    refuel_loop.add_argument("--output", type=Path, required=True, help="new artifact directory")
    refuel_loop.add_argument("--seed", type=int, default=20261002)
    refuel_loop.add_argument("--train-cases", type=int, default=12)
    refuel_loop.add_argument("--holdout-cases", type=int, default=24)
    refuel_loop.add_argument("--rounds", type=int, default=2)
    refuel_loop.add_argument("--replay", type=Path, help="optional recorded DCS capture")
    refuel_loop.add_argument("--tanker", help="exact tanker name for replay")
    refuel_loop.add_argument("--identified", type=Path,
                             help="accepted refuel identify JSON: train and hold out on it")
    identify = refuel_actions.add_parser(
        "identify", help="read-only: fit the plant's response to recorded live trials")
    identify.add_argument("--train", type=Path, nargs="+", required=True,
                          help="live trial directories used for fitting")
    identify.add_argument("--test", type=Path, nargs="+", required=True,
                          help="disjoint live trial directories used only for scoring")
    identify.add_argument("--output", type=Path, required=True, help="new identification JSON")
    refuel_trials = refuel_actions.add_parser(
        "shadow-loop", help="automatic offline DCS reset/resume/capture/pause trials"
    )
    refuel_trials.add_argument("--output", type=Path, required=True)
    refuel_trials.add_argument("--log", type=Path, required=True)
    refuel_trials.add_argument("--mission", type=Path, required=True)
    refuel_trials.add_argument("--tanker", required=True)
    refuel_trials.add_argument("--attempts", type=int, default=3)
    refuel_trials.add_argument("--duration", type=float, default=5)
    refuel_trials.add_argument("--wait-ready", type=float, default=0)
    refuel_trials.add_argument("--prepare-cockpit", action="store_true")
    refuel_trials.add_argument("--call-ready", action="store_true")
    station = refuel_actions.add_parser(
        "station-trial", help="one precontact-only DCS trial, shadow by default"
    )
    station.add_argument("--output", type=Path, required=True)
    station.add_argument("--log", type=Path, required=True)
    station.add_argument("--mission", type=Path, required=True)
    station.add_argument("--tanker", required=True)
    station.add_argument("--duration", type=float, default=10,
                         help="1..60 control seconds; default 10, shadow capture capped at 15")
    station.add_argument("--tanker-rate-limit", type=float, default=.035,
                         help="experimental angular-rate limit, at most 0.040 rad/s")
    station.add_argument("--wait-ready", type=float, default=0)
    station.add_argument("--arm", action="store_true")
    station.add_argument("--confirmation", help="exact personal arming phrase, required with --arm")
    flight = refuel_actions.add_parser(
        "flight-trial", help="one guarded refueling sequence with native radio, shadow by default"
    )
    flight.add_argument("--output", type=Path, required=True)
    flight.add_argument("--log", type=Path, required=True)
    flight.add_argument("--mission", type=Path, required=True)
    flight.add_argument("--tanker", required=True)
    flight.add_argument("--duration", type=float, default=180,
                        help="1..600 control seconds; shadow capture capped at 15")
    flight.add_argument("--tanker-rate-limit", type=float, default=.035,
                        help="experimental angular-rate limit, at most 0.040 rad/s")
    flight.add_argument("--tanker-roll-rate-limit", type=float, default=None,
                        help="optional separate tanker roll-rate limit, at most 0.070 rad/s")
    flight.add_argument("--wait-ready", type=float, default=0)
    flight.add_argument("--contact-calibration", type=Path,
                        help="accepted calibrate-contact JSON; default is the synthetic station")
    flight.add_argument("--fuel-gain", type=float,
                        help="disconnect after this filtered fuel gain (fraction, 0.005..1)")
    flight.add_argument("--fuel-target", type=float,
                        help="absolute fuel fraction of internal capacity (external tanks "
                             "count above 1.0)")
    flight.add_argument("--throttle-trim", type=float,
                        help="initial throttle trim for this aircraft and condition")
    flight.add_argument("--no-turn-required", action="store_true",
                        help="score a straight-flight contact/transfer/disconnect sequence")
    flight.add_argument("--arm", action="store_true")
    flight.add_argument("--confirmation", help="exact personal arming phrase, required with --arm")
    calibrate = refuel_actions.add_parser(
        "calibrate-contact",
        help="read-only: measure the boom contact offset from captured native contact frames")
    calibrate.add_argument("--source", type=Path,
                           help="trial capture NDJSON or dcs.log containing contact frames")
    calibrate.add_argument("--tanker", help="exact tanker unit name (with --source)")
    calibrate.add_argument("--tacview", type=Path, nargs="+",
                           help="Tacview recordings of contacts, e.g. a local track replay")
    calibrate.add_argument("--tacview-ai", action="store_true",
                           help="use AI F-16C_50 refuelling holds (geometric, no fuel data)")
    calibrate.add_argument("--output", type=Path, required=True, help="new calibration JSON")
    station_review = refuel_actions.add_parser(
        "assess-station", help="score saved independent station evidence without DCS access")
    station_review.add_argument("--trial", type=Path, required=True)
    station_review.add_argument("--output", type=Path, required=True)
    refuel_actions.add_parser("setup-status", help="read-only native refueling setup status")
    setup_install = refuel_actions.add_parser(
        "install-setup-hook", help="install native setup hook"
    )
    setup_install.add_argument("--variant", type=Path, required=True)
    setup_install.add_argument("--dry-run", action="store_true")
    setup_install.add_argument("--enable-native-radio", action="store_true",
                               help="opt in trusted hooks to native refueling radio; backed up")
    refuel_capture = refuel_actions.add_parser("capture", help="read-only live or replay capture")
    refuel_capture.add_argument("--log", type=Path, required=True)
    refuel_capture.add_argument("--output", type=Path, default=Path("logs/refueling_capture.json"))
    refuel_capture.add_argument("--duration", type=float, default=15)
    refuel_capture.add_argument("--tanker", help="exact tanker unit name")
    refuel_capture.add_argument("--replay", action="store_true")
    refuel_watch = refuel_actions.add_parser("watch", help="read-only live controller rehearsal")
    refuel_watch.add_argument("--log", type=Path, required=True)
    refuel_watch.add_argument("--output", type=Path, required=True)
    refuel_watch.add_argument("--tanker", required=True, help="exact tanker unit name")
    refuel_watch.add_argument("--duration", type=float, default=30)
    refuel_install = refuel_actions.add_parser(
        "install-hook", help="install read-only capture hook"
    )
    refuel_install.add_argument("--variant", type=Path, required=True)
    refuel_install.add_argument("--dry-run", action="store_true")

    practice = subparsers.add_parser(
        "practice", help="inspect, reset, pause, or resume an offline practice mission"
    )
    practice.add_argument("action", choices=("status", "reset", "pause", "resume"))

    demo = subparsers.add_parser("demo", help="run the deterministic offline simulator")
    _targets(demo)
    demo.add_argument("--duration", type=float, default=120.0)

    subparsers.add_parser("doctor", help="check local prerequisites without changing anything")
    overlay = subparsers.add_parser(
        "overlay",
        help="show the always-on-top DCS control-authority proof",
    )
    overlay.add_argument("--host", default="127.0.0.1")
    overlay.add_argument("--port", type=int, default=34392)

    typesafe = subparsers.add_parser(
        "typesafe", help="read-only approach advice and replay benchmark"
    )
    adviser_commands = typesafe.add_subparsers(dest="adviser_action", required=True)
    for action in ("benchmark", "watch"):
        adviser = adviser_commands.add_parser(action)
        adviser.add_argument("--trace", type=Path, default=Path("logs/live_landing_trace.ndjson"))
        adviser.add_argument("--output", type=Path)
        adviser.add_argument("--mode", choices=("forecast", "diagnostics"), default="forecast")
        adviser.add_argument("--model", default="jev-1.13.0")
        adviser.add_argument("--timeout", type=float, default=5.0)
        adviser.add_argument("--interval", type=float, default=5.0)
        if action == "benchmark":
            adviser.add_argument(
                "--dry-run", action="store_true", help="local baselines; no API calls"
            )
            adviser.add_argument("--max-cases", type=int, default=300)
            adviser.add_argument("--horizon", type=float, default=10.0)
            adviser.add_argument("--threshold", type=float, default=0.5)
        else:
            adviser.add_argument("--duration", type=float, default=60.0)
            adviser.add_argument("--max-age", type=float, default=2.0)
            adviser.add_argument(
                "--rules-only", action="store_true",
                help="diagnostics mode: local facts/rules only; no API client or calls",
            )
    return parser


def _directive(args: argparse.Namespace) -> FlightDirective:
    return SafetyGate().validate_directive(
        FlightDirective(
            heading_deg=args.heading,
            altitude_ft=args.altitude_ft,
            airspeed_kts=args.airspeed_kts,
        )
    )


def _run(args: argparse.Namespace) -> int:
    directive = _directive(args)
    planner = None
    if args.planner == "openai":
        if not os.environ.get("OPENAI_API_KEY"):
            raise PlannerError("OPENAI_API_KEY is required for --planner openai")
        planner = OpenAIPlanner(model=args.model, objective=args.objective)
    runtime = PilotRuntime(
        directive,
        armed=args.arm,
        confirmation=args.confirmation,
        planner=planner,
        config=RuntimeConfig(
            telemetry_port=args.telemetry_port,
            command_port=args.command_port,
            planner_interval_s=args.planner_interval,
        ),
    )
    runtime.run()
    return 0


def _demo(args: argparse.Namespace) -> int:
    directive = _directive(args)
    trace = simulate(directive, duration_s=args.duration)
    print("time_s  heading  altitude_ft  airspeed_kts  vertical_fpm")
    stride = max(1, len(trace) // 12)
    for telemetry in trace[::stride]:
        vertical_fpm = (telemetry.vertical_speed_mps or 0.0) * 196.8504
        print(
            f"{telemetry.model_time:6.1f}  {telemetry.heading_deg or 0:7.1f}  "
            f"{telemetry.altitude_ft or 0:11.0f}  {telemetry.ias_kts or 0:12.1f}  "
            f"{vertical_fpm:12.0f}"
        )
    final = trace[-1]
    print(
        f"Final: heading {final.heading_deg:.1f}, altitude {final.altitude_ft:.0f} ft, "
        f"airspeed {final.ias_kts:.1f} kt"
    )
    return 0


def _doctor() -> int:
    checks = [
        (EXPORTER_SOURCE.is_file(), f"Lua bridge asset: {EXPORTER_SOURCE}"),
        (importlib.util.find_spec("openai") is not None, "optional OpenAI SDK installed"),
        (bool(os.environ.get("OPENAI_API_KEY")), "OPENAI_API_KEY set"),
    ]
    try:
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        probe.bind(("127.0.0.1", 34390))
        probe.close()
        checks.append((True, "telemetry UDP port 34390 available"))
    except OSError as exc:
        checks.append((False, f"telemetry UDP port 34390 unavailable ({exc})"))
    for passed, message in checks:
        print(f"{'PASS' if passed else 'INFO'}  {message}")
    required_ok = checks[0][0] and checks[-1][0]
    return 0 if required_ok else 1


def _practice(action: str) -> int:
    if action == "status":
        result = PracticeClient().request()
    else:
        from .config import runtime_config_from_environment

        session = FlightSession(config=runtime_config_from_environment())
        try:
            # Exclusive telemetry ownership prevents a CLI from resetting a
            # mission underneath an independently armed panel or MCP session.
            session.start()
            session.wait_for_fresh_telemetry(session.config.telemetry_timeout_s)
            result = session.practice_action(action)
        finally:
            session.stop()
    print(json.dumps(result, indent=2))
    return 0


def _typesafe(args: argparse.Namespace) -> int:
    if args.mode == "diagnostics":
        from .diagnostic_benchmark import benchmark as diagnostic_benchmark
        from .diagnostic_watch import watch as diagnostic_watch

        stamp = datetime.now(UTC).strftime("%Y%m%dT%H%M%S%fZ")
        if args.adviser_action == "watch":
            return diagnostic_watch(
                args.trace, args.output or Path(f"logs/jev_matrix_watch_{stamp}.ndjson"),
                rules_only=args.rules_only, model=args.model, timeout_s=args.timeout,
                duration_s=args.duration, interval_s=args.interval, max_age_s=args.max_age,
            )
        output = args.output or Path(f"logs/jev_matrix_benchmark_{stamp}")
        report = diagnostic_benchmark(
            args.trace, output, dry_run=args.dry_run, model=args.model, timeout_s=args.timeout,
            interval_s=args.interval, max_cases=args.max_cases,
        )
        print(json.dumps({"status": report["status"],
                          "report": str((output / "report.json").resolve()),
                          "inventory": report["inventory"], "api": report["metrics"]["api"]},
                         indent=2))
        return 0 if report["status"] in {"completed", "offline_baselines_only"} else 2
    if args.adviser_action == "watch" and args.rules_only:
        raise ValueError("--rules-only requires --mode diagnostics")
    from .advisor_benchmark import benchmark
    from .advisor_watch import watch
    from .typesafe_advisor import TypeSafeAdvisor

    stamp = datetime.now(UTC).strftime("%Y%m%dT%H%M%S%fZ")
    if args.adviser_action == "watch":
        return watch(
            args.trace, args.output or Path(f"logs/typesafe_watch_{stamp}.ndjson"),
            client=TypeSafeAdvisor(model=args.model, timeout_s=args.timeout),
            duration_s=args.duration, interval_s=args.interval, max_age_s=args.max_age,
        )
    output = args.output or Path(f"logs/typesafe_benchmark_{stamp}")
    report = benchmark(
        args.trace, output, dry_run=args.dry_run, model=args.model, timeout_s=args.timeout,
        interval_s=args.interval, max_cases=args.max_cases, horizon_s=args.horizon,
        threshold=args.threshold,
    )
    print(json.dumps({"status": report["status"], "report": str((output / "report.json").resolve()),
                      "inventory": report["inventory"], "api": report["metrics"]["api"]}, indent=2))
    return 0 if report["status"] in {"completed", "offline_baselines_only"} else 2


def main(argv: list[str] | None = None) -> int:
    configure_logging()
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        if args.command == "run":
            return _run(args)
        if args.command == "demo":
            return _demo(args)
        if args.command == "practice":
            return _practice(args.action)
        if args.command == "typesafe":
            return _typesafe(args)
        if args.command == "refuel":
            if args.refuel_action == "flight-trial":
                from .refueling_flight_trial import run_flight_trial

                if args.arm != (args.confirmation is not None):
                    raise ValueError(
                        "live refueling control requires both --arm and --confirmation")
                report = run_flight_trial(
                    args.output, log=args.log, mission=args.mission, tanker_id=args.tanker,
                    duration_s=args.duration, wait_ready_s=args.wait_ready,
                    confirmation=args.confirmation if args.arm else None,
                    max_tanker_angular_rate_rps=args.tanker_rate_limit,
                    max_tanker_roll_rate_rps=args.tanker_roll_rate_limit,
                    contact_calibration=args.contact_calibration,
                    target_fuel_gain=args.fuel_gain, target_fuel_fraction=args.fuel_target,
                    throttle_trim=args.throttle_trim,
                    require_turn=not args.no_turn_required,
                )
                print(json.dumps({key: report[key] for key in
                                  ("status", "arm_attempted", "error", "pause_error")}, indent=2))
                return 0 if report["status"] in {"shadow_ready", "flight_passed"} else 1
            if args.refuel_action == "calibrate-contact":
                from .refueling_calibration import write_calibration, write_tacview_calibration

                if (args.tacview is None) == (args.source is None) or (
                        args.source is not None and not args.tanker) or (
                        args.tacview_ai and args.tacview is None):
                    raise ValueError(
                        "use either --tacview [--tacview-ai] or --source with --tanker")
                result = (write_tacview_calibration(args.tacview, args.output, ai=args.tacview_ai)
                          if args.tacview else
                          write_calibration(args.source, args.output, tanker_id=args.tanker))
                print(json.dumps({key: result[key] for key in
                                  ("accepted", "contact_m", "steady_samples",
                                   "longest_contact_s", "reasons")}, indent=2))
                return 0 if result["accepted"] else 1
            if args.refuel_action == "assess-station":
                from .refueling_loop import write_json
                from .refueling_station import assess_trial

                result = assess_trial(args.trial)
                write_json(args.output, result)
                print(json.dumps(result, indent=2))
                return 0 if result["passed"] else 1
            if args.refuel_action == "station-trial":
                from .refueling_trials import run_station_trial

                if args.arm != (args.confirmation is not None):
                    raise ValueError("live station control requires both --arm and --confirmation")
                report = run_station_trial(
                    args.output, log=args.log, mission=args.mission, tanker_id=args.tanker,
                    duration_s=args.duration, wait_ready_s=args.wait_ready,
                    confirmation=args.confirmation if args.arm else None,
                    max_tanker_angular_rate_rps=args.tanker_rate_limit,
                )
                print(json.dumps({key: report[key] for key in
                                  ("status", "arm_attempted", "control_duration_completed",
                                   "station_holding_passed", "error", "pause_error")}, indent=2))
                return 0 if report["status"] in {"shadow_ready", "trial_completed"} else 1
            if args.refuel_action == "setup-status":
                from .refueling_setup import RefuelingSetupClient

                print(json.dumps(RefuelingSetupClient().request(), indent=2))
                return 0
            if args.refuel_action == "install-setup-hook":
                from .refueling_setup import enable_native_radio, install_setup_hook

                if args.enable_native_radio:
                    # Validate policy before replacing any installed hook.
                    enable_native_radio(args.variant, dry_run=True)
                print("\n".join(install_setup_hook(args.variant, dry_run=args.dry_run)))
                if args.enable_native_radio:
                    print("\n".join(enable_native_radio(args.variant, dry_run=args.dry_run)))
                return 0
            if args.refuel_action == "shadow-loop":
                from .refueling_trials import run_shadow_trials

                report = run_shadow_trials(args.output, log=args.log, mission=args.mission,
                                           tanker_id=args.tanker, attempts=args.attempts,
                                           duration_s=args.duration, wait_ready_s=args.wait_ready,
                                           prepare_cockpit=args.prepare_cockpit,
                                           call_ready=args.call_ready)
                print(json.dumps({key: report[key] for key in
                                  ("status", "attempts_completed", "error", "pause_error")},
                                 indent=2))
                return 0 if report["status"] == "capture_passed" else 1
            if args.refuel_action == "test-loop":
                from .refueling_loop import run_loop

                report = run_loop(args.output, seed=args.seed, train_cases=args.train_cases,
                                  holdout_cases=args.holdout_cases, rounds=args.rounds,
                                  replay=args.replay, tanker_id=args.tanker,
                                  identified=args.identified)
                return 0 if report["status"] == "passed" else 1
            if args.refuel_action == "identify":
                from .refueling_identify import write_identification

                result = write_identification(args.train, args.test, args.output)
                print(json.dumps({key: result[key] for key in
                                  ("accepted", "reason", "scenario")}, indent=2))
                for split in ("train", "test"):
                    for trial, row in result["scores"][split].items():
                        print(f"{split} {Path(trial).name}: vertical MSE "
                              f"{row['default_vertical_mse']:.3f} -> "
                              f"{row['identified_vertical_mse']:.3f}; airspeed MSE "
                              f"{row['default_forward_mse']:.3f} -> "
                              f"{row['identified_forward_mse']:.3f}")
                return 0 if result["accepted"] else 1
            if args.refuel_action == "install-hook":
                from .refueling_shadow import install_refueling_hook

                print("\n".join(install_refueling_hook(args.variant, dry_run=args.dry_run)))
                return 0
            if args.refuel_action == "capture":
                from .refueling_shadow import capture

                report = capture(args.log, args.output, duration_s=args.duration,
                                 tanker_id=args.tanker, replay=args.replay)
                print(json.dumps(report, indent=2))
                return 0 if report["samples"] > 0 and not report["errors"] else 1
            if args.refuel_action == "watch":
                from .refueling_feed import watch

                report = watch(args.log, args.output, tanker_id=args.tanker,
                               duration_s=args.duration)
                print(json.dumps(report, indent=2))
                return 0 if report["samples"] > 0 and report["error"] is None else 1
            from .refueling_simulator import benchmark_refueling

            report = benchmark_refueling(args.output)
            print(json.dumps({key: report[key] for key in
                              ("kind", "case_count", "passed", "failed", "live_dcs_qualified")},
                             indent=2))
            print(f"Report: {args.output.resolve()}")
            return 0 if report["failed"] == 0 else 1
        if args.command == "mission":
            import time as _time

            from .mission_director import FullFlightPlan
            from .refueling_calibration import load_contact_calibration

            contact_m = None
            if args.contact_calibration is not None:
                contact_m, _ = load_contact_calibration(
                    args.contact_calibration, tanker_id=args.tanker or None
                )
            plan = FullFlightPlan(
                departure_airbase=args.departure,
                departure_runway=args.departure_runway,
                tanker_id=args.tanker,
                destination_airbase=args.destination,
                destination_runway=args.destination_runway,
                traffic_side=args.traffic_side,
                cruise_altitude_ft=args.cruise_altitude_ft,
                cruise_airspeed_kts=args.cruise_airspeed_kts,
                target_fuel_fraction=args.fuel_target,
                skip_cold_start=args.skip_cold_start,
                skip_taxi=args.skip_taxi,
                skip_takeoff=args.skip_takeoff,
                skip_landing=args.skip_landing,
                contact_m=contact_m,
            )
            session = FlightSession(config=RuntimeConfig(mission_log_fallback=True))
            session.start()
            try:
                if not session.wait_for_fresh_telemetry(timeout_s=20.0):
                    raise FlightSessionError("no fresh DCS telemetry received within 20 s")
                log_str = "" if args.log is None else str(args.log)
                # Wait briefly for 1x simulation-rate measurement and live Mission Hook v8
                # runway directory (plus airfield surface scan when starting on the ground).
                from .tanker_directory import newest_dcs_log
                from .taxi import latest_airfield_surface

                ready_deadline = _time.monotonic() + 25.0
                resolved_log = Path(log_str) if log_str else newest_dcs_log()
                while _time.monotonic() < ready_deadline:
                    st0 = session.status()
                    sim_ok = (not args.arm) or bool(
                        (st0.get("simulation_timing") or {}).get("compatible_with_control")
                    )
                    with session._lock:
                        has_dir = bool(session._directory_entries()) or (
                            session._latest_mission is not None
                            and bool(session._latest_mission.nearby_runways())
                        )
                        tel0 = session._latest
                    on_ground = (
                        tel0 is not None
                        and tel0.agl_m is not None
                        and tel0.agl_m <= 15.0
                    )
                    surf_ok = (
                        (not on_ground)
                        or args.skip_taxi
                        or resolved_log is None
                        or latest_airfield_surface(resolved_log, airbase=args.departure) is not None
                    )
                    if st0.get("telemetry_fresh") and has_dir and sim_ok and surf_ok:
                        break
                    _time.sleep(0.25)
                if args.arm:
                    status = session.fly_universal_mission(
                        args.confirmation or "", plan, log_path=log_str
                    )
                else:
                    status = session.prepare_universal_mission(plan, log_path=log_str)
                print(json.dumps(status.get("universal_mission"), indent=2), flush=True)
                if not args.arm:
                    return 0
                t_arm = _time.monotonic()
                deadline = t_arm + max(10.0, args.duration)
                last_phase = None
                last_trace = 0.0
                while _time.monotonic() < deadline:
                    st = session.status()
                    um = st.get("universal_mission") or {}
                    if um.get("phase") != last_phase:
                        last_phase = um.get("phase")
                        print(
                            json.dumps(
                                {
                                    "t_s": round(_time.monotonic() - t_arm, 1),
                                    "phase": last_phase,
                                    "reason": um.get("reason"),
                                    "departure": um.get("departure_runway"),
                                    "tanker": um.get("tanker_id"),
                                    "destination": um.get("destination_runway"),
                                }
                            ),
                            flush=True,
                        )
                    now_m = _time.monotonic()
                    if now_m - last_trace >= 5.0:
                        last_trace = now_m
                        tel_d = st.get("telemetry") or {}
                        detail = um.get("phase_detail") or {}
                        sub = (
                            detail.get("stage")
                            or detail.get("control_stage")
                            or detail.get("waypoint_name")
                            or ""
                        )
                        extra = ""
                        ga_reason = (detail.get("pattern_guidance") or {}).get("go_around_reason")
                        if ga_reason:
                            extra = f" ga={ga_reason!r}"
                        print(
                            f"[{now_m - t_arm:6.1f}s] {um.get('phase')}/{sub} "
                            f"IAS={tel_d.get('airspeed_kts')}kt "
                            f"ALT={tel_d.get('altitude_ft_msl')}ft "
                            f"HDG={tel_d.get('heading_deg')} "
                            f"dist_m={detail.get('tanker_distance_m') or detail.get('distance_nm')}"
                            f"{extra}",
                            flush=True,
                        )
                    if not st["armed"]:
                        print(
                            json.dumps(
                                {
                                    "t_s": round(_time.monotonic() - t_arm, 1),
                                    "disarmed": st["last_disarm_reason"],
                                    "error": st.get("last_error"),
                                    "mission": um,
                                },
                                indent=2,
                            ),
                            flush=True,
                        )
                        return 0 if um.get("complete") else 2
                    _time.sleep(0.5)
                raise FlightSessionError("universal mission monitor timed out")
            finally:
                session.stop()
        if args.command == "land":
            from .landing_panel import main as landing_panel_main

            return landing_panel_main()
        if args.command == "overlay":
            from .overlay import main as overlay_main

            return overlay_main(["--host", args.host, "--port", str(args.port)])
        return _doctor()
    except (
        OSError, PlannerError, PracticeError, SetupError, SafetyViolation, FlightSessionError,
        ValueError,
    ) as exc:
        parser.error(str(exc))
    return 2
