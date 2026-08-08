"""Command-line interface for live and simulated flight."""

from __future__ import annotations

import argparse
import importlib.util
import os
import socket

from .installer import EXPORTER_SOURCE
from .models import FlightDirective
from .planner import OpenAIPlanner, PlannerError
from .runtime import PilotRuntime, RuntimeConfig
from .safety import SafetyGate, SafetyViolation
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
    run.add_argument("--planner", choices=("hold", "openai"), default="hold")
    run.add_argument("--model", default=os.environ.get("OPENAI_MODEL", "gpt-5.6-luna"))
    run.add_argument(
        "--objective",
        default="Maintain stable flight near the current directive.",
        help="flight-only objective supplied to the OpenAI planner",
    )
    run.add_argument("--planner-interval", type=float, default=5.0)
    run.add_argument("--telemetry-port", type=int, default=34390)
    run.add_argument("--command-port", type=int, default=34391)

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


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        if args.command == "run":
            return _run(args)
        if args.command == "demo":
            return _demo(args)
        if args.command == "overlay":
            from .overlay import main as overlay_main

            return overlay_main(["--host", args.host, "--port", str(args.port)])
        return _doctor()
    except (OSError, PlannerError, SafetyViolation, ValueError) as exc:
        parser.error(str(exc))
    return 2
