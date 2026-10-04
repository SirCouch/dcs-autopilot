"""Standalone CLI host for the shared guarded flight session."""

from __future__ import annotations

import time
from concurrent.futures import Future, ThreadPoolExecutor

from .config import RuntimeConfig
from .control import FlightController
from .models import AxisCommand, FlightDirective, Telemetry
from .planner import Planner, PlannerError
from .safety import SafetyGate
from .session import ARM_CONFIRMATION, FlightSession, FlightSessionError

__all__ = ["PilotRuntime", "RuntimeConfig"]


class PilotRuntime:
    """Keep optional model planning outside the shared deterministic control loop."""

    def __init__(
        self,
        directive: FlightDirective,
        *,
        armed: bool = False,
        confirmation: str | None = None,
        planner: Planner | None = None,
        config: RuntimeConfig | None = None,
        controller: FlightController | None = None,
        safety: SafetyGate | None = None,
    ) -> None:
        if armed and confirmation != ARM_CONFIRMATION:
            raise FlightSessionError(
                f"live control requires the exact confirmation phrase: {ARM_CONFIRMATION}"
            )
        self.config = config or RuntimeConfig()
        self.safety = safety or SafetyGate()
        self.directive = self.safety.validate_directive(directive)
        self.armed = armed
        self.confirmation = confirmation
        self.planner = planner
        self.controller = controller or FlightController(safety=self.safety)

    def run(self) -> None:
        session = FlightSession(
            self.directive,
            config=self.config,
            controller=self.controller,
            safety=self.safety,
        )
        executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="flight-planner")
        future: Future[FlightDirective] | None = None
        pending_arm = self.armed
        next_plan_at = 0.0
        next_status_at = 0.0
        print(
            f"DCS AI Pilot: telemetry {self.config.host}:{self.config.telemetry_port}, "
            f"commands {self.config.host}:{self.config.command_port}"
        )
        print("Press Ctrl+C to disarm and stop.")
        try:
            session.start()
            while True:
                now = time.monotonic()
                status = session.status()
                if not status["running"]:
                    raise FlightSessionError(status["last_error"] or "flight session stopped")
                if pending_arm and status["telemetry_fresh"]:
                    timing = status["simulation_timing"]
                    if timing["compatible_with_control"]:
                        # Consume authorization once. A later timeout, aircraft
                        # change, reset, or bridge fault can never re-arm here.
                        pending_arm = False
                        status = session.arm(self.confirmation or "")
                    elif timing["estimated_rate_x"] is not None:
                        raise FlightSessionError("DCS must remain at the guarded 1x rate")
                self.armed = status["armed"]
                with session._lock:
                    telemetry = session._latest
                    command = session._last_command

                if future is not None and future.done():
                    try:
                        directive = self.safety.validate_directive(future.result())
                        session.set_directive(directive)
                        self.directive = directive
                        print(f"Planner directive: {directive.as_dict()}")
                    except (PlannerError, ValueError) as exc:
                        print(f"Planner warning: {exc}; retaining previous directive")
                    future = None

                if telemetry is not None and telemetry.controllable and status["telemetry_fresh"]:
                    if self.planner is not None and future is None and now >= next_plan_at:
                        future = executor.submit(self.planner.plan, telemetry, self.directive)
                        next_plan_at = now + self.config.planner_interval_s
                    if now >= next_status_at:
                        self._print_status(telemetry, command, "ARMED" if self.armed else "SHADOW")
                        if status["last_disarm_reason"]:
                            print(status["last_disarm_reason"])
                        next_status_at = now + 1.0
                elif now >= next_status_at:
                    print("Waiting for fresh occupied-aircraft telemetry")
                    next_status_at = now + 1.0
                time.sleep(0.05)
        except KeyboardInterrupt:
            print("Stopping: sending disarm command.")
        finally:
            self.armed = False
            try:
                session.stop()
            finally:
                if future is not None:
                    future.cancel()
                executor.shutdown(wait=False, cancel_futures=True)

    def _print_status(self, telemetry: Telemetry, command: AxisCommand, mode: str) -> None:
        print(
            f"{mode} {telemetry.aircraft}: "
            f"HDG {telemetry.heading_deg or 0:05.1f}->{self.directive.heading_deg:05.1f}  "
            f"ALT {telemetry.altitude_ft or 0:,.0f}->{self.directive.altitude_ft:,.0f} ft  "
            f"IAS {telemetry.ias_kts or 0:.0f}->{self.directive.airspeed_kts:.0f} kt  "
            f"axes P {command.pitch:+.2f} R {command.roll:+.2f} T {command.throttle:.2f}"
        )
