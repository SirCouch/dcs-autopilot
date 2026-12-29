"""Standalone CLI host for the shared guarded flight session."""

from __future__ import annotations

import logging
import time
from concurrent.futures import Future, ThreadPoolExecutor

from .config import RuntimeConfig
from .control import FlightController
from .models import AxisCommand, FlightDirective, Telemetry
from .planner import Planner, PlannerAuthError, PlannerCircuitOpenError, PlannerError
from .safety import SafetyGate
from .session import ARM_CONFIRMATION, FlightSession, FlightSessionError

__all__ = ["PilotRuntime", "RuntimeConfig"]

logger = logging.getLogger(__name__)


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
        max_planner_failures: int = 3,
    ) -> None:
        if armed and confirmation != ARM_CONFIRMATION:
            raise FlightSessionError(
                f"live control requires the exact confirmation phrase: {ARM_CONFIRMATION}"
            )
        if isinstance(max_planner_failures, bool) or max_planner_failures < 1:
            raise ValueError("max_planner_failures must be an integer >= 1")
        self.config = config or RuntimeConfig()
        self.safety = safety or SafetyGate()
        self.directive = self.safety.validate_directive(directive)
        self.armed = armed
        self.confirmation = confirmation
        self.planner = planner
        self.controller = controller or FlightController(safety=self.safety)
        self.max_planner_failures = max_planner_failures
        self.planner_disabled = False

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
        planner_failures = 0
        self.planner_disabled = False
        logger.info(
            "DCS AI Pilot starting: telemetry=%s:%d commands=%s:%d",
            self.config.host, self.config.telemetry_port,
            self.config.host, self.config.command_port,
        )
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
                telemetry, command = session.latest_snapshot()

                if future is not None and future.done():
                    try:
                        directive = self.safety.validate_directive(future.result())
                        session.set_directive(directive)
                        self.directive = directive
                        planner_failures = 0
                        logger.info("Planner directive applied: %s", directive.as_dict())
                    except (PlannerAuthError, PlannerCircuitOpenError) as exc:
                        self.planner_disabled = True
                        logger.warning(
                            "Planner circuit opened (%s); holding deterministic directive", exc,
                        )
                    except (PlannerError, ValueError) as exc:
                        planner_failures += 1
                        if planner_failures >= self.max_planner_failures:
                            self.planner_disabled = True
                            logger.warning(
                                "Planner disabled after %d consecutive failures (%s); "
                                "holding deterministic directive",
                                planner_failures, exc,
                            )
                        else:
                            logger.warning(
                                "Planner warning (%d/%d): %s; retaining previous directive",
                                planner_failures, self.max_planner_failures, exc,
                            )
                    future = None

                if telemetry is not None and telemetry.controllable and status["telemetry_fresh"]:
                    if (
                        self.planner is not None
                        and not self.planner_disabled
                        and future is None
                        and now >= next_plan_at
                    ):
                        future = executor.submit(self.planner.plan, telemetry, self.directive)
                        next_plan_at = now + self.config.planner_interval_s
                    if now >= next_status_at:
                        self._log_status(telemetry, command, "ARMED" if self.armed else "SHADOW")
                        if status["last_disarm_reason"]:
                            logger.warning("Disarm reason: %s", status["last_disarm_reason"])
                        next_status_at = now + 1.0
                elif now >= next_status_at:
                    logger.info("Waiting for fresh occupied-aircraft telemetry")
                    next_status_at = now + 1.0
                time.sleep(0.05)
        except KeyboardInterrupt:
            logger.info("Stopping: sending disarm command.")
        finally:
            self.armed = False
            try:
                session.stop()
            finally:
                if future is not None:
                    future.cancel()
                executor.shutdown(wait=False, cancel_futures=True)

    def _log_status(self, telemetry: Telemetry, command: AxisCommand, mode: str) -> None:
        logger.info(
            "%s %s: HDG %05.1f->%05.1f ALT %.0f->%.0f ft IAS %.0f->%.0f kt "
            "axes P %+.2f R %+.2f T %.2f",
            mode,
            telemetry.aircraft,
            telemetry.heading_deg or 0.0,
            self.directive.heading_deg,
            telemetry.altitude_ft or 0.0,
            self.directive.altitude_ft,
            telemetry.ias_kts or 0.0,
            self.directive.airspeed_kts,
            command.pitch,
            command.roll,
            command.throttle,
        )
