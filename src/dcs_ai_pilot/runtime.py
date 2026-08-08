"""Real-time localhost bridge between DCS telemetry and the flight controller."""

from __future__ import annotations

import secrets
import socket
import time
from concurrent.futures import Future, ThreadPoolExecutor
from contextlib import suppress
from dataclasses import dataclass

from .authority import encode_authority_packet
from .control import FlightController
from .models import AxisCommand, FlightDirective, Telemetry
from .planner import Planner, PlannerError
from .protocol import PacketError, encode_command, parse_telemetry
from .safety import SafetyGate


@dataclass(frozen=True, slots=True)
class RuntimeConfig:
    host: str = "127.0.0.1"
    telemetry_port: int = 34390
    command_port: int = 34391
    overlay_port: int = 34392
    command_ttl_s: float = 0.25
    telemetry_timeout_s: float = 0.5
    mission_timeout_s: float = 0.75
    planner_interval_s: float = 5.0


class PilotRuntime:
    def __init__(
        self,
        directive: FlightDirective,
        *,
        armed: bool = False,
        planner: Planner | None = None,
        config: RuntimeConfig | None = None,
        controller: FlightController | None = None,
        safety: SafetyGate | None = None,
    ) -> None:
        self.config = config or RuntimeConfig()
        self.safety = safety or SafetyGate()
        self.directive = self.safety.validate_directive(directive)
        self.armed = armed
        self.planner = planner
        self.controller = controller or FlightController(safety=self.safety)
        self.session_id = secrets.token_hex(8)
        self.command_sequence = 0

    def run(self) -> None:
        receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        receiver.bind((self.config.host, self.config.telemetry_port))
        receiver.settimeout(0.1)
        destination = (self.config.host, self.config.command_port)
        executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="flight-planner")
        future: Future[FlightDirective] | None = None
        latest: Telemetry | None = None
        latest_received_at = 0.0
        previous_model_time: float | None = None
        next_plan_at = 0.0
        next_status_at = 0.0
        last_packet_sequence = -1

        mode = "ARMED" if self.armed else "SHADOW"
        print(
            f"DCS AI Pilot {mode}: telemetry {self.config.host}:{self.config.telemetry_port}, "
            f"commands {self.config.host}:{self.config.command_port}"
        )
        print("Press Ctrl+C to disarm and stop.")
        try:
            while True:
                now = time.monotonic()
                try:
                    datagram, _address = receiver.recvfrom(16_384)
                except TimeoutError:
                    datagram = None

                if datagram is not None:
                    try:
                        candidate = parse_telemetry(datagram)
                    except PacketError:
                        candidate = None
                    if candidate is not None:
                        if latest is not None and candidate.model_time < latest.model_time:
                            last_packet_sequence = -1
                            previous_model_time = None
                            self.controller.reset()
                        if candidate.sequence > last_packet_sequence:
                            latest = candidate
                            last_packet_sequence = candidate.sequence
                            latest_received_at = now

                if future is not None and future.done():
                    try:
                        self.directive = self.safety.validate_directive(future.result())
                        print(f"Planner directive: {self.directive.as_dict()}")
                    except (PlannerError, ValueError) as exc:
                        print(f"Planner warning: {exc}; retaining previous directive")
                    future = None

                fresh = (
                    latest is not None
                    and now - latest_received_at <= self.config.telemetry_timeout_s
                )
                if not fresh or latest is None or not latest.controllable:
                    if latest is not None:
                        self._send(
                            sender,
                            destination,
                            AxisCommand(),
                            latest,
                            armed=False,
                        )
                        self._publish_overlay(
                            sender,
                            latest,
                            AxisCommand(),
                            armed=False,
                            fresh=False,
                        )
                    if now >= next_status_at:
                        state = (
                            "waiting for occupied-aircraft telemetry"
                            if latest is None
                            else "control inhibited"
                        )
                        print(f"{mode}: {state}")
                        next_status_at = now + 1.0
                    continue

                dt = 0.05
                if previous_model_time is not None:
                    dt = latest.model_time - previous_model_time
                previous_model_time = latest.model_time
                if dt <= 0.0:
                    continue

                command = self.controller.update(latest, self.directive, dt=dt)
                self._send(sender, destination, command, latest, armed=self.armed)
                self._publish_overlay(
                    sender,
                    latest,
                    command,
                    armed=self.armed,
                    fresh=True,
                )

                if self.planner is not None and future is None and now >= next_plan_at:
                    future = executor.submit(self.planner.plan, latest, self.directive)
                    next_plan_at = now + self.config.planner_interval_s

                if now >= next_status_at:
                    self._print_status(latest, command, mode)
                    next_status_at = now + 1.0
        except KeyboardInterrupt:
            print("Stopping: sending disarm command.")
        finally:
            if latest is not None:
                self._send(sender, destination, AxisCommand(), latest, armed=False)
                self._publish_overlay(
                    sender,
                    latest,
                    AxisCommand(),
                    armed=False,
                    fresh=False,
                )
            receiver.close()
            sender.close()
            if future is not None:
                future.cancel()
            executor.shutdown(wait=False, cancel_futures=True)

    def _send(
        self,
        sender: socket.socket,
        destination: tuple[str, int],
        command: AxisCommand,
        telemetry: Telemetry,
        *,
        armed: bool,
    ) -> None:
        packet = encode_command(
            command,
            session_id=self.session_id,
            sequence=self.command_sequence,
            expires_model_time=telemetry.model_time + self.config.command_ttl_s,
            armed=armed,
        )
        self.command_sequence += 1
        sender.sendto(packet, destination)

    def _print_status(self, telemetry: Telemetry, command: AxisCommand, mode: str) -> None:
        print(
            f"{mode} {telemetry.aircraft}: "
            f"HDG {telemetry.heading_deg or 0:05.1f}->{self.directive.heading_deg:05.1f}  "
            f"ALT {telemetry.altitude_ft or 0:,.0f}->{self.directive.altitude_ft:,.0f} ft  "
            f"IAS {telemetry.ias_kts or 0:.0f}->{self.directive.airspeed_kts:.0f} kt  "
            f"axes P {command.pitch:+.2f} R {command.roll:+.2f} T {command.throttle:.2f}"
        )

    def _publish_overlay(
        self,
        sender: socket.socket,
        telemetry: Telemetry,
        command: AxisCommand,
        *,
        armed: bool,
        fresh: bool,
    ) -> None:
        packet = encode_authority_packet(
            armed=armed,
            fresh=fresh,
            telemetry=telemetry,
            directive=self.directive,
            command=command,
            session_id=self.session_id,
            mission=None,
            profile=None,
            disarm_reason=None if armed else "standalone controller is disarmed",
            error=None,
        )
        with suppress(OSError):
            sender.sendto(packet, (self.config.host, self.config.overlay_port))
