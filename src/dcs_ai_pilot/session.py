"""Persistent, thread-safe flight session used by the Codex MCP server."""

from __future__ import annotations

import math
import secrets
import socket
import time
from contextlib import suppress
from threading import Event, RLock, Thread
from typing import Any

from .authority import dcs_ack_matches, encode_authority_packet
from .control import FlightController
from .landing import LandingGuidance, LandingProfileExecutor
from .mission import MissionPacketError, MissionState, parse_mission_state
from .models import MPS_TO_KNOTS, AxisCommand, FlightDirective, Telemetry
from .protocol import PacketError, encode_command, parse_telemetry
from .runtime import RuntimeConfig
from .safety import SafetyGate

ARM_CONFIRMATION = "ARM DCS AI PILOT"


class FlightSessionError(RuntimeError):
    """Raised when a live-session action cannot be performed safely."""


class FlightSession:
    """Own the DCS sockets and maintain the deterministic control loop.

    State-changing methods are safe to call from MCP request handlers while the
    background thread receives telemetry and sends expiring commands.
    """

    def __init__(
        self,
        directive: FlightDirective | None = None,
        *,
        config: RuntimeConfig | None = None,
        controller: FlightController | None = None,
        safety: SafetyGate | None = None,
    ) -> None:
        self.config = config or RuntimeConfig()
        self.safety = safety or SafetyGate()
        self.directive = self.safety.validate_directive(
            directive or FlightDirective(90.0, 15_000.0, 300.0, source="codex")
        )
        self.controller = controller or FlightController(safety=self.safety)

        self._lock = RLock()
        self._stop_event = Event()
        self._telemetry_event = Event()
        self._thread: Thread | None = None
        self._receiver: socket.socket | None = None
        self._sender: socket.socket | None = None
        self._running = False
        self._armed = False
        self._armed_aircraft: str | None = None
        self._latest: Telemetry | None = None
        self._latest_received_at = 0.0
        self._latest_mission: MissionState | None = None
        self._latest_mission_received_at = 0.0
        self._last_mission_sequence = -1
        self._previous_model_time: float | None = None
        self._last_packet_sequence = -1
        self._last_command = AxisCommand()
        self._last_error: str | None = None
        self._last_disarm_reason = "control has not been armed"
        self._command_sequence = 0
        self._session_id = secrets.token_hex(8)
        self._landing_profile: LandingProfileExecutor | None = None
        self._profile_guidance: LandingGuidance | None = None

    def start(self) -> None:
        with self._lock:
            if self._running:
                return
            receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                receiver.bind((self.config.host, self.config.telemetry_port))
                receiver.settimeout(0.05)
            except Exception:
                receiver.close()
                sender.close()
                raise
            self._receiver = receiver
            self._sender = sender
            self._stop_event.clear()
            self._running = True
            self._thread = Thread(
                target=self._run,
                name="dcs-ai-pilot-control",
                daemon=True,
            )
            self._thread.start()

    def stop(self) -> None:
        with self._lock:
            if self._thread is None and self._receiver is None and self._sender is None:
                return
            self._latch_disarm_locked("flight session stopped")
            if self._latest is not None:
                self._send_locked(AxisCommand(), self._latest, armed=False)
                self._publish_overlay_locked(time.monotonic())
            self._stop_event.set()
            thread = self._thread
        if thread is not None:
            thread.join(timeout=2.0)
        with self._lock:
            for sock in (self._receiver, self._sender):
                if sock is not None:
                    sock.close()
            self._receiver = None
            self._sender = None
            self._thread = None
            self._running = False

    def set_directive(self, directive: FlightDirective) -> dict[str, Any]:
        validated = self.safety.validate_directive(directive)
        with self._lock:
            if self._landing_profile is not None:
                raise FlightSessionError(
                    "cancel the prepared landing profile before setting a manual directive"
                )
            self.directive = FlightDirective(
                heading_deg=validated.heading_deg,
                altitude_ft=validated.altitude_ft,
                airspeed_kts=validated.airspeed_kts,
                rationale=validated.rationale,
                source="codex",
            )
            return self._status_locked(time.monotonic())

    def hold_current_flight(self) -> dict[str, Any]:
        with self._lock:
            if self._landing_profile is not None:
                raise FlightSessionError(
                    "cancel the prepared landing profile before selecting a manual hold"
                )
            now = time.monotonic()
            telemetry = self._require_fresh_telemetry_locked(now)
            assert telemetry.heading_deg is not None
            assert telemetry.altitude_ft is not None
            assert telemetry.ias_kts is not None
            directive = FlightDirective(
                heading_deg=telemetry.heading_deg,
                altitude_ft=telemetry.altitude_ft,
                airspeed_kts=telemetry.ias_kts,
                rationale="Hold the flight state observed when Codex issued the command.",
                source="codex",
            )
        return self.set_directive(directive)

    def prepare_landing_profile(self, traffic_side: str = "left") -> dict[str, Any]:
        with self._lock:
            now = time.monotonic()
            telemetry = self._require_fresh_telemetry_locked(now)
            if self._armed:
                raise FlightSessionError("disarm before preparing a landing profile")
            mission = self._require_fresh_mission_locked(now)
            if not mission.active:
                raise FlightSessionError(
                    f"the F16LT trainer is not active: {mission.reason or 'no active pass'}"
                )
            if mission.version != "0.3.0":
                raise FlightSessionError(
                    f"unsupported F16LT version {mission.version!r}; expected '0.3.0'"
                )
            if mission.phase not in {"SEARCH", "ARMING", "INITIAL"}:
                raise FlightSessionError(
                    "the landing profile must be prepared before the break "
                    f"(trainer phase is {mission.phase})"
                )
            runway = mission.runway()
            if runway is None:
                raise FlightSessionError(
                    "the trainer has not selected a runway; enter its initial corridor first"
                )
            if "F-16" not in (telemetry.aircraft or "").upper():
                raise FlightSessionError("the 93rd landing profile supports only the F-16")
            self._landing_profile = LandingProfileExecutor(
                runway,
                traffic_side=traffic_side,
            )
            self._profile_guidance = self._landing_profile.guidance(telemetry, mission)
            self._previous_model_time = telemetry.model_time
            self._last_command = AxisCommand()
            return self._status_locked(now)

    def cancel_landing_profile(
        self,
        reason: str = "Codex cancelled the landing profile",
    ) -> dict[str, Any]:
        with self._lock:
            self._latch_disarm_locked(reason[:240] or "Codex cancelled the landing profile")
            if self._latest is not None:
                self._send_locked(AxisCommand(), self._latest, armed=False)
            self._landing_profile = None
            self._profile_guidance = None
            self.controller.reset()
            self._publish_overlay_locked(time.monotonic())
            return self._status_locked(time.monotonic())

    def arm(self, confirmation: str) -> dict[str, Any]:
        if confirmation != ARM_CONFIRMATION:
            raise FlightSessionError(
                f"arming requires the exact confirmation phrase: {ARM_CONFIRMATION}"
            )
        with self._lock:
            now = time.monotonic()
            telemetry = self._require_fresh_telemetry_locked(now)
            failure = self._arming_failure_locked(telemetry)
            if failure is not None:
                raise FlightSessionError(f"control cannot be armed: {failure}")
            # Shadow mode computes prospective commands while disarmed. Never
            # apply that accumulated state as a step input when arming live.
            self._active_controller_locked().reset()
            self._previous_model_time = telemetry.model_time
            self._last_command = AxisCommand()
            self._armed = True
            self._armed_aircraft = telemetry.aircraft
            self._last_disarm_reason = ""
            self._publish_overlay_locked(now)
            return self._status_locked(now)

    def disarm(self, reason: str = "Codex requested disarm") -> dict[str, Any]:
        with self._lock:
            self._latch_disarm_locked(reason[:240] or "Codex requested disarm")
            if self._latest is not None:
                self._send_locked(AxisCommand(), self._latest, armed=False)
                self._publish_overlay_locked(time.monotonic())
            return self._status_locked(time.monotonic())

    def status(self) -> dict[str, Any]:
        with self._lock:
            return self._status_locked(time.monotonic())

    def wait_for_fresh_telemetry(self, timeout_s: float) -> bool:
        """Wait briefly for the receiver thread to ingest a fresh DCS packet."""

        if timeout_s < 0.0:
            raise ValueError("timeout_s must be non-negative")
        deadline = time.monotonic() + timeout_s
        while True:
            with self._lock:
                if self._telemetry_fresh_locked(time.monotonic()):
                    return True
                self._telemetry_event.clear()
            remaining = deadline - time.monotonic()
            if remaining <= 0.0 or not self._telemetry_event.wait(remaining):
                return False

    def _run(self) -> None:
        assert self._receiver is not None
        while not self._stop_event.is_set():
            candidate: Telemetry | None = None
            mission_candidate: MissionState | None = None
            try:
                datagram, _address = self._receiver.recvfrom(65_535)
            except TimeoutError:
                pass
            except OSError as exc:
                if not self._stop_event.is_set():
                    with self._lock:
                        self._last_error = f"telemetry socket failed: {exc}"
                        self._latch_disarm_locked("telemetry socket failed")
                break
            else:
                if datagram.startswith(b"F16LTM1|"):
                    with suppress(MissionPacketError):
                        mission_candidate = parse_mission_state(datagram)
                else:
                    with suppress(PacketError):
                        candidate = parse_telemetry(datagram)

            now = time.monotonic()
            with self._lock:
                if candidate is not None:
                    self._accept_telemetry_locked(candidate, now)
                if mission_candidate is not None:
                    self._accept_mission_locked(mission_candidate, now)

                fresh = self._telemetry_fresh_locked(now)
                if self._armed and not fresh:
                    self._latch_disarm_locked("telemetry became stale; re-arm is required")
                if self._armed and self._landing_profile is not None:
                    if not self._mission_fresh_locked(now):
                        self._latch_disarm_locked(
                            "trainer mission state became stale; re-arm is required"
                        )
                    elif self._latest_mission is not None and not self._latest_mission.active:
                        self._latch_disarm_locked(
                            "trainer mission state became inactive; re-arm is required"
                        )
                if self._armed and self._latest is not None and not self._latest.controllable:
                    self._latch_disarm_locked("occupied-aircraft telemetry was lost")

                telemetry = self._latest
                if telemetry is None:
                    continue
                if not fresh or not telemetry.controllable:
                    self._send_locked(AxisCommand(), telemetry, armed=False)
                    self._publish_overlay_locked(now)
                    continue
                if self._landing_profile is not None and (
                    not self._mission_fresh_locked(now)
                    or self._latest_mission is None
                    or not self._latest_mission.active
                ):
                    self._last_command = AxisCommand()
                    self._send_locked(AxisCommand(), telemetry, armed=False)
                    self._publish_overlay_locked(now)
                    continue
                if self._armed:
                    envelope_failure = self._envelope_failure_locked(telemetry, now)
                    if envelope_failure is not None:
                        self._latch_disarm_locked(f"flight envelope exceeded: {envelope_failure}")
                        self._last_command = AxisCommand()
                        self._send_locked(AxisCommand(), telemetry, armed=False)
                        self._publish_overlay_locked(now)
                        continue

                dt = 0.05
                if self._previous_model_time is not None:
                    dt = telemetry.model_time - self._previous_model_time
                if dt <= 0.0:
                    continue
                self._previous_model_time = telemetry.model_time
                try:
                    if self._landing_profile is None:
                        command = self.controller.update(telemetry, self.directive, dt=dt)
                    else:
                        mission = self._require_fresh_mission_locked(now)
                        command = self._landing_profile.update(
                            telemetry,
                            mission,
                            dt=dt,
                        )
                        self._profile_guidance = self._landing_profile.last_guidance
                except (ValueError, ArithmeticError) as exc:
                    self._last_error = f"controller failed: {exc}"
                    self._latch_disarm_locked("controller failed")
                    self._send_locked(AxisCommand(), telemetry, armed=False)
                    self._publish_overlay_locked(now)
                    continue
                self._last_command = command
                self._send_locked(command, telemetry, armed=self._armed)
                self._publish_overlay_locked(now)

                if (
                    self._armed
                    and self._profile_guidance is not None
                    and self._profile_guidance.control_stage == "STOPPED"
                ):
                    self._latch_disarm_locked("landing profile completed and aircraft stopped")
                    self._send_locked(AxisCommand(gear_down=True), telemetry, armed=False)
                    self._publish_overlay_locked(now)

        with self._lock:
            self._running = False

    def _accept_telemetry_locked(self, candidate: Telemetry, received_at: float) -> None:
        if self._latest is not None and candidate.model_time < self._latest.model_time:
            self._last_packet_sequence = -1
            self._last_mission_sequence = -1
            self._latest_mission = None
            self._latest_mission_received_at = 0.0
            self._previous_model_time = None
            self._active_controller_locked().reset()
            self._landing_profile = None
            self._profile_guidance = None
            self._latch_disarm_locked("DCS model time reset; re-arm is required")
        if candidate.sequence <= self._last_packet_sequence:
            return
        self._latest = candidate
        self._latest_received_at = received_at
        self._last_packet_sequence = candidate.sequence
        self._telemetry_event.set()
        if self._armed and candidate.aircraft != self._armed_aircraft:
            self._latch_disarm_locked("aircraft changed; re-arm is required")

    def _accept_mission_locked(
        self,
        candidate: MissionState,
        received_at: float,
    ) -> None:
        if candidate.sequence <= self._last_mission_sequence:
            return
        self._latest_mission = candidate
        self._latest_mission_received_at = received_at
        self._last_mission_sequence = candidate.sequence

    def _send_locked(
        self,
        command: AxisCommand,
        telemetry: Telemetry,
        *,
        armed: bool,
    ) -> None:
        if self._sender is None:
            return
        try:
            packet = encode_command(
                command,
                session_id=self._session_id,
                sequence=self._command_sequence,
                expires_model_time=telemetry.model_time + self.config.command_ttl_s,
                armed=armed,
            )
            self._command_sequence += 1
            self._sender.sendto(packet, (self.config.host, self.config.command_port))
        except OSError as exc:
            self._last_error = f"command socket failed: {exc}"
            self._latch_disarm_locked("command socket failed")

    def _publish_overlay_locked(self, now: float) -> None:
        if self._sender is None:
            return
        mission_summary = (
            self._latest_mission.summary()
            if self._latest_mission is not None and self._mission_fresh_locked(now)
            else None
        )
        profile_summary = (
            None if self._profile_guidance is None else self._profile_guidance.as_dict()
        )
        try:
            packet = encode_authority_packet(
                armed=self._armed,
                fresh=self._telemetry_fresh_locked(now),
                telemetry=self._latest,
                directive=self._effective_directive_locked(),
                command=self._last_command,
                session_id=self._session_id,
                mission=mission_summary,
                profile=profile_summary,
                disarm_reason=self._last_disarm_reason or None,
                error=self._last_error,
            )
            self._sender.sendto(packet, (self.config.host, self.config.overlay_port))
        except (OSError, TypeError, ValueError) as exc:
            self._last_error = f"overlay publish failed: {exc}"

    def _telemetry_fresh_locked(self, now: float) -> bool:
        return (
            self._latest is not None
            and now - self._latest_received_at <= self.config.telemetry_timeout_s
        )

    def _mission_fresh_locked(self, now: float) -> bool:
        return (
            self._latest_mission is not None
            and now - self._latest_mission_received_at <= self.config.mission_timeout_s
        )

    def _require_fresh_telemetry_locked(self, now: float) -> Telemetry:
        if not self._running:
            raise FlightSessionError("flight session is not running")
        if not self._telemetry_fresh_locked(now) or self._latest is None:
            raise FlightSessionError("fresh DCS telemetry is required")
        if not self._latest.controllable:
            raise FlightSessionError("an occupied aircraft with complete telemetry is required")
        return self._latest

    def _require_fresh_mission_locked(self, now: float) -> MissionState:
        if not self._mission_fresh_locked(now) or self._latest_mission is None:
            raise FlightSessionError("fresh F16LT trainer state is required")
        return self._latest_mission

    def _active_controller_locked(self) -> FlightController:
        if self._landing_profile is not None:
            return self._landing_profile.controller
        return self.controller

    def _effective_directive_locked(self) -> FlightDirective:
        if self._profile_guidance is not None:
            return self._profile_guidance.directive
        return self.directive

    def _arming_failure_locked(self, telemetry: Telemetry) -> str | None:
        aircraft = telemetry.aircraft or ""
        if "F-16" not in aircraft.upper():
            return f"unsupported aircraft {aircraft!r}; only the F-16 profile is calibrated"
        if self._landing_profile is not None:
            mission = self._latest_mission
            if mission is None or not mission.active:
                return "the F16LT trainer must be active"
            if mission.phase not in {"SEARCH", "ARMING", "INITIAL"}:
                return f"landing control must arm before the break, not in {mission.phase}"
            agl_ft = None if telemetry.agl_m is None else telemetry.agl_m * 3.2808398950131
            if agl_ft is None or not 1_000.0 <= agl_ft <= 2_500.0:
                return "landing-profile arming requires 1,000-2,500 ft AGL"
            if telemetry.ias_kts is None or telemetry.ias_kts < 300.0:
                return "landing-profile arming requires at least 300 kt indicated"
            if telemetry.bank_rad is None or abs(math.degrees(telemetry.bank_rad)) > 15.0:
                return "landing-profile arming requires bank within 15 degrees"
            if telemetry.pitch_rad is None or abs(math.degrees(telemetry.pitch_rad)) > 10.0:
                return "landing-profile arming requires pitch within 10 degrees"
            return None
        if telemetry.agl_m is None or telemetry.agl_m < 1_000.0:
            return "aircraft must be at least 1,000 m AGL"
        if telemetry.ias_mps is None or telemetry.ias_mps * MPS_TO_KNOTS < 160.0:
            return "indicated airspeed must be at least 160 kt"
        if telemetry.bank_rad is None or abs(math.degrees(telemetry.bank_rad)) > 35.0:
            return "bank angle must be within 35 degrees"
        if telemetry.pitch_rad is None or not -15.0 <= math.degrees(telemetry.pitch_rad) <= 20.0:
            return "pitch angle must be between -15 and 20 degrees"
        return None

    def _envelope_failure_locked(self, telemetry: Telemetry, now: float) -> str | None:
        if self._landing_profile is None:
            return self._arming_failure_locked(telemetry)
        if not self._mission_fresh_locked(now) or self._latest_mission is None:
            return "trainer mission state is stale"
        phase = self._latest_mission.phase
        if phase == "DEBRIEF":
            return None
        if telemetry.pitch_rad is None or not -20.0 <= math.degrees(telemetry.pitch_rad) <= 25.0:
            return "pitch angle left the landing envelope (-20 to 25 degrees)"
        bank_limit = {
            "SEARCH": 35.0,
            "ARMING": 35.0,
            "INITIAL": 75.0,
            "BREAK": 75.0,
            "DOWNWIND": 45.0,
            "PERCH": 65.0,
            "FINAL_TURN": 65.0,
            "FINAL": 35.0,
            "SHORT_FINAL": 25.0,
            "TOUCHDOWN": 15.0,
            "ROLLOUT": 15.0,
        }.get(phase, 75.0)
        if telemetry.bank_rad is None or abs(math.degrees(telemetry.bank_rad)) > bank_limit:
            return f"bank angle exceeded the {bank_limit:.0f}-degree {phase} limit"
        minimum_ias = {
            "SEARCH": 250.0,
            "ARMING": 250.0,
            "INITIAL": 250.0,
            "BREAK": 150.0,
            "DOWNWIND": 150.0,
            "PERCH": 130.0,
            "FINAL_TURN": 120.0,
            "FINAL": 115.0,
            "SHORT_FINAL": 105.0,
            "TOUCHDOWN": 0.0,
            "ROLLOUT": 0.0,
        }.get(phase, 0.0)
        if telemetry.ias_kts is None or telemetry.ias_kts < minimum_ias:
            return f"indicated airspeed fell below the {minimum_ias:.0f}-kt {phase} limit"
        airborne_phase = phase not in {"TOUCHDOWN", "ROLLOUT"}
        if (
            airborne_phase
            and telemetry.vertical_speed_mps is not None
            and telemetry.vertical_speed_mps < -12.0
        ):
            return "descent rate exceeded 2,360 fpm"
        if (
            phase in {"SEARCH", "ARMING", "INITIAL", "BREAK", "DOWNWIND"}
            and telemetry.agl_m is not None
            and telemetry.agl_m < 250.0
        ):
            return f"altitude fell below 820 ft AGL during {phase}"
        return None

    def _latch_disarm_locked(self, reason: str) -> None:
        self._armed = False
        self._armed_aircraft = None
        self._last_disarm_reason = reason[:240]

    def _status_locked(self, now: float) -> dict[str, Any]:
        telemetry = self._latest
        fresh = self._telemetry_fresh_locked(now)
        mission_fresh = self._mission_fresh_locked(now)
        age = None if telemetry is None else max(0.0, now - self._latest_received_at)
        mission_age = (
            None
            if self._latest_mission is None
            else max(0.0, now - self._latest_mission_received_at)
        )
        ack_active = bool(self._armed and fresh and dcs_ack_matches(telemetry, self._session_id))
        effective_directive = self._effective_directive_locked()
        return {
            "running": self._running,
            "connected": telemetry is not None,
            "telemetry_fresh": fresh,
            "telemetry_age_s": None if age is None else round(age, 3),
            "armed": self._armed,
            "control_requested": bool(
                self._armed and fresh and telemetry is not None and telemetry.controllable
            ),
            "control_active": ack_active,
            "dcs_control_acknowledged": ack_active,
            "aircraft": None if telemetry is None else telemetry.aircraft,
            "telemetry": None if telemetry is None else telemetry.planner_payload(),
            "directive": effective_directive.as_dict(),
            "last_axes": {
                "pitch": round(self._last_command.pitch, 3),
                "roll": round(self._last_command.roll, 3),
                "rudder": round(self._last_command.rudder, 3),
                "throttle": round(self._last_command.throttle, 3),
                "gear_down": self._last_command.gear_down,
                "wheel_brake": self._last_command.wheel_brake,
            },
            "control_proof": {
                "source": "DCS Lua bridge acknowledgement",
                "session_suffix": self._session_id[-6:],
                "acknowledged": ack_active,
                "sequence": None
                if telemetry is None or telemetry.control_ack is None
                else telemetry.control_ack.sequence,
                "session_matches": bool(
                    telemetry is not None
                    and telemetry.control_ack is not None
                    and telemetry.control_ack.session == self._session_id
                ),
            },
            "mission_state_fresh": mission_fresh,
            "mission_state_age_s": None if mission_age is None else round(mission_age, 3),
            "mission": None if self._latest_mission is None else self._latest_mission.summary(),
            "landing_profile": None
            if self._landing_profile is None
            else {
                "prepared": True,
                "traffic_side": self._landing_profile.traffic_side,
                "guidance": None
                if self._profile_guidance is None
                else self._profile_guidance.as_dict(),
            },
            "last_disarm_reason": self._last_disarm_reason or None,
            "last_error": self._last_error,
            "arm_confirmation_phrase": ARM_CONFIRMATION,
            "arm_requirements": (
                {
                    "aircraft": "F-16 in F16LT v0.3.0",
                    "phase": "SEARCH, ARMING, or INITIAL",
                    "agl_ft": [1_000, 2_500],
                    "minimum_ias_kts": 300,
                    "maximum_abs_bank_deg": 15,
                    "maximum_abs_pitch_deg": 10,
                }
                if self._landing_profile is not None
                else {
                    "aircraft": "F-16 profile",
                    "minimum_agl_m": 1_000,
                    "minimum_ias_kts": 160,
                    "maximum_abs_bank_deg": 35,
                    "pitch_range_deg": [-15, 20],
                }
            ),
        }
