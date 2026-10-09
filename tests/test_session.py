from __future__ import annotations

import json
import math
import socket
import tempfile
import time
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

from dcs_ai_pilot.landing import LandingProfileExecutor
from dcs_ai_pilot.mission import MissionState, Runway, parse_mission_state
from dcs_ai_pilot.mission_log import MissionLogSource
from dcs_ai_pilot.models import MPS_TO_KNOTS, FlightDirective, Telemetry, Vec3
from dcs_ai_pilot.protocol import parse_telemetry
from dcs_ai_pilot.runtime import RuntimeConfig
from dcs_ai_pilot.session import ARM_CONFIRMATION, FlightSession, FlightSessionError
from dcs_ai_pilot.simulator import SimState


def free_udp_port() -> int:
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    probe.bind(("127.0.0.1", 0))
    port = probe.getsockname()[1]
    probe.close()
    return port


def telemetry_packet(
    sequence: int,
    model_time: float,
    *,
    aircraft: str = "F-16C_50",
    bank_rad: float = 0.01,
    agl_m: float = 4000.0,
    ias_mps: float = 154.0,
    position: tuple[float, float, float] = (1.0, 4572.0, 2.0),
    heading_rad: float = 1.0,
    track_rad: float = 0.0,
    control_ack: dict | None = None,
) -> bytes:
    return json.dumps(
        {
            "source": "DCSAIPilot",
            "kind": "telemetry",
            "version": 1,
            "sequence": sequence,
            "model_time": model_time,
            "aircraft": aircraft,
            "position_m": {"x": position[0], "y": position[1], "z": position[2]},
            "velocity_mps": {
                "x": ias_mps * math.cos(track_rad),
                "y": 0,
                "z": ias_mps * math.sin(track_rad),
            },
            "angular_velocity_rps": {"x": 0, "y": 0, "z": 0},
            "attitude_rad": {"heading": heading_rad, "pitch": 0.02, "bank": bank_rad},
            "ias_mps": ias_mps,
            "tas_mps": ias_mps,
            "vertical_speed_mps": 0,
            "aoa_rad": 0.05,
            "mach": 0.47,
            "agl_m": agl_m,
            "control_ack": control_ack,
        },
        separators=(",", ":"),
    ).encode()


def wait_until(predicate, timeout: float = 1.0) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.01)
    raise AssertionError("condition did not become true before timeout")


class FlightSessionTests(unittest.TestCase):
    def test_delayed_arm_rechecks_simulated_startup_descent_before_authority(self) -> None:
        mission = parse_mission_state(
            b"F16LTM1|active=0|reason=F16LT not loaded|theatre=PersianGulf|"
            b"nearby_runway_count=1|nearby_runway_source=DCS_API|"
            b"nearby_runway_generated_t=4|nearby_runway_1="
            b"Test Airport,13,0,60,3475,3475,0,0,0,0,0,DCS_API|sequence=1"
        )
        for sink_fpm, expected_armed in ((-2744.1, False), (-1843.1, True)):
            state = SimState(
                time_s=4.0, altitude_m=1741.0 * 0.3048,
                speed_mps=425.0 / MPS_TO_KNOTS,
                pitch_rad=math.radians(-1.3), north_m=-5.0 * 1852.0,
                vertical_speed_mps=sink_fpm * 0.3048 / 60,
            )
            with self.subTest(sink_fpm=sink_fpm), self.session._lock:
                self.session._latest = state.telemetry(1)
                self.session._latest_received_at = time.monotonic()
                self.session._latest_mission = mission
                self.session._latest_mission_received_at = time.monotonic()
                previous_token = self.session._session_id
                if expected_armed:
                    self.assertTrue(self.session.land_at_airport(
                        ARM_CONFIRMATION, "Test Airport", "13", "left"
                    )["armed"])
                else:
                    with self.assertRaisesRegex(FlightSessionError, "descent rate exceeded"):
                        self.session.land_at_airport(
                            ARM_CONFIRMATION, "Test Airport", "13", "left"
                        )
                    self.assertEqual(self.session._session_id, previous_token)
                    self.assertFalse(self.session.status()["armed"])
                    self.assertFalse(self.session.status()["control_active"])
                self.session.disarm("offline startup-envelope assertion complete")

    def setUp(self) -> None:
        self.telemetry_port = free_udp_port()
        self.command_listener = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.command_listener.bind(("127.0.0.1", 0))
        self.command_listener.settimeout(0.5)
        command_port = self.command_listener.getsockname()[1]
        self.telemetry_sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.session = FlightSession(
            config=RuntimeConfig(
                telemetry_port=self.telemetry_port,
                command_port=command_port,
                telemetry_timeout_s=0.15,
                command_ttl_s=0.1,
                simulation_rate_guard=False,
            )
        )
        self.session.start()

    def tearDown(self) -> None:
        self.session.stop()
        self.telemetry_sender.close()
        self.command_listener.close()

    def send(
        self,
        sequence: int,
        model_time: float,
        *,
        aircraft: str = "F-16C_50",
        bank_rad: float = 0.01,
    ) -> None:
        self.telemetry_sender.sendto(
            telemetry_packet(
                sequence,
                model_time,
                aircraft=aircraft,
                bank_rad=bank_rad,
            ),
            ("127.0.0.1", self.telemetry_port),
        )

    def receive_armed_packet(self) -> str:
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            packet, _address = self.command_listener.recvfrom(4096)
            text = packet.decode()
            if text.split("|")[4] == "1":
                return text
        raise AssertionError("did not receive an armed command")

    def test_malformed_packet_does_not_kill_receiver(self) -> None:
        self.send(1, 1.0)
        wait_until(lambda: self.session.status()["telemetry_fresh"])
        malformed = json.loads(telemetry_packet(2, 1.05))
        malformed["control_ack"] = {"active": True, "pitch": None}
        self.telemetry_sender.sendto(
            json.dumps(malformed).encode(), ("127.0.0.1", self.telemetry_port)
        )
        self.send(3, 1.1)
        wait_until(lambda: self.session.status()["telemetry"]["model_time_s"] == 1.1)
        self.assertTrue(self.session.status()["running"])
        self.assertTrue(self.session._thread.is_alive())

    def test_reconnect_requires_new_runway_data_and_accepts_restarted_sequence(self) -> None:
        with self.session._lock:
            self.session._accept_mission_locked(parse_mission_state(
                "F16LTM1|active=0|theatre=OldTerrain|sequence=100"
            ), time.monotonic())
        self.assertTrue(self.session.status()["mission_state_fresh"])
        self.session.stop()
        self.session.start()
        self.assertFalse(self.session.status()["mission_state_fresh"])
        self.assertFalse(self.session.status()["armed"])
        self.telemetry_sender.sendto(
            b"F16LTM1|active=0|theatre=NewTerrain|sequence=1",
            ("127.0.0.1", self.telemetry_port),
        )
        wait_until(lambda: self.session.status()["mission_state_fresh"])
        self.assertEqual(self.session._latest_mission.text("theatre"), "NewTerrain")

    def test_unexpected_controller_failure_disarms_and_finishes_thread(self) -> None:
        self.send(1, 1.0)
        wait_until(lambda: self.session.status()["telemetry_fresh"])
        self.session.arm(ARM_CONFIRMATION)
        with patch.object(self.session.controller, "update", side_effect=RuntimeError("boom")):
            self.send(2, 1.05)
            wait_until(lambda: not self.session.status()["running"])
        status = self.session.status()
        self.assertFalse(status["armed"])
        self.assertIn("RuntimeError: boom", status["last_error"])
        self.assertIn("control loop failed", status["last_disarm_reason"])

    def test_bridge_fault_latches_disarmed_and_rearm_uses_new_session(self) -> None:
        self.send(1, 1.0)
        wait_until(lambda: self.session.status()["telemetry_fresh"])
        self.session.arm(ARM_CONFIRMATION)
        original_session = self.session._session_id
        self.session.arm(ARM_CONFIRMATION)
        self.assertEqual(self.session._session_id, original_session)
        self.telemetry_sender.sendto(telemetry_packet(
            2, 1.05, control_ack={
                "active": False, "session": original_session, "sequence": 0,
                "fault": "DCS actuator command failed",
            },
        ), ("127.0.0.1", self.telemetry_port))
        wait_until(lambda: not self.session.status()["armed"])
        self.assertIn("DCS bridge fault", self.session.status()["last_error"])
        self.send(3, 1.10)
        wait_until(lambda: self.session.status()["telemetry"]["model_time_s"] == 1.1)
        self.assertFalse(self.session.status()["armed"])
        self.session.arm(ARM_CONFIRMATION)
        self.assertNotEqual(self.session._session_id, original_session)
        self.assertFalse(self.session.status()["dcs_control_acknowledged"])

    def test_trainer_runway_change_blocks_arm_and_disarms_active_profile(self) -> None:
        initial_mission = parse_mission_state(
            "F16LTM1|active=1|version=0.3.0|phase=ARMING|runway_airbase=Test|"
            "runway_name=01|runway_heading=0|runway_width=45|runway_length=3200|"
            "runway_threshold_x=0|runway_threshold_z=0|runway_threshold_elevation=10|sequence=1"
        )
        sample = parse_telemetry(telemetry_packet(
            1, 1.0, agl_m=457.2, ias_mps=170.0, position=(-1000.0, 467.2, 0.0)
        ))
        changed = replace(initial_mission, sequence=2, fields={
            **initial_mission.fields, "runway_name": "19", "runway_heading": "180",
            "runway_threshold_x": "3200",
        })
        with self.session._lock:
            now = time.monotonic()
            self.session._accept_telemetry_locked(sample, now)
            self.session._accept_mission_locked(initial_mission, now)
            self.session.prepare_landing_profile()
            self.session._accept_mission_locked(changed, now)
            with self.assertRaisesRegex(FlightSessionError, "runway changed"):
                self.session.arm(ARM_CONFIRMATION)
            self.assertFalse(self.session.status()["armed"])
            self.session.prepare_landing_profile()
            self.session.arm(ARM_CONFIRMATION)
            self.session._accept_mission_locked(replace(initial_mission, sequence=3), now)
        wait_until(lambda: not self.session.status()["armed"])
        self.assertIn("runway changed", self.session.status()["last_disarm_reason"])

    def test_one_action_landing_uses_live_geometry_without_a_bundled_map(self) -> None:
        with self.assertRaises(FlightSessionError):
            self.session.land_at_airport("yes")
        self.assertIsNone(self.session._recovery_profile)
        with self.session._lock:
            now = time.monotonic()
            self.session._accept_telemetry_locked(parse_telemetry(telemetry_packet(
                1, 1.0, agl_m=457.2, ias_mps=170.0,
                position=(1500000.0, 2457.2, -2481480.0),
                heading_rad=math.radians(270), track_rad=math.radians(270),
            )), now)
            self.session._accept_mission_locked(parse_mission_state(
                "F16LTM1|active=0|theatre=UnbundledTerrain|nearby_runway_count=1|"
                "nearby_runway_source=DCS_API|nearby_runway_1="
                "Mountain Airport,27,270,45,3200,3200,0,1500000,2000,-2500000,2000,DCS_API|"
                "sequence=1"
            ), now)
            status = self.session.land_at_airport(ARM_CONFIRMATION)
        self.assertTrue(status["armed"])
        self.assertEqual(status["navigation"]["theatre"], "UnbundledTerrain")
        selected = status["overhead_recovery"]["reference"]["runway_selection"]["runway"]
        self.assertEqual(selected["airbase"], "Mountain Airport")
        self.assertEqual(selected["heading_true_deg"], 270)
        self.assertEqual(selected["threshold_world_m"]["y_elevation"], 2000)

    def test_one_action_landing_failure_preserves_disarmed_state(self) -> None:
        with self.session._lock:
            now = time.monotonic()
            self.session._accept_telemetry_locked(parse_telemetry(telemetry_packet(1, 1)), now)
            self.session._accept_mission_locked(parse_mission_state(
                "F16LTM1|active=0|nearby_runway_count=0|sequence=1"
            ), now)
            with self.assertRaisesRegex(FlightSessionError, "catalogue is empty"):
                self.session.land_at_airport(ARM_CONFIRMATION)
            self.assertFalse(self.session.status()["armed"])
            self.assertIsNone(self.session._recovery_profile)

    def test_codex_can_set_directive_arm_and_auto_disarm(self) -> None:
        self.send(1, 1.0)
        wait_until(lambda: self.session.status()["telemetry_fresh"])

        updated = self.session.set_directive(FlightDirective(120, 16000, 320))
        self.assertEqual(updated["directive"]["heading_deg"], 120)
        with self.assertRaises(FlightSessionError):
            self.session.arm("yes")

        # Let shadow mode accumulate a turn command before arming. Arming must
        # reset it so the first live packet is slew-limited from neutral.
        for sequence in range(2, 7):
            self.send(sequence, 1.0 + (sequence - 1) * 0.05)
            wait_until(
                lambda sequence=sequence: (
                    self.session.status()["telemetry"]["model_time_s"]
                    >= 1.0 + (sequence - 1) * 0.05
                )
            )

        armed = self.session.arm(ARM_CONFIRMATION)
        self.assertTrue(armed["armed"])
        self.send(7, 1.3)
        packet = self.receive_armed_packet()
        self.assertEqual(packet.split("|")[4], "1")
        self.assertLessEqual(abs(float(packet.split("|")[6])), 0.023)

        wait_until(lambda: not self.session.status()["armed"], timeout=1.0)
        status = self.session.status()
        self.assertIn("stale", status["last_disarm_reason"])
        self.assertFalse(status["control_active"])

    def test_hold_captures_current_state(self) -> None:
        self.send(1, 1.0)
        wait_until(lambda: self.session.status()["telemetry_fresh"])
        status = self.session.hold_current_flight()
        self.assertAlmostEqual(status["directive"]["heading_deg"], 57.3, places=1)
        self.assertAlmostEqual(status["directive"]["altitude_ft"], 15000, delta=1)

    def test_wait_for_fresh_telemetry_covers_receiver_startup(self) -> None:
        self.assertFalse(self.session.wait_for_fresh_telemetry(0.01))
        self.send(1, 1.0)
        self.assertTrue(self.session.wait_for_fresh_telemetry(0.5))
        self.assertTrue(self.session.status()["telemetry_fresh"])

        with self.assertRaisesRegex(ValueError, "non-negative"):
            self.session.wait_for_fresh_telemetry(-1.0)

    def test_simulation_rate_guard_distinguishes_one_x_from_acceleration(self) -> None:
        guarded = FlightSession(
            config=RuntimeConfig(
                telemetry_timeout_s=2.0,
                simulation_rate_guard=True,
            )
        )
        start = time.monotonic()
        one = parse_telemetry(telemetry_packet(1, 10.0))
        two = parse_telemetry(telemetry_packet(2, 10.8))
        accelerated = parse_telemetry(telemetry_packet(3, 12.4))

        with guarded._lock:
            guarded._accept_telemetry_locked(one, start)
            guarded._accept_telemetry_locked(two, start + 0.8)
            one_x = guarded._status_locked(start + 0.8)["simulation_timing"]
            self.assertAlmostEqual(one_x["estimated_rate_x"], 1.0, places=2)
            self.assertTrue(one_x["compatible_with_control"])
            self.assertIsNone(guarded._arming_failure_locked(two))

            guarded._accept_telemetry_locked(accelerated, start + 1.6)
            two_x = guarded._status_locked(start + 1.6)["simulation_timing"]
            self.assertAlmostEqual(two_x["estimated_rate_x"], 2.0, places=2)
            self.assertFalse(two_x["compatible_with_control"])
            self.assertIn(
                "2.00x measured",
                guarded._simulation_rate_failure_locked(start + 1.6) or "",
            )
            self.assertIn(
                "simulation rate left",
                guarded._arming_failure_locked(accelerated) or "",
            )

    def test_control_thread_answers_the_newest_packet_after_a_stall(self) -> None:
        """A command for a queued packet would expire in DCS's past (live 2026-10-06 run 7)."""
        session = FlightSession(config=RuntimeConfig(telemetry_timeout_s=2.0))
        receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        receiver.bind(("127.0.0.1", 0))
        receiver.settimeout(0.05)
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            session._receiver = receiver
            for sequence in range(1, 6):
                sender.sendto(telemetry_packet(sequence, 10.0 + sequence * 0.01),
                              receiver.getsockname())
            time.sleep(0.05)
            first, _address = receiver.recvfrom(65_535)
            telemetry, mission = session._parse_datagram(first, None, None)
            telemetry, mission, drained = session._drain_receiver(telemetry, mission)
            self.assertEqual(drained, 4)
            self.assertEqual(telemetry.sequence, 5)
            self.assertIsNone(mission)
            # The socket is blocking with its timeout again afterwards.
            self.assertEqual(receiver.gettimeout(), 0.05)
            timing = session.status()["control_timing"]
            self.assertIn("max_send_gap_ms", timing)
            self.assertIn("max_gc_pause_ms", timing)
        finally:
            receiver.close()
            sender.close()

    def test_rate_guard_rides_a_receiver_stall_but_not_sustained_acceleration(self) -> None:
        """Live 2026-10-06: DCS ran at exactly 1x while a 0.3 s receiver stall read 0.63x."""
        guarded = FlightSession(
            config=RuntimeConfig(telemetry_timeout_s=2.0, simulation_rate_guard=True),
        )
        start = time.monotonic()
        with guarded._lock:
            sequence, wall = 1, start
            # Four seconds at 1x, packets every 0.1 s.
            for step in range(41):
                wall = start + step * 0.1
                guarded._accept_telemetry_locked(
                    parse_telemetry(telemetry_packet(sequence, 10.0 + step * 0.1)), wall,
                )
                sequence += 1
            # The receiver stalls 0.35 s, then catches up on the model clock.
            model = 14.0
            for step in range(1, 10):
                wall += 0.35 if step == 1 else 0.1
                model += 0.1
                guarded._accept_telemetry_locked(
                    parse_telemetry(telemetry_packet(sequence, model)), wall,
                )
                sequence += 1
                self.assertIsNone(guarded._simulation_rate_failure_locked(wall))
            # Two seconds of 2x still fail.
            for _ in range(20):
                wall += 0.1
                model += 0.2
                guarded._accept_telemetry_locked(
                    parse_telemetry(telemetry_packet(sequence, model)), wall,
                )
                sequence += 1
            failure = guarded._simulation_rate_failure_locked(wall)
            self.assertIn("simulation rate left", failure or "")

    def test_structured_external_hook_log_relay_is_accepted(self) -> None:
        with tempfile.TemporaryDirectory() as temporary_name:
            log_path = Path(temporary_name) / "dcs.log"
            log_path.write_text(
                "INFO SCRIPTING: DCS_AI_PILOT_STATE|active=1|version=0.3.0|"
                "state_source=F16LT%20external%20runtime%20hook%20dcs.log%20relay|"
                "player=Test|unit_type=F-16C_50|phase=INITIAL|"
                "runway_airbase=Test|runway_name=01|runway_heading=0|"
                "runway_width=45|runway_length=3200|runway_threshold_x=0|"
                "runway_threshold_z=0|runway_threshold_elevation=10\n",
                encoding="utf-8",
            )
            self.session._mission_log_source = MissionLogSource([log_path])
            wait_until(lambda: self.session.status()["mission_state_fresh"])
            status = self.session.status()
            self.assertTrue(status["mission"]["active"])
            self.assertEqual(
                status["mission"]["state_source"],
                "F16LT external runtime hook dcs.log relay",
            )
            self.assertEqual(status["mission"]["runway"]["usable_length_m"], 3200.0)

    def test_unvalidated_aircraft_cannot_be_armed(self) -> None:
        self.send(1, 1.0, aircraft="A-10C_2")
        wait_until(lambda: self.session.status()["telemetry_fresh"])
        with self.assertRaisesRegex(FlightSessionError, "only the F-16"):
            self.session.arm(ARM_CONFIRMATION)

    def test_live_envelope_breach_latches_disarmed(self) -> None:
        self.send(1, 1.0)
        self.assertTrue(self.session.wait_for_fresh_telemetry(0.5))
        self.session.arm(ARM_CONFIRMATION)

        self.send(2, 1.05, bank_rad=math.radians(36))
        wait_until(lambda: not self.session.status()["armed"])
        status = self.session.status()
        self.assertIn("flight envelope exceeded", status["last_disarm_reason"])
        self.assertIn("bank angle", status["last_disarm_reason"])

    def test_banked_final_handoff_can_roll_out_or_go_around(self) -> None:
        """Regression for the 2026-08-08 FINAL-transition safety disarm."""

        runway = Runway(
            airbase="Al Dhafra AFB",
            designator="13",
            heading_deg=0.0,
            width_m=60.0,
            length_m=3_475.8,
            threshold_x_m=0.0,
            threshold_y_m=10.0,
            threshold_z_m=0.0,
        )
        mission = MissionState(
            sequence=2,
            received_at=10.0,
            active=True,
            fields={"phase": "FINAL", "version": "0.3.0"},
        )
        profile = LandingProfileExecutor(runway, traffic_side="left")
        session = FlightSession()
        session._landing_profile = profile
        session._latest_mission = mission
        session._latest_mission_received_at = 10.0

        def sample(
            *,
            agl_ft: float,
            bank_deg: float,
            lateral_m: float,
            vertical_speed_mps: float,
        ) -> Telemetry:
            speed_mps = 236.0 / MPS_TO_KNOTS
            return Telemetry(
                sequence=1,
                model_time=166.9,
                aircraft="F-16C_50",
                position_m=Vec3(-4_051.0, 10.0 + agl_ft * 0.3048, lateral_m),
                velocity_mps=Vec3(speed_mps, vertical_speed_mps, 0.0),
                angular_velocity_rps=Vec3(0.0, 0.0, 0.0),
                heading_rad=math.radians(46.0),
                pitch_rad=math.radians(2.6),
                bank_rad=math.radians(bank_deg),
                ias_mps=speed_mps,
                tas_mps=speed_mps,
                vertical_speed_mps=vertical_speed_mps,
                aoa_rad=math.radians(7.3),
                agl_m=agl_ft * 0.3048,
            )

        handoff = sample(
            agl_ft=759.0,
            bank_deg=42.7,
            lateral_m=-42.0,
            vertical_speed_mps=-6.0,
        )
        session._profile_guidance = profile.guidance(handoff, mission)
        self.assertEqual(session._profile_guidance.control_stage, "FINAL")
        self.assertIsNone(session._envelope_failure_locked(handoff, 10.0))

        excessive_bank = sample(
            agl_ft=759.0,
            bank_deg=56.0,
            lateral_m=-42.0,
            vertical_speed_mps=-6.0,
        )
        self.assertIn(
            "55-degree FINAL limit",
            session._envelope_failure_locked(excessive_bank, 10.0) or "",
        )

        unstable = sample(
            agl_ft=497.0,
            bank_deg=45.0,
            lateral_m=9.0 * runway.width_m,
            vertical_speed_mps=-15.0,
        )
        session._profile_guidance = profile.guidance(unstable, mission)
        self.assertEqual(session._profile_guidance.control_stage, "GO_AROUND")
        self.assertIsNone(session._envelope_failure_locked(unstable, 10.0))

    def test_break_rollout_keeps_its_bank_at_the_downwind_phase_boundary(self) -> None:
        """Live 2026-10-09 slot 1: DOWNWIND phase, BREAK_ROLLOUT stage, 45.2 degrees."""

        runway = Runway(
            airbase="Al Dhafra AFB", designator="13", heading_deg=0.0, width_m=60.0,
            length_m=3_475.8, threshold_x_m=0.0, threshold_y_m=10.0, threshold_z_m=0.0,
        )
        session = FlightSession()
        session._landing_profile = LandingProfileExecutor(runway, traffic_side="left")
        session._latest_mission = MissionState(
            sequence=2, received_at=10.0, active=True,
            fields={"phase": "DOWNWIND", "version": "0.3.0"},
        )
        session._latest_mission_received_at = 10.0

        def sample(bank_deg: float) -> Telemetry:
            speed_mps = 214.0 / MPS_TO_KNOTS
            return Telemetry(
                sequence=1, model_time=96.5, aircraft="F-16C_50",
                position_m=Vec3(1_441.0, 10.0 + 1_290.0 * 0.3048, -2_819.0),
                velocity_mps=Vec3(-speed_mps, 0.0, 0.0),
                angular_velocity_rps=Vec3(0.0, 0.0, 0.0),
                heading_rad=math.radians(186.7), pitch_rad=math.radians(3.0),
                bank_rad=math.radians(bank_deg), ias_mps=speed_mps, tas_mps=speed_mps,
                vertical_speed_mps=0.0, aoa_rad=math.radians(9.0), agl_m=1_290.0 * 0.3048,
            )

        session._profile_guidance = replace(
            session._landing_profile.guidance(sample(-45.2), session._latest_mission),
            control_stage="BREAK_ROLLOUT",
        )
        self.assertIsNone(session._envelope_failure_locked(sample(-45.2), 10.0))
        self.assertIn(
            "55-degree DOWNWIND limit",
            session._envelope_failure_locked(sample(-56.0), 10.0) or "",
        )
        # The second live disarm: the hand-over sample itself, stage DOWNWIND
        # still carrying the roll-out's 45 degrees.
        session._profile_guidance = replace(session._profile_guidance, control_stage="DOWNWIND")
        self.assertIsNone(session._envelope_failure_locked(sample(-45.0), 10.0))

    def test_final_turn_uses_human_calibrated_sink_envelope_only_in_turn(self) -> None:
        runway = Runway(
            airbase="Al Dhafra AFB",
            designator="13",
            heading_deg=0.0,
            width_m=60.0,
            length_m=3_475.8,
            threshold_x_m=0.0,
            threshold_y_m=10.0,
            threshold_z_m=0.0,
        )
        session = FlightSession()
        session._landing_profile = LandingProfileExecutor(runway, traffic_side="left")
        session._latest_mission = MissionState(
            sequence=1,
            received_at=10.0,
            active=True,
            fields={"phase": "FINAL_TURN", "version": "0.3.0"},
        )
        session._latest_mission_received_at = 10.0

        def sample(vertical_speed_mps: float) -> Telemetry:
            speed_mps = 205.0 / MPS_TO_KNOTS
            return Telemetry(
                sequence=1,
                model_time=1.0,
                aircraft="F-16C_50",
                position_m=Vec3(-2_000.0, 10.0 + 900.0 * 0.3048, -1_000.0),
                velocity_mps=Vec3(speed_mps, vertical_speed_mps, 0.0),
                angular_velocity_rps=Vec3(0.0, 0.0, 0.0),
                heading_rad=math.radians(90.0),
                pitch_rad=math.radians(2.0),
                bank_rad=math.radians(-45.0),
                ias_mps=speed_mps,
                tas_mps=speed_mps,
                vertical_speed_mps=vertical_speed_mps,
                aoa_rad=math.radians(11.0),
                agl_m=900.0 * 0.3048,
            )

        self.assertIsNone(session._envelope_failure_locked(sample(-15.0), 10.0))
        self.assertIn(
            "3,150 fpm during FINAL_TURN",
            session._envelope_failure_locked(sample(-17.0), 10.0) or "",
        )

        session._latest_mission = MissionState(
            sequence=2,
            received_at=10.0,
            active=True,
            fields={"phase": "FINAL", "version": "0.3.0"},
        )
        self.assertIn(
            "2,360 fpm",
            session._envelope_failure_locked(sample(-15.0), 10.0) or "",
        )

    def test_sink_guards_scale_with_field_density_altitude(self) -> None:
        """A normal final turn over a 3,000 m field sinks faster in true terms."""

        runway = Runway(
            airbase="High Field",
            designator="36",
            heading_deg=0.0,
            width_m=45.0,
            length_m=3_500.0,
            threshold_x_m=0.0,
            threshold_y_m=3_000.0,
            threshold_z_m=0.0,
        )
        session = FlightSession()
        session._landing_profile = LandingProfileExecutor(runway, traffic_side="left")
        session._latest_mission = MissionState(
            sequence=1,
            received_at=10.0,
            active=True,
            fields={"phase": "FINAL_TURN", "version": "0.3.0"},
        )
        session._latest_mission_received_at = 10.0

        def sample(vertical_speed_mps: float) -> Telemetry:
            speed_mps = 205.0 / MPS_TO_KNOTS
            return Telemetry(
                sequence=1,
                model_time=1.0,
                aircraft="F-16C_50",
                position_m=Vec3(-2_000.0, 3_000.0 + 900.0 * 0.3048, -1_000.0),
                velocity_mps=Vec3(speed_mps, vertical_speed_mps, 0.0),
                angular_velocity_rps=Vec3(0.0, 0.0, 0.0),
                heading_rad=math.radians(90.0),
                pitch_rad=math.radians(2.0),
                bank_rad=math.radians(-45.0),
                ias_mps=speed_mps,
                tas_mps=speed_mps * 1.16,
                vertical_speed_mps=vertical_speed_mps,
                aoa_rad=math.radians(11.0),
                agl_m=900.0 * 0.3048,
            )

        # Sea-level limit 16 m/s; at 3,000 m the ISA scale is about 1.16.
        self.assertIsNone(session._envelope_failure_locked(sample(-17.5), 10.0))
        failure = session._envelope_failure_locked(sample(-19.5), 10.0) or ""
        self.assertIn("during FINAL_TURN", failure)
        self.assertIn("3,660 fpm", failure)

    def test_go_around_upwind_may_climb_through_pattern_altitude_floor(self) -> None:
        """A safe missed approach must not disarm at 505 ft in trainer UPWIND."""

        runway = Runway(
            airbase="Al Dhafra AFB",
            designator="13",
            heading_deg=0.0,
            width_m=60.0,
            length_m=3_475.8,
            threshold_x_m=0.0,
            threshold_y_m=10.0,
            threshold_z_m=0.0,
        )
        profile = LandingProfileExecutor(runway, traffic_side="left")
        session = FlightSession()
        session._landing_profile = profile

        final = MissionState(
            sequence=2,
            received_at=10.0,
            active=True,
            fields={"phase": "FINAL", "version": "0.3.0"},
        )
        unstable = Telemetry(
            sequence=1,
            model_time=300.0,
            aircraft="F-16C_50",
            position_m=Vec3(-1.2 * 1_852.0, 10.0 + 475.0 * 0.3048, 0.3 * 1_852.0),
            velocity_mps=Vec3(220.0 / MPS_TO_KNOTS, -5.0, 0.0),
            angular_velocity_rps=Vec3(0.0, 0.0, 0.0),
            heading_rad=math.radians(30.0),
            pitch_rad=math.radians(5.0),
            bank_rad=math.radians(-20.0),
            ias_mps=220.0 / MPS_TO_KNOTS,
            tas_mps=220.0 / MPS_TO_KNOTS,
            vertical_speed_mps=-5.0,
            aoa_rad=math.radians(7.0),
            agl_m=475.0 * 0.3048,
        )
        session._latest_mission = final
        session._latest_mission_received_at = 10.0
        session._profile_guidance = profile.guidance(unstable, final)
        self.assertEqual(session._profile_guidance.control_stage, "GO_AROUND")

        upwind = MissionState(
            sequence=3,
            received_at=10.1,
            active=True,
            fields={"phase": "UPWIND", "version": "0.3.0"},
        )
        climbing = Telemetry(
            sequence=2,
            model_time=300.1,
            aircraft="F-16C_50",
            position_m=Vec3(-1.15 * 1_852.0, 10.0 + 505.0 * 0.3048, 0.22 * 1_852.0),
            velocity_mps=Vec3(246.0 / MPS_TO_KNOTS, 8.0, 0.0),
            angular_velocity_rps=Vec3(0.0, 0.0, 0.0),
            heading_rad=math.radians(8.5),
            pitch_rad=math.radians(9.0),
            bank_rad=math.radians(-10.0),
            ias_mps=246.0 / MPS_TO_KNOTS,
            tas_mps=246.0 / MPS_TO_KNOTS,
            vertical_speed_mps=8.0,
            aoa_rad=math.radians(5.0),
            agl_m=505.0 * 0.3048,
        )
        session._latest_mission = upwind
        session._latest_mission_received_at = 10.1
        session._profile_guidance = profile.guidance(climbing, upwind)
        self.assertEqual(session._profile_guidance.control_stage, "GO_AROUND")
        self.assertIsNone(session._envelope_failure_locked(climbing, 10.1))

    def test_go_around_handoff_requires_stabilized_pattern_altitude(self) -> None:
        """Crossing 800 ft in an 11,000-fpm zoom is not a safe authority handoff."""

        runway = Runway(
            airbase="Al Dhafra AFB",
            designator="13",
            heading_deg=0.0,
            width_m=60.0,
            length_m=3_475.8,
            threshold_x_m=0.0,
            threshold_y_m=10.0,
            threshold_z_m=0.0,
        )
        profile = LandingProfileExecutor(runway, traffic_side="left")
        session = FlightSession()
        session._landing_profile = profile
        final = MissionState(
            sequence=1,
            received_at=10.0,
            active=True,
            fields={"phase": "FINAL", "version": "0.3.0"},
        )
        missed = Telemetry(
            sequence=1,
            model_time=1.0,
            aircraft="F-16C_50",
            position_m=Vec3(-1_500.0, 10.0 + 498.0 * 0.3048, 754.0),
            velocity_mps=Vec3(200.0 / MPS_TO_KNOTS, -10.0, 0.0),
            angular_velocity_rps=Vec3(0.0, 0.0, 0.0),
            heading_rad=math.radians(30.0),
            pitch_rad=math.radians(3.0),
            bank_rad=math.radians(-40.0),
            ias_mps=200.0 / MPS_TO_KNOTS,
            tas_mps=200.0 / MPS_TO_KNOTS,
            vertical_speed_mps=-10.0,
            aoa_rad=math.radians(12.0),
            agl_m=498.0 * 0.3048,
        )
        session._profile_guidance = profile.guidance(missed, final)
        self.assertEqual(session._profile_guidance.control_stage, "GO_AROUND")

        def recovery_sample(
            *,
            agl_ft: float,
            vertical_speed_fpm: float,
            pitch_deg: float,
            bank_deg: float,
        ) -> Telemetry:
            return Telemetry(
                sequence=2,
                model_time=2.0,
                aircraft="F-16C_50",
                position_m=Vec3(0.0, 10.0 + agl_ft * 0.3048, 0.0),
                velocity_mps=Vec3(
                    250.0 / MPS_TO_KNOTS,
                    vertical_speed_fpm * 0.3048 / 60.0,
                    0.0,
                ),
                angular_velocity_rps=Vec3(0.0, 0.0, 0.0),
                heading_rad=0.0,
                pitch_rad=math.radians(pitch_deg),
                bank_rad=math.radians(bank_deg),
                ias_mps=250.0 / MPS_TO_KNOTS,
                tas_mps=250.0 / MPS_TO_KNOTS,
                vertical_speed_mps=vertical_speed_fpm * 0.3048 / 60.0,
                aoa_rad=math.radians(5.0),
                agl_m=agl_ft * 0.3048,
            )

        zoom = recovery_sample(
            agl_ft=2_333.7,
            vertical_speed_fpm=11_250.6,
            pitch_deg=18.4,
            bank_deg=-18.9,
        )
        stabilized = recovery_sample(
            agl_ft=1_500.0,
            vertical_speed_fpm=500.0,
            pitch_deg=5.0,
            bank_deg=-5.0,
        )

        self.assertFalse(session._go_around_recovered_locked(zoom))
        self.assertTrue(session._go_around_recovered_locked(stabilized))

    def test_landing_profile_uses_trainer_state_and_dcs_ack_proof(self) -> None:
        mission = (
            b"F16LTM1|active=1|version=0.3.0|player=Test|unit_type=F-16C_50|"
            b"phase=ARMING|runway_airbase=Test|runway_name=01|runway_heading=0|"
            b"runway_width=45|runway_length=3200|runway_threshold_x=0|"
            b"runway_threshold_z=0|runway_threshold_elevation=10|sequence=1"
        )
        self.telemetry_sender.sendto(mission, ("127.0.0.1", self.telemetry_port))
        self.telemetry_sender.sendto(
            telemetry_packet(
                1,
                1.0,
                agl_m=457.2,
                ias_mps=170.0,
                position=(-1000.0, 467.2, 0.0),
            ),
            ("127.0.0.1", self.telemetry_port),
        )
        wait_until(
            lambda: (
                self.session.status()["telemetry_fresh"]
                and self.session.status()["mission_state_fresh"]
            )
        )
        live_runway_context = self.session.status()["runway_relative"]
        self.assertEqual(live_runway_context["runway"]["usable_length_m"], 3200.0)
        self.assertEqual(
            live_runway_context["position"]["longitudinal_zone"], "approach"
        )
        prepared = self.session.prepare_landing_profile("left")
        self.assertTrue(prepared["landing_profile"]["prepared"])
        self.assertEqual(prepared["mission"]["phase"], "ARMING")
        self.assertEqual(
            prepared["landing_profile"]["reference"]["human_reference"][
                "excluded_identity_markers"
            ],
            ["WAZE"],
        )
        runway_context = prepared["landing_profile"]["guidance"]["runway_relative"]
        self.assertEqual(runway_context["runway"]["usable_length_m"], 3200.0)
        self.assertEqual(runway_context["position"]["longitudinal_zone"], "approach")
        self.session.arm(ARM_CONFIRMATION)
        self.telemetry_sender.sendto(
            telemetry_packet(
                2,
                1.05,
                agl_m=457.2,
                ias_mps=170.0,
                position=(-990.0, 467.2, 0.0),
            ),
            ("127.0.0.1", self.telemetry_port),
        )
        command = self.receive_armed_packet()
        command_sequence = int(command.split("|")[2])
        session_id = command.split("|")[1]
        ack = {
            "active": True,
            "session": session_id,
            "sequence": command_sequence,
            "pitch": float(command.split("|")[5]),
            "roll": float(command.split("|")[6]),
            "rudder": float(command.split("|")[7]),
            "throttle": float(command.split("|")[8]),
            "gear_down": None,
            "wheel_brake": False,
        }
        packet = json.loads(
            telemetry_packet(
                3,
                1.10,
                agl_m=457.2,
                ias_mps=170.0,
                position=(-980.0, 467.2, 0.0),
                control_ack=ack,
            )
        )
        packet["version"] = 2
        self.telemetry_sender.sendto(
            json.dumps(packet).encode(),
            ("127.0.0.1", self.telemetry_port),
        )
        wait_until(lambda: self.session.status()["dcs_control_acknowledged"])
        status = self.session.status()
        self.assertTrue(status["control_active"])
        self.assertTrue(status["control_proof"]["session_matches"])

    def test_no_miz_persian_gulf_recovery_uses_live_runway_catalogue(self) -> None:
        mission = (
            b"F16LTM1|active=0|reason=F16LT not loaded|theatre=PersianGulf|"
            b"nearby_runway_count=1|nearby_runway_source=DCS_API|"
            b"nearby_runway_generated_t=1|nearby_runway_1="
            b"Al Dhafra AFB,13,0,60,3475.8,3500,24.2,-212000,10,-173000,11,DCS_API|"
            b"sequence=1"
        )
        self.telemetry_sender.sendto(mission, ("127.0.0.1", self.telemetry_port))
        self.telemetry_sender.sendto(
            telemetry_packet(
                1,
                1.0,
                agl_m=1_500.0 * 0.3048,
                ias_mps=330.0 / MPS_TO_KNOTS,
                position=(-230000.0, 10.0 + 1_500.0 * 0.3048, -172500.0),
                heading_rad=0.0,
                track_rad=0.0,
            ),
            ("127.0.0.1", self.telemetry_port),
        )
        wait_until(
            lambda: (
                self.session.status()["telemetry_fresh"]
                and self.session.status()["mission_state_fresh"]
            )
        )

        prepared = self.session.prepare_overhead_recovery(
            "Al Dhafra",
            "RWY 13",
            "left",
        )
        self.assertFalse(prepared["mission"]["active"])
        self.assertEqual(prepared["navigation"]["theatre"], "PersianGulf")
        self.assertEqual(prepared["navigation"]["live_runway_catalog"]["count"], 1)
        recovery = prepared["overhead_recovery"]
        self.assertTrue(recovery["prepared"])
        self.assertFalse(recovery["handed_off_to_pattern"])
        self.assertEqual(
            recovery["reference"]["runway_selection"]["runway"]["usable_length_m"],
            3475.8,
        )
        self.assertEqual(
            recovery["reference"]["landing_profile"]["human_reference"][
                "excluded_identity_markers"
            ],
            ["WAZE"],
        )
        self.assertIn(
            recovery["guidance"]["control_stage"],
            {"RECOVERY_ARRIVAL", "RUNWAY_ALIGNMENT"},
        )

        armed = self.session.arm(ARM_CONFIRMATION)
        self.assertTrue(armed["armed"])
        self.telemetry_sender.sendto(
            telemetry_packet(
                2,
                1.05,
                agl_m=1_500.0 * 0.3048,
                ias_mps=330.0 / MPS_TO_KNOTS,
                position=(-229991.5, 10.0 + 1_500.0 * 0.3048, -172500.0),
                heading_rad=0.0,
                track_rad=0.0,
            ),
            ("127.0.0.1", self.telemetry_port),
        )
        command = self.receive_armed_packet()
        self.assertEqual(command.split("|")[4], "1")

        # The recovery flies its own phases on export telemetry: relayed
        # runway state going stale (live 2026-10-08, a 922-ms dcs.log read)
        # no longer disarms it or blanks its commands.
        stale_after = time.monotonic() + self.session.config.mission_timeout_s + 0.3
        sequence, model_time = 3, 1.10
        while time.monotonic() < stale_after:
            self.telemetry_sender.sendto(
                telemetry_packet(
                    sequence,
                    model_time,
                    agl_m=1_500.0 * 0.3048,
                    ias_mps=330.0 / MPS_TO_KNOTS,
                    position=(-229991.5 + sequence * 8.5, 10.0 + 1_500.0 * 0.3048, -172500.0),
                    heading_rad=0.0,
                    track_rad=0.0,
                ),
                ("127.0.0.1", self.telemetry_port),
            )
            sequence, model_time = sequence + 1, model_time + 0.05
            time.sleep(0.05)
        status = self.session.status()
        self.assertFalse(status["mission_state_fresh"])
        self.assertTrue(status["armed"], status.get("last_disarm_reason"))
        self.assertEqual(self.receive_armed_packet().split("|")[4], "1")
        self.session.disarm("no-.miz recovery integration complete")

    def test_upwind_takeover_starts_guarded_closed_break(self) -> None:
        """The INITIAL-to-UPWIND authorization race must retain break guidance."""

        mission = (
            b"F16LTM1|active=1|version=0.3.0|player=Test|unit_type=F-16C_50|"
            b"phase=UPWIND|runway_airbase=Test|runway_name=01|runway_heading=0|"
            b"runway_width=45|runway_length=3200|runway_threshold_x=0|"
            b"runway_threshold_z=0|runway_threshold_elevation=10|sequence=1"
        )
        self.telemetry_sender.sendto(mission, ("127.0.0.1", self.telemetry_port))
        self.telemetry_sender.sendto(
            telemetry_packet(
                1,
                1.0,
                agl_m=1_363.0 * 0.3048,
                ias_mps=344.2 / MPS_TO_KNOTS,
                position=(4.225 * 1_852.0, 10.0 + 1_363.0 * 0.3048, -0.125 * 1_852.0),
                heading_rad=0.0,
                track_rad=0.0,
            ),
            ("127.0.0.1", self.telemetry_port),
        )
        wait_until(
            lambda: (
                self.session.status()["telemetry_fresh"]
                and self.session.status()["mission_state_fresh"]
            )
        )

        prepared = self.session.prepare_landing_profile("left")
        self.assertEqual(
            prepared["landing_profile"]["guidance"]["control_stage"],
            "CLOSED_BREAK_ENTRY",
        )
        armed = self.session.arm(ARM_CONFIRMATION)
        self.assertTrue(armed["armed"])
        self.assertEqual(
            armed["landing_profile"]["guidance"]["target"]["heading_deg"],
            190.0,
        )

        self.telemetry_sender.sendto(
            telemetry_packet(
                2,
                1.05,
                agl_m=1_363.0 * 0.3048,
                ias_mps=344.2 / MPS_TO_KNOTS,
                position=(4.23 * 1_852.0, 10.0 + 1_363.0 * 0.3048, -0.125 * 1_852.0),
                heading_rad=0.0,
                track_rad=0.0,
            ),
            ("127.0.0.1", self.telemetry_port),
        )
        command = self.receive_armed_packet()
        self.assertLess(float(command.split("|")[6]), 0.0)
        self.session.disarm("socket UPWIND regression complete")

        self.telemetry_sender.sendto(
            telemetry_packet(
                3,
                1.10,
                agl_m=1_363.0 * 0.3048,
                ias_mps=344.2 / MPS_TO_KNOTS,
                position=(13_000.0, 10.0 + 1_363.0 * 0.3048, 0.0),
                heading_rad=0.0,
                track_rad=0.0,
            ),
            ("127.0.0.1", self.telemetry_port),
        )
        wait_until(lambda: self.session.status()["telemetry"]["model_time_s"] >= 1.10)
        with self.assertRaisesRegex(FlightSessionError, "6-NM working area"):
            self.session.arm(ARM_CONFIRMATION)

    def test_arming_resets_shadow_landing_phase_latches(self) -> None:
        """A shadow break from an earlier initial must not survive live arming."""

        mission = (
            b"F16LTM1|active=1|version=0.3.0|player=Test|unit_type=F-16C_50|"
            b"phase=INITIAL|runway_airbase=Test|runway_name=01|runway_heading=0|"
            b"runway_width=45|runway_length=3200|runway_threshold_x=0|"
            b"runway_threshold_z=0|runway_threshold_elevation=10|sequence=1"
        )
        self.telemetry_sender.sendto(mission, ("127.0.0.1", self.telemetry_port))
        self.telemetry_sender.sendto(
            telemetry_packet(
                1,
                1.0,
                agl_m=457.2,
                ias_mps=170.0,
                position=(1300.0, 467.2, 0.0),
            ),
            ("127.0.0.1", self.telemetry_port),
        )
        wait_until(
            lambda: (
                self.session.status()["telemetry_fresh"]
                and self.session.status()["mission_state_fresh"]
            )
        )
        prepared = self.session.prepare_landing_profile("left")
        self.assertEqual(
            prepared["landing_profile"]["guidance"]["control_stage"],
            "BREAK_ENTRY",
        )

        # Fly back to a new initial while disarmed. The shadow executor keeps
        # the old break latch until arm performs the required full reset.
        self.telemetry_sender.sendto(
            telemetry_packet(
                2,
                1.05,
                agl_m=457.2,
                ias_mps=170.0,
                position=(-1000.0, 467.2, 0.0),
            ),
            ("127.0.0.1", self.telemetry_port),
        )
        wait_until(
            lambda: self.session.status()["telemetry"]["model_time_s"] >= 1.05
        )
        self.assertEqual(
            self.session.status()["landing_profile"]["guidance"]["control_stage"],
            "BREAK_ENTRY",
        )

        armed = self.session.arm(ARM_CONFIRMATION)
        self.assertTrue(armed["armed"])
        guidance = armed["landing_profile"]["guidance"]
        self.assertEqual(guidance["control_stage"], "INITIAL")
        self.assertEqual(guidance["target"]["heading_deg"], 0.0)
        self.assertEqual(guidance["target"]["airspeed_kts"], 320.0)


if __name__ == "__main__":
    unittest.main()
