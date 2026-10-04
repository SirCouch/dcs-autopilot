from __future__ import annotations

import socket
import threading
import time
import unittest
from contextlib import contextmanager
from dataclasses import replace
from unittest.mock import Mock, patch
from urllib.parse import quote

from dcs_ai_pilot import cli, mcp_server
from dcs_ai_pilot.models import AxisCommand, FlightDirective, Telemetry
from dcs_ai_pilot.practice import PREFIX, PracticeClient, PracticeError, encode_request, parse_reply
from dcs_ai_pilot.session import FlightSession
from dcs_ai_pilot.simulator import simulate

TOKEN = "a" * 32


def reply(request_id=TOKEN, **overrides):
    fields = {
        "ok": "1", "generation": "4", "paused": "1", "offline": "1", "loading": "0",
        "reset_state": "idle", "reset_available": "1",
        "mission": "C:\\test | 50%\\practice.miz", "error": "",
        "ticket": "b" * 32,
        "player_unit": "7", "restore_unit": "7", "aircraft_present": "1",
    }
    fields.update(overrides)
    return (f"{PREFIX}|{request_id}|" + "|".join(
        f"{key}={quote(str(value), safe='')}" for key, value in fields.items()
    )).encode()


@contextmanager
def hook_server(handler):
    errors = []
    stop = threading.Event()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 0))
        sock.settimeout(0.05)

        def serve():
            while not stop.is_set():
                try:
                    packet, address = sock.recvfrom(1024)
                except TimeoutError:
                    continue
                try:
                    response = handler(packet.decode())
                    if response is not None:
                        sock.sendto(response, address)
                except Exception as exc:
                    errors.append(exc)
                    break

        thread = threading.Thread(target=serve, daemon=True)
        thread.start()
        try:
            yield PracticeClient(port=sock.getsockname()[1], timeout_s=0.1)
        finally:
            stop.set()
            thread.join(1)
    if errors:
        raise errors[0]


class PracticeProtocolTests(unittest.TestCase):
    def test_protocol_roundtrip_and_text_escaping(self):
        self.assertEqual(encode_request(TOKEN, "status"), f"{PREFIX}|{TOKEN}|status".encode())
        self.assertEqual(
            encode_request(TOKEN, "reset", "b" * 32),
            f"{PREFIX}|{TOKEN}|reset|{'b' * 32}".encode(),
        )
        result = parse_reply(reply(), TOKEN)
        self.assertTrue(result["paused"])
        self.assertEqual(result["generation"], 4)
        self.assertEqual(result["mission"], "C:\\test | 50%\\practice.miz")
        self.assertEqual(result["player_unit"], "7")
        self.assertTrue(result["aircraft_present"])

    def test_rejects_malformed_and_unmatched_protocol(self):
        for packet in (
            reply("b" * 32), reply() + b"|ok=1", reply().replace(b"|ok=1", b""),
            reply(paused="yes"), reply(generation="nan"), reply(reset_state="complete"),
            reply() + b"|command=arm", reply().replace(b"mission=", b"mission=%ZZ"),
            reply(aircraft_present="yes"), reply(player_unit="../7"), reply(restore_unit="F16"),
            reply().replace(b"DCSAIPRACTICE/2", b"DCSAIPRACTICE/1"),
            b"\xff", b"x" * 8193,
        ):
            with self.subTest(packet=packet[:100]), self.assertRaises(PracticeError):
                parse_reply(packet, TOKEN)
        for args in ((TOKEN, "arm", TOKEN), (TOKEN, "reset"), ("bad", "status")):
            with self.subTest(args=args), self.assertRaises(ValueError):
                encode_request(*args)

    def test_client_requires_a_new_paused_mission_not_just_dispatch_ack(self):
        requests = []
        reset_ticket = None

        def handle(packet):
            nonlocal reset_ticket
            _, request_id, action, *ticket = packet.split("|")
            requests.append(action)
            if len(requests) == 1:
                reset_ticket = "b" * 32
                return reply(request_id)
            if action == "reset":
                self.assertEqual(ticket, [reset_ticket])
                return reply(request_id, reset_state="pending")
            if len(requests) == 3:
                # Even "ready" with the old generation must not count as a reset.
                return reply(request_id, reset_state="ready")
            return reply(request_id, generation="5", reset_state="ready")

        with hook_server(handle) as client:
            self.assertEqual(client.request("reset")["generation"], 5)
        self.assertEqual(requests, ["status", "reset", "status", "status"])

    def test_resume_waits_for_the_original_cockpit_not_only_unpause(self):
        requests = []

        def handle(packet):
            _, request_id, action, *_ = packet.split("|")
            requests.append(action)
            if len(requests) == 1:
                return reply(request_id, reset_state="ready", player_unit="", aircraft_present="0")
            if len(requests) == 2:
                return reply(request_id, reset_state="resuming", paused="0", aircraft_present="0")
            if len(requests) == 3:
                return reply(request_id, reset_state="idle", paused="0", aircraft_present="0")
            return reply(request_id, reset_state="idle", paused="0")

        with hook_server(handle) as client:
            self.assertTrue(client.request("resume")["aircraft_present"])
        self.assertEqual(requests, ["status", "resume", "status", "status"])

    def test_resume_missing_wrong_or_changed_cockpit_is_never_success(self):
        for invalid in (
            {"aircraft_present": "0"}, {"player_unit": "8"}, {"generation": "5"},
            {"mission": "different.miz"}, {"offline": "0"},
            {"reset_state": "failed", "error": "spawn timed out"},
        ):
            requests = []

            def handle(packet, requests=requests, invalid=invalid):
                _, request_id, action, *_ = packet.split("|")
                requests.append(action)
                if len(requests) == 1:
                    return reply(request_id, reset_state="ready")
                return reply(request_id, **{"paused": "0", "reset_state": "idle", **invalid})

            with (
                self.subTest(invalid=invalid), hook_server(handle) as client,
                self.assertRaises(PracticeError),
            ):
                client.request("resume", timeout_s=0.15)
            self.assertEqual(requests.count("resume"), 1)

    def test_offline_denial_never_sends_a_mutation(self):
        requests = []

        def handle(packet):
            _, request_id, action = packet.split("|")
            requests.append(action)
            return reply(request_id, offline="0")

        with hook_server(handle) as client, self.assertRaisesRegex(PracticeError, "offline"):
            client.request("reset")
        self.assertEqual(requests, ["status"])

    def test_lost_mutation_reply_is_not_retried(self):
        requests = []

        def handle(packet):
            _, request_id, action, *_ = packet.split("|")
            requests.append(action)
            return reply(request_id) if action == "status" else None

        with (
            hook_server(handle) as client,
            self.assertRaisesRegex(PracticeError, "may have been accepted"),
        ):
            client.request("reset")
        self.assertEqual(requests, ["status", "reset"])

    def test_rejected_and_incomplete_resets_are_not_reported_as_success(self):
        for refused in (False, True):
            def handle(packet, refused=refused):
                _, request_id, action, *_ = packet.split("|")
                return reply(
                    request_id, ok="0" if action == "reset" and refused else "1",
                    error="restart unavailable" if refused else "", reset_state="pending",
                )

            with hook_server(handle) as client, self.assertRaises(PracticeError):
                client.request("reset", timeout_s=0.15)

    def test_rejects_unbounded_timeouts_and_invalid_actions(self):
        for timeout in (0, float("inf"), float("nan"), 61):
            with self.assertRaises(ValueError):
                PracticeClient().request("reset", timeout_s=timeout)
        for port in (True, 0, 65536):
            with self.assertRaises(ValueError):
                PracticeClient(port=port)
        with self.assertRaises(ValueError):
            PracticeClient().request("arm")


class PracticeSessionTests(unittest.TestCase):
    def test_controllable_status_excludes_heartbeats_partial_packets_and_stale_aircraft(self):
        simulated = simulate(FlightDirective(90, 15000, 300), duration_s=0.1)[-1]
        session = FlightSession()
        for telemetry, age, expected in (
            (Telemetry(1, 1.0, None), 0, False),
            (replace(simulated, aircraft=None), 0, False),
            (replace(simulated, ias_mps=None), 0, False),
            (simulated, 0, True), (simulated, 10, False),
        ):
            session._latest = telemetry
            session._latest_received_at = time.monotonic() - age
            with self.subTest(telemetry=telemetry, age=age):
                self.assertEqual(session.status()["telemetry_controllable"], expected)
                self.assertFalse(session.status()["armed"])

    def test_simulated_airborne_reset_withdraws_axes_before_touching_dcs(self):
        session = FlightSession()
        session._latest = simulate(FlightDirective(90, 15000, 300), duration_s=0.1)[-1]
        session._armed = True
        session._last_command = AxisCommand(pitch=0.2, roll=-0.3, throttle=0.7)
        client = Mock()

        with patch.object(session, "_send_locked") as send:
            def request(_action):
                # Every packet before the lifecycle change is a disarmed neutral
                # release (one starts the bridge-release wait, one clears profiles).
                self.assertGreaterEqual(send.call_count, 1)
                for call in send.call_args_list:
                    self.assertEqual(call, ((AxisCommand(), session._latest), {"armed": False}))
                self.assertFalse(session._armed)
                self.assertEqual(session._last_command, AxisCommand())
                return {"paused": True}

            client.request.side_effect = request
            self.assertFalse(session.practice_action("reset", client=client)["armed"])

    def test_disarms_and_clears_profile_before_lifecycle_action_even_on_failure(self):
        for fail in (False, True):
            session = FlightSession()
            session._armed = True
            session._landing_profile = Mock()
            session._recovery_profile = Mock()
            session._profile_guidance = Mock()

            def request(action, session=session, fail=fail):
                self.assertEqual(action, "reset")
                self.assertFalse(session._armed)
                self.assertIsNone(session._landing_profile)
                self.assertIsNone(session._recovery_profile)
                self.assertIsNone(session._profile_guidance)
                if fail:
                    raise PracticeError("offline test fault")
                return {"paused": True}

            client = Mock()
            client.request.side_effect = request
            if fail:
                with self.assertRaises(PracticeError):
                    session.practice_action("reset", client=client)
            else:
                self.assertFalse(session.practice_action("reset", client=client)["armed"])
            self.assertFalse(session.status()["armed"])

    def test_status_cli_does_not_start_flight_session(self):
        with (
            patch.object(cli, "FlightSession") as session,
            patch.object(cli, "PracticeClient") as client,
            patch("builtins.print"),
        ):
            client.return_value.request.return_value = {"paused": True}
            self.assertEqual(cli.main(["practice", "status"]), 0)
        session.assert_not_called()

    def test_cli_bind_failure_cannot_reset_another_sessions_mission(self):
        with (
            patch.object(cli, "FlightSession") as session,
            patch.object(cli, "PracticeClient") as client,
        ):
            session.return_value.start.side_effect = OSError("port owned by MCP")
            with self.assertRaises(OSError):
                cli._practice("reset")
        client.assert_not_called()
        session.return_value.practice_action.assert_not_called()
        session.return_value.stop.assert_called_once()

    def test_mcp_practice_status_does_not_start_or_modify_flight_session(self):
        with (
            patch.object(mcp_server, "_require_session") as session,
            patch.object(mcp_server, "PracticeClient") as client,
        ):
            client.return_value.request.return_value = {"paused": True}
            self.assertTrue(mcp_server.get_practice_status()["paused"])
        session.assert_not_called()

    def test_mcp_mutation_uses_guarded_shared_session(self):
        with patch.object(mcp_server, "_require_session") as require_session:
            mcp_server.control_practice_mission("reset")
        require_session.return_value.practice_action.assert_called_once_with("reset")
