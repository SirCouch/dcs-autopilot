from __future__ import annotations

import json
import shutil
import subprocess
import tempfile
import unittest
from contextlib import contextmanager
from pathlib import Path
from unittest.mock import Mock, patch

from dcs_ai_pilot.refueling_setup import (
    HOOK_SOURCE,
    PREFIX,
    RefuelingSetupClient,
    SetupError,
    enable_native_radio,
    encode_request,
    install_setup_hook,
    native_radio_config_bytes,
    parse_reply,
)
from dcs_ai_pilot.session import FlightSession, FlightSessionError

TOKEN = "a"*32


def reply(**overrides):
    result = dict(schema=PREFIX, id=TOKEN, ok=True, generation=1, mission="offline.miz",
                  player="1", offline=True, paused=True, loading=False, aircraft="F-16C_50",
                  error="", ticket="b"*32, dispatched=False, ready_sent=False,
                  intent_sent=False, radio_tanker="", native_radio_available=True, radio_setup="",
                  door_open=False, contact=False, ready_command=4127, capabilities="")
    result.update(overrides)
    return result


class RefuelingSetupTests(unittest.TestCase):
    def test_native_radio_permission_is_opt_in_narrow_backed_up_and_idempotent(self):
        source = (b'-- local option\nnet.allow_unsafe_api = {"userhooks",}\n'
                  b'net.allow_dostring_in = {"mission",}\nother_option = 7\n')
        updated = native_radio_config_bytes(source)
        self.assertIn(b'net.allow_unsafe_api = {"userhooks",}', updated)
        self.assertIn(b'"mission",\n    "server",', updated)
        self.assertEqual(native_radio_config_bytes(updated), updated)
        for bad in (source.replace(b'"userhooks"', b'"scripting"'),
                    source.replace(b'"mission"', b'"gui"'),
                    source+b'net.allow_dostring_in = {}\n',
                    source.replace(b'{"mission",}', b'{computePolicy()}')):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                native_radio_config_bytes(bad)
        with tempfile.TemporaryDirectory() as directory:
            variant = Path(directory)
            (variant/"Config").mkdir()
            path = variant/"Config"/"autoexec.cfg"
            path.write_bytes(source)
            install_setup_hook(variant)
            self.assertEqual(path.read_bytes(), source)
            enable_native_radio(variant, dry_run=True)
            self.assertEqual(path.read_bytes(), source)
            enable_native_radio(variant)
            self.assertEqual(path.read_bytes(), updated)
            self.assertIn("already configured", enable_native_radio(variant)[0])
            self.assertEqual(len(list(path.parent.glob("*.bak"))), 1)
            self.assertEqual(list(path.parent.glob("*.bak"))[0].read_bytes(), source)

    def test_strict_protocol_and_no_arbitrary_command_actions(self):
        self.assertEqual(encode_request(TOKEN, "status"), f"{PREFIX}|{TOKEN}|status".encode())
        self.assertEqual(encode_request(TOKEN, "open", "b"*32),
                         f"{PREFIX}|{TOKEN}|open|{'b'*32}".encode())
        self.assertEqual(encode_request(TOKEN, "intent", "b"*32, "Arco 1"),
                         f"{PREFIX}|{TOKEN}|intent|{'b'*32}|4172636f2031".encode())
        for tanker in (None, "", " ", "\x00evil", "a"*129, "Tanker\n"):
            with self.subTest(tanker=tanker), self.assertRaises(ValueError):
                encode_request(TOKEN, "ready", "b"*32, tanker)
        for action in ("arm", "setcommand", "2001", "weapon", "open|ignored"):
            with self.assertRaises(ValueError):
                encode_request(TOKEN, action, "b"*32)
        self.assertEqual(parse_reply(json.dumps(reply()).encode(), TOKEN), reply())
        for bad in (reply(offline=1), reply(door_open=1), reply(contact="false"),
                    reply(ready_command=2001.5), reply(generation=True), reply(ticket="bad"),
                    reply(id="b"*32), reply(intent_sent=1), reply(native_radio_available=1),
                    reply(radio_tanker=7), reply(extra="unknown")):
            with self.subTest(bad=bad), self.assertRaises(SetupError):
                parse_reply(json.dumps(bad).encode(), TOKEN)
        with self.assertRaises(SetupError):
            parse_reply(json.dumps(reply()).replace('"ok": true', '"ok": true, "ok": true')
                        .encode(), TOKEN)

    def test_client_never_retries_uncertain_mutation(self):
        client = RefuelingSetupClient()
        with (
            patch.object(client, "_exchange", side_effect=[reply(), TimeoutError()]) as exchange,
            self.assertRaisesRegex(SetupError, "may have occurred"),
        ):
            client.request("open", mission="offline.miz")
        self.assertEqual([call.args[1] for call in exchange.call_args_list], ["status", "open"])

    def test_dispatch_guard_covers_only_nonblocking_send_not_reply_wait(self):
        inside = False
        sock = Mock()

        @contextmanager
        def guard():
            nonlocal inside
            inside = True
            try:
                yield
            finally:
                inside = False

        def send(packet):
            self.assertTrue(inside)
            sock.setblocking.assert_called_with(False)
            self.assertIn(b"|ready|", packet)

        def receive(_size):
            self.assertFalse(inside)
            return json.dumps(reply(dispatched=True)).encode()

        sock.send.side_effect, sock.recv.side_effect = send, receive
        with patch("dcs_ai_pilot.refueling_setup.secrets.token_hex", return_value=TOKEN):
            result = RefuelingSetupClient()._exchange(
                sock, "ready", "b"*32, "Arco", dispatch_guard=guard)
        self.assertTrue(result["dispatched"])
        sock.send.assert_called_once()

    def test_client_refuses_wrong_mission_contact_and_inappropriate_pause_state(self):
        for action, changed in (("open", {"paused": False}), ("open", {"contact": None}),
                                ("open", {"offline": False}),
                                ("open", {"mission": "different.miz"}),
                                ("ready", {"paused": False, "door_open": False}),
                                ("ready", {"paused": False, "door_open": True,
                                           "native_radio_available": False}),
                                ("ready", {"paused": False, "door_open": True,
                                           "intent_sent": True, "radio_tanker": "wrong"}),
                                ("intent", {"paused": False, "door_open": True,
                                            "intent_sent": True})):
            client = RefuelingSetupClient()
            with patch.object(client, "_exchange", return_value=reply(**changed)) as exchange:
                with self.subTest(action=action, changed=changed), self.assertRaises(SetupError):
                    client.request(action, mission="offline.miz",
                                   tanker_id="Arco" if action != "open" else None)
                exchange.assert_called_once()

    def test_session_requires_owned_disarmed_control_and_never_arms(self):
        session, client = FlightSession(), Mock()
        with self.assertRaises(FlightSessionError):
            session.refueling_setup("open", mission="offline.miz", client=client)
        session._running, session._armed = True, True
        with self.assertRaises(FlightSessionError):
            session.refueling_setup("open", mission="offline.miz", client=client)
        client.request.assert_not_called()
        session._armed = False
        with patch.object(session, "_status_locked", return_value={}), patch.object(session, "arm"):
            session.refueling_setup("open", mission="offline.miz", client=client)
            session.arm.assert_not_called()
        self.assertFalse(session._armed)
        client.request.assert_called_once_with("open", mission="offline.miz", tanker_id=None)

    def test_installer_idempotent_backed_up_and_preserves_other_hooks(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            install_setup_hook(root, dry_run=True)
            self.assertFalse((root/"Scripts").exists())
            install_setup_hook(root)
            target = root/"Scripts"/"Hooks"/HOOK_SOURCE.name
            original = target.read_bytes()
            self.assertIn("already current", install_setup_hook(root)[0])
            target.write_bytes(original+b"-- previous local version\n")
            install_setup_hook(root)
            self.assertEqual(target.read_bytes(), original)
            backups = list(target.parent.glob("*.bak"))
            self.assertEqual(len(backups), 1)
            self.assertTrue(backups[0].read_bytes().endswith(b"-- previous local version\n"))
            target.write_bytes(b"unrecognized custom hook")
            with self.assertRaises(ValueError):
                install_setup_hook(root)

    @unittest.skipUnless(shutil.which("texlua"), "texlua required for Lua/Python parity")
    def test_native_lua_guards_and_wire_parity(self):
        with tempfile.TemporaryDirectory() as directory:
            packet = Path(directory)/"reply.json"
            result = subprocess.run([shutil.which("texlua"),
                                     str(HOOK_SOURCE.parent/"verify_refueling_setup.lua"),
                                     str(HOOK_SOURCE), str(packet)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
            data = parse_reply(packet.read_bytes(), f"{1:032x}")
            self.assertFalse(data["dispatched"])
            self.assertIsNone(data["ready_command"])
            self.assertFalse(data["native_radio_available"])
            self.assertFalse(data["door_open"])
