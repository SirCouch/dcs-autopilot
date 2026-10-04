from __future__ import annotations

import unittest

from dcs_ai_pilot.overlay_process import OverlaySupervisor, overlay_autostart_enabled


class FakeProcess:
    def __init__(self, _command, **kwargs) -> None:
        self.pid = 1234
        self.kwargs = kwargs
        self.returncode = None
        self.terminated = False

    def poll(self):
        return self.returncode

    def terminate(self):
        self.terminated = True
        self.returncode = 0

    def wait(self, timeout):
        return self.returncode


class OverlaySupervisorTests(unittest.TestCase):
    def test_environment_switch_defaults_on_and_accepts_false_values(self) -> None:
        self.assertTrue(overlay_autostart_enabled({}))
        self.assertFalse(overlay_autostart_enabled({"DCS_AI_PILOT_AUTO_OVERLAY": "off"}))

    def test_starts_only_one_owned_overlay_and_closes_it(self) -> None:
        calls = []

        def start(command, **kwargs):
            calls.append((command, kwargs))
            return FakeProcess(command, **kwargs)

        supervisor = OverlaySupervisor(
            host="127.0.0.1",
            port=34392,
            executable="python.exe",
            port_available=lambda _host, _port: True,
            popen=start,
        )
        self.assertEqual(supervisor.ensure_running()["state"], "running")
        self.assertEqual(supervisor.ensure_running()["state"], "running")
        self.assertEqual(len(calls), 1)
        self.assertIn("dcs_ai_pilot.overlay", calls[0][0])
        process = supervisor._process
        supervisor.close()
        self.assertTrue(process.terminated)

    def test_respects_an_existing_listener_without_owning_it(self) -> None:
        supervisor = OverlaySupervisor(
            host="127.0.0.1",
            port=34392,
            enabled=True,
            port_available=lambda _host, _port: False,
            popen=lambda *_args, **_kwargs: self.fail("must not spawn"),
        )
        self.assertEqual(supervisor.ensure_running()["state"], "external_listener")
        supervisor.close()


if __name__ == "__main__":
    unittest.main()
