from __future__ import annotations

import io
import unittest
from contextlib import redirect_stderr, redirect_stdout
from unittest.mock import patch

from dcs_ai_pilot.cli import build_parser, main
from dcs_ai_pilot.session import ARM_CONFIRMATION

ARGS = ["refuel", "flight-trial", "--output", "test-output", "--log", "test.log",
        "--mission", "test.miz", "--tanker", "Texaco-1"]


class RefuelingFlightCliTests(unittest.TestCase):
    def test_new_sequence_defaults_to_shadow_with_existing_limits(self):
        args = build_parser().parse_args(ARGS)
        self.assertFalse(args.arm)
        self.assertIsNone(args.confirmation)
        self.assertEqual(args.duration, 180)
        self.assertEqual(args.tanker_rate_limit, .035)

    def test_both_explicit_arm_and_confirmation_are_required_before_runner(self):
        for extra in (["--arm"], ["--confirmation", ARM_CONFIRMATION]):
            with (self.subTest(extra=extra),
                  patch("dcs_ai_pilot.refueling_flight_trial.run_flight_trial") as run,
                  redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error):
                main(ARGS+extra)
            self.assertEqual(error.exception.code, 2)
            run.assert_not_called()

    def test_cli_forwards_authorization_only_when_explicit_and_preserves_failure(self):
        for extra, confirmation, status, expected in (
            ([], None, "shadow_ready", 0),
            (["--arm", "--confirmation", ARM_CONFIRMATION], ARM_CONFIRMATION, "blocked", 1),
        ):
            with (self.subTest(status=status),
                  patch("dcs_ai_pilot.refueling_flight_trial.run_flight_trial") as run,
                  redirect_stdout(io.StringIO())):
                run.return_value = {"status": status, "arm_attempted": bool(confirmation),
                                    "error": None, "pause_error": None}
                self.assertEqual(main(ARGS+extra), expected)
            self.assertEqual(run.call_args.kwargs["confirmation"], confirmation)
            self.assertEqual(run.call_args.kwargs["duration_s"], 180)
