from __future__ import annotations

import tempfile
import time
import unittest
from pathlib import Path

from dcs_ai_pilot.mission_log import BackgroundMissionLog, MissionLogSource


class MissionLogSourceTests(unittest.TestCase):
    def test_exact_external_hook_relay_and_mission_reset(self) -> None:
        with tempfile.TemporaryDirectory() as temporary_name:
            log_path = Path(temporary_name) / "dcs.log"
            log_path.write_text(
                "2026 INFO Dispatcher (Main): loadMission trainer.miz\n"
                "2026 INFO SCRIPTING (Main): DCS_AI_PILOT_STATE|active=1|"
                "version=0.3.0|state_source=F16LT%20external%20runtime%20hook%20"
                "dcs.log%20relay|player=Test%7CPilot|unit_type=F-16C_50|"
                "phase=ARMING|runway_airbase=Al%20Dhafra%20AFB|runway_name=13|"
                "runway_heading=127.9|runway_width=46|runway_length=3660|"
                "runway_raw_length=3710|runway_threshold_offset=25|"
                "runway_threshold_x=-209599|runway_threshold_z=-174989|"
                "runway_threshold_elevation=16|runway_end_elevation=18|"
                "theatre=PersianGulf|nearby_runway_count=1|"
                "nearby_runway_source=F16LT_API|nearby_runway_1="
                "Al Dhafra%252C AFB,13,127.9,46,3660,3710,25,-209599,16,"
                "-174989,18,F16LT_API\n",
                encoding="utf-8",
            )
            source = MissionLogSource([log_path])
            state = source.poll(received_at=10.0)
            self.assertIsNotNone(state)
            assert state is not None
            self.assertTrue(state.active)
            self.assertEqual(state.player, "Test|Pilot")
            self.assertEqual(
                state.text("state_source"),
                "F16LT external runtime hook dcs.log relay",
            )
            runway = state.runway()
            self.assertIsNotNone(runway)
            assert runway is not None
            self.assertEqual(runway.length_m, 3660.0)
            self.assertEqual(runway.physical_length_m, 3710.0)
            self.assertEqual(runway.departure_end_y_m, 18.0)
            catalog = state.nearby_runways()
            self.assertEqual(len(catalog), 1)
            self.assertEqual(catalog[0].runway.airbase, "Al Dhafra, AFB")
            self.assertEqual(catalog[0].source, "F16LT_API")

            with log_path.open("a", encoding="utf-8") as stream:
                stream.write("2026 INFO SCRIPTING (Main): DCS_AI_PILOT_STATE|active=1|")
            self.assertIsNone(source.poll(received_at=11.0))
            with log_path.open("a", encoding="utf-8") as stream:
                stream.write("version=0.3.0|phase=FINAL\n")
            final = source.poll(received_at=11.1)
            self.assertIsNotNone(final)
            assert final is not None
            self.assertEqual(final.phase, "FINAL")

            with log_path.open("a", encoding="utf-8") as stream:
                stream.write("2026 INFO Dispatcher (Main): loadMission another.miz\n")
            reset = source.poll(received_at=12.0)
            self.assertIsNotNone(reset)
            assert reset is not None
            self.assertFalse(reset.active)
            self.assertEqual(reset.reason, "mission reloading")



class BackgroundMissionLogTests(unittest.TestCase):
    def test_a_slow_log_read_never_blocks_the_caller(self) -> None:
        class SlowSource:
            directory = None
            last_error = None

            def poll(self, *, received_at: float | None = None) -> str:
                time.sleep(0.3)
                return "state"

        reader = BackgroundMissionLog(SlowSource(), interval_s=0.01)  # type: ignore[arg-type]
        try:
            started = time.monotonic()
            reader.poll()
            self.assertLess(time.monotonic() - started, 0.05)
            deadline = time.monotonic() + 2.0
            result = None
            while result is None and time.monotonic() < deadline:
                result = reader.poll()
                time.sleep(0.02)
            self.assertEqual(result, "state")
            # Handed over once, then nothing new until the next read.
            self.assertIsNone(reader.poll())
            # Windows timers resolve about 15 ms: a 0.3 s sleep can read 0.297 s.
            self.assertGreaterEqual(reader.longest_read_s, 0.25)
        finally:
            reader.close()

    def test_relay_lines_arrive_through_the_reader(self) -> None:
        with tempfile.TemporaryDirectory() as temporary_name:
            log_path = Path(temporary_name) / "dcs.log"
            log_path.write_text(
                "2026 INFO SCRIPTING (Main): DCS_AI_PILOT_STATE|active=1|"
                "version=0.3.0|phase=FINAL\n",
                encoding="utf-8",
            )
            reader = BackgroundMissionLog(MissionLogSource([log_path]), interval_s=0.01)
            try:
                deadline = time.monotonic() + 2.0
                state = None
                while state is None and time.monotonic() < deadline:
                    state = reader.poll()
                    time.sleep(0.02)
                self.assertIsNotNone(state)
                assert state is not None
                self.assertEqual(state.phase, "FINAL")
            finally:
                reader.close()


if __name__ == "__main__":
    unittest.main()
