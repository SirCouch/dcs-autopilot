from __future__ import annotations

import asyncio
import unittest

from dcs_ai_pilot import mcp_server


class FakeSession:
    def __init__(self) -> None:
        self.calls = []
        self.started = False
        self.wait_timeout = None
        self.config = mcp_server.RuntimeConfig(telemetry_timeout_s=0.25)

    def start(self):
        self.started = True

    def status(self):
        return {"running": True, "armed": False}

    def wait_for_fresh_telemetry(self, timeout_s):
        self.wait_timeout = timeout_s
        return True

    def set_directive(self, directive):
        self.calls.append(("directive", directive))
        return {"directive": directive.as_dict()}

    def hold_current_flight(self):
        self.calls.append(("hold",))
        return {"held": True}

    def prepare_landing_profile(self, traffic_side):
        self.calls.append(("prepare_landing", traffic_side))
        return {"landing_profile": {"prepared": True, "traffic_side": traffic_side}}

    def prepare_overhead_recovery(self, airbase, runway_designator, traffic_side):
        self.calls.append(
            ("prepare_recovery", airbase, runway_designator, traffic_side)
        )
        return {
            "overhead_recovery": {
                "prepared": True,
                "airbase": airbase,
                "runway": runway_designator,
                "traffic_side": traffic_side,
            }
        }

    def cancel_landing_profile(self, reason):
        self.calls.append(("cancel_landing", reason))
        return {"landing_profile": None, "armed": False}

    def land_at_airport(self, confirmation, airbase, runway_designator, traffic_side):
        self.calls.append(("land", confirmation, airbase, runway_designator, traffic_side))
        return {"armed": True}

    def arm(self, confirmation):
        self.calls.append(("arm", confirmation))
        return {"armed": True}

    def prepare_refueling_profile(self, tanker_id, log_path, **options):
        self.calls.append(("prepare_refueling", tanker_id, log_path, options))
        return {"refueling_profile": {"prepared": True}, "armed": False}

    def cancel_refueling_profile(self, reason):
        self.calls.append(("cancel_refueling", reason))
        return {"refueling_profile": None, "armed": False}

    def prepare_tanker_rendezvous(self, tanker_id, log_path):
        self.calls.append(("rendezvous", tanker_id, log_path))
        return {"tanker_rendezvous": {"active": True}, "armed": False}

    def cancel_tanker_rendezvous(self):
        self.calls.append(("cancel_rendezvous",))
        return {"tanker_rendezvous": {"active": False}, "armed": False}

    def disarm(self, reason):
        self.calls.append(("disarm", reason))
        return {"armed": False}


class MCPServerTests(unittest.TestCase):
    def setUp(self) -> None:
        self.session = FakeSession()
        mcp_server._replace_session(self.session)  # type: ignore[arg-type]

    def tearDown(self) -> None:
        mcp_server._replace_session(None)

    def test_tools_are_focused_and_annotated(self) -> None:
        tools = asyncio.run(mcp_server.server.list_tools())
        by_name = {tool.name: tool for tool in tools}
        self.assertEqual(
            set(by_name),
            {
                "get_flight_status",
                "get_practice_status",
                "control_practice_mission",
                "set_flight_directive",
                "hold_current_flight",
                "prepare_93rd_landing_profile",
                "prepare_overhead_recovery",
                "land_at_airport",
                "cancel_landing_profile",
                "prepare_refueling_profile",
                "cancel_refueling_profile",
                "list_tankers",
                "prepare_tanker_rendezvous",
                "cancel_tanker_rendezvous",
                "get_airfield_surface_status",
                "prepare_universal_mission",
                "fly_universal_mission",
                "cancel_universal_mission",
                "arm_flight_control",
                "disarm_flight_control",
            },
        )
        self.assertTrue(by_name["get_airfield_surface_status"].annotations.read_only_hint)
        self.assertFalse(by_name["get_airfield_surface_status"].annotations.destructive_hint)
        self.assertFalse(by_name["prepare_universal_mission"].annotations.destructive_hint)
        self.assertTrue(by_name["fly_universal_mission"].annotations.destructive_hint)
        self.assertFalse(by_name["fly_universal_mission"].annotations.read_only_hint)
        self.assertFalse(by_name["cancel_universal_mission"].annotations.destructive_hint)
        self.assertTrue(by_name["get_flight_status"].annotations.read_only_hint)
        self.assertTrue(by_name["get_practice_status"].annotations.read_only_hint)
        self.assertFalse(by_name["get_practice_status"].annotations.destructive_hint)
        self.assertFalse(by_name["control_practice_mission"].annotations.read_only_hint)
        self.assertTrue(by_name["control_practice_mission"].annotations.destructive_hint)
        self.assertFalse(by_name["control_practice_mission"].annotations.idempotent_hint)
        self.assertTrue(by_name["arm_flight_control"].annotations.destructive_hint)
        self.assertTrue(by_name["land_at_airport"].annotations.destructive_hint)
        self.assertFalse(by_name["land_at_airport"].annotations.read_only_hint)
        self.assertFalse(by_name["set_flight_directive"].annotations.open_world_hint)
        self.assertFalse(by_name["prepare_refueling_profile"].annotations.read_only_hint)
        self.assertFalse(by_name["prepare_refueling_profile"].annotations.destructive_hint)
        self.assertFalse(by_name["cancel_refueling_profile"].annotations.destructive_hint)
        self.assertTrue(by_name["list_tankers"].annotations.read_only_hint)
        self.assertFalse(by_name["list_tankers"].annotations.destructive_hint)
        self.assertFalse(by_name["prepare_tanker_rendezvous"].annotations.read_only_hint)
        self.assertFalse(by_name["prepare_tanker_rendezvous"].annotations.destructive_hint)

    def test_tanker_rendezvous_tools_never_arm(self) -> None:
        self.assertFalse(mcp_server.prepare_tanker_rendezvous("Arco")["armed"])
        self.assertEqual(self.session.calls[-1], ("rendezvous", "Arco", ""))
        self.assertFalse(mcp_server.cancel_tanker_rendezvous()["armed"])
        self.assertEqual(self.session.calls[-1], ("cancel_rendezvous",))

    def test_tool_handlers_control_the_active_session(self) -> None:
        self.assertFalse(mcp_server.get_flight_status()["armed"])
        self.assertTrue(self.session.started)
        self.assertEqual(
            self.session.wait_timeout,
            self.session.config.telemetry_timeout_s,
        )
        result = mcp_server.set_flight_directive(180, 18000, 325, "turn south")
        self.assertEqual(result["directive"]["heading_deg"], 180)
        prepared = mcp_server.prepare_93rd_landing_profile("left")
        self.assertTrue(prepared["landing_profile"]["prepared"])
        recovered = mcp_server.prepare_overhead_recovery("Al Dhafra", "13L", "left")
        self.assertTrue(recovered["overhead_recovery"]["prepared"])
        self.assertEqual(
            self.session.calls[-1],
            ("prepare_recovery", "Al Dhafra", "13L", "left"),
        )
        cancelled = mcp_server.cancel_landing_profile("test cancel")
        self.assertIsNone(cancelled["landing_profile"])
        self.assertTrue(mcp_server.arm_flight_control("ARM DCS AI PILOT")["armed"])
        self.assertFalse(mcp_server.disarm_flight_control("test complete")["armed"])
        self.assertEqual(self.session.calls[-1], ("disarm", "test complete"))

    def test_server_instructions_require_user_authorization(self) -> None:
        self.assertIn("Never arm unless the user explicitly asks", mcp_server.INSTRUCTIONS)
        self.assertIn("weapons", mcp_server.INSTRUCTIONS)

    def test_one_action_landing_defaults_to_live_nearest_runway(self) -> None:
        self.assertTrue(mcp_server.land_at_airport("ARM DCS AI PILOT")["armed"])
        self.assertEqual(self.session.calls[-1], ("land", "ARM DCS AI PILOT", "", "", "auto"))

    def test_refueling_preparation_defaults_to_bounded_precontact_and_never_arms(self):
        self.assertFalse(mcp_server.prepare_refueling_profile("Arco")["armed"])
        self.assertEqual(self.session.calls[-1], ("prepare_refueling", "Arco", "", {
            "precontact_only": True, "maximum_duration_s": 10, "radio_mission": None,
            "contact_m": None, "target_fuel_gain": None, "target_fuel_fraction": None,
            "throttle_trim": None, "max_tanker_angular_rate_rps": .035,
            "max_tanker_roll_rate_rps": None,
        }))
        self.assertFalse(mcp_server.prepare_refueling_profile(
            "Arco", target_fuel_gain=.1, throttle_trim=.48)["armed"])
        self.assertEqual(self.session.calls[-1][-1]["target_fuel_gain"], .1)
        self.assertEqual(self.session.calls[-1][-1]["throttle_trim"], .48)
        self.assertFalse(mcp_server.prepare_refueling_profile(
            "Arco", radio_mission="offline.miz")["armed"])
        self.assertEqual(self.session.calls[-1][-1]["radio_mission"], "offline.miz")
        self.assertFalse(mcp_server.cancel_refueling_profile("end test")["armed"])
        self.assertEqual(self.session.calls[-1], ("cancel_refueling", "end test"))



if __name__ == "__main__":
    unittest.main()
