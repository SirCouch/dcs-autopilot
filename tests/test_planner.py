from __future__ import annotations

import unittest
from types import SimpleNamespace

from dcs_ai_pilot.models import FlightDirective, Telemetry, Vec3
from dcs_ai_pilot.planner import OpenAIPlanner, PlannerError


class FakeResponses:
    def __init__(self, arguments: str) -> None:
        self.arguments = arguments
        self.request = None

    def create(self, **kwargs):
        self.request = kwargs
        return SimpleNamespace(
            output=[
                SimpleNamespace(
                    type="function_call",
                    name="set_flight_directive",
                    arguments=self.arguments,
                )
            ]
        )


class FakeClient:
    def __init__(self, arguments: str) -> None:
        self.responses = FakeResponses(arguments)


def sample_telemetry() -> Telemetry:
    return Telemetry(
        sequence=1,
        model_time=5,
        aircraft="F-16C_50",
        position_m=Vec3(0, 4572, 0),
        heading_rad=1.0,
        pitch_rad=0.02,
        bank_rad=0.05,
        ias_mps=154,
        tas_mps=160,
        vertical_speed_mps=0,
        agl_m=4000,
    )


class PlannerTests(unittest.TestCase):
    def test_openai_planner_accepts_only_function_directive(self) -> None:
        client = FakeClient(
            '{"heading_deg":100,"altitude_ft":16000,'
            '"airspeed_kts":310,"rationale":"gentle correction"}'
        )
        planner = OpenAIPlanner(client=client, objective="Turn gently left")
        directive = planner.plan(
            sample_telemetry(),
            FlightDirective(90, 15000, 300),
        )
        self.assertEqual(directive.source, "openai")
        self.assertEqual(directive.heading_deg, 100)
        self.assertEqual(
            client.responses.request["tool_choice"],
            {"type": "function", "name": "set_flight_directive"},
        )
        self.assertIn("operator_objective", client.responses.request["input"])

    def test_missing_function_call_fails_closed(self) -> None:
        class EmptyResponses:
            def create(self, **_kwargs):
                return SimpleNamespace(output=[])

        client = SimpleNamespace(responses=EmptyResponses())
        planner = OpenAIPlanner(client=client)
        with self.assertRaises(PlannerError):
            planner.plan(sample_telemetry(), FlightDirective(90, 15000, 300))


if __name__ == "__main__":
    unittest.main()
