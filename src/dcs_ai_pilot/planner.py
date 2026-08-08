"""High-level planners, including the optional OpenAI Responses API planner."""

from __future__ import annotations

import json
from collections.abc import Mapping
from typing import Any, Protocol

from .models import FlightDirective, Telemetry
from .safety import SafetyGate


class PlannerError(RuntimeError):
    """Raised when a planner cannot produce a valid flight directive."""


class Planner(Protocol):
    def plan(
        self,
        telemetry: Telemetry,
        current: FlightDirective,
    ) -> FlightDirective: ...


class OpenAIPlanner:
    """Ask a model for conservative targets, never for raw flight controls."""

    INSTRUCTIONS = """You are the high-level flight manager for a virtual aircraft in
DCS World, used only in an offline practice mission. Choose one conservative heading,
altitude, and airspeed directive from the supplied telemetry. Maintain a wide safety
margin, make small changes, and favor stable flight. You cannot command raw axes,
cockpit controls, targeting, sensors, or weapons. Always call set_flight_directive.
"""

    def __init__(
        self,
        *,
        model: str = "gpt-5.6-luna",
        objective: str = "Maintain stable flight near the current directive.",
        client: Any | None = None,
        safety: SafetyGate | None = None,
    ) -> None:
        self.model = model
        self.objective = objective[:500]
        self.safety = safety or SafetyGate()
        if client is None:
            try:
                from openai import OpenAI
            except ImportError as exc:
                raise PlannerError(
                    "OpenAI planner requires the optional dependency: uv sync --extra openai"
                ) from exc
            client = OpenAI(timeout=12.0, max_retries=1)
        self.client = client

    def plan(self, telemetry: Telemetry, current: FlightDirective) -> FlightDirective:
        if not telemetry.controllable:
            raise PlannerError("planner requires complete occupied-aircraft telemetry")
        limits = self.safety.limits
        tool = {
            "type": "function",
            "name": "set_flight_directive",
            "description": "Set conservative flight-only targets for the deterministic autopilot.",
            "strict": True,
            "parameters": {
                "type": "object",
                "properties": {
                    "heading_deg": {
                        "type": "number",
                        "minimum": 0,
                        "maximum": 360,
                    },
                    "altitude_ft": {
                        "type": "number",
                        "minimum": limits.min_altitude_ft,
                        "maximum": limits.max_altitude_ft,
                    },
                    "airspeed_kts": {
                        "type": "number",
                        "minimum": limits.min_airspeed_kts,
                        "maximum": limits.max_airspeed_kts,
                    },
                    "rationale": {
                        "type": "string",
                    },
                },
                "required": [
                    "heading_deg",
                    "altitude_ft",
                    "airspeed_kts",
                    "rationale",
                ],
                "additionalProperties": False,
            },
        }
        prompt = json.dumps(
            {
                "telemetry": telemetry.planner_payload(),
                "current_directive": current.as_dict(),
                "operator_objective": self.objective,
                "instruction": "Choose the next stable flight directive toward the objective.",
            },
            separators=(",", ":"),
        )
        try:
            response = self.client.responses.create(
                model=self.model,
                instructions=self.INSTRUCTIONS,
                input=prompt,
                tools=[tool],
                tool_choice={"type": "function", "name": "set_flight_directive"},
            )
        except Exception as exc:  # SDK/network errors are surfaced uniformly to the runtime.
            raise PlannerError(f"OpenAI planner request failed: {exc}") from exc
        return self.safety.validate_directive(_directive_from_response(response))


def _field(value: Any, name: str, default: Any = None) -> Any:
    if isinstance(value, Mapping):
        return value.get(name, default)
    return getattr(value, name, default)


def _directive_from_response(response: Any) -> FlightDirective:
    output = _field(response, "output")
    if not isinstance(output, (list, tuple)):
        raise PlannerError("OpenAI response did not contain an output list")
    for item in output:
        if _field(item, "type") != "function_call":
            continue
        if _field(item, "name") != "set_flight_directive":
            continue
        arguments = _field(item, "arguments")
        try:
            payload = json.loads(arguments)
        except (TypeError, json.JSONDecodeError) as exc:
            raise PlannerError("planner returned invalid function arguments") from exc
        if not isinstance(payload, Mapping):
            raise PlannerError("planner function arguments must be an object")
        try:
            heading = _number(payload, "heading_deg")
            altitude = _number(payload, "altitude_ft")
            airspeed = _number(payload, "airspeed_kts")
            rationale = payload.get("rationale", "")
            if not isinstance(rationale, str):
                raise ValueError("rationale must be a string")
        except (KeyError, TypeError, ValueError) as exc:
            raise PlannerError(f"planner returned malformed directive: {exc}") from exc
        return FlightDirective(
            heading_deg=heading,
            altitude_ft=altitude,
            airspeed_kts=airspeed,
            rationale=rationale,
            source="openai",
        )
    raise PlannerError("OpenAI response did not call set_flight_directive")


def _number(payload: Mapping[str, Any], name: str) -> float:
    value = payload[name]
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{name} must be numeric")
    return float(value)
