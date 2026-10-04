"""Shared localhost transport limits for every controller entry point."""

from __future__ import annotations

import math
import os
from dataclasses import dataclass

MAX_COMMAND_TTL_S = 0.25


@dataclass(frozen=True, slots=True)
class RuntimeConfig:
    host: str = "127.0.0.1"
    telemetry_port: int = 34390
    command_port: int = 34391
    overlay_port: int = 34392
    command_ttl_s: float = MAX_COMMAND_TTL_S
    telemetry_timeout_s: float = 0.5
    mission_timeout_s: float = 0.75
    planner_interval_s: float = 5.0
    mission_log_fallback: bool = False
    simulation_rate_guard: bool = True

    def __post_init__(self) -> None:
        if self.host != "127.0.0.1":
            raise ValueError("flight control must remain bound to 127.0.0.1")
        for name in ("telemetry_port", "command_port", "overlay_port"):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, int) or not 0 <= value <= 65535:
                raise ValueError(f"{name} must be an integer between 0 and 65535")
        for name in (
            "command_ttl_s", "telemetry_timeout_s", "mission_timeout_s", "planner_interval_s"
        ):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be positive and finite")
        if self.command_ttl_s > MAX_COMMAND_TTL_S:
            raise ValueError(f"command_ttl_s must not exceed {MAX_COMMAND_TTL_S} seconds")


def runtime_config_from_environment() -> RuntimeConfig:
    """Use the same bridge configuration for MCP, the panel, and landing scripts."""

    return RuntimeConfig(
        telemetry_port=int(os.environ.get("DCS_AI_PILOT_TELEMETRY_PORT", "34390")),
        command_port=int(os.environ.get("DCS_AI_PILOT_COMMAND_PORT", "34391")),
        overlay_port=int(os.environ.get("DCS_AI_PILOT_OVERLAY_PORT", "34392")),
        command_ttl_s=float(os.environ.get("DCS_AI_PILOT_COMMAND_TTL_S", "0.25")),
        telemetry_timeout_s=float(os.environ.get("DCS_AI_PILOT_TELEMETRY_TIMEOUT_S", "0.5")),
        mission_timeout_s=float(os.environ.get("DCS_AI_PILOT_MISSION_TIMEOUT_S", "1.25")),
        mission_log_fallback=os.environ.get(
            "DCS_AI_PILOT_MISSION_LOG_FALLBACK", "1"
        ).strip().lower() not in {"0", "false", "no", "off"},
        simulation_rate_guard=os.environ.get(
            "DCS_AI_PILOT_SIMULATION_RATE_GUARD", "1"
        ).strip().lower() not in {"0", "false", "no", "off"},
    )
