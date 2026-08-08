"""Codex MCP tools for directly piloting the guarded DCS flight session."""

from __future__ import annotations

import os
from collections.abc import AsyncIterator
from contextlib import asynccontextmanager
from threading import RLock
from typing import Any

from mcp.server.mcpserver import MCPServer
from mcp.types import ToolAnnotations

from .models import FlightDirective
from .runtime import RuntimeConfig
from .session import ARM_CONFIRMATION, FlightSession, FlightSessionError

INSTRUCTIONS = (
    "Controls only a virtual F-16 in an offline DCS practice mission. Always call "
    "get_flight_status before changing state. Never arm unless the user explicitly asks "
    f"to arm and personally provides the exact phrase '{ARM_CONFIRMATION}'. After arming, "
    "check status after each maneuver and disarm on stale telemetry, errors, or unsafe state. "
    "Use only flight directives or the guarded 93rd landing profile; weapons, targeting, "
    "countermeasures, and multiplayer automation are out of scope. The authority overlay is "
    "truthful only when dcs_control_acknowledged is true."
)

_session_lock = RLock()
_session: FlightSession | None = None


def _runtime_config_from_environment() -> RuntimeConfig:
    return RuntimeConfig(
        telemetry_port=int(os.environ.get("DCS_AI_PILOT_TELEMETRY_PORT", "34390")),
        command_port=int(os.environ.get("DCS_AI_PILOT_COMMAND_PORT", "34391")),
        overlay_port=int(os.environ.get("DCS_AI_PILOT_OVERLAY_PORT", "34392")),
        command_ttl_s=float(os.environ.get("DCS_AI_PILOT_COMMAND_TTL_S", "0.25")),
        telemetry_timeout_s=float(os.environ.get("DCS_AI_PILOT_TELEMETRY_TIMEOUT_S", "0.5")),
        mission_timeout_s=float(os.environ.get("DCS_AI_PILOT_MISSION_TIMEOUT_S", "0.75")),
    )


def _replace_session(session: FlightSession | None) -> None:
    """Set the active session; isolated for lifecycle management and focused tests."""

    global _session
    with _session_lock:
        _session = session


def _require_session() -> FlightSession:
    with _session_lock:
        if _session is None:
            raise FlightSessionError("the DCS flight session has not started")
        session = _session
        # Codex can initialize an MCP server more than once while refreshing its
        # tool catalog. Defer the exclusive UDP bind until an actual tool call so
        # discovery cannot race another short-lived initialization.
        session.start()
        return session


@asynccontextmanager
async def _lifespan(_server: MCPServer[Any]) -> AsyncIterator[dict[str, FlightSession]]:
    session = FlightSession(config=_runtime_config_from_environment())
    _replace_session(session)
    try:
        yield {"flight_session": session}
    finally:
        session.stop()
        _replace_session(None)


server = MCPServer(
    name="dcs-ai-pilot",
    title="DCS AI Pilot",
    description="Read DCS flight state and command the guarded F-16 flight controller.",
    instructions=INSTRUCTIONS,
    version="0.3.0",
    lifespan=_lifespan,
)


@server.tool(
    title="Get DCS flight status",
    annotations=ToolAnnotations(
        readOnlyHint=True,
        destructiveHint=False,
        idempotentHint=True,
        openWorldHint=False,
    ),
)
def get_flight_status() -> dict[str, Any]:
    """Read live telemetry, arm state, current targets, axes, and safety diagnostics."""

    session = _require_session()
    # The UDP receiver starts lazily on the first real tool call. Give its
    # background thread one telemetry timeout to ingest DCS's next 20 Hz packet
    # so an initial status request does not report a false disconnect.
    session.wait_for_fresh_telemetry(timeout_s=session.config.telemetry_timeout_s)
    return session.status()


@server.tool(
    title="Set DCS flight directive",
    annotations=ToolAnnotations(
        readOnlyHint=False,
        destructiveHint=False,
        idempotentHint=True,
        openWorldHint=False,
    ),
)
def set_flight_directive(
    heading_deg: float,
    altitude_ft: float,
    airspeed_kts: float,
    rationale: str = "Codex-selected flight maneuver",
) -> dict[str, Any]:
    """Set bounded heading, MSL altitude, and indicated-airspeed targets.

    This changes the target but does not arm control. Call get_flight_status
    first and keep maneuvers conservative.
    """

    return _require_session().set_directive(
        FlightDirective(
            heading_deg=heading_deg,
            altitude_ft=altitude_ft,
            airspeed_kts=airspeed_kts,
            rationale=rationale,
            source="codex",
        )
    )


@server.tool(
    title="Hold current DCS flight state",
    annotations=ToolAnnotations(
        readOnlyHint=False,
        destructiveHint=False,
        idempotentHint=True,
        openWorldHint=False,
    ),
)
def hold_current_flight() -> dict[str, Any]:
    """Capture current heading, altitude, and airspeed as the new directive."""

    return _require_session().hold_current_flight()


@server.tool(
    title="Prepare 93rd F-16 landing profile",
    annotations=ToolAnnotations(
        readOnlyHint=False,
        destructiveHint=False,
        idempotentHint=True,
        openWorldHint=False,
    ),
)
def prepare_93rd_landing_profile(traffic_side: str = "left") -> dict[str, Any]:
    """Prepare, but do not arm, the copied 93rd F16LT overhead pattern.

    Requires fresh telemetry plus the mission's authoritative F16LT v0.3.0
    runway/phase feed. ``traffic_side`` must be ``left`` or ``right``.
    """

    return _require_session().prepare_landing_profile(traffic_side)


@server.tool(
    title="Cancel DCS landing profile",
    annotations=ToolAnnotations(
        readOnlyHint=False,
        destructiveHint=False,
        idempotentHint=True,
        openWorldHint=False,
    ),
)
def cancel_landing_profile(
    reason: str = "Codex cancelled the landing profile",
) -> dict[str, Any]:
    """Disarm immediately and return to the normal conservative controller."""

    return _require_session().cancel_landing_profile(reason)


@server.tool(
    title="Arm DCS flight control",
    annotations=ToolAnnotations(
        readOnlyHint=False,
        destructiveHint=True,
        idempotentHint=True,
        openWorldHint=False,
    ),
)
def arm_flight_control(confirmation: str) -> dict[str, Any]:
    """Begin applying flight axes after explicit user authorization.

    Call only when the user personally supplied the exact phrase
    'ARM DCS AI PILOT' in the current conversation. The server also requires
    fresh, stable F-16 telemetry. The normal profile requires high altitude;
    the prepared 93rd profile uses its trainer-specific initial gate.
    """

    return _require_session().arm(confirmation)


@server.tool(
    title="Disarm DCS flight control",
    annotations=ToolAnnotations(
        readOnlyHint=False,
        destructiveHint=False,
        idempotentHint=True,
        openWorldHint=False,
    ),
)
def disarm_flight_control(reason: str = "Codex requested disarm") -> dict[str, Any]:
    """Immediately stop applying flight axes; safe to call repeatedly."""

    return _require_session().disarm(reason)


def main() -> None:
    server.run(transport="stdio")


if __name__ == "__main__":
    main()
