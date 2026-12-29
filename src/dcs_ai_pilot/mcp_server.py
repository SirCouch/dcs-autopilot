"""Codex MCP tools for directly piloting the guarded DCS flight session."""

from __future__ import annotations

from collections.abc import AsyncIterator
from contextlib import asynccontextmanager
from pathlib import Path
from threading import RLock
from typing import Any, Literal

from mcp.server.mcpserver import MCPServer
from mcp.types import ToolAnnotations

from .config import RuntimeConfig, runtime_config_from_environment
from .mission_director import FullFlightPlan
from .models import FlightDirective
from .overlay_process import OverlaySupervisor, overlay_autostart_enabled
from .practice import PracticeClient
from .refueling_calibration import load_contact_calibration
from .session import ARM_CONFIRMATION, FlightSession, FlightSessionError
from .tanker_directory import latest_tanker_directory, newest_dcs_log
from .taxi import latest_airfield_surface

INSTRUCTIONS = (
    "Controls only a virtual F-16 in an offline DCS practice mission. Always call "
    "get_flight_status before changing state. Never arm unless the user explicitly asks "
    f"to arm and personally provides the exact phrase '{ARM_CONFIRMATION}'. After arming, "
    "check status after each maneuver and disarm on stale telemetry, errors, or unsafe state. "
    "Use only flight directives, land_at_airport, guarded experimental refueling, "
    "the guarded runway recovery, or the 93rd "
    "landing profile; weapons, targeting, countermeasures, and multiplayer automation are "
    "out of scope. The authority overlay is truthful only when "
    "dcs_control_acknowledged is true. Use get_practice_status and "
    "control_practice_mission to reset/pause/resume a user-requested offline practice "
    "attempt. Reset discards current mission progress and returns paused and disarmed; "
    "resume does not arm. Never carry an arm authorization across a fault or reset."
    " Refueling defaults to a ten-second precontact-only test; it cannot approach contact. "
    "Full refueling geometry and gains remain unqualified in DCS. Prepare and review "
    "refueling status before requesting the user's arming phrase."
)

_session_lock = RLock()
_session: FlightSession | None = None
_overlay_supervisor: OverlaySupervisor | None = None


def _runtime_config_from_environment() -> RuntimeConfig:
    return runtime_config_from_environment()


def _replace_session(session: FlightSession | None) -> None:
    """Set the active session; isolated for lifecycle management and focused tests."""

    global _session
    with _session_lock:
        _session = session


def _replace_overlay_supervisor(supervisor: OverlaySupervisor | None) -> None:
    """Set the overlay supervisor; isolated for lifecycle management and tests."""

    global _overlay_supervisor
    with _session_lock:
        _overlay_supervisor = supervisor


def _ensure_overlay() -> dict[str, Any] | None:
    with _session_lock:
        supervisor = _overlay_supervisor
    return None if supervisor is None else supervisor.ensure_running()


def _overlay_status() -> dict[str, Any] | None:
    with _session_lock:
        supervisor = _overlay_supervisor
    return None if supervisor is None else supervisor.status()


def _require_session() -> FlightSession:
    with _session_lock:
        if _session is None:
            raise FlightSessionError("the DCS flight session has not started")
        session = _session
        # Codex can initialize an MCP server more than once while refreshing its
        # tool catalog. Defer the exclusive UDP bind until an actual tool call so
        # discovery cannot race another short-lived initialization.
    _ensure_overlay()
    session.start()
    return session


@asynccontextmanager
async def _lifespan(_server: MCPServer[Any]) -> AsyncIterator[dict[str, FlightSession]]:
    config = _runtime_config_from_environment()
    session = FlightSession(config=config)
    overlay = OverlaySupervisor(
        host=config.host,
        port=config.overlay_port,
        enabled=overlay_autostart_enabled(),
    )
    _replace_session(session)
    _replace_overlay_supervisor(overlay)
    try:
        yield {"flight_session": session}
    finally:
        session.stop()
        overlay.close()
        _replace_overlay_supervisor(None)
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
    status = session.status()
    status["authority_overlay"] = _overlay_status()
    return status


@server.tool(
    title="Get DCS practice mission status",
    annotations=ToolAnnotations(
        readOnlyHint=True, destructiveHint=False, idempotentHint=True, openWorldHint=False,
    ),
)
def get_practice_status() -> dict[str, Any]:
    """Read mission generation, pause/loading state and offline restart-hook readiness."""
    return PracticeClient().request()


@server.tool(
    title="Control offline DCS practice mission",
    annotations=ToolAnnotations(
        readOnlyHint=False, destructiveHint=True, idempotentHint=False, openWorldHint=False,
    ),
)
def control_practice_mission(action: Literal["reset", "pause", "resume"]) -> dict[str, Any]:
    """Disarm, then reset/pause/resume the current offline mission on user request.

    Reset discards the current attempt and waits for a fresh paused mission.
    No action arms flight control. Use resume, inspect fresh flight status, and
    obtain the exact arming phrase before another controlled attempt.
    """
    return _require_session().practice_action(action)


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
    title="Prepare airport overhead recovery",
    annotations=ToolAnnotations(
        readOnlyHint=False,
        destructiveHint=False,
        idempotentHint=True,
        openWorldHint=False,
    ),
)
def prepare_overhead_recovery(
    airbase: str = "",
    runway_designator: str = "",
    traffic_side: str = "auto",
) -> dict[str, Any]:
    """Prepare, but do not arm, recovery to a live DCS runway and overhead break.

    The Saved Games hook supplies exact ``Airbase:getRunways`` geometry for
    every airfield on the map, so this does not require a grading-overlay
    ``.miz``. An empty airbase selects the nearest one. An empty runway selects
    the direction with the most headwind within 15 kt crosswind and 5 kt
    tailwind; a runway outside those limits is refused. Without wind data the
    nearest threshold is used. A runway must also leave room to stop and clear
    pattern-area terrain on at least one side. ``traffic_side`` ``auto`` picks
    the side clear of terrain and away from a parallel runway; an explicit
    side is still checked against terrain. Live DCS runway geometry works
    across terrains; bundled map data is optional location context.
    """

    return _require_session().prepare_overhead_recovery(
        airbase,
        runway_designator,
        traffic_side,
    )


@server.tool(
    title="Land the F-16 at an airport",
    annotations=ToolAnnotations(
        readOnlyHint=False,
        destructiveHint=True,
        idempotentHint=False,
        openWorldHint=False,
    ),
)
def land_at_airport(
    confirmation: str,
    airbase: str = "",
    runway_designator: str = "",
    traffic_side: str = "auto",
) -> dict[str, Any]:
    """Select a live runway, prepare its overhead recovery, and arm in one action.

    Any airfield on the map can be named. An empty airport selects the nearest
    one, and an empty runway the most-into-wind direction within the wind
    limits (see prepare_overhead_recovery). Requires
    fresh airborne F-16 telemetry, live runway geometry, and measured 1x timing.
    Call only after the user personally supplies 'ARM DCS AI PILOT'. A failed
    start remains disarmed; a fault or go-around never starts a second attempt.
    """

    return _require_session().land_at_airport(
        confirmation, airbase, runway_designator, traffic_side
    )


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
    """Disarm immediately, cancel landing/recovery, and return to manual directives."""

    return _require_session().cancel_landing_profile(reason)


@server.tool(
    title="Prepare experimental DCS refueling",
    annotations=ToolAnnotations(
        readOnlyHint=False, destructiveHint=False, idempotentHint=False, openWorldHint=False,
    ),
)
def prepare_refueling_profile(
    tanker_id: str, log_path: str = "", precontact_only: bool = True,
    maximum_duration_s: float = 10, radio_mission: str | None = None,
    contact_calibration: str = "", target_fuel_gain: float | None = None,
    target_fuel_fraction: float | None = None, throttle_trim: float | None = None,
    max_tanker_angular_rate_rps: float = .035, max_tanker_roll_rate_rps: float | None = None,
) -> dict[str, Any]:
    """Prepare disarmed F-16/KC-135 shadow guidance from newly appended DCS frames.

    Defaults to precontact station keeping, with approach to contact disabled.
    No Ready call is required for that preparation experiment. Full refueling
    requires the observed Ready call and actual clearance before closure.
    Supplying the exact radio_mission filename opts into automatic Intent/Ready
    after arming and a stable precontact hold; it never sends radio while disarmed.
    Arming remains a separate destructive tool with the exact personal phrase.
    A new preparation is required after log rotation or mission reset.

    The station comes from the tanker type's calibrated table.
    ``contact_calibration`` is the path to a different accepted calibration
    file. ``target_fuel_gain`` disconnects after that fraction of internal
    capacity has transferred. Without it, the jet fills to
    ``target_fuel_fraction``, or until flow stops if it arrived above that.
    ``throttle_trim`` only seeds the throttle integrator, which learns the
    jet's real trim. ``max_tanker_roll_rate_rps`` (opt-in, not live-qualified)
    limits the tanker's roll-in rate separately, so the angular-rate limit
    applies only to its turn. Without it, a 2 deg/s roll-in into an orbit
    exceeds the total-rate limit.
    """
    contact_m = None
    if contact_calibration:
        contact_m, _ = load_contact_calibration(Path(contact_calibration), tanker_id=tanker_id)
    return _require_session().prepare_refueling_profile(
        tanker_id, log_path, precontact_only=precontact_only,
        maximum_duration_s=maximum_duration_s,
        radio_mission=radio_mission,
        contact_m=contact_m,
        target_fuel_gain=target_fuel_gain,
        target_fuel_fraction=target_fuel_fraction,
        throttle_trim=throttle_trim,
        max_tanker_angular_rate_rps=max_tanker_angular_rate_rps,
        max_tanker_roll_rate_rps=max_tanker_roll_rate_rps,
    )


@server.tool(
    title="List DCS tankers",
    annotations=ToolAnnotations(
        readOnlyHint=True, destructiveHint=False, idempotentHint=True, openWorldHint=False,
    ),
)
def list_tankers(log_path: str = "") -> dict[str, Any]:
    """List every friendly tanker the refueling hook has seen, at any range.

    Read-only. It reads the newest dcs.log (or ``log_path``). Each tanker shows
    type, callsign, distance, altitude, speed, track and bearing, and whether
    the F-16 can refuel from it (a calibrated boom) or why not. It needs
    refueling hook v6 and an occupied F-16. The ``unit_id`` is the
    ``tanker_id`` for prepare_refueling_profile.
    """
    path = Path(log_path) if log_path else newest_dcs_log()
    if path is None or not path.is_file():
        return {"available": False, "reason": "no DCS log found; supply log_path"}
    directory = latest_tanker_directory(path)
    if directory is None:
        return {
            "available": False,
            "log_path": str(path),
            "reason": (
                "no tanker directory logged yet; install refueling hook v6 "
                "and occupy an F-16"
            ),
        }
    return {"available": True, "log_path": str(path), **directory.summary()}


@server.tool(
    title="Join a DCS tanker",
    annotations=ToolAnnotations(
        readOnlyHint=False, destructiveHint=False, idempotentHint=True, openWorldHint=False,
    ),
)
def prepare_tanker_rendezvous(tanker_id: str, log_path: str = "") -> dict[str, Any]:
    """Fly the cruise controller from anywhere to an observation point behind a tanker.

    The stages are intercept, conversion onto the tanker's track, trail 1 NM
    behind, and, on a straight tanker leg only, a slow approach to about
    200 m behind and 30 m below. COMPLETE means the jet is inside the
    refueling profile's arming corridor. This only changes the cruise
    directive and never arms: arming still needs the exact personal phrase.
    Refueling still needs its own preparation and arming. Get ``tanker_id``
    from list_tankers. A manual directive or hold cancels the join-up; stale
    tanker data or closing inside 120 m stops it and disarms.
    """
    return _require_session().prepare_tanker_rendezvous(tanker_id, log_path)


@server.tool(
    title="Cancel DCS tanker join-up",
    annotations=ToolAnnotations(
        readOnlyHint=False, destructiveHint=False, idempotentHint=True, openWorldHint=False,
    ),
)
def cancel_tanker_rendezvous() -> dict[str, Any]:
    """Stop the tanker join-up; the last join-up directive keeps being flown."""
    return _require_session().cancel_tanker_rendezvous()


@server.tool(
    title="Cancel DCS refueling",
    annotations=ToolAnnotations(
        readOnlyHint=False, destructiveHint=False, idempotentHint=True, openWorldHint=False,
    ),
)
def cancel_refueling_profile(reason: str = "Codex cancelled refueling") -> dict[str, Any]:
    """Disarm and close the experimental refueling profile; never arm another mode."""
    return _require_session().cancel_refueling_profile(reason)


@server.tool(
    title="Get airfield pavement and taxi surface status",
    annotations=ToolAnnotations(
        readOnlyHint=True, destructiveHint=False, idempotentHint=True, openWorldHint=False,
    ),
)
def get_airfield_surface_status(airbase: str = "", log_path: str = "") -> dict[str, Any]:
    """Read the newest on-ground airfield pavement, parking, and obstacle scan.

    Read-only. Requires Mission Hook v8 and an occupied aircraft on the ground.
    """
    path = Path(log_path) if log_path else newest_dcs_log()
    if path is None or not path.is_file():
        return {"available": False, "reason": "no DCS log found; supply log_path"}
    surface = latest_airfield_surface(path, airbase=airbase)
    if surface is None:
        return {
            "available": False,
            "log_path": str(path),
            "reason": (
                "no airfield surface scan logged yet; "
                "install Mission Hook v8 while on the ground"
            ),
        }
    return {"available": True, "log_path": str(path), **surface.summary()}


@server.tool(
    title="Prepare universal gate-to-gate flight mission",
    annotations=ToolAnnotations(
        readOnlyHint=False, destructiveHint=False, idempotentHint=False, openWorldHint=False,
    ),
)
def prepare_universal_mission(
    departure_airbase: str = "",
    departure_runway: str = "",
    tanker_id: str = "",
    destination_airbase: str = "",
    destination_runway: str = "",
    traffic_side: str = "auto",
    cruise_altitude_ft: float = 18_000.0,
    cruise_airspeed_kts: float = 340.0,
    target_fuel_fraction: float = 0.95,
    skip_cold_start: bool = False,
    skip_taxi: bool = False,
    skip_takeoff: bool = False,
    skip_landing: bool = False,
    log_path: str = "",
    contact_calibration: str = "",
) -> dict[str, Any]:
    """Prepare (disarmed) a universal start -> taxi -> takeoff -> nav -> refuel -> land mission.

    Works from any parking spot on any DCS map without pre-reading a .miz file.
    Call fly_universal_mission or arm_flight_control with 'ARM DCS AI PILOT' to execute.
    """
    contact_m = None
    if contact_calibration:
        contact_m, _ = load_contact_calibration(
            Path(contact_calibration), tanker_id=tanker_id or None
        )
    plan = FullFlightPlan(
        departure_airbase=departure_airbase,
        departure_runway=departure_runway,
        tanker_id=tanker_id,
        destination_airbase=destination_airbase,
        destination_runway=destination_runway,
        traffic_side=traffic_side,
        cruise_altitude_ft=cruise_altitude_ft,
        cruise_airspeed_kts=cruise_airspeed_kts,
        target_fuel_fraction=target_fuel_fraction,
        skip_cold_start=skip_cold_start,
        skip_taxi=skip_taxi,
        skip_takeoff=skip_takeoff,
        skip_landing=skip_landing,
        contact_m=contact_m,
    )
    return _require_session().prepare_universal_mission(plan, log_path=log_path)


@server.tool(
    title="Fly universal gate-to-gate mission",
    annotations=ToolAnnotations(
        readOnlyHint=False, destructiveHint=True, idempotentHint=False, openWorldHint=False,
    ),
)
def fly_universal_mission(
    confirmation: str,
    departure_airbase: str = "",
    departure_runway: str = "",
    tanker_id: str = "",
    destination_airbase: str = "",
    destination_runway: str = "",
    traffic_side: str = "auto",
    cruise_altitude_ft: float = 18_000.0,
    cruise_airspeed_kts: float = 340.0,
    target_fuel_fraction: float = 0.95,
    skip_cold_start: bool = False,
    skip_taxi: bool = False,
    skip_takeoff: bool = False,
    skip_landing: bool = False,
    log_path: str = "",
    contact_calibration: str = "",
) -> dict[str, Any]:
    """Prepare and arm a universal gate-to-gate mission (requires 'ARM DCS AI PILOT')."""
    contact_m = None
    if contact_calibration:
        contact_m, _ = load_contact_calibration(
            Path(contact_calibration), tanker_id=tanker_id or None
        )
    plan = FullFlightPlan(
        departure_airbase=departure_airbase,
        departure_runway=departure_runway,
        tanker_id=tanker_id,
        destination_airbase=destination_airbase,
        destination_runway=destination_runway,
        traffic_side=traffic_side,
        cruise_altitude_ft=cruise_altitude_ft,
        cruise_airspeed_kts=cruise_airspeed_kts,
        target_fuel_fraction=target_fuel_fraction,
        skip_cold_start=skip_cold_start,
        skip_taxi=skip_taxi,
        skip_takeoff=skip_takeoff,
        skip_landing=skip_landing,
        contact_m=contact_m,
    )
    return _require_session().fly_universal_mission(confirmation, plan, log_path=log_path)


@server.tool(
    title="Cancel universal flight mission",
    annotations=ToolAnnotations(
        readOnlyHint=False, destructiveHint=False, idempotentHint=True, openWorldHint=False,
    ),
)
def cancel_universal_mission(reason: str = "Codex cancelled universal mission") -> dict[str, Any]:
    """Disarm and cancel any prepared or running universal gate-to-gate mission."""
    return _require_session().cancel_universal_mission(reason)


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
