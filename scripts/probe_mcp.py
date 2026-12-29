"""Start the real stdio server, enumerate tools, and call its status tool."""

from __future__ import annotations

import asyncio
import os
import sys
from pathlib import Path

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client

ROOT = Path(__file__).resolve().parents[1]


async def probe() -> None:
    environment = dict(os.environ)
    environment["PYTHONPATH"] = str(ROOT / "src")
    environment["DCS_AI_PILOT_TELEMETRY_PORT"] = "0"
    environment["DCS_AI_PILOT_COMMAND_PORT"] = "9"
    environment["DCS_AI_PILOT_AUTO_OVERLAY"] = "0"
    parameters = StdioServerParameters(
        command=sys.executable,
        args=["-m", "dcs_ai_pilot.mcp_server"],
        cwd=ROOT,
        env=environment,
    )
    async with (
        stdio_client(parameters) as (read_stream, write_stream),
        ClientSession(read_stream, write_stream) as session,
    ):
        initialized = await session.initialize()
        tools = await session.list_tools()
        expected = {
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
        }
        names = {tool.name for tool in tools.tools}
        if names != expected:
            raise RuntimeError(f"unexpected tools: {sorted(names)}")
        result = await session.call_tool("get_flight_status", {})
        if result.is_error:
            raise RuntimeError(f"status tool failed: {result.content}")
        print(
            f"PASS MCP stdio probe: {initialized.server_info.name}, "
            f"{len(names)} tools, status call succeeded"
        )


if __name__ == "__main__":
    asyncio.run(probe())
