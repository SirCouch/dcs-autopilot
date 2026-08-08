# Repository Guidelines

## Scope

This repository controls a virtual aircraft in DCS World. Keep the OpenAI model
in the slow, high-level planning loop and keep deterministic Python code in the
fast axis-control loop. The first supported profile is an airborne F-16C in an
offline practice mission.

Do not add weapon release, targeting, countermeasure, multiplayer automation,
or real-aircraft interfaces. Control must remain bound to localhost, disarmed by
default, and protected by short command expiry.

## Development

Use Python 3.11 or newer and `uv` for environment management. Keep the core
controller dependency-free; the OpenAI SDK stays optional.

```powershell
uv sync
$env:PYTHONPATH = "src"
python -m unittest discover -s tests -v
python -m dcs_ai_pilot demo
python -m dcs_ai_pilot doctor
uv run python scripts/probe_mcp.py
texlua dcs/verify_export.lua dcs/DCSAIPilotExport.lua
```

Run `uv run ruff check .` when Ruff is available. Preserve existing
`Export.lua` callbacks and keep installer operations idempotent and backed up.

## Flight-control changes

Every controller change needs an offline simulator assertion. Every protocol
change needs Python parsing/encoding tests and a matching Lua change. Live DCS
testing starts in shadow mode; document the aircraft module, weather, loadout,
altitude, airspeed, and axis-sign calibration used.

MCP status tools must remain explicitly read-only. Any tool that can activate
flight control must remain destructive, require the exact user confirmation
phrase, enforce the airborne arming envelope, and latch disarmed after faults.
