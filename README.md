# DCS AI Pilot

DCS AI Pilot is a standalone Model Context Protocol (MCP) server and guarded
flight-control bridge for DCS World. Any MCP-compatible LLM or coding harness
can inspect telemetry and issue bounded high-level flight or mission directives,
while deterministic local Python code flies the fast axis-control loop.

It starts disarmed. Every new arm action requires the exact confirmation phrase
`ARM DCS AI PILOT`. Preparation and shadow modes never apply flight controls.

## Architecture

```text
operator objective --> LLM / coding harness --> MCP tools --> bounded flight/mission command
                                                                            |
                                                                            v
DCS -- UDP telemetry + read-only log relay -------------------> deterministic controller
 ^                                                                                 |
 +---------------- localhost UDP <-- expiring command <-- safety gate -------------+
                                      |
                                      +--> topmost DCS-ACK proof overlay
```

An LLM never receives raw flight-axis tools. Through MCP it can inspect live
telemetry, runways, airfield surfaces, and tankers; set bounded heading,
altitude, and airspeed directives; prepare a landing, refueling, or
gate-to-gate mission profile; arm with explicit user confirmation; or disarm.
Local Python turns those high-level targets into pitch, roll, rudder, throttle,
gear, and wheel-brake commands at 20 Hz.

This split is intentional: model inference can take seconds, while stable flight
control requires predictable, low-latency updates every simulation frame.

## Capabilities and scope

- **Airborne F-16C cruise control** (aircraft-neutral telemetry and protocol)
  with heading, altitude, and airspeed capture, vertical damping, and PID
  learned throttle/pitch trim
- **Universal gate-to-gate mission director** (`COLD_START -> TAXI -> TAKEOFF
  -> NAV -> optional REFUEL -> RECOVERY_AND_LANDING`) driven from live DCS
  telemetry, runway directories, and airfield surface scans without modifying
  `.miz` files
- **Terrain-independent airport recovery and overhead landing** using live
  map-wide `Airbase:getRunways()` geometry, wind-aware runway selection,
  stopping-distance and pattern terrain-clearance suitability checks, onboard
  weight/density/wind adaptation, tiered below-500-ft stabilized-approach and
  go-around gates, and an optional local GUI panel (`dcs-ai-pilot land`)
- **Aerial refueling development track** with map-wide tanker discovery
  (`list_tankers`), KC-135 boom station tables, rendezvous join-up, precontact
  stabilization, bounded closure/contact/transfer/separation state machine,
  offline simulator benchmarks, and read-only live log capture (live autonomous
  contact remains experimental)
- **Offline single-player practice lifecycle** (`status`, `reset`, `resume`,
  `pause`) over a separate localhost-only UDP hook
- **Truthful control-authority overlay** displaying green only when DCS itself
  acknowledges an active, unexpired command from the current random session
- **Offline point-mass and closed-loop simulators** for safe controller
  development and automated testing
- **Idempotent DCS bridge installer** that preserves and backs up existing
  `Export.lua` callbacks

**Safety boundaries:** All sockets are bound strictly to `127.0.0.1`. Control
requires offline single-player flight, fresh telemetry, measured ~1x DCS
simulation timing, the airborne or ground arming envelope, and the exact phrase
`ARM DCS AI PILOT`. Stale feeds, aircraft changes, DCS clock resets, envelope
excursions, or socket/controller faults latch the session disarmed; it never
re-arms itself. Multiplayer automation is explicitly out of scope.

## MCP tools

The persistent MCP server (`dcs-ai-pilot-mcp`) owns the local UDP sockets and
keeps the 20 Hz control loop running between tool calls; the calling LLM or
coding harness does not need to poll every frame.

### Read-only status

| Tool | Effect |
|---|---|
| `get_flight_status` | Read live telemetry, targets, axes, runway context, connection, and safety state |
| `get_practice_status` | Read offline mission, pause, loading, and reset state without starting flight control |
| `get_airfield_surface_status` | Read the newest on-ground airfield pavement, parking, and obstacle scan |
| `list_tankers` | List live friendly tankers across the map with type, callsign, track, and compatibility |

### Disarmed preparation and configuration

| Tool | Effect |
|---|---|
| `set_flight_directive` | Set bounded true heading, MSL altitude, and indicated airspeed targets |
| `hold_current_flight` | Capture the current heading, altitude, and airspeed |
| `prepare_overhead_recovery` | Select a live DCS runway and prepare recovery to its 5-NM initial and overhead pattern |
| `cancel_landing_profile` | Disarm and clear the active landing/recovery profile |
| `prepare_tanker_rendezvous` | Prepare cruise join-up to an observation point behind a live tanker |
| `cancel_tanker_rendezvous` | Disarm and cancel the active tanker rendezvous |
| `prepare_refueling_profile` | Prepare bounded precontact (default) or full aerial refueling guidance |
| `cancel_refueling_profile` | Disarm and close the active refueling feed |
| `prepare_universal_mission` | Prepare a gate-to-gate cold-start/taxi/takeoff/nav/refuel/landing flight plan |
| `cancel_universal_mission` | Disarm and cancel the active universal mission |

### Guarded activation, disarm, and mission lifecycle

| Tool | Effect |
|---|---|
| `arm_flight_control` | Apply live axes only after exact `ARM DCS AI PILOT` confirmation and envelope checks |
| `disarm_flight_control` | Immediately stop applying axes and latch disarmed |
| `land_at_airport` | Select a live runway, prepare overhead recovery, and arm atomically with `ARM DCS AI PILOT` |
| `fly_universal_mission` | Prepare and arm a universal gate-to-gate mission with `ARM DCS AI PILOT` |
| `control_practice_mission` | Disarm and reset, pause, or resume the current offline single-player mission |

Normal airborne arming requires fresh F-16C telemetry at or above 1,000 m AGL
and 160 kt IAS, within 35 degrees bank and -15 to +20 degrees pitch, and
measured 0.75–1.25x simulation timing. Recovery, landing, refueling, and ground
mission phases enforce their own phase-specific envelopes.

## 1. Run without DCS

Python 3.11+ and `uv` are required.

```powershell
uv sync
uv run dcs-ai-pilot demo --heading 90 --altitude-ft 15000 --airspeed-kts 300
uv run dcs-ai-pilot doctor
```

The demo runs the deterministic offline simulator from near 9,800 ft on heading
000 toward the requested cruise targets. It is a controller smoke test, not a
full F-16 aerodynamic model.

Install development tools and run the verification suite:

```powershell
uv sync --extra dev
uv run ruff check .
uv run pytest -q -k "not lua and not texlua"
uv run python scripts/probe_mcp.py
```

When a Lua interpreter (`texlua`) is available, verify the DCS Lua bridge and
hook contracts directly:

```powershell
texlua dcs/verify_export.lua dcs/DCSAIPilotExport.lua
texlua dcs/verify_mission_hook.lua dcs/DCSAIPilotMissionHook.lua
texlua dcs/verify_practice_hook.lua dcs/DCSAIPilotPracticeHook.lua
texlua dcs/verify_refueling_hook.lua dcs/DCSAIPilotRefuelingHook.lua
texlua dcs/verify_refueling_setup.lua dcs/DCSAIPilotRefuelingSetupHook.lua
```

## 2. Connect any MCP client or coding harness

DCS AI Pilot exposes a standard stdio MCP server (`dcs-ai-pilot-mcp`) designed
to work with any MCP-compatible LLM client or coding harness.

The repository root includes a ready-to-use `.mcp.json` configuration:

```json
{
  "mcpServers": {
    "flight": {
      "command": "uv",
      "args": ["run", "--frozen", "dcs-ai-pilot-mcp"]
    }
  }
}
```

Alternatively, after syncing the environment, point your MCP client directly at
the built virtual-environment executable:

```powershell
uv sync
$pilotMcp = Join-Path (Resolve-Path .).Path ".venv\Scripts\dcs-ai-pilot-mcp.exe"
```

Reload your MCP client, open a new session, and ask for the current DCS flight
status. Do not register multiple DCS AI Pilot MCP server instances at the same
time, and do not run the MCP server alongside the standalone CLI or landing
panel: only one process can own telemetry UDP port `34390`.

## 3. Install the DCS bridge

Close DCS World first. Preview the exact DCS Saved Games profiles and files
that will change:

```powershell
uv run python scripts/install_export.py --dry-run
```

Then install:

```powershell
uv run python scripts/install_export.py
```

The installer detects DCS profiles under `%USERPROFILE%\Saved Games`, appends a
managed loader to `Scripts\Export.lua` (backing up any existing `Export.lua`
first and preserving existing callbacks), copies the export bridge to
`Scripts\DCSAIPilot\DCSAIPilotExport.lua`, and installs the read-only mission
hook as `Scripts\Hooks\DCSAIPilotMissionHook.lua`.

Live map-wide runway discovery and airfield surface scanning require no mission
file edits, but do require the narrow user-hook permission stanza: merge
[`dcs/dcs_ai_pilot_autoexec.cfg`](dcs/dcs_ai_pilot_autoexec.cfg) into your DCS
profile's `Config\autoexec.cfg` before restarting DCS.

Optional targets and hooks:

```powershell
# Target a single DCS Saved Games variant or uninstall only this project's files:
uv run python scripts/install_export.py --variant DCS
uv run python scripts/install_export.py --uninstall

# Install the offline practice reset/pause/resume hook:
uv run python scripts/install_export.py --variant DCS.openbeta --practice-only

# Install the read-only tanker discovery and aerial refueling hook:
uv run python -m dcs_ai_pilot refuel install-hook --variant "$env:USERPROFILE/Saved Games/DCS.openbeta"
```

Restart DCS World after installing or updating any Lua file.

## 4. Control-authority overlay

The MCP server automatically starts and supervises an always-on-top authority
overlay on its first tool call (set `DCS_AI_PILOT_AUTO_OVERLAY=0` to opt out).
You can also launch it manually:

```powershell
uv run dcs-ai-pilot overlay
```

| Color | Meaning |
|---|---|
| **Green** | `AI PILOT ACTIVE` — DCS Lua bridge applied a valid, unexpired command from this random session |
| **Amber** | `AI PILOT ARMED` — Python is armed, awaiting matching DCS acknowledgement |
| **Red** | `AI PILOT DISARMED` — no AI flight inputs are being applied |
| **Gray** | `OFFLINE` — no fresh authority heartbeat within 1.2 seconds |

Drag the overlay with the left mouse button; press `Esc` or right-click to
close it.

## 5. Operating workflows

### Shadow mode and armed cruise

Start a single-player mission already airborne in clear weather above 10,000 ft
and near 300 kt. Verify telemetry and prospective commands in shadow mode first
(no axes are applied):

```powershell
uv run dcs-ai-pilot run --heading 90 --altitude-ft 15000 --airspeed-kts 300
```

Confirm axis signs match your bindings before arming (if any exported axis is
reversed, stop and adjust the sign constants near the top of
`dcs/DCSAIPilotExport.lua`). Then arm deterministic flight:

```powershell
uv run dcs-ai-pilot run --heading 90 --altitude-ft 15000 --airspeed-kts 300 --arm --confirmation "ARM DCS AI PILOT"
```

Press `Ctrl+C` at any time to send an immediate disarm packet and exit.

### Airport overhead recovery and landing

Launch the local landing panel:

```powershell
uv run dcs-ai-pilot land
```

Pick any live airport and runway from the map-wide directory (or leave both
blank for the nearest suitable directional threshold), choose `auto`, `left`,
or `right` traffic, enter `ARM DCS AI PILOT`, and press **Land at airport**.
Through MCP, `prepare_overhead_recovery` prepares a disarmed recovery and
`land_at_airport` prepares and arms atomically with the same confirmation
phrase.

The recovery controller routes to a 5-NM initial at 1,500 ft above runway
elevation and 320 KCAS, then flies the deterministic overhead pattern using its
export-telemetry phase tracker:

| Phase | Target / Gate |
|---|---|
| **Initial -> Break** | Align runway heading at 1,500 ft / 320 KCAS; break toward the clear traffic side, decelerate toward 220 KCAS |
| **Break -> Downwind** | Establish reciprocal heading, >=1.2 NM spacing (widened for weight/density), 1,500 ft, gear down |
| **Downwind -> Perch** | 45-degree threshold-bearing perch |
| **Perch -> Final turn** | Descending turn through 800 ft on lift/AoA-managed bank and airspeed |
| **Final -> Short final** | Capture centerline and 2.5-degree glidepath with crosswind crab; flare below 50 ft |
| **Touchdown -> Rollout** | Aerobrake, nose-down near 100 kt, rudder centerline steering, brake below 95 kt to <=1 kt |

Below 500 ft above runway elevation, tiered stabilized-approach gates check
centerline error, alignment, bank, and speed. Violations latch a wings-level
go-around that levels off between 1,200 and 2,000 ft before handing back
control.

### Universal gate-to-gate mission

Run a full cold-start, taxi, takeoff, route navigation, optional aerial
refueling, and destination landing plan from any parking spot or airborne start
with zero `.miz` pre-planning (shadow mode by default):

```powershell
uv run dcs-ai-pilot mission --departure "Al Dhafra" --destination "Al Dhafra"
uv run dcs-ai-pilot mission --departure "Al Dhafra" --destination "Al Dhafra" --arm --confirmation "ARM DCS AI PILOT"
```

Through MCP, use `prepare_universal_mission` (disarmed) and
`fly_universal_mission` (requires `ARM DCS AI PILOT`). Ground phases are
automatically skipped if armed airborne, and cold start is skipped if the
engine is already running.

### Aerial refueling (experimental)

Aerial refueling runs as a separate track alongside landing. Live autonomous
contact remains experimental and unqualified; always start with offline
benchmarks and disarmed shadow capture.

```powershell
# Run the offline synthetic refueling benchmark:
uv run python -m dcs_ai_pilot refuel benchmark --output logs/refueling_benchmark.json

# Read-only live capture and shadow rehearsal from dcs.log:
uv run python -m dcs_ai_pilot refuel capture --log "$env:USERPROFILE/Saved Games/DCS.openbeta/Logs/dcs.log" --duration 15 --output logs/refueling_capture.json
uv run python -m dcs_ai_pilot refuel watch --log "$env:USERPROFILE/Saved Games/DCS.openbeta/Logs/dcs.log" --tanker '- Arco Tanker' --duration 30 --output logs/refueling_shadow_commands.ndjson
```

Through MCP, `list_tankers` enumerates live tankers across the map,
`prepare_tanker_rendezvous` guides join-up to an observation trail point, and
`prepare_refueling_profile` defaults to a bounded precontact-only shadow hold.
See [docs/refueling-validation.md](docs/refueling-validation.md) for setup,
validation records, and limitations.

### Offline practice mission lifecycle

With the practice hook installed, inspect or reset the currently loaded
single-player mission without leaving your workflow:

```powershell
uv run dcs-ai-pilot practice status
uv run dcs-ai-pilot practice reset
uv run dcs-ai-pilot practice resume
uv run dcs-ai-pilot practice pause
```

All mutations disarm first, clear prepared profiles, require one-use expiring
tickets on localhost UDP `34393`, and refuse multiplayer or track playback.

## 6. Ports, protocol, and safety

| Direction | Loopback endpoint | Payload |
|---|---:|---|
| DCS to Python | `127.0.0.1:34390` | Versioned JSON ownship telemetry and command acknowledgement |
| Python to DCS | `127.0.0.1:34391` | Expiring axes, gear/brake/cockpit intent, session token, sequence, and arm bit |
| Python to overlay | `127.0.0.1:34392` | DCS-acknowledged authority heartbeat |
| Practice hook | `127.0.0.1:34393` | Offline single-player status and ticketed reset/pause/resume |

Mission directories, airfield surface scans, and tanker telemetry flow through
a read-only `dcs.log` relay polled on a dedicated background thread so disk I/O
never stalls the 20 Hz control loop. Every command expires after at most 0.25
simulation seconds; Lua retires a session token on disarm, expiry, clock reset,
or actuator failure.

See [SECURITY.md](SECURITY.md) for the security model and
[docs/adrs/README.md](docs/adrs/README.md) for architecture decision records.

## 7. Known risks and limitations

- `LoSetCommand` axis behavior can vary across DCS modules and input bindings;
  always verify in shadow mode first and recalibrate after module or binding
  changes.
- This project is intended strictly for local, offline single-player practice.
- Envelope guards and pattern terrain checks are not a general terrain- or
  collision-avoidance system.
- Offline simulators validate control logic, not full real-time DCS
  aerodynamics across every weight, weather, and airfield configuration.
- Any high-level LLM directive can still propose an unsuitable target; hard
  bounds reduce risk but do not make unattended operation safe.

Never leave an armed session unattended.
