# DCS AI Pilot

DCS AI Pilot is a standalone Codex plugin and guarded bridge that lets Codex
direct an aircraft while deterministic local code flies it in DCS World. The
first milestone targets stable airborne F-16C cruise: heading, altitude, and
airspeed capture in an offline practice mission.

It starts disarmed. Live MCP control requires the user to type the exact
confirmation phrase `ARM DCS AI PILOT` in every new flight session. The CLI
also offers a separate shadow mode that computes controls without applying
them.

## Design

```text
operator objective --> Codex --> five MCP tools --> bounded flight directive
                                                     |
DCS --telemetry--> persistent deterministic controller (20 Hz) --> safety gate
 ^                                                               |
 +--------------------- localhost UDP <-- expiring axis command --+
```

Codex never receives a raw-axis or cockpit-command tool. It can inspect flight
status; choose a true heading, MSL altitude, and indicated airspeed inside fixed
bounds; hold the current flight state; arm; or disarm. Python turns those
targets into pitch, roll, rudder, and throttle. An optional OpenAI Responses API
planner remains available for standalone CLI use.

This split is intentional: an API request can take seconds, while stable flight
control needs a predictable update every simulation frame.

## Current scope

- Airborne F-16C-first control, with aircraft-neutral telemetry and protocol
- Heading, altitude, and airspeed capture
- Offline point-mass simulator for safe controller development
- Bundled Codex plugin with status, directive, hold, arm, and disarm tools
- Persistent MCP flight session that keeps the 20 Hz loop alive between calls
- Optional OpenAI high-level planner for standalone CLI use
- Localhost-only DCS `Export.lua` bridge at 20 Hz
- Shadow mode, target bounds, envelope overrides, command TTL, and Ctrl+C disarm
- Idempotent installer that preserves and backs up an existing `Export.lua`

Not implemented yet: startup, taxi, takeoff, approach, landing, route databases,
terrain avoidance, vision, cockpit switch operation, or formation flight.
Weapons, targeting, countermeasures, and multiplayer automation are explicitly
out of scope.

## Can Codex actually fly it?

Yes—after the DCS export bridge and plugin are installed, a new Codex thread
can control stable airborne F-16 cruise through these tools:

| Tool | Effect |
|---|---|
| `get_flight_status` | Read telemetry, targets, axes, connection, and safety state |
| `set_flight_directive` | Set bounded heading, altitude, and airspeed targets |
| `hold_current_flight` | Capture the current heading, altitude, and airspeed |
| `arm_flight_control` | Apply axes only after explicit user confirmation and envelope checks |
| `disarm_flight_control` | Immediately stop applying axes and latch disarmed |

The MCP process owns the sockets and runs the controller continuously; Codex
does not need to issue a tool call every frame. Arming is allowed only with
fresh F-16 telemetry at or above 1,000 m AGL and 160 kt, within 35 degrees of
level bank and between -15 and +20 degrees pitch. A stale feed, aircraft change,
DCS time reset, or controller/socket fault latches the session disarmed. It
will not re-arm itself.

Start DCS in a safe, already-airborne single-player F-16 mission, then ask
Codex: `Show me the current DCS flight status.` Review the status before setting
a directive. Codex must not arm until you personally send the exact phrase
`ARM DCS AI PILOT`.

## 1. Run without DCS

Python 3.11+ and `uv` are recommended.

```powershell
uv sync
uv run dcs-ai-pilot demo --heading 90 --altitude-ft 15000 --airspeed-kts 300
uv run dcs-ai-pilot doctor
```

The demo starts near 9,800 ft on heading 000 and should converge toward the
requested targets. It is a controller smoke test, not an F-16 flight model.

Run the focused tests with:

```powershell
$env:PYTHONPATH = "src"
python -m unittest discover -s tests -v
```

When a Lua interpreter is available, verify the bridge callback and command
contract with:

```powershell
texlua dcs/verify_export.lua dcs/DCSAIPilotExport.lua
```

Verify that a real MCP client can start the stdio server, discover all five
tools, and call the status tool:

```powershell
uv run python scripts/probe_mcp.py
```

## 2. Install the DCS bridge

Close DCS first. Preview the exact profiles and files that would change:

```powershell
uv run python scripts/install_export.py --dry-run
```

Then install:

```powershell
uv run python scripts/install_export.py
```

The installer detects DCS profiles below `%USERPROFILE%\Saved Games`, appends a
managed loader to `Scripts\Export.lua`, and copies the bridge to
`Scripts\DCSAIPilot\DCSAIPilotExport.lua`. It does not replace other Tacview,
SRS, DCS-BIOS, or overlay callbacks. Any changed `Export.lua` is backed up first.

To target one profile or uninstall only this project's files:

```powershell
uv run python scripts/install_export.py --variant DCS
uv run python scripts/install_export.py --uninstall
```

## 3. Enable the Codex MCP tools

For a local checkout, register the already-built virtual-environment launcher
directly with Codex. This gives the desktop app, CLI, and IDE extension the same
stdio MCP configuration:

```powershell
uv sync
$pilotMcp = Join-Path (Resolve-Path .).Path ".venv\Scripts\dcs-ai-pilot-mcp.exe"
codex mcp add dcs-ai-pilot -- $pilotMcp
codex mcp list
```

Codex CLI `0.147.0` can retain a removed defer-all-tools flag while its tool
search function is unavailable. Disable that stale compatibility flag if this
version does not expose the DCS tools:

```powershell
codex features disable tool_search_always_defer_mcp_tools
```

Restart the Codex desktop app and open a new thread, then ask for the current
DCS flight status. The repository also contains plugin packaging manifests,
but do not install the plugin and direct MCP registration simultaneously: each
would launch a server competing for telemetry port `34390`. The MCP session and
standalone CLI likewise cannot run at the same time.

## 4. Prove telemetry in shadow mode

Start a simple single-player mission already airborne, in clear weather, above
10,000 ft and near 300 kt. Then run:

```powershell
uv run dcs-ai-pilot run --heading 90 --altitude-ft 15000 --airspeed-kts 300
```

The console should show live aircraft state, target state, and computed axes
prefixed with `SHADOW`. Nothing is applied to DCS.

Before live control, be ready to pause DCS and keep the aircraft high enough to
recover manually. Some modules or bindings can reverse an exported axis. If the
shadow/live response is reversed, stop immediately and adjust the documented
sign constants near the top of `dcs/DCSAIPilotExport.lua`.

## 5. Arm deterministic flight

Only after shadow telemetry looks correct:

```powershell
uv run dcs-ai-pilot run --heading 90 --altitude-ft 15000 --airspeed-kts 300 --arm
```

Press `Ctrl+C` to send a disarm packet and exit. Independently, each live command
expires after 0.25 simulation seconds. If Python stalls, disconnects, or stops
receiving fresh telemetry, the Lua bridge stops applying axes.

## 6. Let the OpenAI planner direct the flight

Install the optional SDK and set an API key in the process environment:

```powershell
uv sync --extra openai
$env:OPENAI_API_KEY = "your-api-key"
```

Start in shadow mode:

```powershell
uv run dcs-ai-pilot run `
  --planner openai `
  --objective "Maintain a gentle left-hand orbit while holding 15000 ft and 300 kt" `
  --heading 90 --altitude-ft 15000 --airspeed-kts 300
```

Add `--arm` only after reviewing the proposed `Planner directive` lines. The
default model is configurable with `--model` or `OPENAI_MODEL`.

## Ports and protocol

| Direction | UDP endpoint | Payload |
|---|---:|---|
| DCS to Python | `127.0.0.1:34390` | Versioned JSON ownship telemetry |
| Python to DCS | `127.0.0.1:34391` | Compact versioned axis command with session, sequence, arm bit, and DCS-time expiry |

Both sockets are hard-bound to loopback. The bridge exports only ownship flight
state and ignores malformed, stale, expired, or out-of-order commands.

## Known risks and limitations

- `LoSetCommand` behavior can vary by DCS module and binding setup. Recalibrate
  after changing the module, input bindings, or exporter command signs.
- DCS servers can restrict exported state; this project is intended for local
  single-player practice.
- The envelope guard is not a terrain-avoidance or collision-avoidance system.
- The offline simulator validates control logic, not real F-16 dynamics.
- An OpenAI model can propose a poor target. Hard bounds reduce that risk but do
  not make unattended operation safe.

Never leave an armed session unattended.

## Live calibration record

On 2026-08-07, the guarded MCP path was tested in the DCS Open Beta F-16C_50
in a local airborne mission. Weather and loadout were not captured. A stable
hold at roughly 14,800 ft MSL and 343 kt verified pitch and roll command signs:
positive pitch was nose-up and negative roll produced left bank. Throttle
response used the documented inverted DCS export axis. The eight-second hold
kept heading at 119 degrees and altitude within 27 ft, with no telemetry or
controller errors.

The first 25-degree left-turn calibration began around 15,700 ft MSL and 440 kt.
The original roll command reached -0.61 and produced 35.6 degrees of left bank
in under one second, so the external monitor aborted and disarmed. The calibrated
controller now resets shadow state at arm, limits normal roll commands to 0.18,
targets at most 15 degrees of bank, adds roll-rate damping, and automatically
latches disarmed outside the arming envelope. Repeat live validation must begin
with a small turn from stable, manually recoverable flight.

The tuned follow-up was flown near 6,200 ft MSL, 5,200-5,600 ft AGL, and
556-557 kt. A left command changed heading by 7.4 degrees before its conservative
75-second settle timer, with 4.8 degrees maximum bank. The return-right command
changed heading by 7.0 degrees into its 3-degree completion tolerance, with
4.7 degrees maximum bank. Altitude stayed within 40 ft, airspeed stayed within
1 kt, telemetry remained fresh, and both legs disarmed without a control fault.
