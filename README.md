# DCS AI Pilot

DCS AI Pilot is a standalone Codex plugin and guarded bridge that lets Codex
direct an aircraft while deterministic local code flies it in DCS World. The
The normal mode targets stable airborne F-16C cruise. A separate guarded
profile copies the phase sequence and grading targets embedded in
`context/93rd-F16-LT-PG.miz` for an overhead-pattern landing.

It starts disarmed. Live MCP control requires the user to type the exact
confirmation phrase `ARM DCS AI PILOT` in every new flight session. The CLI
also offers a separate shadow mode that computes controls without applying
them.

## Design

```text
operator objective --> Codex --> seven MCP tools --> bounded flight/profile command
                                                     |
DCS --telemetry + trainer state--> deterministic controller (20 Hz) --> safety gate
 ^                                                                        |
 +-------------------------- localhost UDP <-- expiring command -----------+
                                      |
                                      +--> topmost DCS-ACK proof overlay
```

Codex never receives a raw-axis or cockpit-command tool. It can inspect flight
status; choose a true heading, MSL altitude, and indicated airspeed inside fixed
bounds; hold the current flight state; arm; or disarm. Python turns those
targets into pitch, roll, rudder, and throttle. The landing profile can also
request gear-down and wheel-brake states. An optional OpenAI Responses API
planner remains available for standalone CLI use.

This split is intentional: an API request can take seconds, while stable flight
control needs a predictable update every simulation frame.

## Current scope

- Airborne F-16C-first control, with aircraft-neutral telemetry and protocol
- Heading, altitude, and airspeed capture
- Offline point-mass simulator for safe controller development
- Bundled Codex plugin with status, directive, hold, arm, and disarm tools
- Persistent MCP flight session that keeps the 20 Hz loop alive between calls
- F16LT v0.3.0 runway/phase synchronization for the 93rd landing trainer
- Mission-only overhead-break, downwind, final-turn, final, flare, and rollout executor
- DCS-originated command acknowledgement and an always-on-top authority overlay
- Optional OpenAI high-level planner for standalone CLI use
- Localhost-only DCS `Export.lua` bridge at 20 Hz
- Shadow mode, target bounds, envelope overrides, command TTL, and Ctrl+C disarm
- Idempotent installer that preserves and backs up an existing `Export.lua`

Not implemented yet: startup, taxi, takeoff, general-purpose approaches, route
databases, terrain avoidance, vision, or formation flight. The landing executor
is deliberately limited to the supplied F16LT v0.3.0 trainer; it is not a
general DCS autoland.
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
| `prepare_93rd_landing_profile` | Prepare the trainer's current runway and overhead sequence without arming |
| `cancel_landing_profile` | Disarm and return to the normal conservative controller |
| `arm_flight_control` | Apply axes only after explicit user confirmation and envelope checks |
| `disarm_flight_control` | Immediately stop applying axes and latch disarmed |

The MCP process owns the sockets and runs the controller continuously; Codex
does not need to issue a tool call every frame. Normal arming is allowed only
with fresh F-16 telemetry at or above 1,000 m AGL and 160 kt, within 35 degrees
of level bank and between -15 and +20 degrees pitch. The prepared trainer
profile instead requires its exact initial gate: 1,000-2,500 ft AGL, at least
300 KCAS, and nearly wings-level. Its expanded bank/low-altitude envelope
exists only while the authoritative trainer state is fresh. A stale feed,
aircraft change, DCS time reset, envelope excursion, or controller/socket fault
latches the session disarmed. It will not re-arm itself.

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
texlua dcs/verify_mission_hook.lua dcs/DCSAIPilotMissionHook.lua
```

Verify that a real MCP client can start the stdio server, discover all seven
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
managed loader to `Scripts\Export.lua`, copies the bridge to
`Scripts\DCSAIPilot\DCSAIPilotExport.lua`, and installs the trainer-state hook
as `Scripts\Hooks\DCSAIPilotMissionHook.lua`. It does not replace other Tacview,
SRS, DCS-BIOS, or overlay callbacks. Any changed `Export.lua` is backed up first.

To target one profile or uninstall only this project's files:

```powershell
uv run python scripts/install_export.py --variant DCS
uv run python scripts/install_export.py --uninstall
```

Restart DCS after installing or updating either Lua file.

## 3. Run the control-authority overlay

Start the topmost overlay before or after DCS:

```powershell
uv run dcs-ai-pilot overlay
```

The display is green only for **CODEX CONTROL • DCS ACK**: the DCS Lua bridge
has applied a still-valid command from the same random controller session. It
is amber while Python is armed but has no matching DCS acknowledgement, red
while disarmed, and gray after a 1.2-second heartbeat timeout. The window shows
the trainer phase, live/target flight state, applied axes, session suffix, and
DCS command sequence. Drag it with the left mouse button; press `Esc` or
right-click to close it.

## 4. Enable the Codex MCP tools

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

## 5. Prepare the 93rd landing trainer

The `.miz` contains a grader, not a recorded successful control track. The
mission-only executor therefore copies the grader's own phase transitions and
reference gates:

| Phase | Copied movement target |
|---|---|
| Initial | Runway heading, 1,500 ft AGL, 300+ KCAS through a five-second arm dwell |
| Break | Overhead turn above 40° bank, decelerating toward 220 KCAS |
| Downwind | Reciprocal heading, 1.2 nm spacing, 1,500 ft AGL, 200 KCAS, gear down |
| Perch/final turn | Turn at the 45° bearing; capture 800 ft AGL, 45° bank, and about 11° AoA abeam |
| Final | Centerline, 2.5° glidepath, stable speed, flare below 50 ft AGL |
| Touchdown/rollout | Aim about 1,000 ft past threshold, aerobrake near 11°, lower the nose near 100 kt, then brake below 95 kt |

Load `93rd-F16-LT-PG.miz`, occupy an airborne F-16 slot, and let the trainer
select its initial runway. Ask Codex to show status, then prepare the 93rd
landing profile. Preparation remains disarmed and reports the exact runway,
trainer phase, runway-relative geometry, and prospective targets. Arm only
after verifying the overlay, axis signs, weather, fuel/loadout, and an
unobstructed single-player pattern.

The normal controller retains its calibrated 15-degree bank limit. The landing
profile's wider bank and below-1,000-m envelope cannot activate without fresh
F16LT v0.3.0 state and never re-arms after a fault.

## 6. Prove telemetry in shadow mode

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

## 7. Arm deterministic flight

Only after shadow telemetry looks correct:

```powershell
uv run dcs-ai-pilot run --heading 90 --altitude-ft 15000 --airspeed-kts 300 --arm
```

Press `Ctrl+C` to send a disarm packet and exit. Independently, each live command
expires after 0.25 simulation seconds. If Python stalls, disconnects, or stops
receiving fresh telemetry, the Lua bridge stops applying axes.

## 8. Let the OpenAI planner direct the flight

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
| DCS to Python | `127.0.0.1:34390` | Versioned JSON ownship/ack telemetry plus F16LT mission state |
| Python to DCS | `127.0.0.1:34391` | Expiring axes, gear/brake intent, session, sequence, and arm bit |
| Python to overlay | `127.0.0.1:34392` | DCS-acknowledged authority heartbeat |

Every socket is hard-bound to loopback. The bridge exports only ownship flight
state and ignores malformed, stale, expired, or out-of-order commands.

## Known risks and limitations

- `LoSetCommand` behavior can vary by DCS module and binding setup. Recalibrate
  after changing the module, input bindings, or exporter command signs.
- DCS servers can restrict exported state; this project is intended for local
  single-player practice.
- The envelope guard is not a terrain-avoidance or collision-avoidance system.
- The offline simulator validates control logic, not real F-16 dynamics.
- The 93rd profile reproduces the mission's gates, but its first live landing
  after any DCS/module update still requires supervised shadow calibration.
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
