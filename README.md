# DCS AI Pilot

DCS AI Pilot is a standalone, guarded bridge that lets an OpenAI model act as
the flight manager while deterministic local code flies the aircraft in DCS
World. The first milestone targets stable airborne F-16C cruise: heading,
altitude, and airspeed capture in an offline practice mission.

It starts in **shadow mode**. In shadow mode it reads telemetry and computes
controls, but the Lua bridge refuses to apply them. Live control requires an
explicit `--arm` every time.

## Design

```text
operator objective       OpenAI planner (slow, optional)
        |                         |
        +----------------> bounded flight directive
                                  |
DCS --telemetry--> deterministic controller (20 Hz) --> safety gate
 ^                                                        |
 +-------------- localhost UDP <-- expiring axis command -+
```

The model never receives a raw-axis or cockpit-command tool. It can only choose
a true heading, MSL altitude, and indicated airspeed inside fixed bounds. Python
turns those targets into pitch, roll, rudder, and throttle. The OpenAI planner
uses a forced, strict function call through the Responses API, following the
[official function-calling pattern](https://developers.openai.com/api/docs/guides/function-calling).

This split is intentional: an API request can take seconds, while stable flight
control needs a predictable update every simulation frame.

## Current scope

- Airborne F-16C-first control, with aircraft-neutral telemetry and protocol
- Heading, altitude, and airspeed capture
- Offline point-mass simulator for safe controller development
- Optional OpenAI high-level planner with a plain-language flight objective
- Localhost-only DCS `Export.lua` bridge at 20 Hz
- Shadow mode, target bounds, envelope overrides, command TTL, and Ctrl+C disarm
- Idempotent installer that preserves and backs up an existing `Export.lua`

Not implemented yet: startup, taxi, takeoff, approach, landing, route databases,
terrain avoidance, vision, cockpit switch operation, or formation flight.
Weapons, targeting, countermeasures, and multiplayer automation are explicitly
out of scope.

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

## 3. Prove telemetry in shadow mode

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

## 4. Arm deterministic flight

Only after shadow telemetry looks correct:

```powershell
uv run dcs-ai-pilot run --heading 90 --altitude-ft 15000 --airspeed-kts 300 --arm
```

Press `Ctrl+C` to send a disarm packet and exit. Independently, each live command
expires after 0.25 simulation seconds. If Python stalls, disconnects, or stops
receiving fresh telemetry, the Lua bridge stops applying axes.

## 5. Let the OpenAI planner direct the flight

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

- `LoSetCommand` behavior can vary by DCS module and binding setup. The F-16C
  axis directions and throttle range require a live calibration pass.
- DCS servers can restrict exported state; this project is intended for local
  single-player practice.
- The envelope guard is not a terrain-avoidance or collision-avoidance system.
- The offline simulator validates control logic, not real F-16 dynamics.
- An OpenAI model can propose a poor target. Hard bounds reduce that risk but do
  not make unattended operation safe.

Never leave an armed session unattended.
