# DCS AI Pilot

DCS AI Pilot is a standalone MCP server and guarded bridge that lets any
MCP-compatible LLM or coding harness direct an aircraft while deterministic
local code flies it in DCS World. The
normal mode targets stable airborne F-16C cruise. The airport landing action
selects exact live DCS runway geometry on the current terrain, flies to a stabilized
overhead initial, and then uses the phase sequence and grading targets extracted
by `../add_f16_landing_overlay.py`. It works in an unmodified mission and does
not require a grading-overlay `.miz`.

It starts disarmed. Every new arm action requires the exact confirmation phrase
`ARM DCS AI PILOT`. The landing panel combines runway selection, preparation,
and arming in one button press after that confirmation. MCP and CLI control
use the same guarded session; preparation and shadow mode do not apply controls.

## Design

```text
operator objective --> LLM / coding harness --> MCP tools --> bounded flight/profile command
                                                                            |
                                                                            v
DCS -- UDP telemetry + exact external-hook log relay ---------> deterministic controller
 ^                                                                                 |
 +---------------- localhost UDP <-- expiring command <-- safety gate -------------+
                                      |
                                      +--> topmost DCS-ACK proof overlay
```

The LLM never receives a raw-axis or cockpit-command tool. It can inspect flight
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
- Standard stdio MCP server with status, directive, hold, arm, and disarm tools
  for any MCP-compatible LLM or coding harness
- Persistent MCP flight session that keeps the 20 Hz loop alive between calls
- Local airport/runway selector and a single `land_at_airport` MCP action
- Bundled decoded Persian Gulf map with 30 named airfields, exact DCS-local
  coordinate fit, and a coarse 1,024 m terrain-class context grid
- No-`.miz` live `Airbase:getRunways()` catalogue with threshold, heading,
  dimensions, surface elevation, slope, bearing, and ownship-relative geometry
- Terrain-independent runway recovery; the bundled Persian Gulf map is optional context
- Guarded recovery to a five-NM initial followed by runway alignment at the
  overlay's exact 1,500-ft/320-KCAS overhead entry
- F16LT v0.3.0 runway/phase synchronization for the 93rd landing trainer
- Exact no-`.miz` structured `dcs.log` relay for builds that discard cross-state returns
- Threshold-origin, dimension-aware runway context in every prepared landing status
- Overhead-break, downwind, final-turn, final, flare, and rollout executor with
  an export-telemetry phase mirror when F16LT is not present in the mission
- DCS-originated command acknowledgement and an always-on-top authority overlay
- Optional OpenAI high-level planner for standalone CLI use
- Localhost-only DCS `Export.lua` bridge at 20 Hz
- Shadow mode, target bounds, envelope overrides, command TTL, and Ctrl+C disarm
- Measured DCS model-time interlock that permits MCP live control only near 1x
- Idempotent installer that preserves and backs up an existing `Export.lua`

Not implemented yet: startup, taxi, takeoff, instrument approaches, terrain
avoidance, vision, or formation flight. The decoded splatmap reports terrain
class, not forward obstacle height, so current DCS AGL remains a safety input
and the recovery is not a terrain-avoidance route planner. The landing executor
is an F-16 overhead-pattern controller, not a general DCS autoland.
Weapons, targeting, countermeasures, and multiplayer automation are explicitly
out of scope.

## Can an LLM actually fly it?

Yes—after the DCS export bridge and MCP server are configured, any
MCP-compatible LLM or coding harness session can control stable airborne F-16
cruise through these tools:

| Tool | Effect |
|---|---|
| `get_flight_status` | Read telemetry, targets, axes, connection, and safety state |
| `get_practice_status` | Read offline mission, pause, loading, and reset state without starting flight control |
| `control_practice_mission` | Disarm and reset, pause, or resume the current offline practice mission |
| `set_flight_directive` | Set bounded heading, altitude, and airspeed targets |
| `hold_current_flight` | Capture the current heading, altitude, and airspeed |
| `prepare_93rd_landing_profile` | Prepare the trainer's current runway and overhead sequence without arming |
| `prepare_overhead_recovery` | Select a nearby live DCS runway and prepare recovery to its five-NM initial and overhead pattern without arming |
| `land_at_airport` | Select a live runway, prepare recovery, and arm atomically with the exact confirmation phrase |
| `cancel_landing_profile` | Disarm and return to the normal conservative controller |
| `arm_flight_control` | Apply axes only after explicit user confirmation and envelope checks |
| `disarm_flight_control` | Immediately stop applying axes and latch disarmed |

The MCP process owns the sockets and runs the controller continuously; the LLM
does not need to issue a tool call every frame. Normal arming is allowed only
with fresh F-16 telemetry at or above 1,000 m AGL and 160 kt, within 35 degrees
of level bank and between -15 and +20 degrees pitch. The prepared trainer
profile instead requires its exact initial gate: 1,000-2,500 ft AGL, at least
300 KCAS, and nearly wings-level. The runway-recovery profile requires 3,000 ft
AGL while en route and at least 1,000 ft AGL on arrival/initial. Its expanded
bank/low-altitude envelope exists only while the live runway state is fresh. A stale feed,
aircraft change, DCS time reset, envelope excursion, or controller/socket fault
latches the session disarmed. It will not re-arm itself.

Start DCS in a safe, already-airborne single-player F-16 mission, then ask
your assistant: `Show me the current DCS flight status.` Review the status before
setting a directive. The assistant must not arm until you personally send the
exact phrase `ARM DCS AI PILOT`.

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
texlua dcs/verify_practice_hook.lua dcs/DCSAIPilotPracticeHook.lua
```

Verify that a real MCP client can start the stdio server, discover all eleven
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
The generic runway catalogue needs no mission edits and no F16LT script. It
does require the narrow user-hook/mission permission stanza: merge
[`dcs/dcs_ai_pilot_autoexec.cfg`](dcs/dcs_ai_pilot_autoexec.cfg) into that DCS
profile's `Config\autoexec.cfg` before restarting DCS. The same stanza enables
optional live F16LT state.

To target one profile or uninstall only this project's files:

```powershell
uv run python scripts/install_export.py --variant DCS
uv run python scripts/install_export.py --uninstall
```

Restart DCS after installing or updating either Lua file.

### Iterate without manually resetting each attempt

The practice hook lets an LLM or coding harness restore the current offline mission's starting
conditions and leave it paused while revising the Python controller. Install it
once into the DCS profile you use; for an existing bridge installation:

```powershell
uv run python scripts/install_export.py --variant DCS.openbeta --practice-only --dry-run
uv run python scripts/install_export.py --variant DCS.openbeta --practice-only
```

Start or restart DCS once to load the new hook, then load an airborne F-16
single-player practice mission. The commands are:

```powershell
uv run dcs-ai-pilot practice status
uv run dcs-ai-pilot practice reset
uv run dcs-ai-pilot practice resume
uv run dcs-ai-pilot practice pause
```

`reset` discards the current attempt, invokes DCS's native Fly Again action, and
waits for a new mission generation with a confirmed pause. This restores the
mission's original start, not an arbitrary mid-flight checkpoint. `resume`
restores the selected F-16 client slot, requests the single-player Fly action,
and waits for the cockpit to exist before reporting success. Slot selection and
spawn can complete on separate frames. A missing slot or a ten-second spawn
timeout leaves the attempt failed and paused; the hook never guesses another
slot. Select the starting F-16 once before the first reset.
After resuming, wait for fresh, controllable F-16 telemetry, runway geometry, and
measured 1x timing before preparing or arming another attempt. Export heartbeats
without an occupied aircraft do not satisfy the runner's readiness check.

The CLI owns the flight session during mutations. If the MCP server or landing
panel already owns it, use the MCP `control_practice_mission` tool instead of
launching a competing controller. `get_practice_status` is read-only and uses a
separate port, so it also works without fresh export telemetry while paused.

For a supervised landing attempt that resets after an unsuccessful outcome:

```powershell
uv run python scripts/live_al_dhafra_landing.py --arm --confirmation "ARM DCS AI PILOT" --airbase "Al Dhafra" --runway "13" --reset-after
```

For the verified Windows slot-1 Al Dhafra workflow, start with the F-16 paused
and use the foreground runner from the repository root:

```powershell
.\scripts\run_f16_practice.ps1 -DcsProcessId (Get-Process DCS).Id -Confirmation "ARM DCS AI PILOT"
```

This runs one attempt with the current Python source. An unsuccessful attempt
resets the mission, restores slot 1, dismisses the leftover native role dialog,
and returns the cockpit paused and disarmed. A completed landing stays parked
and paused for verification. It also accepts the paused
`reset_state=ready` state between attempts. Keep DCS in the foreground during
flight. An existing MCP or panel controller must first release the telemetry
port; the runner refuses competing ownership before resuming. The Python
runner's `--resume-before` option performs resume/readiness/arming locally,
so tool-approval latency does not leave the low airborne spawn uncontrolled.
It pauses on exit, including a rejected start, and never retries arming.

The PowerShell cockpit helper is specific to the verified native single-player
F-16 slot-1 workflow. It validates the DCS process, foreground window, offline
mission, saved slot, and actual restored aircraft before sending one Escape
key; a finally block requests pause. It has no axis or arming commands.

The runner saves the terminal flight status in `logs/live_landing_status.ndjson`,
then emits `RESET_READY` only after the fresh paused mission is confirmed. Reset
failure produces `RESET_FAILED` and a nonzero exit code. Shadow checks, rejected
arming, and Ctrl+C do not trigger automatic resets. Each invocation loads the
current Python source, so the CLI workflow can run revised code without
restarting DCS or the chat. A running MCP process must be restarted to load
Python source changes; its tools do not hot-reload controller classes.

Every session lifecycle mutation clears prepared profiles and disarms under
the session lock. It never re-arms; each runner invocation requires the exact
`ARM DCS AI PILOT` phrase and the existing airborne checks. The hook
accepts only localhost requests on UDP `34393`, only for a loaded single-player
mission, and uses one-use status tickets that expire after one real-time second.
It refuses multiplayer and track playback and accepts no mission paths or Lua
code from clients. Lost reset acknowledgements are reported as uncertain rather
than automatically sending another reset.

The implementation follows the installed DCS `API/Sim_ControlAPI.md` and the
native single-player `InstantActionMissionEnd`/`BriefingDialog` actions. Offline
Python transport/session tests and `verify_practice_hook.lua` cover the lifecycle.
Protocol version 2 adds the selected/saved slot and actual aircraft presence to
status, and a `resuming` state. Updating from version 1 requires a DCS restart;
an old running hook cannot serve the new protocol. The live checks below verify
restart and slot restoration, including the Windows dialog cleanup.
Record aircraft, mission weather/loadout,
starting altitude/airspeed, and axis calibration with each live trial.

The first supervised reset check on 2026-09-05 used F-16C_50 in
`93rd-F16-LT-PG-v1-20260807-230011.miz`, Al Dhafra RWY 13, left traffic.
Preparation ran disarmed before an explicitly authorized takeover at 2,219 ft
AGL, 434.7 KCAS, heading 127.7 degrees, and measured 0.999x simulation timing.
The installed pitch/roll/rudder signs were +1/+1/+1. The mission file specifies
zero wind and ground turbulence, 20 C, cloud preset `Preset2` at 2,500 m,
80-km visibility, and disabled fog/dust. All nine F-16 client slots have the same
fuel value (1625) and pylon configuration; exact CLSIDs are saved in the attempt
record because the selected client slot and any live payload changes were not
independently observed.

DCS acknowledged control in `CLOSED_BREAK_ENTRY`. The trainer subsequently
returned to `SEARCH` with no selected runway, and the existing runway interlock
latched the controller disarmed. This was an aborted attempt, not a completed
landing. With disarm confirmed, the practice hook restored mission generation
1 to 2 and reported `reset_state=ready`, `paused=true`, and `offline=true`.
A later read showed the same generation running again; whether DCS or operator
input released the pause was not established. Mission restart is verified;
persistent pause and automatic single-player spawn still need separate checks.
The flight snapshots and mission-file conditions are recorded locally under
`logs/practice_attempt_2026-09-05T20-25-49-038Z.json`.

A subsequent disarmed check restored generation 2 to 3, then resumed with the
version 1 hook. DCS produced heartbeats for over 17 simulated seconds with no
occupied aircraft: calling `spawnPlayer()` alone did not restore a Client slot.
The mission was paused again without arming. Version 2 saves the selected slot
before restart and restores it using the same `setPlayerUnit()` action as DCS's
native role dialog before requesting Fly. Offline tests exercise delayed slot
selection, delayed/missing aircraft, changed slots, and cancellation by pause.
The next live check verified version 2 restoring slot `1` (`F16-1-1`) after a
generation 1-to-2 restart. Fresh F-16 telemetry appeared at model time 0.974 s,
1,733 ft AGL, 423.3 KCAS, and measured 1.017x timing, with control disarmed.
The trainer was still loading, so shadow preparation correctly refused without
a selected runway. The runner now also waits for a populated runway catalogue
or selected trainer runway, rather than treating an empty mission heartbeat as
ready. A later read found simulation resumed and the slot empty; DCS logged a
player/unit exit at 21:24:08.850 UTC. The source of that change is unconfirmed,
so stable pause/slot persistence remains unverified. The check is recorded in
`logs/practice_v2_check_2026-09-05T21-27-26-937Z.json`.
No completed live training campaign has been verified.

The follow-up check with the cockpit left paused verified ten seconds of
continuous pause and slot-1 occupancy, plus successful disarmed RWY 13 recovery
preparation. A fresh reset then exposed a startup timing problem: at model time
1.113 s, the aircraft was at 1,729 ft AGL and descending at 1,652 fpm with no
runway feed; at 2.143 s, descent reached 2,427 fpm while the runway feed was still
empty. No arm request was sent. Practice hook revision 3 (still wire protocol 2)
now advances the empty mission to three seconds before selecting and spawning
the saved aircraft, allowing mission-start scripts to initialize first. Warm-up
shares the existing ten-second completion watchdog and pauses on timeout. This
startup change is covered by Lua tests and requires a DCS restart to load.
Its live check produced eight runway entries at model time 3.343 s, before the
first inspected F-16 sample at 4.110 s (1,729 ft AGL, 424.1 KCAS, -1,645 fpm).
Native dialog tables were unavailable to the isolated hook in this DCS build,
so its optional `hide()` calls did not remove the role dialog. The bounded
Windows helper closes it with Escape immediately after verified restoration
and pauses again; the native Back action must not be used because it clears
the slot. This restored a clear paused cockpit at model time 3.498 s,
1,741 ft AGL, 420.6 KCAS and -619 fpm.

The subsequent local calibration runs used the same mission, weather, loadout,
runway and +1/+1/+1 axis signs. A delayed MCP arm request arrived about 9.6
simulated seconds after its safe preflight sample and immediately tripped the
descent guard. Arming now checks that descent limit before granting authority.
Local `--resume-before` startup removed this gap. A background-window run
stopped at a measured 0.56x; keeping DCS foreground restored normal 1x timing.

The first acknowledged foreground run exposed a startup pitch oscillation,
ending at -2,593 fpm after 4.6 seconds of control. Recovery-only pitch-rate
damping reduced the next run's initial sink to about 300 fpm and allowed the
break, downwind, and final turn. That run commanded a go-around at approximately
482 ft AGL because centerline error exceeded the existing approach gate. It
then reached the 3,000-ft circuit guard while still climbing near 4,800 fpm.
The go-around's climb-rate limiter had skipped its level-off branch; level-off
now runs alongside the limiter and has a closed-loop offline regression.
The repeat on 2026-09-05 at 23:00 UTC verified a stabilized go-around handoff
at 1,418 ft AGL, +430 fpm, 238.5 KCAS and approximately 10 degrees bank. The
Windows runner then reset to generation 9, restored slot 1 and returned it
paused with no role dialog. The next candidate added bounded final-turn trim:
maximum altitude deficit improved from 127.4 to 108.2 ft, but centerline error
at the 500-ft go-around gate increased from 494 to 527 m. That candidate was
not retained. Its go-around also stabilized and the runner restored generation
10 to the paused occupied F-16 cockpit. Six local calibration attempts are
summarized in `logs/training_results_2026-09-05.json`; mission conditions and
the preceding shadow/MCP checks are in `logs/training_session_2026-09-05.json`.
These are supervised calibration iterations, not evidence of a completed
landing or a fully trained policy. Full records are appended to
`logs/live_landing_status.ndjson`, with per-run PowerShell output in
`logs/f16_attempt_*.log`.

Further goal-driven iterations record compact 10-Hz samples in
`logs/live_landing_trace.ndjson`. Rate-error trim reduced the 500-ft centerline
miss from 494 to 348 m. Using the qualified 205-KCAS target with unknown weight
then reached `FINAL`, but still went around with a 305-m centerline overshoot.
That trace exposed unnecessary bank unloading below 9 degrees AoA even while
the descent remained shallow. Low-AoA unloading now also requires at least
1,500 fpm sink; the earlier rapid-sink regression remains covered. The fitted
offline lift model was revised after the higher-speed flight contradicted its
initial constant-AoA response assumption. Those early passes ended in go-arounds.

Two later startups reached the descent guard because the initial 0.8/s pitch
ramp built lift too slowly. Recovery pitch slew is now 1.5/s with the existing
rate damping and envelope guards. The Windows restoration helper pauses in
the same process immediately after native cockpit restoration, before its
Escape-key dwell. These changes do not automatically re-arm a failed attempt.

Later traces identified fullscreen minimization freezes during app switching.
DCS was restarted in windowed mode after backing up its graphics options;
a new disarmed shadow pass verified 1.013x timing under the same F-16 mission,
weather, loadout, and axis signs. The timing guard remains unchanged. The
Windows run/restore helpers share a verified focus method when AppActivate
alone cannot bring DCS forward.

The final turn now uses the measured horizontal flight path for its radius and
altitude schedule. The recorded nose heading led ground track by 8--11 degrees
in bank; correcting this reduced bank at final entry from 51.8 to 28.9 degrees.
The 25-degree gate still rejected that pass. The next correction leads rollout
from measured time to the exact F16LT crossing gate and caps final-phase bank
commands at 20 degrees below 500 ft. Short measured-state replays cover both
changes.

The supervised run on 2026-09-06 in
`logs/f16_attempt_20260906_192736.log` completed the overhead, touchdown, and
rollout below the controller's 1-kt stop threshold on Al Dhafra runway 13.
At a recorded 0.9 kt, the aircraft finished 3,335.2 m along the 3,475.8-m runway, 9.8 m left of
centerline, with 140.6 m remaining. The runner disarmed and paused the occupied
aircraft in generation 10 without resetting the completed flight. Cockpit
images and the verified result are saved in
`logs/f16_landing_20260906_192736_result.json`. The grader recorded touchdown
about 184 ft before its threshold, outside the ideal touchdown zone; this run
demonstrates the full stop in the recorded practice configuration.

Final-speed adaptation now stays within 9 kt of the aircraft's response while
retaining the 10-kt overspeed guard. Local weight estimates require two seconds
of settled motion, and aft rollout pitch stays released through a rebound.
After live F16LT debrief, a confirmed ground rollout can finish for up to
60 model seconds with fresh matching mission data and the same physical runway
in the nearby catalogue. Either directional threshold can identify that
pavement; another parallel runway is rejected. The airborne arming envelope,
fault disarm, and command expiry remain enforced. All 159 unit tests, Ruff,
and a replay of the captured debrief/reset packets passed before the live run.

## 3. Control-authority overlay

The MCP server automatically starts and supervises the topmost overlay on its
first real tool call. To opt out, set `DCS_AI_PILOT_AUTO_OVERLAY=0`. You can
also start it manually before or after DCS:

```powershell
uv run dcs-ai-pilot overlay
```

The display is green only for **AI PILOT ACTIVE - FLYING THE AIRCRAFT**: the DCS
Lua bridge has applied a still-valid command from the same random controller
session. It is amber while Python is armed but has no matching DCS
acknowledgement, red while disarmed, and gray after a 1.2-second heartbeat
timeout. The window shows
the trainer phase, live/target flight state, applied axes, session suffix, and
DCS command sequence. Drag it with the left mouse button; press `Esc` or
right-click to close it.

## 4. Enable the MCP tools

DCS AI Pilot exposes a standard stdio MCP server (`dcs-ai-pilot-mcp`) that works
with any MCP-compatible LLM client or coding harness (such as Claude Code,
Cursor, VS Code, Windsurf, or CLI agents).

The repository root already includes a ready-to-use `.mcp.json` configuration
using `uv`:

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

Alternatively, after syncing the local environment, register the built
virtual-environment launcher directly with your MCP client or coding harness:

```powershell
uv sync
$pilotMcp = Join-Path (Resolve-Path .).Path ".venv\Scripts\dcs-ai-pilot-mcp.exe"
```

Reload or restart your MCP client, open a new session, and ask for the current
DCS flight status. Do not register multiple DCS AI Pilot MCP server entries
simultaneously, and do not run the MCP server and standalone CLI at the same
time: each would launch a process competing for telemetry port `34390`.

## 5. Land at an airport

After installing the bridge and starting an airborne F-16 in a local practice
mission, open the landing panel:

```powershell
uv run dcs-ai-pilot land
```

Choose a live airport and runway, or leave both fields blank for the nearest
directional runway threshold. Select left or right traffic, type
`ARM DCS AI PILOT`, and press **Land at airport**. That action selects the
geometry, prepares the recovery, checks the airborne envelope, and arms the
controller together. The panel shows the flight stage and turns green only
when DCS acknowledges applied control. **Disarm — take control** or closing
the panel releases control. A fault consumes the authorization; another landing
requires the phrase again.

The panel owns the flight session. Close another running AI Pilot CLI or MCP
session before using it. Through MCP, `land_at_airport` performs the same
action using the same phrase. `prepare_overhead_recovery` remains available
for inspecting the proposed recovery while disarmed.

Runway selection uses live geometry without an airport whitelist or a bundled
map requirement. The current aircraft profile is still the F-16C. Nearest
selection does not assess wind, runway stopping distance, or approach obstacles;
terrain-independent geometry is not proof of a successful landing at every
airport. Start new airport validation in shadow mode.

The Saved Games hook enumerates airbases and directional runways through DCS's
own `Airbase:getRunways()` API. `prepare_overhead_recovery` selects a requested
nearby airbase/runway, or the nearest directional threshold when either value
is left empty. It first targets a point five NM before the threshold, captures
the runway centerline at 1,500 ft AGL and 320 KCAS, and then hands control to
the same deterministic overhead-break executor described below. A matching
live F16LT v0.3.0 phase is authoritative when present; otherwise the controller
mirrors the embedded phase gates using DCS's live airborne/contact observation,
with an export-telemetry contact proxy when that observation is unavailable. Neither path
opens, rewrites, or replaces the active `.miz`.

`get_flight_status` also reports ownship DCS-local coordinates, coarse decoded
terrain class, five nearest mapped airfields, nearby live runways, bearing and
distance to each threshold, and the selected runway's full threshold-origin
frame. The bundled map is generated from the installed Persian Gulf clipmaps,
RN5 airfield references, and 101 `beacons.lua` control points (under 0.1 m fit
error in the generated artifact):

```powershell
Push-Location ..
uv run python dcs-ai-pilot/scripts/build_theater_map.py
Pop-Location
```

RN5 `runway_*` material classes are never treated as runway identity or flight
geometry. Live DCS runway data is authoritative; the decoded map is location
context only.

### Exact overlay pattern

The `.miz` contains a grader, not a recorded successful control track. The
mission-only executor therefore copies the grader's own phase transitions and
reference gates:

| Transition | Exact embedded v0.3.0 predicate | Movement target |
|---|---|---|
| Arm → Initial | Five valid seconds in the ±0.5 nm corridor, track within 5°, heading within 20°, 1,000–2,500 ft AGL, 300+ KCAS, Mach ≤1, and ±1,500 fpm | Runway heading and 1,500 ft AGL |
| Initial → Break | Heading change >5° **and** bank >40° | Deterministic selected traffic side; grader's one-G-per-100-KCAS bank reference; decelerate toward 220 KCAS |
| Break → Downwind | Bank <30° continuously for 0.4 s | Reciprocal heading, 1.2 nm spacing, 1,500 ft AGL, 200 KCAS, gear down |
| Downwind → Perch | `along <= -abs(lateral)` and spacing >300 m | The grader's 45° threshold-bearing perch; no fixed-distance substitute |
| Perch → Final turn | Bank >20° while descending | Capture 800 ft AGL, 45° bank, and about 11° AoA at 90° off runway heading |
| Final turn → Final | Inside 2.5 nm and either lineup <0.6°, or lineup <3.2° with bank <5° | Cross/capture centerline without rolling parallel while displaced |
| Final → Short final | At or below 150 ft AGL | Hold centerline and 2.5° glidepath; begin the landing flare below 50 ft |
| Touchdown → Rollout | Confirmed weight-on-wheels; rollout starts after 1 s | Touch down 850–1,150 ft past threshold for full credit, aerobrake near 11°, nose down near 100 kt, brake below 95 kt |

The export-only fallback requires a sustained on-runway contact signature.
Its contact latch releases on a bounce or a DCS model-time reset. Lift-off
above 20 ft during touchdown or rollout commands a go-around. The grader's
debrief can begin while the aircraft is still moving, so braking continues
until ground speed is at most 1 kt before the session reports completion.

F16LT labels `DOWNWIND` as soon as break bank remains below 30 degrees; that
label does not mean reciprocal heading has already been captured. The landing
executor therefore retains up to 45 degrees of break-rollout authority, with a
six-degree traffic-side heading lead, until the aircraft is within eight
degrees of reciprocal. In the final turn it derives a tangent turn radius from
live speed, runway-relative spacing, and runway width, then uses a landing-only
3.0 heading-to-bank gain to finish heading capture. Signed lineup correction
reverses immediately after crossing centerline. On final, a 3.5-gain
position-and-drift controller looks ahead toward the 1,000-ft aiming point;
unlike threshold-angle-only guidance, it remains defined after threshold
crossing and settles both centerline position and lateral drift before contact.

The Saved Games runtime hook passes the trainer's actual
usable and physical runway lengths, width, calibrated threshold
offset/elevation, departure-end elevation, and estimated landing weight. Live
status and prepared-profile guidance convert
ownship position and velocity into the same threshold-origin frame used by the
grader. It injects only a read-only logger into the already-running Lua state;
it never opens, rewrites, or replaces the mission archive. Status and guidance report
signed along-runway distance, centerline error in meters and runway widths,
pavement-edge clearance, runway progress, local runway height, track/drift,
2.5-degree path height error, perch-gate margin, and position relative to the
850-1,150 ft ideal touchdown zone. This is live mission geometry, not a static
airport-name lookup. The relay is read-only structured output in DCS's existing
log; ownship telemetry and every control command remain on the localhost UDP
bridge. This preserves the restricted DCS scripting configuration on builds
that execute cross-state calls but discard their returned value.

### Human landing reference

`Test_data/Passes-20260807.zip` contains the grader's runway-relative debriefs,
which are a better control-learning input than reconstructing runway geometry
from latitude/longitude alone. The Tacview archive is also audited for source
identity and trajectory coverage. Rebuild and verify the bundled deterministic
reference with:

```powershell
uv run python scripts/analyze_human_landings.py --verify
```

The filter is applied before qualification or statistics: all identities tagged
`WAZE` are excluded. Of 42 reports, four are excluded by that rule, 38 remain
eligible, and 13 non-excluded passes scoring at least 80 are used for aggregate
technique ranges. The raw audit retains 68,373 transform samples from 29
non-excluded F-16 trajectory objects and rejects 24,676 samples from 19 excluded
objects. Archive SHA-256 values and the resulting distributions are stored in
`src/dcs_ai_pilot/human_landing_reference.json`.

Human aggregates never replace the overlay's exact targets. They refine only
values the grader permits or leaves referential: the 860-ft qualified median is
bounded inside the exact 700-900 ft final-turn ideal window, and the qualified
168-205 KCAS final-rollout range bounds fallback energy control. Whenever the
grader supplies landing weight, the controller instead uses the trainer's exact
F-16 schedule (145 KCAS at 11 degrees AoA for 20,000 lb, scaled by square root
of weight) and its weight-adjusted aerobrake nose-down threshold. The 1.20-nm
downwind, 2.5-degree glidepath, 1,000-ft aiming point, 13-degree touchdown AoA,
and 11-degree aerobrake target remain authoritative.

Recorded-state regressions also use the qualified distribution as a safety
envelope without turning it into a new target. In particular, a replay of the
live break transition must remain inside the widest qualified non-WAZE
downwind rollout (1.33 NM), and the recorded final-turn centerline crossing at
28 degrees short must still command turn continuation rather than rollout. A
separate read-only Tacview final-turn sink audit excludes `WAZE` before
statistics; its non-excluded 90th and 95th percentiles are 2,643 and 3,131 fpm.
Those observations support a 3,150-fpm `FINAL_TURN`-only safety envelope while
all other airborne phases retain the 2,360-fpm limit.

Load a normal, unmodified single-player mission on the desired terrain and occupy an
airborne F-16 slot. No `-grading-overlay.miz` copy and no change to the active
mission are required. Ask your assistant to show status, then prepare an overhead
recovery for the desired nearby airport/runway. If the normal unmodified
`../context/93rd-F16-LT-PG.miz` is loaded, the hook also adopts its live trainer
phase and selected runway automatically; `prepare_93rd_landing_profile` remains
available for that trainer-specific entry.
Preparation remains disarmed and reports the exact runway, trainer phase,
runway-relative geometry, and prospective targets. Arm only after verifying the
overlay, axis signs, weather, fuel/loadout, and an unobstructed single-player
pattern.

The normal controller retains its calibrated 15-degree bank limit. The landing
profile's wider bank and below-1,000-m envelope cannot activate without fresh
runway state and never re-arms after a fault.

The legacy script name is retained for existing workflows, but it now selects
from the live runway catalogue and uses the same landing action as the panel:

```powershell
uv run python scripts/live_al_dhafra_landing.py
uv run python scripts/live_al_dhafra_landing.py --arm --confirmation "ARM DCS AI PILOT"
```

Use `--airbase`, `--runway`, and `--traffic-side` to select a specific pattern.
Without `--arm` it only prepares and reports the recovery. Fresh live runway
geometry is required; there is no hardcoded Al Dhafra geometry fallback.

Below 500 ft AGL the executor also applies tiered stabilized-approach gates for
centerline error, heading, bank, and speed. A geometrically converging
`PERCH`/`FINAL_TURN` intercept gets a bounded 35-degree-heading/55-degree-bank
transition window only between 300 and 500 ft, matching F16LT's later exact
final-entry gate; the tighter 300-ft and 150-ft limits are unchanged. A
violation latches a wings-level go-around. The controller reduces power and
pitch to arrest an excessive climb, then hands control back only at
1,200-2,000 ft AGL, within 1,200 fpm vertical speed and 10 degrees of pitch and
bank. The panel, MCP, CLI, and script all use that same handoff gate. Another
attempt requires a fresh explicit arm command.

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
uv run dcs-ai-pilot run --heading 90 --altitude-ft 15000 --airspeed-kts 300 --arm --confirmation "ARM DCS AI PILOT"
```

Press `Ctrl+C` to send a disarm packet and exit. Independently, each live command
expires after at most 0.25 simulation seconds. If Python stalls, disconnects,
or stops receiving fresh telemetry, the bridge releases axes and brakes and
retires that command session. Telemetry returning cannot re-arm it.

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

Add `--arm --confirmation "ARM DCS AI PILOT"` only after reviewing the proposed
`Planner directive` lines. The
default model is configurable with `--model` or `OPENAI_MODEL`.

## 9. TypeSafe approach adviser and replay benchmark

TypeSafe is an optional, read-only adviser in a separate process. It receives a
compact approach summary and estimates whether the recorded controller will
enter `GO_AROUND` within ten simulation seconds, plus a diagnostic concern
category. The deterministic controller retains all flight authority. The adviser
does not open a DCS socket, arm, change targets, or apply axes, and requires no
additional Python dependencies.

Set `TYPESAFE_API_KEY` securely in the process or Windows user environment. For a
local `.env` file, use `uv run --env-file .env` as below; `.env` is ignored by Git.
Requests use the [TypeSafe API](https://docs.typesafe.ai/api) with pinned model
`jev-1.13.0`. Only allowlisted current/past telemetry, runway-relative geometry,
guidance targets, and Python-computed five-second trends go to TypeSafe. Session
identifiers, control axes, future outcomes, and target rationale stay local.

Replay a finished `logs/live_landing_trace.ndjson` recording:

```powershell
uv run dcs-ai-pilot typesafe benchmark --dry-run
uv run --env-file .env dcs-ai-pilot typesafe benchmark
```

Use `--trace PATH` for another recording and `--output DIRECTORY` for a new output
directory. Defaults are five-second sampling, a ten-second prediction horizon,
at most 300 cases, and a fixed 0.5 probability threshold. The benchmark splits
whole sessions into development/test groups before API calls and excludes
unfinished negative observation windows. It compares Jev with an always-negative
baseline, a small current-envelope heuristic, and linear trend projection; the
heuristics approximate selected limits, not the complete historical controller.

Each output directory contains frozen `cases.ndjson`, `questions.json`, per-call
`predictions.ndjson` for API runs, and `report.json` with hashes, split membership,
precision/recall, false-positive rate, Brier score, AUROC, calibration, warning
lead times, latency, API failures, and estimated token cost. A dry run makes no API
calls. Existing output directories are never overwritten. Samples within a flight
are correlated, and these labels measure agreement with historical controller
transitions, not correct piloting decisions or improved landing performance.

To observe an already running landing recorder, enable its existing `--trace`
option, then start this separate observer:

```powershell
uv run --env-file .env dcs-ai-pilot typesafe watch --duration 120
```

The observer starts at the end of the trace, evaluates new armed approach samples
at most once every five seconds, and writes advice to a new local JSONL file. It
checks session, phase, arming state, and a two-second freshness limit again after
each response. Late or superseded advice is marked `discarded_stale_advice`.
Requests have a five-second timeout and no automatic retries; authentication
failure or three consecutive errors stop the observer. This command does not
start a mission or activate flight control.

The first API replay (2026-10-01 UTC) evaluated 194 snapshots from 20 sessions;
the fixed test split contains 56 snapshots from six sessions, including ten
positive windows. All 194 calls succeeded. Median latency was 231 ms, p95 was
304 ms, and maximum was 442 ms. The 189,143 input tokens cost an estimated
$0.00794 at the [published input rate](https://docs.typesafe.ai/models).

| Predictor, fixed 0.5 threshold | Test recall | Test false-positive rate | Test AUROC | Test Brier (lower is better) |
|---|---:|---:|---:|---:|
| Jev 1.13.0 | 0% | 0% | 0.690 | 0.151 |
| Linear projection heuristic | 80% | 21.7% | 0.791 | 0.214 |
| Current-envelope heuristic | 0% | 0% | 0.500 | 0.179 |
| Always no event | 0% | 0% | 0.500 | 0.179 |

Jev never crossed the alert threshold, so its 82.1% test accuracy merely matches
always predicting no event. Its probability scores show some discrimination,
but the Python projection ranks the upcoming events better. Keep this version
as an experimental observer; this run does not support granting it control
authority. No prompt or threshold was tuned after inspecting the test results.
The local artifacts are in `logs/typesafe_jev_20261001/`; the raw trace and logs
are excluded from Git. Live observer behavior has offline coverage; this replay
did not run a new DCS flight.

An independent contract check on 2026-10-01 used the official TypeSafe Python SDK
0.7.2: both questions passed its Pydantic schemas, the complete serialized request
matched the SDK's request, and both response parsers agreed. Six live synthetic
literal-decision cases also passed, covering yes/no polarity and all six concern
options. Results are in `logs/typesafe_contract_20261001.json`. Reproduce with:

```powershell
uv run --with typesafe-sdk==0.7.2 --env-file .env python scripts/validate_typesafe_contract.py --live --output logs/typesafe_contract_new.json
```

Omit `--live` for schema, serialization, and parser checks with no API calls. The
SDK is used only in the isolated validation environment. This confirms correct
API formatting, not accurate flight prediction. The production Noul reads the
`noul` probability directly; the Choice's `confidence` is a separate field and
does not become the go-around probability. Question identifiers are routing keys;
the task is stated in `instructions` and each outcome in `criteria`.

The original forecast asks Jev to infer a future controller transition from
numeric telemetry. It does not supply the complete historical controller, its
version-specific thresholds, or runway dimensions. This is a harder and less
specified task than a literal semantic decision. TypeSafe explicitly recommends
[performing arithmetic in code and asking narrow questions](https://docs.typesafe.ai/model-jaggedness/jev-1.13).
Future adviser experiments should supply Python-computed facts and explicit
decision rubrics, with new evaluation flights; the first benchmark remains intact.

### Experimental facts and diagnostic matrix (2026-10-01 Eastern)

The separate `--mode diagnostics` experiment computes shared Python facts and
applies a local rules baseline before optionally asking Jev for three ordinal
Scores: alignment, energy, and descent. `--mode forecast` remains the default
and preserves the historical questions, probability metrics, and artifacts.
Diagnostic Scores describe concern on a 0–2 rubric; they are **not** probabilities
of a go-around. Historical controller transitions cannot validate this rubric.

Prepare a rules-only replay without a key, API construction, or network calls:

```powershell
uv run dcs-ai-pilot typesafe benchmark --mode diagnostics --dry-run --output logs/jev_matrix_rules_new
```

Omit `--dry-run` to enable diagnostic API calls for eligible facts. Each fresh
output directory freezes cases, facts, questions, matrix policy, session splits,
and source hashes. Its report compares rules-only and Jev/matrix decision counts,
evidence coverage, failures, and latency. It makes no diagnostic accuracy or
calibration claim without independent labels. Whole original sessions stay in
one split, including resets and gaps. A reused historical test set is not a new
untouched test set.

The local landing trace now records `advisory_context` from authoritative landing
guidance: runway geometry, policy/profile, phase, target provenance, gear reference,
and current guard state. Older traces lack this context and remain explicitly
unavailable; the replay does not invent runway dimensions or policy versions.
Missing dimensions cannot yield a complete `MONITOR` decision. The matrix and its
thresholds remain experimental, and a current deterministic guard always wins.
The initial ordinal cutoffs are 0.75 (moderate), 1.5 (warning), and 0.65 minimum
confidence. A single moderate concern preserves an attention flag under `MONITOR`;
two moderate dimensions yield `WARN_COMBINED`. These thresholds are unvalidated.

The independent diagnostic observer also supports a fully local rules-only mode:

```powershell
uv run dcs-ai-pilot typesafe watch --mode diagnostics --rules-only --duration 120
uv run --env-file .env dcs-ai-pilot typesafe watch --mode diagnostics --duration 120
```

It tails new rows from EOF, uses the same facts/history quality contract as replay,
checks freshness and semantic applicability before and after requests, and logs
local request/completion times, fact hashes, and invalidation reasons. Changed
phase, runway, target, policy, gate, quality, guard, or material evidence can
invalidate a reply even within the same flight phase. Accepted advice expires
without waiting for a replacement call; rules-only snapshots expire too. Records
include explicit expiry times, and a new blocking request revokes prior success.
Authentication errors or three consecutive
request errors stop it. These commands only read trace files and emit advice;
they do not start DCS, create a flight session, or activate control.

## Airport portability and qualification

The intended landing milestone is F-16 operation at suitable fixed-wing runways
across every DCS terrain. Discovery should cover every airport and explicitly
report unsuitable or unverified fields. The current implementation is not yet
qualified for that milestone. Arbitrary airport names and coordinates already
flow from live DCS geometry into a runway-relative controller; the Persian Gulf
reference map is optional, and no Al Dhafra coordinate lookup is required for
the generic recovery path. The convenience practice scripts and their default
mission are still specific to the Al Dhafra development setup.

The 2026-10-01 portability review fixed two uses of truthiness that treated valid
000-degree aircraft heading as missing, a landing target floor that rejected
below-sea-level runway elevations, and ASCII-only airport-name normalization.
Exact names take priority; ambiguous normalized names require disambiguation.
`tests/test_airport_portability.py` checks 720 transformed, 1.25-second simulator
replays: five approach situations, six headings, elevations -100/0/1500/4500 m,
widths 30/45/60 m, and both traffic sides. These are geometric invariance checks,
not 720 complete landings or validations of real airports, density altitude,
weather, surface friction, or terrain clearance.

| Area | Current status / remaining work |
|---|---|
| Airport discovery | Mission hook v6 logs a paged directory of every runway on the map at mission start and every 5 minutes. Any airfield can be selected by name from anywhere; with no name, the nearest airbase is used. Per-tick state still carries the nearest 12 directions with fresh wind. The directory requires reinstalling the hook and restarting DCS; older hooks keep the nearest-12 behaviour. |
| Geometry fidelity | DCS supplies runway center, course, length, and width. The generic fallback assumes zero displaced threshold, which still needs explicit validity and map-specific evidence. A missing terrain-height lookup now drops the runway instead of reporting sea level. Pattern and approach gates (arming window, short final, flare, stabilized-approach bands, break protection, go-around level-off and circuit limit) use height above the runway datum; radar AGL is kept for ground contact and terrain floors. |
| Runway suitability | Each landing direction must leave room to stop by this controller's own model. Touchdown is assumed at the end of the 2,000-ft touchdown zone, at on-speed AoA for weight (30,000 lb assumed until the pattern estimate exists) and at true airspeed for field elevation (ISA). Headwind gets half credit and tailwind counts 150 %. Braking is the rollout's 2.5 m/s2 model with slope, plus its response time and 200 m reserve. Unusable runways are refused with the numbers. Surface condition, temperature and displaced thresholds are not modelled. |
| Arrival and missed approach | Guidance flies directly to a five-NM initial with a fixed overhead pattern. Hook v6 samples terrain 0.7 and 1.4 NM abeam on each side of every runway direction. Traffic side `auto` (the default) chooses a side with 1,000 ft clearance below pattern altitude, away from a parallel runway; an explicit side is still checked against that terrain. There is still no forward terrain check on the arrival or the missed-approach track. |
| Weather and elevation | Hook v6 samples wind 10 m above each threshold. The landing direction is chosen into wind within 15 kt crosswind and 5 kt tailwind; outside those limits the runway is refused, even when requested by name. Every live landing so far was in calm air, so crosswind, turbulence, density-altitude, and slope validation are still missing. |
| Live evidence | Development evidence is concentrated at Al Dhafra. Installed terrain folders are Caucasus, GermanyColdWar, Kola, MarianaIslands, PersianGulf, Sinai, and Syria; installation is not flight qualification or proof of license availability. |

Qualification order is: complete authoritative airport discovery and geometry
validation; runway/weather/performance suitability; terrain-aware arrival and
missed approach; then recorded shadow and controlled landing trials across
airports, both runway directions, elevations, widths, slopes, weather, weights,
and traffic sides. Each trial must record DCS/module version, map, runway,
weather/loadout, starting altitude/airspeed, axis calibration, touchdown position,
sink, centerline error, stopping margin, and any go-around/interlock. Map and
airport coverage must be reported explicitly; a simulator pass cannot fill a
missing live-flight result. Missing geometry or an unsuitable field must be
reported rather than silently guessed.

### Refueling with any tanker, from anywhere

These changes are offline-tested only.

- **Finding tankers.** Refueling hook v6 logs a 1 Hz directory of every
  friendly tanker at any range. The read-only MCP tool `list_tankers` shows
  each tanker's type, callsign, distance, bearing, altitude, speed and track,
  and whether the F-16 can refuel from it.
- **Station table.** `refueling_stations.py` sets each tanker type's method
  and stations. The KC-135 is a calibrated boom station; its accepted contact
  calibration now ships in `src/dcs_ai_pilot/calibrations/`. Drogue tankers
  (KC135MPRS, KC130, S-3B Tanker, IL-78M) are refused as incompatible, and
  unknown types as uncalibrated.
- **Join-up.** `prepare_tanker_rendezvous` flies the normal cruise controller
  from any position to an observation point about 200 m behind and 30 m
  below the tanker, which is inside the refueling arming corridor. The stages
  are intercept, conversion, trail 1 NM behind, and a slow approach on a
  straight tanker leg only.
  - It never arms, and refueling still needs its own preparation and arming.
  - Closing inside 120 m or stale tanker data stops it and disarms.
- **Fuel target.** A jet arriving above an absolute fuel target (external
  tanks) now fills until flow stops instead of disconnecting at once.
- **Radio binding.** A radio clearance addressed to the receiver binds even
  with other aircraft near the tanker. Unaddressed clearances still need the
  isolated pair.

Air-to-air refueling is now a separate development track running alongside
landing. The experimental F-16/KC-135 controller starts at **Ready Precontact**
and implements precontact stabilization, clearance gating, bounded closure,
contact acquisition, fuel-flow verification, station keeping through tanker
turns, disconnect requests, and aft/down separation or breakaway. Python owns
the complete fast loop; Jev is not in the refueling control path.

`refueling.py` defines the `DCSAI_REFUEL/1` observation contract and transforms
position and velocity into the rotating tanker frame, including angular-rate
compensation. `refueling_control.py` owns the state machine and bounded axis
demands. Aircraft-pair offsets are synthetic fixtures and are explicitly **not
qualified for live DCS contact**. `refueling_profile.py` connects the paired
read-only feed to the existing guarded `FlightSession`.
The shared export bridge accepts a guarded V3 refueling disconnect intent;
landing continues to use V2. Live autonomous refueling remains unqualified.

The MCP `prepare_refueling_profile(tanker_id, log_path)` tool prepares shadow
guidance, disarmed. It defaults to a **ten-second precontact-only trial**, which
holds the aft station and cannot close toward contact even after clearance.
This preparation mode can establish station before the radio exchange. Setting
`precontact_only=false` selects the complete sequence, which requires an observed
Ready call and then clearance. `maximum_duration_s` is bounded to 1–600 seconds.
Only the existing `arm_flight_control` tool can activate the prepared profile,
with the user's exact `ARM DCS AI PILOT` phrase and fresh arming checks.

The session verifies the log frame against independent UDP ownship pose,
velocity and model time, plus the bridge's refueling capability. It requires an
offline F-16C, open AIR REFUEL switch, gear up, at least 1,000 m AGL, 180–400 kt
IAS, bank within 35 degrees and pitch within 15 degrees. Feed age is limited to
150 ms. Duration expiry, faults and completed separation disarm; a fault cannot
rearm itself. Mission reset removes the prepared profile. Landing and refueling
are exclusive flight modes; `cancel_refueling_profile` disarms and closes the feed.

```powershell
uv run python -m dcs_ai_pilot refuel benchmark --output logs/refueling_benchmark.json
## Automatic training, held-out evaluation, recorded replay, and three DCS shadow trials:
.\scripts\run_refueling_test_loop.ps1
# Include verified native AIR REFUEL opening (setup hook must be installed):
.\scripts\run_refueling_test_loop.ps1 -PrepareCockpit
# Opt in to native addressed radio, restart DCS, then include Intent and Ready:
uv run python -m dcs_ai_pilot refuel install-setup-hook --variant "$env:USERPROFILE/Saved Games/DCS.openbeta" --enable-native-radio
.\scripts\run_refueling_test_loop.ps1 -PrepareCockpit -CallReady
## Add -OfflineOnly to omit DCS launch/reset/capture.
uv run python -m unittest discover -s tests -p 'test_refueling*.py' -v
texlua dcs/verify_refueling_hook.lua dcs/DCSAIPilotRefuelingHook.lua
```

The first benchmark passed 48/48 synthetic cases: four headings, two altitudes,
straight and +/-20-degree tanker turns, and two wind conditions. An independent
kinematic plant models the receiver, tanker, actuator lag, boom capture, fuel
transfer and disconnect. Fault scenarios cover stale samples, tanker changes,
breakaway calls, lost contact, absent fuel flow and an unconfirmed disconnect. Passing these cases does
not validate DCS aerodynamics, wake turbulence, boom geometry, or any map.

The automated loop records every attempt and source/configuration hashes in a
new `logs/refueling_pipeline_*` directory. It searches closure speed and throttle
trim using training scenarios, freezes the winner, then evaluates separate
unseen scenarios, the 48-case regression matrix and six fault cases. Candidates
are saved for review; they do not replace live defaults. DCS shadow trials use
the verified offline mission and exclusive telemetry ownership, automatically
reset/resume/capture/pause, and cannot arm. Both a 262-attempt offline run and
three real DCS shadow attempts completed successfully. Live contact remains
unqualified. Setup, evidence and limitations: [refueling validation](docs/refueling-validation.md).

The native setup hook verifies AIR REFUEL OPEN and addressed Intent/Ready calls
in real DCS. It selects the powered F-16 transmitter from the tanker's live
frequency/modulation, tunes it, verifies cockpit readback, then sends the named
native refueling message. Arco in the tested V5 fixture uses COM1/UHF at
305.000 MHz AM; COM2/VHF remains unchanged. `-CallReady` waits for the observed
addressed tanker reply to finish before Ready, and defaults to a 30-second
disarmed capture. The independent hook records both cockpit radios alongside
the actual callbacks. Missing or mismatched evidence fails qualification.

Native radio access needs the explicit `--enable-native-radio` installation
option. It backs up the known local policy and adds only the `server` target
for trusted `userhooks`; mission scripts do not gain the API. Ordinary hook
installation leaves this policy unchanged. Setup has no axis or arming endpoint,
and each radio action is attempted at most once per mission generation.

An opt-in `radio_mission` filename on `prepare_refueling_profile` connects station
keeping to the native radio sequence. Preparation remains disarmed. After a
separate deliberate arm and positive DCS control acknowledgement, it holds the
configured precontact station for three seconds before Intent. Ready requires
the independently observed, addressed tanker reply to finish and a fresh stable
hold immediately before transmission. A separate worker handles radio waits;
the axis loop continues throughout speech. Full-mode closure still requires
observed Ready and Cleared Contact. `precontact_only=True` continues holding
even with clearance. Cancellation, expired telemetry or uncertain dispatch
withdraw authority without retrying or re-arming. This combined workflow passes
the independent simulator but has not been qualified in controlled DCS flight.
The training script runs refueling regression tests before the offline search
and disarmed DCS capture stages.

`refuel station-trial` provides a single bounded precontact-only experiment,
shadow by default, with at most one deliberate arm after the existing exact
personal confirmation. The first shadow run passed all arming gates on 21
samples and returned paused/disarmed. The first authorized live attempt exposed
a receive/processing clock race before any positive control acknowledgement;
that race is fixed and covered by an independent-plant regression. Full
regression results and current artifacts are recorded in the validation document.
The latest authorized five-second interval received
88 positive DCS acknowledgements and released on time, but failed station keeping
and entered BREAKAWAY. The runner now scores actual station motion separately
from control completion; `refuel assess-station` can review saved evidence
without DCS access. Delayed-response startup tests led to velocity-trend damping
and faster throttle reduction. The updated offline loop passes 262 attempts.
V5 adds approach room and explicitly disables unlimited fuel. These corrections,
live contact and fuel transfer still need controlled DCS validation.
The subsequent authorized V5 trial stopped after about 1.2 seconds when relative
speed exceeded 12 m/s; it did not establish station. V6 starts nearer precontact
with a receiver-only speed reduction. Its authorized ten-second trial completed
with 176 active-control acknowledgements and no fault, but ended 13.83 m from
station at 2.77 m/s relative speed, with zero stable dwell. It disarmed and paused.
The independent test plant now also exercises pitch-rate response, unequal
push/pull authority and deadband. These are stress hypotheses, not fitted DCS
aerodynamics. The pitch velocity gain is revised from .045 to .070 within the
same axis and slew limits; live holding with this change remains unqualified.
The automated loop separately gates both the default and selected configurations
against held-out response models. A station trial still defaults to ten seconds;
an explicit duration of up to 60 seconds allows acquisition and dwell to be
measured, with one exact-confirmation arm at most. Shadow capture remains capped
at 15 seconds because uncontrolled coasting cannot establish a station.
The authorized extended V6 trial stopped after about 40 seconds on the unchanged
telemetry freshness guard. Vertical/lateral motion improved, but the receiver
remained 16.35 m forward of station. Its recorded throttle and a controller
reconstruction exposed the old trim-correction limit. Trim adaptation now uses
the existing throttle range with saturation protection; both independent
response models test the wider mismatch. The subsequent authorized trial reached
1.215 m station error and 1.620 s stable dwell, but again stopped near 41 s on
freshness, short of a verified hold. Session faults explicitly fail the station
assessment even when the last guidance label remains STABILIZE. A disarmed
60-second capture did not reproduce the timing gap. A separately authorized
diagnostic trial then stopped at model time 7.927 s on a 157 ms frame age;
the native paired log showed a 245 ms wall-time gap with only 28 ms of model-time
advance. Read-only exporter diagnostics now also measure work between the
Before/After callbacks, and the trial recorder retains the final log tail after
pausing. A subsequent disarmed capture measured 141.121 ms inside a native frame,
outside the measured export callbacks. This establishes that long native frames
also occur without flight control; their cause remains unproven. The diagnostics
passed 339 Python tests and Lua regressions. A later Lua-tested fix prevents time
spent paused before mission exit from inflating the timing record.
The original DCS profile has since been restored. A 60-second disarmed capture
with an independent process heartbeat did not reproduce the long stall.
Refueling freshness is now rechecked after potentially slow log reads, retaining
the original receipt times; injected-delay tests prove stale commands cannot
retain authority or automatically re-arm. All 341 Python tests passed, and a
fresh DCS shadow rehearsal recorded 60 arming-ready samples and no arm attempt.
The subsequent separately authorized live V6 trial completed all 60 seconds
without a fault and passed the station-holding assessment: 5.871 s continuous
stable dwell, final station error 1.649 m and relative speed 0.112 m/s. Its 1,049
acknowledged independent paired samples establish precontact holding in this
F-16/KC-135 fixture. No Ready call, contact or fuel transfer occurred; the full
refueling sequence remains unqualified. Generation 4 ended paused, offline and
disarmed. That authorization is consumed; another live trial requires fresh
exact confirmation. This successful run does not establish the earlier stalls'
cause or prove they are eliminated.
See the validation document for the runnable command and recorded limitations.

`refuel flight-trial` now captures one full-sequence experiment, shadow by
default. It uses the session's guarded native COM1 radio sequence, allows at
most one exact-confirmation arm, and disarms before pausing on completion,
fault, Ready rejection or its fixed duration limit (maximum 240 seconds).
Its independent assessor requires actual contact and sustained fuel gain,
transfer during a tanker turn, dedicated disconnect and stable separation;
elapsed time alone cannot pass. The V7 fixture shortens the verified V6
tanker leg to 28 km while preserving its remaining mission content. Full
DCS refueling and contact geometry remain unqualified. The initial V7 shadows
passed early arming gates but later recorded native frame stalls above 150 ms;
they are timing failures. Shadow qualification now also checks recorded
freshness after initial readiness and native frame timing across the capture,
independently of uncontrolled motion. Missing timing evidence fails closed.
Read-only hook timing reports separately measure source installation, observation
and capture work to investigate those stalls. These diagnostic window maxima
do not change flight-control limits or establish a cause by themselves.

The independent `DCSAIPilotRefuelingHook.lua` (v6) captures friendly tanker service
providers within 2 km of the occupied airborne F-16, using the mission API for pose,
velocity and receiver fuel. When that API is absent it falls back to friendly stock
tanker types in mission groups. Each frame carries the tanker's real type;
compatibility is decided in Python from `refueling_stations.py`. It also logs a 1 Hz
directory of every friendly tanker at any range for `list_tankers` and the join-up.
Copy it into the profile's `Scripts\Hooks` folder and restart DCS after updating it. It reads cockpit arguments 555 (AIR REFUEL
switch), 113 (RDY), 114 (AR/NWS) and 115 (DISC) from the installed F-16 definitions.
It runs only in offline, non-track sessions and has no command socket or cockpit
action. It preserves the landing hook and existing Export callbacks. Capture
records go to `dcs.log`; the Python observer does not claim the axis UDP port.

```powershell
uv run python -m dcs_ai_pilot refuel install-hook --variant "$env:USERPROFILE/Saved Games/DCS.openbeta"
# Restart DCS after installing or updating the hook, then load an offline F-16 mission.
uv run python -m dcs_ai_pilot refuel capture --log "$env:USERPROFILE/Saved Games/DCS.openbeta/Logs/dcs.log" --duration 15 --output logs/refueling_capture.json
uv run python -m dcs_ai_pilot refuel watch --log "$env:USERPROFILE/Saved Games/DCS.openbeta/Logs/dcs.log" --tanker '- Arco Tanker' --duration 30 --output logs/refueling_shadow_commands.ndjson
```

Live capture starts at the current end of the log. `--replay` explicitly enables
historical analysis. `--tanker` selects an exact unit name when multiple tankers
are present. Contact samples can suggest unit-origin offsets; they do not
automatically qualify a calibration. Unknown cockpit readings remain unknown.
The RDY light is never interpreted as a Ready Precontact radio call. Native
`onRadioMessage` callbacks are captured, including the observed English
`PLAYER: ready pre-contact` subtitle. Because that phrase has no recipient,
the parser requires an earlier addressed intent, matching occupied receiver
callsign, a unique tanker callsign, and no other friendly aircraft within 2 km
of the pair. Unsupported languages or ambiguous radio identity remain unknown.
"Chicks in tow" is never clearance to contact. The optional structured radio
panel observer remains unavailable in the tested isolated DCS user-hook state.

`watch` is a read-only controller rehearsal with no sockets or arming API. It
ignores historical frames, waits for observed Ready Precontact, and records
prospective commands. Log rotation, stale data after guidance starts, changed
mission/receiver identity, and out-of-order frames stop the rehearsal.

`scripts/prepare_refueling_practice.py` creates a separate copy of an installed
ED refueling mission with the player 65 m aft and 12 m below the tanker origin.
It preserves the original source, weather, loadout and tanker route, records
source/output hashes and setup metadata, and refuses to overwrite existing
mission files. It aligns the player's first route leg with the tanker, removes
the player's AI wingmen and other nearby AI F-16 receiver groups, and records
those removals. V3 live telemetry confirmed the corrected initial heading;
its other nearby F-16 flight elicited repeated "chicks in tow" replies.
This start offset is for shadow capture, not boom contact.

`DCSAI/3` adds one disconnect bit to the existing command contract. The Lua
bridge checks the F-16 airborne envelope and confirmed contact, then closes
the dedicated AIR REFUEL switch (device 4, command 3008). It never uses the
combined missile-step/NWS/disconnect button. Python still requires observed
loss of contact; a sent or acknowledged switch command is not proof of boom
release. Disarmed and expired requests never operate the switch. The cockpit
action and its aerodynamic consequences have not yet been tested in DCS.

Before attempting live contact, qualify the radio event source, contact and fuel
feedback, receiver/tanker geometry, refueling-gain axis response and a dedicated
disconnect action. Begin with disarmed capture and bounded precontact trials.
Record module/build, map, weather, loadout, starting MSL/AGL, IAS/TAS, signs,
timing and contact errors. The integration retains the exact `ARM DCS AI PILOT`
confirmation, airborne checks, localhost ownership, short command expiry and
latched disarm on faults. No live autonomous refueling is claimed yet.

## Ports and protocol

| Direction | UDP endpoint | Payload |
|---|---:|---|
| DCS to Python | `127.0.0.1:34390` | Versioned JSON ownship/ack telemetry plus F16LT mission state |
| Python to DCS | `127.0.0.1:34391` | Expiring axes, gear/brake intent, session, sequence, and arm bit |
| Python to overlay | `127.0.0.1:34392` | DCS-acknowledged authority heartbeat |

Every socket is hard-bound to loopback. The bridge exports only ownship flight
state and ignores malformed, stale, expired, or out-of-order commands.
Python and Lua reject non-finite command values and lifetimes over 0.25 seconds.
Lua retires a session token after disarm, expiry, clock reset, or actuator
failure; only a new explicit arm action creates a new token. Failed axis or
brake releases are retried, and telemetry carries an inactive fault
acknowledgement so Python also latches disarmed.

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

Review correction: the earlier point-mass replay's touchdown-to-stop claim
below was invalid. Its contact proxy stayed latched while the airborne model
lifted off during rollout. The regression now requires a go-around at that
lift-off and preserves the preceding approach checks. Separate offline checks
cover bounce recovery and braking to a stop. No live end-to-end landing or
all-airport validation is claimed by these tests.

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

On 2026-10-04 the cruise controller gained learned trim and damping. The
changes have been tested offline only; that S-turn was flown on the earlier
law.

- **Speed loop:** now PI (`throttle_speed_gain` 0.03,
  `throttle_speed_integral_gain` 0.002). The fixed 0.62 throttle trim is only
  the integrator's starting point.
- **Vertical loop:** gains `pitch_rate_damping` 3.0 (recovery's live value)
  and a vertical-speed integrator active only within 10 m of the target
  altitude.

On the live-identified V6 and V11 receiver fits the changes:

- remove a 37 kt steady airspeed error;
- stop a 412 ft heavy-jet level-off overshoot with 0.1 s latency;
- cut sustained-turn sag from 49 ft to under 10 ft.

Landing and recovery keep their previous throttle and vertical laws. Qualify
the cruise change in shadow mode, then with a supervised climb and level-off,
before relying on it. Evidence is in `tests/test_control.py`; the sweeps are
in the untracked `.lab/pid/`.

On 2026-08-08 the no-`.miz` F16LT relay was verified live against the unchanged
93rd mission, including exact Al Dhafra RWY 13 geometry. The first automated
landing attempt was unsuccessful. A requested left break became a right break
because the former 0.1-degree reciprocal tie-break was smaller than the live
heading variation. F16LT later changed `FINAL_TURN` to `FINAL` while the jet was
still banked; the envelope layer disarmed before final guidance could roll out
or latch its go-around, and the aircraft was lost well before the threshold.
The controller now uses a deliberate 10-degree break-direction bias, evaluates
current landing guidance before the envelope decision, permits the exact
45-degree bank through the FINAL handoff, and retains bounded control during a
latched full-power go-around. Regression tests reproduce both live failure
conditions.

The second supervised attempt confirmed the corrected left break: heading
decreased from 128 to 83 degrees and runway-relative motion moved to the
requested left side. It also exposed a separate phase-coupling fault. F16LT's
position-only perch gate advanced to `FINAL_TURN` at heading 350 degrees, about
42 degrees before the jet had captured the RWY 13 reciprocal. The shortest-angle
controller then reversed right toward its final intercept and flew parallel to
the runway, reaching 2.79 nm left of centerline. Control was manually disarmed
wings-level at about 575 ft AGL and 241 kt after the jet passed abeam of the
runway 2.58 nm off centerline; no landing was attempted from that geometry.

The landing executor now keeps a local `DOWNWIND_CAPTURE` stage until reciprocal
heading, 1.20-nm spacing, bank, and energy gates are all satisfied, and final-turn
targets explicitly preserve the selected traffic-side turn direction. A
`PERCH`/`FINAL_TURN` aircraft that crosses the threshold more than four runway
widths off centerline now latches a full-power go-around even when the trainer
never reaches `FINAL`. Regression tests reproduce the exact premature-transition
and passed-threshold telemetry. A third supervised attempt remains required
before claiming successful end-to-end landing validation.

The third supervised attempt was aborted without an aircraft loss after the
left break began 1.03 nm before the threshold. The landing profile had been
allowed to cross its 1,200-m break gate in disarmed shadow mode; when the jet
returned to a new initial, `FlightSession.arm()` reset only the inner axis
controller and preserved the executor's `_break_committed` latch. The arm path
now resets the complete landing executor and recomputes guidance from the exact
live telemetry and mission sample before enabling axes. A socket-level
regression reproduces the shadow pass, new initial, and arm sequence and requires
the live target to return to runway heading/320 kt rather than inheriting the
old break.

The fourth supervised attempt confirmed that full executor reset works: the
left break did not commit until the jet crossed 1,200 m down RWY 13. It also
confirmed the local phase guard under live conditions. F16LT advanced to
`PERCH`, but the executor correctly retained `DOWNWIND_CAPTURE` while reciprocal
heading, spacing, and energy converged. At 234.7 KCAS, however, the original
landing speed loop commanded 0.32 throttle, exactly matching the observed DCS
steady-state requirement. The speed therefore never crossed the 230-KCAS gate,
and the downwind extended beyond 5 NM. Control was disarmed with the jet stable,
wings-level, gear down, and climbing slowly at about 1,350 ft AGL.

For the fifth attempt, the landing-only controller used a 0.50 throttle trim and
0.025 speed gain. A calibrated offline regression starts at the recorded
234.7-KCAS/0.32-throttle equilibrium and requires capture below 230 KCAS before
the downwind reaches 2 NM. The later sixth-attempt calibration reduces that trim
to 0.35 to correct the observed 214-KCAS plateau.

The fifth supervised attempt exposed an authorization/phase-boundary race. The
aircraft was stable on RWY 13 initial when control was authorized, but F16LT
aborted the pass for flying through before the DCS acknowledgement completed and
correctly entered its closed-circuit `UPWIND` phase. The executor had no explicit
`UPWIND` branch, so it fell back to runway heading and 320 KCAS instead of
starting the closed break. It extended about 4.2 NM beyond the threshold before
control was manually disarmed, stable and wings-level at about 1,360 ft AGL and
344 KCAS.

The executor now maps a fresh `UPWIND` state to `CLOSED_BREAK_ENTRY`, using the
same selected traffic side, 220-KCAS target, and F16LT one-G-per-100-KCAS bank
schedule as the normal break. An `UPWIND` transition after the executor has
already reached final remains a latched climb-out and auto-disarm, rather than
silently starting another circuit. Preparation and arming can accept a strictly
runway-aligned upwind takeover only inside the trainer's 6-NM working area and
the existing 1,000-2,500-ft, 300-KCAS, bank, pitch, exact-phrase gates. The
fallback tracker now mirrors the embedded trainer's fly-through-to-upwind and
closed-break transitions. Simulator and socket regressions reproduce the fifth
attempt. A sixth supervised attempt was therefore required before claiming
successful end-to-end landing validation.

The sixth supervised attempt used the unchanged
`93rd-F16-LT-PG-v1-20260807-230011.miz`, F-16C_50, Al Dhafra RWY 13, and the
left overhead pattern. Weather and loadout were not captured. The revised Break
geometry worked: the aircraft reached the reciprocal with 1.06-NM mean
downwind spacing and 1.12 NM at the perch, instead of the earlier 1.53-NM
extension. Peak Break bank was 72.7 degrees at 306 KCAS, close to the grader's
70.9-degree one-G-per-100-KCAS reference.

Vertical control did not preserve pattern altitude. The Break began at 1,407 ft
AGL, reached -2,149 fpm at 62.5 degrees of bank, and bottomed at 1,121 ft. The
grader's Break-accumulator altitude was approximately 1,264 ft and the Downwind
mean was approximately 1,182 ft against the 1,500-ft target. The root cause was
deterministic: the inner loop treated the F-16's 6.4-degree gear-down pitch
attitude as flight-path angle even while the aircraft was nearly level, which
cancelled the climb correction. It now closes that loop around inertial flight
path, uses stronger bank lift feedforward, and, after capturing the graded peak
bank, unloads for low altitude, high sink, or AoA above 14 degrees.

The Final Turn began at 48.2 degrees aft, and its 90-degree snapshot was
otherwise usable: 957 ft AGL, 46.7 degrees bank, and 11.0 degrees AoA. The
fixed-bank controller remained at roughly 215 KCAS, however, so its turn radius
was too large for 1.12-NM spacing. It entered FINAL 1.86 NM out at 722 ft and a
3.66-degree glidepath while still 42.5 degrees short of runway heading, then
overshot by 616 m (10.27 runway widths). The stabilized gate commanded a safe
go-around at 498 ft, and control automatically disarmed after the positive
climb.

The landing speed trim is now 0.35, calibrated from the observed 214-KCAS
0.32-throttle plateau. Final-turn bank is computed from live speed, spacing,
heading, and the actual 60-m runway width instead of assuming that 45 degrees
always produces the correct radius. A bounded 52-degree recovery cap is used
only when fast geometry requires it; normal on-speed geometry remains inside
the grader's bank bands. Moving-altitude feedforward prevents the former high
rollout, and the exact live starting state is now covered by horizontal and
vertical replays using F16LT's real centerline-or-wings-level Final gate. A
seventh supervised attempt remained required before claiming a successful
end-to-end landing.

The seventh supervised attempt used the no-`.miz` runtime hook with an F-16C_50,
Al Dhafra RWY 13, and the left overhead pattern; DCS loaded its normal
`tempMission.miz`, and no mission archive was created or rewritten. Weather and
loadout were not captured. The guarded `UPWIND` takeover entered the closed
break near 1,560 ft AGL and 304 KCAS. The Break reached about 64 degrees bank,
then the aircraft established reciprocal at 204 KCAS, 1.199 NM spacing, and
roughly 1,455-1,541 ft AGL. This confirmed that the revised break, altitude
recovery, spacing, and energy control were materially better.

The attempt entered the final turn at about 1,585 ft AGL and 203 KCAS. Over the
next 3.25 seconds, forward-stick guidance combined with increasing bank to
drive pitch attitude from 7.4 to -3.6 degrees and sink from essentially level
to 2,506 fpm. The safety layer correctly auto-disarmed before the threshold.
The deterministic fault was that the moving-altitude loop could demand the same
12 m/s descent used by the global trip boundary, leaving no arrest margin while
bank lift was falling.

The recalibrated profile now tapers the last part of downwind toward 1,400 ft,
caps pre-turn sink at 1,280 fpm, caps final-turn demand at 2,657 fpm, prohibits
forward-stick final-turn commands, and uses asymmetric slew, inertial
flight-path, AoA, bank-lift, and sink-recovery feedback. The phase-specific live
guard trips at 3,150 fpm in `FINAL_TURN`; every other phase stays at 2,360 fpm.
The 300-500-ft transition gate no longer rejects a valid converging turn before
F16LT's exact Final predicate.

The recorded-state simulator replays the seventh attempt from its successful
downwind through final turn, exact Final entry, short final, and flare. It
requires 700-1,000 ft and
10.4-12.5 degrees AoA at the 90-degree snapshot, less than 2,800 fpm peak sink,
a 1.75-3.25-degree Final-entry path, and the overlay's full-credit touchdown
bands: 850-1,150 ft, 0-50 fpm, 12.65-13.35 degrees AoA, centerline between the
93-inch main-gear track, +/-1.05 degrees bank, and +/-0.70 kt drift. Those
contact-proxy bands are retained as approach checks, not proof of physical
touchdown. The replay then lifts off and must command a go-around. At this
point in the calibration record, an eighth supervised attempt was still required.

The eighth supervised attempt again used the no-`.miz` runtime hook, F-16C_50,
Al Dhafra RWY 13, and the left overhead pattern. The break and downwind geometry
were repeatable: 1.188-1.205 NM spacing, 202-208 KCAS, gear down, reciprocal
heading, and a recovery from 1,313 to 1,505 ft AGL. At the perch, however, the
aircraft was already descending at 809 fpm from 1,312 ft AGL. Full tangent-radius
bank then built to 48.6 degrees while AoA fell to 7.4 degrees; at heading 264.8,
1,000 ft AGL, and 215 KCAS, sink reached 3,912 fpm. The phase-specific 3,150-fpm
gate correctly removed control authority before the aircraft could continue the
unsafe turn. The trainer subsequently reset, and no re-arm was attempted.

The deterministic cause was in the pre-perch controller: its feedforward grew
with pattern progress instead of the derivative of the moving altitude target,
so it continued requesting descent even when the aircraft was already below
schedule. The revised taper now follows the actual target rate, finishes a
quarter pattern-width before the perch, and uses the remaining time to arrest
sink. An unknown-weight final turn targets the qualified non-WAZE 190-KCAS
median; a valid F16LT weight retains its exact on-speed schedule. Final-turn
roll-in is capped at 30 degrees when entry sink is present, downward acceleration
progressively unloads bank, and 2,300 fpm forces a 15-degree recovery limit. The
2,657-fpm scheduled descent and 3,150-fpm hard trip remain distinct.

The replay retains its Final, short-final, flare, and contact-proxy band checks;
the review correction above replaces its former stop assertion. A dedicated
eighth-pass regression reproduces the 809-to-3,912-fpm transient and requires
lift preload plus bank unload before the trip sample. A ninth supervised attempt
is required before claiming a live end-to-end landing.

The ninth supervised attempt repeated the no-`.miz` left pattern and improved
the break/downwind energy state: the aircraft established near 1.33 NM spacing
at about 207 KCAS, with sink arrested to roughly 218 fpm before the perch. It
entered the final turn below schedule at about 1,190 ft AGL. At 129.6 degrees
from runway heading it was 979 ft AGL, 200 KCAS, 10.6 degrees AoA, and descending
at 1,912 fpm. The eighth-pass protection interpreted that still-qualified sink
as a reason to reduce the bank limit to about 22 degrees. Sink stopped
worsening, but the widened radius left the aircraft 644 m (10.74 runway widths)
off centerline at the 500-ft stability gate. The executor correctly latched a
full-power go-around and removed authority after reporting a stable climb. A
subsequent disarmed sample showed an unsafe attitude and descent before the
pilot recovered; telemetry then froze. The rapid observed progression suggested
non-1x simulation timing, but the frozen export prevented proving the rate from
that pass.

The corrected final turn now uses altitude-aware lift preload whenever the jet
reaches the 1,280-ft perch schedule more than 50 ft low. It retains the
geometry-derived capture bank through the recorded 1,912-fpm point, begins
progressive unload only at 2,100 fpm while sink is worsening, and reaches its
15-degree recovery bank by 2,700 fpm, leaving margin below the independent
3,150-fpm session trip. A rolling model-time/wall-time guard also requires a
measured 0.75-1.25x DCS rate before arming and withdraws authority if that range
is left. The ninth-pass regression requires continued left capture at the exact
recorded geometry and recovery-bank command at 2,800 fpm. A tenth supervised
attempt at 1x is required before claiming a live end-to-end landing.

The tenth supervised attempt ran at a measured 1.00x and repeated the left
no-`.miz` pattern. The break established a 1.25-1.33 NM downwind at roughly
204-208 KCAS. The final turn was materially tighter than the ninth pass: at 508
ft AGL the aircraft was 0.275 NM from centerline with only 7.4 degrees of lineup
error, compared with the prior 644-m miss. It was nevertheless 133 ft below the
moving target and descending at 2,226 fpm. The 500-ft gate correctly commanded
a go-around for a remaining 487-m lateral error, and authority was removed
after a stable 4,781-fpm climb.

The recorded vertical command exposed a priority inversion: 12.7 degrees AoA
was moderately above the 11-degree final-turn target but still below the
independent 14-degree protection threshold, yet the AoA loop subtracted 0.10
pitch while the aircraft was both low and sinking faster than scheduled. The
controller now suppresses that nose-down trim only during the bounded low/sink
recovery state; the 14-degree high-AoA cap remains unchanged. A tenth-pass
regression replays the exact 508-ft sample and requires the same recovery pitch
as an otherwise identical 11-degree-AoA sample. An eleventh supervised attempt
is required before claiming a live end-to-end landing.

The eleventh supervised attempt loaded that correction and ran at a measured
1.00x. DCS acknowledged the new controller session and the authority overlay
reported active control. The break remained bounded, but rolled onto a
1.36-1.40 NM downwind at 204-207 KCAS. At the perch the aircraft was nearly
level at 1,178 ft AGL, 102 ft below the 1,280-ft entry schedule. In the middle
of the final turn it reached 620 ft AGL against a 776-ft target, 201 KCAS,
12.4 degrees AoA, 41.8 degrees bank, and 2,310 fpm sink. The tenth-pass change
correctly preserved aft pitch, but the command rested on the 0.373 sink minimum
and did not erase the accumulating altitude deficit. The unchanged 500-ft gate
then commanded a go-around for a 754-m centerline error and removed authority
after passing 800 ft in a positive climb.

The resulting calibration keeps that stability gate unchanged. Downwind
spacing correction increases from 12 to 24 degrees per NM so the measured wide
rollout converges on the overlay's exact 1.20-NM target before the perch.
Final-turn height feedback increases from 0.028 to 0.045, vertical-speed pitch
gain from 0.035 to 0.045, and anticipated bank-lift feedforward from 0.10 to
0.20. An eleventh-pass regression reproduces both recorded states and requires
at least 0.40 aft pitch at the 620-ft sample while retaining at least 40 degrees
of capture-bank authority. A twelfth supervised attempt is required before
claiming a live end-to-end landing.

After the eleventh go-around, the old handoff condition removed authority as
soon as the aircraft crossed 800 ft with positive rate and less than 20 degrees
bank. The recorded aircraft was actually climbing through 11,251 fpm at that
handoff, and the later frozen disarmed sample reached 34,015 ft AGL. The
missed-approach controller now begins reducing pitch and power above 2,500 fpm,
reaches its strongest zoom arrest by 6,000 fpm, and retracts gear after positive
rate above 300 ft. It does not hand authority back until the aircraft is between
1,200 and 2,000 ft AGL with vertical speed within 1,200 fpm and both pitch and
bank within 10 degrees. Dedicated regressions reproduce the 5,963-fpm and
11,251-fpm samples; neither the final stability gate nor its go-around latch is
relaxed.
