# F-16 / KC-135 refueling validation

Status on 2026-10-03 UTC: **precontact station holding passed in one F-16/KC-135
fixture; disarmed, with no live autonomous contact or fuel-transfer success**.

## Recorded DCS evidence

The offline fixture derives from the installed ED Persian Gulf Air Refueling
QuickStart. The original mission is preserved. Aircraft is F-16C_50, tanker is
KC-135 `- Arco Tanker`; DCS recording reports 2.9.29.27278. Original ED payload
and weather are preserved: 1,949 kg starting internal fuel, no external tanks,
zero configured turbulence, wind around 2.06 m/s at 2,000/8,000 m, QNH 760 mmHg,
temperature 14.3 C, RainyPreset3. Exact payload, wind directions, starting route,
mission hashes and removed AI groups are in each mission's JSON sidecar.

| Capture | Evidence | Limit |
|---|---|---|
| V2 Tacview | Player started about 87 degrees away from tanker heading. | Unit heading alone did not control the airborne spawn; first route leg was corrected. |
| V3 first launch | 809 valid paired frames over 46.55 s; maximum sample gap 71 ms; corrected starting heading. | No Ready call, contact, or door-open samples. Receiver passed the tanker and exceeded the 2 km capture radius. |
| V3 native radio launch | 807 valid paired frames; maximum gap 62 ms; addressed Intent to Refuel and Arco reply captured. | Nearby AI F-16 flight occupied/queued for tanker; repeated `chicks in tow` replies. |
| V3 queued radio flush | Native `PLAYER: ready pre-contact` captured repeatedly with current receiver ID and model time. | Tanker remained on trail instructions; this is not Cleared Contact. Native subtitles omit recipient on some messages. |
| V4 isolated receiver | 804 valid paired frames, no parsing errors, maximum gap 62 ms. Addressed Intent, Ready Precontact, and Arco Return Precontact captured with verified native callsign binding. | No Cleared Contact. AIR REFUEL signal closed and contact false in all 804 frames. |

V4 captured Ready at model time 20.434 s and Return Precontact at 23.344 s.
At the nearest Ready frame (20.444 s), the receiver was 379.19 m ahead of the
tanker, 204.97 m below it, moving forward relative to it at 39.57 m/s, IAS
324.26 kt. It had already left the 250 m controller envelope. At the return
reply it was about 500.92 m ahead and 231.79 m below. This was a disarmed
observation flight; the controller did not apply axes. The next experiment
must establish station and confirm the open-switch observation before closure.

The first V3 frame had approximately 7,910.8 m MSL / 7,777.9 m AGL, IAS 140.35 m/s
(272.8 kt), TAS 211.86 m/s (411.8 kt), heading 358.16 degrees. Measured relative
position was 72.15 m aft, 8.81 m below and 0.22 m left of tanker origin. These are
starting-position measurements, not a calibrated boom contact station.

Artifacts in `logs/`: `refueling_live_shadow_v3_replay_20261002.json` and its
NDJSON sidecar, `refueling_radio_native_v3_20261002.json`,
`refueling_radio_flush_20261002.json`, and `refueling_benchmark_20261002.json`.
V4 artifacts are `refueling_v4_live_20261002.json`, its NDJSON sidecar, and
`refueling_v4_events_20261002.json` with geometry at each radio event.
Saved Games mission sidecars record the complete setup. The first V3 Tacview
recording is `Tacview-20261001-200526-DCS-DCS-AI-Refueling-Shadow-20261001-v3.zip.acmi`.

## Current safeguards and tests

The native English radio parser requires addressed intent before a generic
Ready call, exact occupied receiver identity, one matching tanker callsign and
no other friendly aircraft within 2 km of that tanker. Unsupported languages,
duplicate callsigns, missing APIs and other nearby receivers do not authorize
closure. Mission changes clear radio state. Trail/proceed-precontact replies
cannot serve as contact clearance. V4 removes only nearby competing AI F-16
groups and the receiver's wingmen from the qualification copy.

The read-only `refuel watch` command follows newly appended log frames and
records prospective deterministic commands. It has no sockets or arming API.
Log truncation, ordering violations and identity changes latch a feed fault;
stale data after guidance begins stops the rehearsal. A stable precontact dwell
must be established again if clearance arrives after drift.

The independent kinematic benchmark passes 48/48 cases across headings,
altitudes, winds and both tanker-turn directions. Six fault scenarios cover
stale samples, changed tanker, breakaway, contact loss, no fuel flow and a
disconnect that never occurs. Synthetic geometry, boom capture and plant
response do not constitute DCS qualification.

The additive V3 command format carries a dedicated disconnect intent. Lua
permits the F-16 AIR REFUEL close action only on a fresh armed command within
the airborne refueling envelope and while contact is indicated. Python must
still observe loss of contact before separation. Lua tests cover expiry,
shadow requests, actuator failure, repeat suppression, partial gear extension
and natural disconnect. Legacy landing commands remain V2.

The guarded session integration is implemented. MCP preparation defaults to
ten seconds of precontact-only control with contact approach disabled, including
when Ready and Cleared Contact are observed. This mode can establish station
before the Ready call; the complete refueling mode still requires that call.
Preparing never arms. Activation retains the exact personal confirmation,
independent UDP/log pose and timing agreement, bridge capability, 1x simulation
rate, airborne envelope, open switch, no existing contact and 150 ms feed age.
The controller resets at deliberate arming. Session/bridge faults and duration
expiry latch disarmed; completion releases authority before any zero-axis
completion command can be applied. Reset closes the refueling feed, and prepared
landing/refueling modes cannot overlap.

Validation after the fuel-signal fix: 279 full-suite tests passed, including 34
refueling tests; repository-wide Ruff passed; both Lua verifiers passed; the real MCP
stdio probe enumerated 13 tools and successfully called read-only status. The
new session tests drive the complete session loop using the independent plant
and encoded command boundary: precontact without Ready, denied full-mode arming
without Ready, no closure in precontact mode, complete turning transfer and
disconnect/separation, stale feed, socket and bridge faults, reset, capability
absence, mismatched ownship, partial gear, closed door and exact confirmation.
Test transport is simulated; this is not live DCS aerodynamic qualification.
Full output: `logs/refueling_fuel_regression_20261002.txt`.
The post-integration 48-case benchmark also passed all cases, with its six
fault scenarios passing: `logs/refueling_fuel_benchmark_20261002.json`.

## Independent recorder and fuel-signal checks

The completed V4 Tacview recording independently matched 803 captured frames.
Receiver/tanker relative displacement differed by a median 0.229 m and a maximum
2.128 m after interpolating each object's own position-update timestamps.
Tacview also recorded throttle around 0.98–1.03 and 49.543 kg of fuel loss.
The cross-check does not calibrate the contact station. Report and source hashes:
`logs/refueling_v4_tacview_crosscheck_20261002.json`.

The no-contact capture contained 68 positive fuel-reading steps, up to a fraction
of 0.000441. The controller now requires sustained gain across a two-second
window, comparing separated half-second averages with a minimum rise of 0.001.
Fuel-target completion also requires confirmed transfer and filtered total gain.
Independent-plant tests cover jitter without flow, real flow with jitter, and
large positive signal discontinuities. This prevents noise from claiming success.

## Automated training and test loop

Run the complete pipeline from the repository root:

```powershell
.\scripts\run_refueling_test_loop.ps1
# Offline training, evaluation and recorded replay only:
.\scripts\run_refueling_test_loop.ps1 -OfflineOnly
```

The pipeline searches bounded closure-speed and throttle-trim candidates in the
independent plant. It randomizes heading, altitude, wind, both tanker-turn
directions, starting offsets, trim bias, actuator response and fuel measurement
noise. Training and held-out sets use distinct deterministic random streams.
The training winner is written before held-out evaluation. It is an experimental
artifact and is never installed into live controller defaults.

Each run uses a new output directory, records source hashes and all scenario
parameters, and flushes one JSON record per attempt. It then evaluates 48 fixed
regression cases and six fault cases. A safe abort is scored as a fault response,
not successful refueling. Actual transfer, target fuel, the complete emitted stage
sequence, contact error and separation are required for nominal success.

The initial run completed 262 attempts across nine candidates: 16/16 training,
32/32 unseen cases, 48/48 regression cases and 6/6 fault cases for the selected
candidate. Baseline also passed 32/32 unseen cases. Selected closure speed was
1.0 m/s versus the unchanged production default of 0.8; mean held-out duration
was 161.51 s versus 170.63 s. Worst contact error was 2.841 m for both. These are
kinematic-plant results, not DCS flight performance.
Report: `logs/refueling_auto_loop_20261002/report.json`.

The V4 replay is parsed and checked without counterfactual control claims. It
retains 804 valid frames, zero precontact-eligible frames, no confirmed transfer
and the proximity/speed rejection at Ready. A valid recording does not mean the
flight is ready to arm.

The real DCS stage launches the hash-verified V4 mission when DCS is closed, then
automatically resets, resumes, captures and pauses three five-second trials.
Direct `--mission` launch worked for this single-Player F-16 fixture; older cold
launch failures involved the separate landing fixture. The initial live run
completed three fresh mission generations and returned paused and disarmed.
Report: `logs/refueling_dcs_shadow_loop_20261002/report.json`.

The final combined one-command run also passed end to end:
`logs/refueling_pipeline_20261002_verified/offline/report.json` and
`logs/refueling_pipeline_20261002_verified/dcs-shadow/report.json`.
It repeated the 262 offline attempts, then captured 87, 85 and 84 valid frames
in fresh DCS generations 5, 6 and 7 (256 total), with no parsing errors and a
maximum gap of 64 ms. Final practice status confirms generation 7, the occupied
F-16, the exact V4 mission, offline and paused. No trial armed flight control.
The full regression suite passed 289 tests, repository-wide Ruff passed, and
`git diff --check` passed. Test log:
`logs/refueling_pipeline_regression_20261002.txt`.

`refuel shadow-loop` requires exclusive telemetry-port ownership, the exact
mission hash/path, an occupied offline F-16, and a fresh paused reset generation.
It cannot arm. Unknown lifecycle state, changed mission, missing frames, log
rotation and port conflicts stop the run. Reset acknowledgements are never
blindly retried. Cleanup disarms and attempts to pause only the verified mission.
This command runs current source directly and does not require refreshing the
MCP tool catalog. Stop any other disarmed session owner before using it.

The initial shadow trials observed AIR REFUEL closed, no radio calls and no
contact. The subsequent native setup trials below open and independently verify
the switch. Radio automation, refueling-axis calibration and controlled contact
remain outstanding. Exact personal arming confirmation and fault/reset disarm
rules continue to apply to controlled trials.

## Native setup and bounded station trial

The original v1 `refuel install-setup-hook --variant <Saved Games DCS directory>` installed the
backed-up, idempotent `DCSAIPilotRefuelingSetupHook.lua`. It binds only
127.0.0.1:34394. Its typed protocol permits read-only status, AIR REFUEL OPEN
through the F-16 fuel device, and one named native Ready hotkey per mission
generation. Mutations require a 250 ms single-use ticket bound to the endpoint,
mission, player and generation, an occupied offline F-16, gear up, the airborne
envelope and known no contact. Opening also requires pause; the owning Python
session must be disarmed. There is no axis, arming or arbitrary Lua/command
endpoint. The existing autoexec permissions were not expanded.
This historical hotkey approach is superseded by the v2 native radio path below.

The five-second `logs/refueling_open_shadow_20261002/report.json` trial observed
the door open in 85/85 frames. The twelve-second native Ready trial observed it
open in 205/205 frames, but recorded **no radio callback or bound Ready state**.
An accepted dispatch does not prove a radio call. The trial scorer now requires
the requested switch/radio observations and stops after failure, preserving the
capture separately. Older setup acknowledgements contained an erroneous error
string even when `ok` was true; that Lua formatting bug is fixed and tested.

The installed Input environment resolves the named Ready command to 1760 in
this DCS build. The mission-side communicator objects expose IDs but no
`sendRawMessage` method; the isolated user hook has no initialized radio panel.
These observations do not justify manufacturing a Ready/clearance callback.

The station runner is now concrete and defaults to shadow:

```powershell
uv run python -m dcs_ai_pilot refuel station-trial `
  --output logs/refueling_station_new_trial `
  --log "$env:USERPROFILE/Saved Games/DCS.openbeta/Logs/dcs.log" `
  --mission "$env:USERPROFILE/Saved Games/DCS.openbeta/Missions/DCS-AI-Refueling-Shadow-20261001-v4.miz" `
  --tanker='- Arco Tanker' --duration 5
```

It verifies the fixture hash, takes exclusive session ownership, resets, opens
AIR REFUEL while paused, resumes, and prepares precontact-only guidance. It
records independent paired telemetry and session timing, readiness, commands,
control acknowledgements and disarm reasons. The live variant additionally
requires `--arm --confirmation 'ARM DCS AI PILOT'` supplied personally by the
user. It can attempt arming once, runs for at most 1..10 control seconds, cannot
advance toward contact, never re-arms after a fault, and disarms/pauses on exit.
A live result needs a DCS control acknowledgement and observed duration release;
this is only a bounded station experiment, never full refueling qualification.

`logs/refueling_station_shadow_20261002/report.json` completed with **no arming
attempt**, open-door observations, 177 session samples and 21 samples passing
all live arming gates, including independent UDP/log agreement and measured 1x
rate. The first/last eligible sample times were 1.064/2.305 s; this is not one
continuous safe interval. DCS finished offline and paused in generation 2.
One previous launch stalled on a black screen, was recorded in
`logs/refueling_black_launch_20261002.log`, and was recovered before this run.

The persistent precontact replay started at 1.024 s and emitted nine prospective
commands before latching a fault at 1.564 s. Tanker angular rate briefly rose to
0.03533 rad/s, above the unchanged 0.035 limit; later uncontrolled relative speed
exceeded 12 m/s. The replay does not predict what applied control would do. It
proves that a controlled calibration must be bounded and may stop early.
Artifact: `logs/refueling_station_shadow_20261002/replay-with-rehearsal.json`.

Validation: **302 tests passed**, including the independent plant/session
boundary, setup Lua/Python parity, observed setup scoring, shadow default,
single arming attempt, fault cleanup and acknowledgement requirements.
Repository-wide Ruff and `git diff --check` passed. Full output:
`logs/refueling_station_regression_20261002.txt`.

The updated full pipeline also passed 262 offline attempts and three native
setup/shadow trials: 88, 87 and 86 frames, with AIR REFUEL open in all 261 and
maximum gap 63 ms. No Ready or contact was observed. Artifacts:
`logs/refueling_prepared_pipeline_20261002/{offline,dcs-shadow}/report.json`.

After the user's exact arming confirmation, the first five-second maximum live
station trial attempted arming at 1.015 s and latched disarmed by 1.065 s with
`fresh refueling frame required`. It recorded no positive control acknowledgement
and returned the occupied offline V4 mission paused in generation 6. This is
an integration failure, not a station-holding or axis-calibration pass. Artifact:
`logs/refueling_station_live_20261002/report.json`.

Investigation found a clock-ordering race: a foreground arm/readiness call could
poll the log while the control thread waited for its lock. The loop then used
its earlier UDP-arrival time to evaluate the newer log receive timestamp,
incorrectly rejecting a fresh frame as future-dated. The loop now evaluates
freshness using a clock read inside the lock while preserving the true UDP
arrival time for telemetry age and simulation-rate checks. The 150 ms limit
and fault latch are unchanged. An independent-plant regression reproduces the
failure with the prior ordering and passes with the correction. The full suite
passes **303 tests**; Ruff passes. Output:
`logs/refueling_clock_fix_regression_20261002.txt`.

Trial logs now preserve arming/disarm transitions even when no new telemetry
timestamp arrives, and include wall-clock and telemetry-age diagnostics.

The separately confirmed clock-corrected trial armed at 0.957 s and recorded
**nine positive DCS control acknowledgements** from 1.067 through 1.477 s. The
tanker angular-rate guard then latched disarmed at 1.537 s; DCS returned paused
in generation 8. This validates the command path and fault release, but its
roughly half-second response is insufficient for axis or station qualification.
Artifact: `logs/refueling_station_clockfix_live_20261002/report.json`.

## Tanker roll tracking refinement

An explicit experimental `--tanker-rate-limit 0.040` is available for the single
station trial; the normal controller, session and MCP defaults stay at 0.035
rad/s. Values above 0.040 are rejected. The setting bounds total tanker angular
velocity, including pitch/roll motion, and is recorded in the trial setup and
profile status. Other proximity, receiver-envelope, freshness, expiry and fault
gates are unchanged. Live trial manifests now include Python source hashes and
the installed capture/setup/practice-hook hashes.

Testing the larger envelope exposed roll-in lag: at 1.8 deg/s tanker roll rate,
the earlier controller lost contact at about 94.95 s and separated after only
reaching 0.71235 fuel fraction. COMPLETE after that breakaway is not a successful
refuel. The correction leads the tanker's measured longitudinal roll rate while
damping relative roll rate. The independent plant now tests uncertain receiver
roll effectiveness as well as response lag, and the training loop randomizes
both receiver response and tanker roll rate. The nominal axis response used by
this controller is still an unqualified DCS calibration.

Sixteen additional cases cover both 20-degree turn directions, four headings,
8 m/s wind and 85%/115% receiver roll effectiveness at the faster tanker roll
rate. All complete transfer, disconnect and separation with contact error below
3 m. Tests also retain the original default and prove that a rate above 0.040
faults and cannot recover without deliberate reset.

The expanded 262-attempt training run passes 16/16 selected training cases,
32/32 held-out cases, 48/48 regression cases and 6/6 fault cases. Selected
candidate worst held-out contact error is 1.333 m; baseline is 1.334 m on the
same new scenarios. These are synthetic results. Artifact:
`logs/refueling_turn_training_20261002/report.json`.

The new 0.040 shadow rehearsal recorded 27 arming-eligible samples, from 0.956
through 2.346 s, and returned paused/disarmed in generation 9. Its persistent
uncontrolled replay eventually faults on relative speed at 2.386 s; it no longer
faults on the earlier measured tanker motion. Artifact:
`logs/refueling_turn_shadow_20261002/report.json`. The following separately
authorized trial then used this setting for live control.

The full suite passes **305 tests**, repository-wide Ruff passes, and the real
MCP stdio probe starts the server, enumerates 13 tools and calls read-only status.
Full output: `logs/refueling_turn_full_regression_20261002.txt`.

## First completed control interval: station keeping failed

The third personally authorized trial armed at 1.003 s, recorded 88 session
samples with positive DCS control acknowledgement, and released at its five-second
limit without a reported fault. It finished offline, paused and disarmed in V4
generation 10. The historical runner called this `trial_completed`; that status
only checked acknowledgement and timer release. It did **not** establish station
keeping. Artifact: `logs/refueling_turn_live_20261002/report.json`.

Independent capture during acknowledged control shows the receiver advancing
from 68.40 m aft to 24.58 m aft. Station error grew from 6.66 m to 41.55 m,
relative speed peaked at 11.80 m/s, and the controller entered BREAKAWAY at
4.733 s. There was zero stable dwell, zero contact and no observed fuel gain.
Separation was incomplete when the timer withdrew authority.

The runner now scores actual motion separately from execution. A station pass
requires three continuous seconds within 2 m of precontact and below 0.4 m/s
relative speed, ending stable, with no breakaway/fault. Independent capture must
match nearby positive control acknowledgements from the current session. Empty
data, shadow-only samples, gaps, reversed time and breakaway cannot produce a
pass. Completed control with failed station keeping returns
`control_completed_station_failed` and a nonzero CLI exit status.

Saved trials can be checked without opening a simulator or control socket:

```powershell
uv run python -m dcs_ai_pilot refuel assess-station `
  --trial logs/refueling_turn_live_20261002 `
  --output logs/refueling_station_review_new.json
```

The corrected retrospective assessment is
`logs/refueling_turn_live_20261002/station-assessment-v2.json`; the historical
capture, source manifest and report are preserved unchanged.

## Delayed response and revised startup fixture

In the live trace, closing speed continued increasing while throttle was being
reduced. The original independent plant applied acceleration immediately and
started already trimmed. It now supports separate first-order thrust and pitch
response delays, initial closing/sink speeds and initial accelerations. These
are stress models, **not** identified DCS aerodynamics. The short live trace
does not establish engine time constants, axis gains or steady trim.

The controller low-pass filters measured vertical/forward velocity trends and
uses them to damp delayed response. Throttle reduction slew changes from 0.15
to 0.50 units/s; increase slew remains 0.15 units/s. Existing command limits,
expiry, receiver envelope and default 0.035 tanker rate guard remain unchanged.
Five independent startup cases with 0.5..3 s response delay recover and retain
precontact without breakaway, including a 5.55 m/s initial closing speed and
5.5 m/s sink. These corrections have not yet been qualified in live control.

The complete session regression also exposed a post-release reporting defect:
continued uncontrolled simulation could overwrite a completed trial with a
later proximity fault. Release now freezes the trial controller's terminal
state and returns inactive commands. Feed/readiness inspection remains available;
only another deliberately confirmed arm resets the released controller.

The new training run randomizes pitch/thrust response delay as well as the
existing dynamics. It passes 16/16 selected training, 32/32 held-out, 48/48
regression and 6/6 fault cases across 262 attempts. Selected worst held-out
contact error is 1.367 m versus 1.369 m for the baseline configuration on the
same scenarios. Candidate settings remain artifacts, not installed defaults.
Artifact: `logs/refueling_lag_training_20261002/report.json`.

The V5 fixture starts 130 m aft and 12 m below the tanker to provide more room
for startup acquisition; the commanded precontact station remains 65 m aft.
It explicitly forces `mission.forcedOptions.fuel=false`. The installed DCS
MissionOptionsView maps that field to UNLIMITED FUEL; V4 had no forced value,
contained `options.difficulty.fuel=true`, and its latest trace showed constant
fuel throughout. The original ED mission, V4 fixture, weather, loadout and
tanker route are unchanged. The new mission and setup metadata are under
`logs/refueling_fixture_v5_20261002/`; SHA-256 is
`7119634761871058c56c0b0fc48142f16c9ca419abb6eb81f35b2d53966b1f4d`.

Validation: **311 tests pass**, including all landing tests, station scoring,
delayed startup, full refueling session/release and mission-copy checks. Ruff
and `git diff --check` pass. Test log:
`logs/refueling_lag_full_regression_20261002.txt`.

V5's first launch stalled before the practice hook replied; the shadow runner
stopped without arming. Its log is preserved as
`logs/refueling_v5_stalled_launch_20261002.log`. After recovery of that verified
launch, the disarmed rehearsal succeeded: 176 valid frames, AIR REFUEL open in
all 176, maximum gap 62 ms, and 19 samples passing the arming gates. The first
and last eligible status times were 1.345 and 2.306 s. It returned the occupied
offline mission paused in generation 2. Receiver fuel decreased from 0.597276
to 0.591845 during the capture, confirming that consumption is now observable.
There was no Ready call, contact or control acknowledgement. Artifact:
`logs/refueling_lag_shadow_retry_20261002/report.json`.

The tanker pitches during spawn; early V5 frames are above the permitted
tanker-relative corridor even at a lower world altitude. Replay now uses the
same STABILIZE/WAIT_CLEARANCE starting gate as live arming, instead of starting
on a frame already demanding BREAKAWAY. All seven replay-loop tests pass after
that correction, including a new corridor regression. The V5 start stress
experiment uses an independently eligible 1.386 s capture frame and passes five
0.5..3 s lag cases. It takes approximately 70 simulated seconds to establish
station from this farther start; a short live calibration must not be described
as full acquisition. Artifact: `logs/refueling_v5_start_stress_20261002_v2.json`.
The earlier scratch stress report selected a mismatched status/observation
timestamp and is invalid as evidence for the live arming state.

The current source passes Ruff and the MCP stdio probe (13 tools, read-only
status); the bridge doctor confirms its asset and a free telemetry port.

## Native addressed radio and correct transmitter

The read-only GUI and mission-manager probes did not expose native radio
communicators. The separate main simulation state, named `server`, did: the
initialized panel exposed the occupied receiver and its real communicator,
with named Intent and Ready message constants. The unsuccessful GUI permission
experiment was removed and its original configuration restored before this
investigation. Probe evidence is preserved in `logs/refueling_gui_probe_20261002/`,
`logs/refueling_gui_enabled_probe_20261002/`, `logs/refueling_native_probe_20261002/`
and `logs/refueling_server_probe_20261002/`.

The v2 setup protocol accepts only status, AIR REFUEL OPEN, and one addressed
Intent/Ready sequence for an exact tanker name. It retains localhost binding,
250 ms endpoint/player/mission/generation leases, offline airborne checks,
disarmed session ownership and no automatic retries. Names are encoded as data
and quoted in fixed Lua; arbitrary commands and source are not accepted.
The native path verifies the actual receiver, its communicator, and the selected
friendly KC-135 service before dispatch. Its optional installer adds only the
`server` target to the known trusted-userhook policy, with backup and idempotence;
ordinary installation never changes that policy.

The first native trial captured Intent but no tanker reply. It revealed that
addressing the right tanker does not select the aircraft's transmitter.
The corrected setup uses the tanker's live frequency and modulation to select
F-16 COM1/UHF (device 36) or COM2/VHF (device 38), checks power and intercom
availability, tunes/selects the transmitter, and reads the actual device back
before sending. It follows the radio-device methods used by the installed ED
`RadioCommandDialogsPanel.lua`; it does not inject menu keys or fake callbacks.
Capture hook v5 independently reads both cockpit radios during native callbacks.

**Arco in V5 uses COM1/UHF, 305.000 MHz AM.** The first corrected 15-second trial
recorded Intent and Arco's reply, but its 10.07-second reply did not finish until
after the capture ended. Ready was correctly withheld. A separate 30-second
disarmed rehearsal then recorded:

| Model time | Independently observed radio event |
| --- | --- |
| 1.405 s | Player addresses Arco1-1 and requests rejoin. |
| 7.526 s | Arco addresses Colt 1 and directs proceed to pre-contact. |
| 17.878 s | Player calls Ready Precontact after Arco finishes speaking. |
| 20.788 s | Arco replies Return Precontact. |

Both radio dispatches selected device 36/AN-ARC-164. Independent cockpit readings
were 305000210 Hz during Intent and 305000429 Hz during Ready, AM, powered;
COM2 stayed at 127000036 Hz. The sub-kHz differences are present in the simulator's
radio readback. Dispatch-time receiver/tanker differences were under the 500 Hz
verification limit. The capture contains 522 paired frames, AIR REFUEL open in
all 522, 212 frames bound to the observed Ready call, maximum gap 61 ms, and no
contact or Cleared Contact. It finished offline, paused and disarmed in generation
3, with no arming attempt. Artifact:
`logs/refueling_radio_exchange_shadow_20261003/report.json`.

The first paired frame after Ready (17.928 s) measured the uncontrolled receiver
220.75 m ahead and 177.48 m below the tanker, with 35.41 m/s relative forward
velocity. Return Precontact is therefore consistent with the aircraft being far
outside the precontact/boom station; it is not a failed radio test. These disarmed
runs verify communications only. A controlled flight must establish and retain
the precontact station before Ready, then approach the contact station only on
observed clearance. The synthetic station offsets are not live boom calibration.

Radio shadow trials may now run up to 60 seconds to accommodate native speech;
the PowerShell loop defaults to 30 seconds when `-CallReady` is selected. The
live station-control limit remains ten seconds. Tests reject wrong radios,
unsupported band/modulation, failed tuning/readback, mismatched receiver/tanker,
unaddressed or stale replies, repeated dispatch, and overlong trial durations.
Full regression: 316 tests passed (`logs/refueling_radio_selection_regression_20261003.txt`),
then all 13 trial tests passed after extending only the disarmed radio window.
Ruff and both Lua hook verifiers pass. Landing behavior and axis-control code
were not changed by this radio work.

The complete training/shadow pipeline then passed: 262 offline attempts, selected
candidate c006 with 16/16 training, 32/32 held-out, 48/48 regression and 6/6 fault
cases; worst held-out contact error 1.367 m. Three automatic DCS resets each
completed the Intent/reply/Ready/Return exchange on COM1/UHF, 305 MHz AM. They
captured 518, 519 and 523 paired frames, 210 Ready-bound frames each, maximum gap
71 ms, and zero contact/cleared frames. It finished generation 6 paused/offline
and disarmed, with no arming attempt. Artifacts:
`logs/refueling_radio_pipeline_20261003/offline/report.json` and
`logs/refueling_radio_pipeline_20261003/dcs-shadow/report.json`.

A final precontact-only shadow rehearsal with the current hooks and explicit
0.040 rad/s tanker limit passed the arming checks on 19 samples from 1.365 to
2.325 s. It made no arm attempt and received no active-control acknowledgements.
It finished generation 7 paused/offline and disarmed. Artifact:
`logs/refueling_radio_station_shadow_20261003/report.json`. The pending request
for one ten-second controlled trial remains unapproved; the earlier five-second
authorization was already consumed by the recorded V4 trial.

These results qualify the automated radio exchange in this fixture. Return
Precontact is not clearance to approach the boom. Station acquisition, contact,
fuel transfer and separation still need controlled DCS evidence.

## Holding station during the native radio exchange (2026-10-03 UTC)

The radio-only shadow fixture deliberately lets the aircraft coast. It cannot
establish the boom station. The new optional `radio_mission` parameter on session
and MCP refueling preparation connects native Intent/Ready to the deterministic
station controller. It is disabled by default and never transmits while the
session is disarmed. Existing post-Ready and precontact-only preparation defaults
are retained; no landing controller or DCS hook change is needed for this path.

After an exact, separately authorized arm, the worker requires a matching active
DCS control acknowledgement and three seconds within 2 m of the configured
precontact point and below 0.4 m/s relative speed. Intent is sent once. The fresh
log feed supplies the actual native Intent callback and addressed tanker reply;
the entire reply must finish before Ready. Fresh receiver identity, station,
door/no-contact state, flight envelope, simulation rate and authority token are
checked again immediately before the one nonblocking localhost radio send.
Status and response waits run outside the flight-control lock. Disarm, a new
session token or a replaced profile invalidates a pending worker; a timeout or
uncertain dispatch latches disarmed and cannot automatically retry.

With this explicit option, a full profile may hold before the Ready call, but
cannot enter CLOSURE without independently observed Ready and fresh clearance.
Losing Ready after it was observed remains a fault. Precontact-only mode cannot
enter closure even if both signals are present. Unaddressed replies expire the
radio sequence after 45 seconds. These are deterministic control gates, not
claims that the synthetic station coordinates match the live DCS boom.

The independent-plant session test exercises actual log parsing, telemetry UDP
parsing, command encoding and the native-radio worker's dispatch gate. Its
scripted 6.02-second Intent and 10.07-second tanker reply require more than 16.3
seconds of continuous hold between calls; station error stays below 2 m. The
same session then acquires synthetic contact, transfers fuel above 0.85 through
a 15-degree tanker turn, requests disconnect, separates and disarms. Separate
assertions cover stale/drifted/wrong-receiver transmission, lost Ready, an
unaddressed reply, uncertain dispatch, cancellation during a blocked radio
status request and the absence of a flight lock during response waits.

`run_refueling_test_loop.ps1` now runs the refueling regression suite before parameter
search or DCS capture. A failed integration gate stops the pipeline before DCS
is launched or reset. Live station acquisition, boom geometry and fuel transfer
remain unqualified. The ten-second station-only authorization available at this
stage did not authorize the longer combined-radio workflow and has since been
consumed. No live authorization remains outstanding.

The follow-up live shadow capture exposed a startup ordering issue: UDP can
precede the first paired log frame, and the first exported relative velocity
can be outside the arming corridor. The adapter now waits, disarmed, for the
same starting gates used by an explicit arm. It reports `shadow_wait_reason`
while waiting. Once guidance starts, stale data and envelope violations still
latch; this wait cannot reset an armed, completed or faulted attempt.

The corrected DCS rehearsal (`logs/refueling_station_envelope_shadow_20261003/`)
started prospective STABILIZE guidance at model time 1.366 s and found 19
arming-ready samples. Continued uncontrolled coasting subsequently exceeded
the relative-motion envelope and correctly latched FAULT. This is an arming
and shadow-startup check, **not** a successful station hold. It made no arm
attempt, recorded no active-control acknowledgement, and ended generation 10
paused/offline/disarmed. Earlier incomplete-startup captures are retained in
`refueling_station_guard_shadow_20261003` and
`refueling_station_startup_shadow_20261003` for comparison.

The automated offline pipeline passed 262 attempts with 16/16 training,
32/32 holdout, 48/48 regression and 6/6 fault cases (candidate c006, maximum
held-out contact error 1.367 m). Its seven radio/station integration tests also
passed. Artifact: `logs/refueling_station_radio_pipeline_20261003_v2/`.
Subsequent startup regressions are included in the complete test suite.
Final regression: **327 tests passed** in
`logs/refueling_radio_station_regression_verified_20261003.txt`. Ruff, both
refueling Lua verifiers, the 13-tool MCP stdio probe and bridge diagnostics also
passed. The final read-only check confirmed generation 10 paused/offline and
telemetry port 34390 available, with no active controller.

## Authorized V5 trial and revised precontact fixture (2026-10-03 UTC)

The user supplied a fresh exact confirmation for one ten-second maximum V5
precontact trial with the existing delayed-response corrections and explicit
0.040 rad/s tanker angular-rate limit. The runner attempted exactly one arm,
at model time 1.306 s. It logged 20 active-control status samples before the
relative-motion guard stopped the trial at about 2.506 s. The 21 nearby paired
capture samples measured relative speed increasing from 7.878 to 12.093 m/s,
crossing the unchanged 12 m/s limit. Position moved from
(-131.50, -3.02, -2.61) m to (-122.67, -11.15, -1.87) m in the tanker frame;
error to the configured precontact station fell from 67.15 to 57.71 m, but
stable dwell remained zero. It did not complete ten seconds or qualify station,
contact, fuel transfer or separation. It disarmed and paused automatically in
generation 11. That confirmation is consumed; the runner did not re-arm.

Artifacts: `logs/refueling_station_lagfix_10s_live_20261003/report.json`,
paired capture, session recording, source/mission hashes and
`response-analysis.json`. The read-only analysis compares a separate V5 shadow
reset within 75 ms of each sample and decomposes relative velocity into
translation and tanker rotation. By the last pair, controlled pitch was about
1.97 degrees versus 1.30 degrees in the shadow capture, and descent was about
0.20 m/s slower. Receiver speed was also lower after throttle reduction. These
observations support the intended response direction but are too short and
confounded by startup transients to identify gains, trim or time constants.
No controller gain, axis sign, slew rate or envelope limit was changed.

V6 tests a more appropriate precontact starting condition. It starts 65 m aft
and 18 m below the tanker in mission/world coordinates, reducing the receiver's
mission start speed by 6 m/s to 205.2083 m/s; the tanker remains at 211.2083 m/s.
The additional world vertical offset accounts approximately for the tanker's
pitched body frame. These are fixture offsets, not calibrated boom coordinates.
The original mission, weather, receiver loadout, tanker route and unlimited-fuel
disabled setting are preserved. The builder now accepts a bounded -10..10 m/s
receiver-only speed offset; tests verify both receiver waypoints, unchanged
tanker/weather/source content and rejection of invalid offsets.

New fixture: `logs/refueling_fixture_v6_20261003/DCS-AI-Refueling-Shadow-20261003-v6.miz`.
SHA-256: `1a30227c2bb4da5c4ed178eaf33582b2197dbfd80aa107e711600671b6287b8f`.
Its automated disarmed rehearsal captured 266 valid paired samples, AIR REFUEL
open in all samples, maximum gap 61 ms, and 59 arming-ready status samples from
0.985 through 4.225 s. The first eligible state was approximately
(-75.01, -11.92, -1.98) m, velocity (-0.45, -1.86, -1.67) m/s: 10.20 m station
error and 2.54 m/s relative speed. Continued uncontrolled drift later faults as
expected. No radio call, clearance, contact or active-control acknowledgement
occurred. Artifact: `logs/refueling_v6_station_shadow_20261003/report.json`.
It finished generation 2 paused/offline/disarmed, with telemetry port 34390 free.
The revised fixture passes its two builder tests and targeted Ruff checks;
the unchanged flight controller's complete 327-test regression remains recorded
above. A new deliberate confirmation is needed for a controlled V6 trial.

## V6 bounded control and response-model correction (2026-10-03 UTC)

The fresh exact confirmation for V6 was consumed by one ten-second precontact
trial, with the existing .045 pitch velocity gain and explicit 0.040 rad/s tanker
limit. The runner armed at model time 0.895 s and released at 10.927 s. It received
176 active-control acknowledgements, with 180 nearby independent paired samples.
There was no FAULT or BREAKAWAY and no pause error. The entire controlled trace
remained in STABILIZE: **control duration completed; station holding failed**.

Initial relative position was (-74.985, -11.831, -1.900) m and velocity
(-0.576, -1.487, -1.859) m/s. The final pair at 10.907 s was
(-51.209, -13.000, 0.181) m and (0.649, 2.680, 0.264) m/s. Station error peaked
at 16.552 m and ended at 13.828 m; relative speed peaked at 7.729 m/s and ended
at 2.770 m/s. Stable dwell was zero. No Ready call, clearance, contact or fuel
transfer was claimed. This was a station-only trial and made no radio call;
the previously verified Arco radio remains COM1/UHF, 305 MHz AM.

Evidence: `logs/refueling_v6_station_live_20261003/report.json`, its paired/session
recordings, and `response-analysis.json`. The analysis script
`.lab/analyze_refueling_station_trial.py` associates recorded commands and a
separate reset's shadow samples within 75 ms. This shows response direction and
overshoot; it cannot validate hypothetical commands or uniquely identify DCS
axis gains. The trial ended paused/offline and disarmed in generation 3.

The installed Eagle Dynamics **DCS F-16C Early Access Guide**, Fuel Control Panel,
page 67, confirms that AIR REFUEL OPEN below 400 knots selects takeoff/landing
FLCS gains. The manual's mode description does not identify the axis transfer
function used here. The new `RefuelingPlant(pitch_model="rate")` is therefore an
explicit, independent stress hypothesis: stick deflection requests pitch rate,
attitude affects the lagged flight path, and releasing the stick does not itself
arrest a climb. It includes unequal push/pull authority, a small deadband, speed
and IAS/TAS scaling. The original acceleration model remains available and is
still tested. Neither model is a calibrated F-16 flight model or boom model.

The unchanged controller completed only 8/16 full sequences in the rate-response
comparison. Increasing the velocity-error gain from .045 to .070 completed all
16 and all 19 startup stress cases. The acceleration lead remains 0.8 seconds,
pitch limit remains +/-0.18, and pitch slew remains 0.25 per second. No landing
code, radio, hook, protocol, throttle gain or airborne envelope changed in this
correction. Comparison artifacts are `logs/refueling_rate_probe_20261003.json`
and `logs/refueling_rate_sequence_probe_20261003.json`. These cases were used to
choose the correction; they are not held-out evidence.

The training loop now freezes its selected candidate before evaluating a separate
seeded set of rate-response cases, and evaluates the live default configuration
as well as the uninstalled selected candidate. A failure of either response set
fails the overall gate. The first expanded loop passed 294 attempts, including
32/32 response cases for the selected candidate, maximum contact error 1.568 m:
`logs/refueling_response_pipeline_20261003/offline/report.json`. The final run in
`logs/refueling_response_final_20261003/offline/report.json` passed **326 attempts**,
including 32/32 rate-response cases for each configuration. Worst contact error
was 1.582 m for the default and 1.568 m for the selected configuration. All 48
geometric regression cases and six fault cases passed. No parameter search
installs its candidate into live control.

Final regression: **332 tests passed** in
`logs/refueling_response_full_regression_final_20261003.txt`. This includes the
separate landing tests and the extended station window's default-disarmed,
one-arm, timeout and fault-latch assertions. Ruff, export Lua expiry/actuator-fault
verification, bridge diagnostics, the demo and 13-tool MCP probe also passed.

The station runner now accepts an explicit maximum of 60 seconds while retaining
the ten-second default. Ten seconds was enough to prove bounded actuation, but
the independent startup cases take longer to acquire a stable station. The
extended window still allows only one deliberate arm, uses the same command
expiry and fault latch, and disarms/pauses on completion or fault without retry.
An unarmed rehearsal uses the requested profile but captures at most 15 seconds.
The earlier ten-second confirmation does not authorize this extended trial.

The revised gain's shadow rehearsal found 60 arming-ready status samples from
1.015 through 4.316 s, with 255 valid paired frames and a maximum gap of 63 ms.
AIR REFUEL was open throughout; no arm, active acknowledgement or radio call
occurred. The 60-second profile used the bounded 15-second shadow capture and
ended generation 2 paused/offline/disarmed. Evidence:
`logs/refueling_v6_response_shadow_20261003/report.json`. DCS PID 63992 was launched
after process/log evidence confirmed the earlier instance had exited normally.

## V6 extended trial and thrust-trim correction (2026-10-03 UTC)

The user then supplied the exact phrase for **one** 60-second maximum trial with
the revised pitch gain. Source and mission hashes matched the preceding shadow
setup. This confirmation was used once. The runner armed around model time
1.055 s and stopped at 41.082 s because a paired frame's wall-clock age reached
0.187 s, beyond the unchanged 0.150 s limit. It received 730 active-control status
samples and 698 nearby independent pairs. The independent recording had 716
frames and a maximum model-time gap of 61 ms; this does not disprove the observed
wall-clock stall. The trial did not finish its duration, did not retry, and
ended generation 3 paused/offline/disarmed with no pause error.

The final independent relative position was (-48.660, -11.442, 0.050) m and velocity
(0.100, -0.295, 0.057) m/s. Relative speed was down to 0.316 m/s, but the receiver
was still 16.350 m from the requested station. Stable dwell was zero. There was
no Ready call, clearance, boom contact or fuel transfer. Evidence is in
`logs/refueling_v6_response_live_20261003/`, including the original report,
paired/session recordings, response analysis and the hash-matched
`controller-used.py` source snapshot.

Read-only reconstruction using that controller and independent frames reached
the old -0.2 throttle-integral bound at 9.946 s and remained there. Recorded
throttle after 25 s had median 0.317. With nominal trim 0.6, the old bound could
only learn a base of 0.4; the remaining correction depended on a persistent
speed error, preventing a return to the requested aft station. Frame-time
reconstruction is not an exact replay of the live control scheduler, but the
recorded command and sustained position/velocity offset agree with this limit.
Artifact: `trim-analysis.json` in that live-trial directory.

The controller now learns trim across the **existing** 0.15..0.85 throttle range,
with conditional integration to avoid accumulating farther into output saturation.
The nominal trim, proportional/integral gains, pitch gain, command expiry, slew
limits and envelope/freshness guards are unchanged. Six independent tests span
both response models and trim biases of -0.32, -0.29 and +0.20. The old controller
failed both negative-bias cases in both models; the correction acquired station
in all six. Rate-response holdouts now also cover the wider -0.32..+0.20 trim
range. These results do not yet qualify the correction in DCS.

The station scorer now includes session-level interruptions. A freshness fault
can leave the last controller guidance frozen at STABILIZE; that must not make
`no_breakaway_or_fault` true. A regression verifies that even a preceding stable
hold cannot mask a session fault, while normal timed release remains valid.
The stopped trial's corrected read-only score is
`logs/refueling_v6_response_live_20261003/station-assessment-reviewed.json`;
the original recording and report are preserved.

The trim correction passed **334 tests** in
`logs/refueling_trim_full_regression_20261003.txt` and **326 benchmark attempts**
with fresh seed 20261003 in `logs/refueling_trim_pipeline_20261003/offline/`.
All 32 rate-response holdouts passed for both the default and selected controllers;
maximum contact errors were 1.510 m and 1.522 m respectively. All 48 geometric
regression cases and six fault cases passed. Candidate c007 is an uninstalled
training artifact; the live default retains its original trim and closure settings.
Ruff and whitespace checks passed. No landing implementation was changed.

The corrected trim controller then passed the live **disarmed** rehearsal in
`logs/refueling_v6_trim_shadow_20261003/report.json`: 263 paired frames, AIR REFUEL
open throughout, maximum gap 61 ms, and 58 arming-ready samples from 1.055 through
4.326 s. There were zero active-control acknowledgements and no arm attempt.
It ended generation 4 paused/offline/disarmed. As before, continued uncontrolled
coasting is not a station-hold test.

## V6 trim trial and timing diagnosis (2026-10-03 UTC)

The user authorized one 60-second maximum precontact-only trial with the trim
correction. That authorization was used once. The receiver came within **1.215 m**
of station, with final relative speed **0.490 m/s**, and reached **1.620 seconds**
of continuous stable dwell. This is an improvement over the previous 16.350 m
offset, but it fails the required three-second hold and ending-speed criterion.
It also stopped on a freshness fault: paired-frame age **0.188 s**, above the
unchanged **0.150 s** limit, at the last accepted model time **41.242 s**.

Evidence: `logs/refueling_v6_trim_live_20261003/`. There were 732 active-control
status samples and 697 nearby independent pairs. The final relative position was
(-65.569, -10.927, 0.041) m and velocity (0.468, -0.135, 0.054) m/s. The native
flight recording was preserved as `native-recording.trk`. No Ready call, contact
or fuel transfer occurred. The session fault correctly fails the independent
station score even though its last guidance label remains STABILIZE. The trial
ended generation 5 paused/offline/disarmed without a pause error or re-arm.

Both extended trials stopped near 41 s. In the native DCS log, the next paired
frame after the trim trial's last accepted frame arrived 270 ms later, with a
245 ms model-time gap. The trial recorder had already stopped before that late
line, so its smaller recorded maximum gap did not disprove a native output gap.
The source of the gap remains unproven; neither the controller nor the freshness
limit was changed in response.

A subsequent 60-second **disarmed** timing capture did not reproduce the stall
around 41 s. It recorded 2,901 host status snapshots and 868 paired frames;
the maximum native log gap was 64 ms, maximum host poll gap 32 ms, and maximum
observed UDP age 79 ms. The uncontrolled receiver left the hook's 2 km radius
after model time 50.344 s. That expected later loss is not station evidence or
the earlier 41-second fault. Generation 6 ended paused/offline/disarmed.
Files: `logs/refueling_v6_timing_shadow_20261003/`, including `timing-analysis.json`.

The exporter now emits separate, read-only `DCSAI_EXPORT_TIMING/1` diagnostics:
the maximum interval between native export callbacks, its model-time advance,
and the time spent in the previous callbacks versus this pilot's callbacks.
Records use LuaSocket wall time and are emitted about once a second or after a
slow frame. Missing/reset clocks cannot grant control or extend expiry. Existing
callbacks still run once in their original order. This instrumentation is for
diagnosis, **not a claimed fix** for the stall.

The trial runner now pauses before collecting a final bounded log tail, retaining
a delayed diagnostic without resuming, re-arming or sending another radio call.
Reports preserve native timing records, session-observed ages and the installed
exporter's hash. Malformed timing records remain diagnostic errors; timing data
cannot substitute for independent geometry, fresh telemetry or control proof.

Validation passed **338 Python tests**, the Lua expiry/reset/actuator-fault and
timing assertions, and Ruff. The previously passed 326-attempt benchmark still
uses the identical controller. Source:
`logs/refueling_timing_full_regression_20261003.txt`. The targeted installation
backed up the old exporter and verified the loader, landing hook, refueling hooks
and practice hook were unchanged: `logs/refueling_export_timing_install_20261003/`.
Only a mission reset was needed; the export environment reloads on mission load.

The instrumented shadow rehearsal passed in
`logs/refueling_v6_timing_shadow_ready_20261003/`: 261 paired frames, AIR REFUEL
open throughout, maximum paired gap 62 ms, 59 arming-ready snapshots from
1.015 through 4.255 s, and 14 valid timing records. Maximum
native callback interval was 13.224 ms; the largest measured callback duration
was 2.741 ms. There was no arm attempt or active acknowledgement, and generation
7 ended paused/offline/disarmed. The user then supplied exact confirmation for
one 60-second maximum precontact-only diagnostic trial, recorded below.

## V6 diagnostic trial and disarmed native-frame measurement (2026-10-03 UTC)

The diagnostic trial used its authorization once, with the same controller,
trim correction and explicit 0.040 rad/s tanker limit. It armed at model time
1.046 s and recorded **120 active-control status samples** before stopping at
the last session telemetry time **7.927 s**: paired-frame age **0.157 s** exceeded
the unchanged **0.150 s** limit. It never established stable dwell, called Ready,
acquired contact or transferred fuel. Generation 8 ended paused/offline/disarmed,
with no pause error or re-arm. Evidence: `logs/refueling_v6_timing_live_20261003/`.
All live confirmations are now consumed; there is no outstanding authorization.

The retained native log shows **245 ms of wall time** between paired frames at
7.957 and 7.985 s, only **28 ms of model-time advance**. This fault occurred much
earlier than the previous two 41-second faults. The initial timing diagnostic
measured at most 25.858 ms between Before callbacks and 1.652 ms in an individual
callback. Those measurements did not cover the whole stalled frame: pausing can
prevent the next Before callback that would expose the interval.

The diagnostic now measures Before-to-After wall time as `frame_work_s` and
subtracts the measured callbacks as `between_callbacks_s`. These are read-only
observations; they do not change control, freshness or command expiry. Older
records without these fields remain explicitly unknown. The updated parser,
recorder and integration passed **339 Python tests** in
`logs/refueling_timing_v2_full_regression_20261003.txt`, plus Lua regression
assertions. The controller and its 326-attempt benchmark are unchanged.

A subsequent 60-second background capture remained disarmed throughout and
recorded **60 valid timing records**. At model time 2.666 s it measured
**141.121 ms** of native frame work outside the measured export callbacks; the
largest individual callback duration in the capture was **4.580 ms**. A later
Before callback recorded a 143.175 ms interval with 29 ms of model-time advance.
The long frame did not coincide with either recorded observational status read.
Generation 9 ended paused/offline/disarmed without a capture error. Evidence:
`logs/refueling_v6_timing_background_20261003/` and the adjacent
`refueling_v6_timing_background_20261003-monitor.ndjson`.

This confirms that long native frames can occur without active flight control.
It does not identify their cause or prove that the callbacks, other integrations,
renderer or controller caused the earlier live faults. No controller gains,
freshness threshold or fault latch were relaxed.

A further timing-only correction makes mission exit flush completed measurements
without counting time spent paused before exit as native frame work. The Lua
verifier covers that case. Its targeted installation into `DCS.openbeta` is
recorded in `logs/refueling_export_timing_v3_install_20261003/`, with exporter
SHA-256 `3d276b439dcaf239e6ef62d5f1ad74ceebea54340ac519e7f5c2e18c6f1e3ed2`.
The old exporter was backed up; hashes verify the existing export loader,
landing hook, refueling hooks and practice hook were unchanged.

An isolated `DCS.AIPilotRefuelTest` profile was prepared for a disarmed comparison,
but its launch stalled before any window or mission hook became available. The
shadow report in `logs/refueling_isolated_shadow_ready_20261003/` contains zero
attempts and no arm attempt; it is not a performance comparison. The stalled
startup log and process identity were preserved in
`logs/refueling_isolated_startup_recovery_20261003/` before stopping that test
process and restoring the original profile. Its practice hook then verified
the exact V6 fixture paused/offline with the F-16 occupied.

A subsequent 60-second disarmed capture used a separate Python process as a
buffered scheduling heartbeat, plus high-resolution timings around the probe's
status checks, log reads and flushes. Unlike the earlier status-only probe, this
heartbeat does not acquire a session lock or perform per-sample disk writes.
Evidence: `logs/refueling_v6_scheduler_shadow_20261003/`, especially
`scheduler-analysis.json` and `timing-analysis.json`.

The capture recorded 869 paired frames, 2,893 host iterations, 3,856 independent
heartbeat samples during the capture and 59 native timing records. Maximum
native frame work was 16.426 ms, the Before-to-Before interval 19.419 ms, and
paired native-log gap 67 ms. The independent heartbeat's longest interval was
38.196 ms. Probe status checks took at most 0.951 ms, reads 2.411 ms and flushes
0.391 ms. This run did not reproduce a long stall; it cannot establish the
earlier delay's cause or prove that it is fixed. Timing records contain window
maxima, so their reporting timestamps are not necessarily peak-frame timestamps.
As in the earlier disarmed runs, the uncontrolled receiver eventually left the
2 km capture radius; this is not a station-holding test. Generation 2 of the
restored process ended paused/offline/disarmed with no arm attempt or error.

## Freshness after log I/O and restored shadow rehearsal (2026-10-03 UTC)

Review found a separate authority-check defect: refueling could poll a slow log
read and then assess freshness using the time from before that read. The session
now re-samples its clock after refueling polling, preserving both the original
UDP arrival and paired-frame receipt timestamps. Arming and readiness also
recheck UDP age, paired-frame age and simulation-rate freshness after polling.
The change is confined to the refueling path; landing branches and controller
gains are unchanged. It corrects stale-time evaluation, not the cause of the
native frame stalls.

The new independent simulator regression injects a 200 ms read delay after
arming and proves that every command from delay completion onward is disarmed,
even after subsequent fresh frames arrive. Separate arm/readiness cases inject
200 ms and 600 ms reads and prove no session token change, armed command or
started profile. All **341 Python tests** passed, including landing tests, in
`logs/refueling_post_poll_full_regression_20261003.txt`; Ruff passed as well.
The refueling controller remains SHA-256
`2eb182fd89c15f12a8b67cadc8dbde36ec4de9e06271c6863ada6078af146229`,
so its prior 326-attempt benchmark is unchanged.

The final disarmed rehearsal is
`logs/refueling_v6_post_poll_shadow_20261003/`. It prepared the 60-second maximum
precontact-only profile with the explicit 0.040 rad/s tanker limit and captured
15 seconds without arming: 256 paired frames, AIR REFUEL open throughout,
maximum paired model-time gap 88 ms, and **60 arming-ready samples** from
1.027 through 4.327 s. There were zero active-control acknowledgements and no
arm attempt. Fourteen valid native timing records measured a maximum 62.132 ms
frame work interval; observed paired-frame age stayed at or below 125 ms.
Generation 3 ended paused/offline/disarmed without a pause error. The setup
manifest records the tested Python and installed-hook hashes. This is a passed
arming rehearsal, not proof of station acquisition or a full refueling flight.

The user subsequently supplied fresh exact confirmation for one 60-second
maximum precontact-only trial with these checks and unchanged control parameters.
That authorization was consumed by the completed trial below; no live
authorization remains outstanding.

## V6 precontact station-holding pass (2026-10-03 UTC)

The authorized trial in `logs/refueling_v6_post_poll_live_20261003/` completed
the full **60-second** control interval without a fault and passed every
independent station-holding check. It recorded **1,084 active-control status
samples** and **1,049 acknowledged independent paired samples**. The longest
continuous stable dwell was **5.871 s**, exceeding the required three seconds
within 2 m of station and below 0.4 m/s relative speed. The final independent
sample at model time 61.006 s had **1.649461 m** station error and **0.111841 m/s**
relative speed. The controller ended in WAIT_CLEARANCE and released control at
the duration limit.

The capture contains **1,067 paired frames**, all with AIR REFUEL open, no parse
errors, and a maximum paired model-time gap of 93 ms. Sixty valid native timing
records measured a maximum **39.019 ms** frame-work interval; observed paired-frame
age stayed at or below **79 ms**. There were no control interruptions or report
errors. Generation 4 ended paused/offline/disarmed with no pause error or re-arm.
The fixture, source and installed-hook hashes are retained in `setup.json`.

This is live evidence of precontact acquisition and holding in the tested V6
Persian Gulf F-16C/KC-135 setup, with the existing pitch/trim correction and
explicit 0.040 rad/s tanker-rate limit. It does not establish general performance
in other conditions. No Ready call, Cleared Contact, boom contact or fuel transfer
occurred: this was the precontact-only mode. Contact geometry, the complete
radio-to-contact sequence, transfer through tanker turns, disconnect and
separation/breakaway remain unqualified in DCS. The absence of a stall in this
trial also does not identify or eliminate the cause of the earlier native delays.
The trial's exact confirmation is consumed; another live arm requires fresh
exact confirmation.

## Full-sequence runner and V7 fixture (2026-10-03 UTC)

`refuel flight-trial` now prepares one bounded full-profile experiment with
automatic native radio. It defaults to a disarmed rehearsal capped at 15 seconds;
live control requires both `--arm` and the exact personally supplied confirmation.
Control is limited to at most 240 seconds, with no retry or automatic re-arm.
An addressed Return Precontact response before approach ends the attempt.
Cleanup withdraws authority before pausing. Time expiry is a failed full sequence,
even if precontact holding was successful. Setup manifests include runtime limits,
fixture hashes, Python source hashes and installed hook hashes.

The separate assessor recomputes relative geometry from native paired telemetry
and matches it to same-session active acknowledgements. It requires stable
precontact, observed Ready and clearance before approach, contact with sustained
fuel gain, positive transfer during at least five degrees of tanker heading
change, a dedicated disconnect, closed door and stable separation followed by
normal released completion. It reports straight-flight completion separately.
Faults, re-arming, observation gaps and fuel spikes cannot pass. Contact offsets
are reported as observations, not an automatically accepted calibration.

All **390 Python tests** passed in
`logs/refueling_hook_timing_regression_20261003.txt`; Ruff passed. This includes
the independent assessor counterexamples, single-arm runner lifecycle tests,
CLI authorization tests and fixture-preservation tests. The controller and its
326-attempt benchmark remain unchanged.

The scorer matches decision-frame timestamps within the runtime's existing
150 ms UDP/paired-frame envelope while still requiring native clearance before
the actual decision observation. Its pre-Ready dwell subtracts 150 ms of native
Ready observation uncertainty and reports both the observed dwell and conservative
lower bound. This may reject a valid exactly-three-second dwell when finer event
timing is unavailable; it never invents additional stable time.

The accepted V7 archive is
`logs/refueling_fixture_v7_from_v6_20261003/DCS-AI-Refueling-Shadow-20261003-v7.miz`,
SHA-256 `1c6023f29d94f611f585e878b744d5c7bf51037546ba2a7ed23efe22147458d4`.
It derives from the hash-verified V6 archive. Decoded comparison proves exactly
two changed values: x/y of the tanker's second waypoint. All remaining mission
content and nonmission ZIP assets are unchanged. The tanker leg is now 28 km,
with nominal travel time 132.57 seconds; actual turn timing remains unmeasured.
The earlier candidate derived from the changed installed source is marked
rejected in `logs/refueling_fixture_v7_20261003/REJECTED.json` and must not be used.

V7 retains the Persian Gulf F-16C_50/KC-135 setup: receiver altitude 7906.8 m,
mission start speed 205.208 m/s, 65 m aft and 18 m below the tanker, which starts
at 7924.8 m and 211.208 m/s. These are fixture values, not measured indicated
airspeeds. Receiver fuel is 1949 kg; the full unchanged payload is recorded in
the sidecar. Weather retains RainyPreset3, cloud base 800 m, no ground turbulence,
and 2.0616 m/s wind at 8000 m. Axis conventions remain pitch/roll/rudder +1 and
inverted thrust. Arco uses COM1/UHF 305.000 MHz AM, preset 1. The experiment keeps
the explicit 0.040 rad/s tanker limit and unchanged axis, expiry and freshness
limits. Contact target (-25, -8, 0) m remains synthetic and unqualified in DCS.

Disarmed command (the output directory must be new):

```powershell
uv run python -m dcs_ai_pilot refuel flight-trial --output logs/refueling_v7_full_shadow_20261003 --log "$env:USERPROFILE/Saved Games/DCS.openbeta/Logs/dcs.log" --mission logs/refueling_fixture_v7_from_v6_20261003/DCS-AI-Refueling-Shadow-20261003-v7.miz '--tanker=- Arco Tanker' --duration 240 --tanker-rate-limit .040 --wait-ready 120
```

Two initial disarmed V7 rehearsals are recorded in
`logs/refueling_v7_full_shadow_20261003/` and
`logs/refueling_v7_warm_shadow_20261003/`. They captured 256/255 paired frames,
155/156 early arming-ready samples, AIR REFUEL open throughout, and no arm,
radio transmission or active-control acknowledgement. Both ended paused,
offline and disarmed. However, native frame stalls recurred around model time
8.2 seconds: maximum work 211.464/240.097 ms, with recorded feed age reaching
235/188 ms. This exceeds the unchanged 150 ms refueling freshness limit.
The second capture was a reset in the same loaded DCS process, so warm startup
did not remove the observed failure. The initial reports' `shadow_ready` label
only reflected an early ready interval and must not be treated as a clean
timing rehearsal. Saved `shadow-quality-v2.json` reports explicitly mark both
as blocked while retaining the original reports. The runner now grades every
recorded UDP/paired age from the first arming-ready sample onward and all native
post-resume frame-gap/frame-work maxima against 150 ms. Unknown, malformed or
missing evidence fails. Native timing windows include initial settling because
they do not identify the exact peak timestamp; this is deliberately conservative.
These evidence gates change shadow qualification, not the live controller limits.
The running build was DCS 2.9.30.28536 MT. DCS's own log emitted
`ModelTimeQuantizer: ANTIFREEZE ENABLED` at both stalls. These observations
locate a native delay but do not establish its cause.

The paused OPEN reply initially reports native radio unavailable because probing
waits until the unpaused mission reaches one second. The capture then records
successful native radio initialization. Correct live cockpit tuning is verified
at transmission: the guarded dispatcher selects the compatible powered UHF
device, tunes to the selected tanker's current frequency/modulation and reads
the frequency back before sending. These disarmed rehearsals did not transmit
or independently establish a new cockpit frequency readback.

The optional diagnostic V8 fixture is
`logs/refueling_fixture_v8_diagnostic_20261003/DCS-AI-Refueling-Diagnostic-20261003-v8.miz`,
SHA-256 `4529fd3cb78cef63e90a1a636b61c6b5e44bcb9879dc68bcaeb2289e8d55a2bc`.
It removes only active background groups 11, 12, 13, 91 and 173: four IL-76MD
contrail flights and one E-3A. All retained groups, triggers, routes, weather,
player/tanker states and nonmission archive assets are identical to V7, allowing
aircraft-array reindexing. The 30 late-activated groups remain; their nearest
activation-zone boundary starts 57.7 km away. No mission timer or delayed task
was found near eight seconds. The only timed briefing starts after three seconds,
with a 0.2505-second sound and 20-second text display. These facts do not identify
the stall's cause.

The builder's removal option defaults off and rejects known dangling group/unit
references or ambiguous identities. Tests cover the separate group/unit ID
namespaces and conservative rejection of unknown script calls. Static evidence
in V8's `verification.json` proves the default builder reproduces V7 byte-for-byte
and the guarded opt-in builder reproduces V8 byte-for-byte. This is a performance
comparison fixture, not a qualified refueling configuration.

The quiet V7 reference, `logs/refueling_v7_quiet_shadow_20261003/`, also failed
both timing gates with other test/analysis processes idle: maximum native frame
work 188.992 ms, frame gap 191.616 ms, UDP age 234 ms and paired age 218 ms.
The first native stall was reported near model time 7.894 s. It ended generation
4 paused/offline/disarmed. Concurrent test work therefore does not explain away
the observed V7 timing failure.

The initial V8 load wait expired before its hook became available, with zero
capture attempts or arm attempts (`logs/refueling_v8_diagnostic_shadow_20261003/`).
After load, `logs/refueling_v8_loaded_shadow_20261003/` exposed a distinct setup
failure: generation plus the longer fixture path exceeded the existing
160-character telemetry mission-ID limit. The parser rejected all paired frames,
so no sample was arming-ready and no control was activated. Native timing still
recorded a 276.590 ms frame gap; this invalid capture cannot establish a successful
performance comparison. Generation 2 ended paused/offline/disarmed.

A byte-identical copy at `logs/refuel_v8/DCS-AI-Refuel-v8.miz` retains the V8
SHA-256 above and yields a 108-character generation-prefixed mission ID at
generation 2. The original evidence is preserved. Use this short path for V8
experiments; the protocol limit remains unchanged.

The runner now validates the prospective generation-prefixed native filename
before reset and checks it again before cockpit setup. It uses the existing
wire validator and preserves the native filename rather than casefolding it.
Boundary, generation rollover, malformed-generation and Unicode tests prove
rejection occurs without reset, setup, resume or arm. Practice generation counts
load beginnings, so its prefix is a conservative length bound for the refueling
hook's completed-load generation. The short-path V8 launch spent several minutes
in graphics startup; its evidence is preserved in
`logs/refueling_v8_short_startup_20261003/`. The user reported a black screen.
DCS then logged mission-load completion at 16:32:37 UTC and the practice hook
confirmed generation 1 paused/offline with the F-16 occupied. The snapshot's
initial note that the hook was unavailable was superseded by that status check;
this was prolonged startup, not proof of a permanent deadlock.

The valid short-path capture is `logs/refueling_v8_short_shadow_20261003/`.
It recorded 265 paired frames, AIR REFUEL open throughout, 156 early arming-ready
samples and zero arm attempts or active-control acknowledgements. Both timing
gates still failed: native frame gap 200.260 ms, frame work 128.468 ms, UDP age
266 ms and paired age 235 ms. The native stall record is at model time 8.277 s.
Generation 2 ended paused/offline/disarmed without a pause error. Removing the
five background aircraft did not eliminate the observed timing failure.

### Read-only hook phase timing

The refueling hook now records optional wall-clock durations for source install,
radio-observer installation, telemetry preparation, capture dispatch and combined
synchronous capture work. `DCS_AI_PILOT_REFUEL_HOOK_TIMING|` records use the strict
`DCSAI_REFUEL_HOOK_TIMING/1` diagnostic schema. Reports retain these records under
`hook_timing`; they neither grant control authority nor change freshness limits.
Each duration is an independent window maximum, so phase maxima must not be
added together or assigned the record's timestamp as an exact peak time.
Measured work includes synchronous dispatch but excludes the outer offline
guards and timing aggregation/reporting. Deferred mission execution, if used by
DCS's dispatch path, is not bounded by this caller-side measurement. Native
export timing remains a separate measure of frame delay. A zero phase value
does not distinguish no invocation from work below clock resolution.

The optional `socket.gettime` clock opens no socket. Missing, throwing,
nonfinite or backwards clock readings suppress timing evidence while preserving
capture. Lua tests cover slow install and capture attribution, pause/reset
handling, logger failures and unchanged offline/playback guards. Seven focused
Python tests also passed, including a cross-language test that runs the Lua hook
and validates its actual timing records with the Python parser. The existing
normal observation fixture remains unchanged.

The backed-up installation is recorded in
`logs/refueling_hook_timing_install_20261003/`. The installed refueling-hook
SHA-256 is `5ca8bdfbf74cd585d917fdb129ae543e9c1b960460a71e5c77eaef7fc3608a5a`.
Before/after manifests prove the landing hook, exporter, Export.lua loader,
refueling setup hook and practice hook were preserved. This installation is
diagnostic only; it does not establish that the hook caused the observed stalls.

The quiet capture `logs/refueling_v8_hook_timing_shadow_20261003/` recorded
14 valid hook timing windows, with synchronous work no greater than 3.195 ms.
Both shadow timing gates still failed: native frame gap 209.095 ms, frame work
206.966 ms, UDP age 281 ms and paired age 188 ms. The first native stall record
is at model time 8.312 s. Its surrounding hook windows were below 2.396 ms.
This shows a short measured synchronous capture path; it does not rule out
deferred mission work or unmeasured callbacks. Generation 2 ended paused,
offline and disarmed, with no arm attempt or pause error.

### Reversible landing-callback isolation

One comparison temporarily excluded only `DCSAIPilotMissionHook.lua` and
`DCSLandingCoachHook.lua` from DCS startup. Their exact installed bytes were
preserved, then restored as soon as the isolated process finished loading.
All nine installed hook hashes matched afterward; the isolated process retained
its original callback set until the next restart. The refueling/practice hooks,
Export loader, SRS, DTC and Tacview stayed unchanged. Evidence and startup logs
are in `logs/refueling_hook_isolation_20261003/`; capture setup hashes describe
files on disk, so use these startup logs to identify the runtime callback set.

| Same V8 shadow fixture | Native frame gap/work, ms | UDP/paired age, ms | Shadow result |
|---|---:|---:|---|
| Both landing callbacks loaded | 209.095 / 206.966 | 281 / 188 | Failed both timing gates |
| Both landing callbacks excluded | 22.518 / 20.367 | 79 / 94 | Passed both timing gates |
| Both callbacks restored after restart | 131.741 / 118.681 | 235 / 172 | Failed freshness; native timing passed |
| Only legacy callback excluded | 119.614 / 114.702 | 234 / 172 | Failed freshness; native timing passed |

The isolated and restored captures are respectively
`logs/refueling_v8_no_landing_hooks_shadow_20261003/` and
`logs/refueling_v8_landing_hooks_restored_shadow_20261003/`. Every capture was
disarmed and ended paused/offline. This comparison implicates the two-hook
integration as a performance candidate, but does not identify a particular
function or establish repeatability. In this fixture the current landing relay
reports `no ownship point`, so its runway enumeration is not an observed cause.
The legacy hook serves the separate external landing overlay on localhost
34380; permanently removing it would reduce that overlay's functionality.
Excluding only that legacy callback did not resolve the recorded failure
(`logs/refueling_v8_no_legacy_hook_shadow_20261003/`). Its file was restored
byte-for-byte after startup; the startup log and restoration receipt are in
`logs/refueling_legacy_hook_isolation_20261003/`. This configuration's prolonged
graphics startup also eventually completed, after approximately eight and a
half minutes at the logged DLSS initialization step.

## Contact safety, calibration and identified-plant training (2026-10-03 UTC)

A code review found that every disarm path left a receiver in boom contact
attached: Python sends the disconnect intent only while armed, and Lua's
`latchDisarm` released pitch/roll/rudder but neither AIR REFUEL nor thrust.
The likely first trigger was the first contact itself, because contact more
than 5 m from the synthetic `contact_m` faulted.

**Breakaway release (Lua, DCSAI/3 sessions only).** When the bridge held
refueling authority, any latch (Python disarm, expiry, bridge fault, export
stop) now closes AIR REFUEL if the contact lamp (arg 114) is lit, without an
envelope gate, and eases thrust 0.20 below the last applied value (never
increasing it, floor 0.15). The outcome is acknowledged as
`control_ack.refueling_release` (`disconnected`, `not_in_contact`,
`door_closed`, `failed`, `unavailable`) and logged as `DCSAI_REFUEL_RELEASE/1`.
An out-of-envelope disconnect request still disconnects first, then latches.
Landing (V2) release is byte-for-byte unchanged in behaviour. Shadow packets
never act. Python/Lua constants and outcome strings are cross-checked by test.

**Release before pause.** `practice_action` disarms, then waits up to 1 s
(outside the session lock) for telemetry showing DCS no longer acknowledges
the session, before any pause/reset/resume. The profile records the stage and
contact state at release. `refuel flight-trial` fails the attempt if authority
ended in contact without a confirmed safe release outcome.

**Contact handling.** Contact during CLOSURE within `contact_acceptance_m`
(default 5 m) is held where it occurred. Farther away it is a controlled
BREAKAWAY with disconnect intent, not a fault that releases control behind the
tanker. Contact before closure still faults. A stable 20 s hold at the
configured station without contact breaks away ("calibrate contact_m"),
instead of waiting for the 120 s clearance to expire.

**Calibration.** `refuel calibrate-contact --source <capture or dcs.log>
--tanker <name> --output <json>` measures the unit-origin contact offset from
independently captured contact frames (door open, lamp lit, settled, under
1 m/s). It requires at least 40 steady samples, 2 s continuous contact, a
10th–90th percentile spread under 3 m per axis and a plausible boom box.
`refuel flight-trial --contact-calibration` loads only an accepted file for
the same tanker. `--fuel-gain` sets a relative transfer target and
`--no-turn-required` scores a straight sequence for a first contact trial.
The assessor now scores the trial's own stations and fuel target.

**Simulator realism.** `run_scenario` issues clearance 4 s after the receiver
first holds precontact, instead of a fixed t = 8 s that made the 120 s
clearance validity an artificial deadline. The boom contact point and capture
envelope are plant parameters, so miscalibration is testable.

**Plant identified from live traces.** `refuel identify` fits the pitch-rate
and thrust models by open-loop 3 s prediction over acknowledged intervals only.
Fitted on the V6 post-poll and trim trials and scored on three held-out V6
trials (`logs/refueling_plant_id_20261003/identification.json`):

| Held-out trial | Vertical MSE, default → identified | Airspeed MSE, default → identified |
|---|---:|---:|
| V6 response | 2.142 → 0.156 | 83.996 → 0.008 |
| V6 station | 1.127 → 0.125 | 108.247 → 0.017 |
| V6 timing | 1.235 → 0.771 | 109.649 → 0.022 |

Fitted values: pitch-rate gain 9.72 deg/s, pitch response 0.52 s, flight-path
response 1.77 s, trim AoA 4.40 deg, push authority 0.45 of pull, deadband
0.024, thrust effectiveness 0.234 of the original plant, thrust response
0.61 s, trim bias −0.278 (steady throttle ≈ 0.32, matching V6's recorded 0.317),
IAS/TAS 0.66. The original plant's thrust response was about 4× too strong.
This is a reduced model fitted to closed-loop excitation, not a flight model.

**Loop.** Training now mixes the original plant, pitch-rate stress cases and
the identified family (±15% perturbation); it searches closure, trim, pitch
gain and both throttle gains, and ranks by stationary station-keeping RMS
(hold, contact, transfer), then contact error and time. An identified holdout
gates both baseline and selected. `logs/refueling_identified_pipeline_v2_20261003/`
passed 918 attempts: candidate c016 (pitch gain 0.088 vs 0.070) reduced
identified-holdout RMS 0.646 → 0.558 m and worst contact 1.922 → 1.730 m;
all geometric, response, identified, regression and fault suites passed for
both. c016 is an uninstalled artifact. On the identified plant a full 0.85
sequence takes about 230 s, so a first live contact trial should use
`--fuel-gain`. Robustness boundary: a plant with roughly twice the identified
pitch lag produced a ±6 m vertical limit cycle that no searched gain or
pitch-rate damping removed; it remains outside the qualified envelope.

**Landing hook.** The repository's `DCSAIPilotMissionHook.lua` had been
corrupted (`env` → `.env` in five places inside the injected relay source;
its own verifier failed). It was restored byte-identical to the installed v4.
v5 then replaces the fixed 5 s whole-source re-injection (dozens of
synchronous cross-state dispatches plus a recompile) with installs at 0, 2, 5,
10 and 20 s after mission load or slot change, then every 120 s.

**Installation and disarmed DCS check.** Backed up and installed the exporter
and landing hook (`logs/refueling_release_install_20261003/` before/after
manifests: only those two files changed). The disarmed V8 rehearsal
`logs/refueling_release_shadow_20261003/` loaded the new exporter: 256 paired
frames, no parse errors, AIR REFUEL open in all, 143 arming-ready samples, no
arm, generation 4 paused/offline/disarmed. It was blocked by one 188 ms UDP
age; native frame maxima were 137/132 ms, because that process still had the
old landing hook (hooks load only at DCS startup).

DCS was then restarted through the guarded launcher on the same V8 fixture
(`logs/refueling_hook_backoff_startup_20261003/`, ready in 135 s), with both
landing callbacks loaded and only the install schedule changed. Two identical
disarmed rehearsals passed both timing gates:

| Same V8 shadow fixture | Native frame gap/work, ms | UDP/paired age, ms | Result |
|---|---:|---:|---|
| Old hook, 5 s re-injection | 137.2 / 132.1 | 188 / 78 | Blocked |
| v5 backoff, run 1 (generation 2) | 13.9 / 12.4 | 78 / 79 | shadow_ready |
| v5 backoff, run 2 (generation 3) | 24.4 / 11.2 | 78 / 79 | shadow_ready |

Captures: `logs/refueling_hook_backoff_shadow_20261003/` (264 frames, 156
ready) and `..._shadow2_20261003/` (266 frames, 154 ready); AIR REFUEL open in
every frame, no arm, ended paused/offline/disarmed. With the earlier
isolation table, this identifies the periodic whole-relay re-injection as the
cause of the ~8 s stalls in these captures. Shadow captures are capped at 15 s,
so a longer disarmed timing capture is still needed to cover the ~41 s V6 stalls.

Validation: **420 Python tests**, all five Lua verifiers, Ruff and the
13-tool MCP probe passed (`logs/refueling_release_regression_20261003/`).

### Contact geometry from Tacview

`refuel calibrate-contact --tacview <recordings>` now accepts Tacview ACMI
recordings (contact = sustained local-player fuel gain within 60 m of a
KC-135), and `--tacview-ai` accepts AI F-16C_50 refuelling holds (geometric:
steady hold inside the boom box, at least two consistent holds). The ACMI
frame transform matched the native V6 paired capture within 0.333/0.068/0.017 m
median (forward/up/right, 341 samples, tanker pitched about 4°).

Sources tried: the multiplayer `.trk` files do not replay on DCS 2.9.30
(`track: invalid version. track version = 428, game version = 431`; recorded
on 2.9.29), and the multiplayer client Tacview recordings contain four real
player contacts (about 22 kg/s) but no tanker object. The existing single-player
V2/V3 recordings do contain the QuickStart's AI `Colt21`/`Colt22` F-16C_50
flight refuelling from Arco. Five holds across three sessions give the
accepted aircraft-pair calibration
`logs/refueling_contact_calibration_20261003/ai-contact.json`:
**contact (−23.66, −8.20, −0.00) m**, 343 steady samples, holds agreeing within
0.034 m. This is about 1.36 m from the synthetic (−25, −8, 0). It assumes the
AI refuelling point is the player's boom contact geometry; a player contact
capture supersedes it.

With that point in the plant boom, the calibrated controller completes a
+0.05 fuel-gain sequence in 107 s (default plant) and 165 s (identified plant),
and the full 0.85 sequence in 173/231 s. The synthetic station against the same
boom never connects and separates safely. The calibrated disarmed V8 rehearsal
`logs/refueling_calibrated_shadow_20261003/` passed: 265 frames, 148
arming-ready samples, native timing 21.6/20.1 ms, no arm, paused afterwards.
Full suite: **426 tests** passed.

### First armed contact trial (2026-10-04 00:13 local)

The user supplied the exact confirmation for one trial of the calibrated
full-profile command (`--fuel-gain .05 --no-turn-required`, AI-derived
contact calibration, 0.040 rad/s tanker limit, 240 s cap). Evidence:
`logs/refuel_first_contact_20261003/`. The runner armed once at model time
1.065 s and recorded 2,437 acknowledged status samples. The receiver started
10.2 m from precontact, overshot forward to 15.5 m error by 13 s, then
converged to 1.3–2.3 m error by 33–52 s. A slow ±2 m surge oscillation at
0.2–1.0 m/s never met the 3 s dwell (2 m, 0.4 m/s), so Intent was never sent.
No radio call, clearance, contact or fuel transfer occurred.

At 52.689 s the controller latched `invalid refueling control interval`. Native
frames were regular there (52.552 and 52.600 s, 0.048 s apart). The exporter
sends UDP only every 0.05 s of model time, so no packet went out for 52.600.
The processed paired frames were 52.465 and 52.689 s (0.224 s), while the newest
frame was 16 ms old. The old 0.2 s interval limit was stricter than the bridge's
0.25 s command lifetime. The fault disarmed control, the bridge acknowledged
its release as `not_in_contact`, and DCS paused in generation 4 with no retry.
This was the first live exercise of the breakaway-release path.

Correction: the controller interval limit now equals the command lifetime
(`MAX_COMMAND_TTL_S`, 0.25 s); longer gaps have already expired the command in
DCS. Sample-age, freshness and expiry limits are unchanged. A regression
reproduces the 0.224 s live interval, fails under the old limit and still faults
beyond 0.25 s. **427 tests** pass. The confirmation is consumed; another live
trial needs a fresh exact confirmation.

The same session's 60 s disarmed timing capture (`logs/refueling_v8_timing60_20261003/`)
still saw occasional native frames above 100 ms (maximum work 156 ms at 18 s)
and 2 of 2,868 UDP samples above 150 ms. Stalls are reduced, not eliminated.

### Second armed trial and the reset-count timing pattern

A second exact confirmation was used once (`logs/refuel_second_contact_20261003/`):
armed at 1.1 s, disarmed at 4.1 s with `refueling feed does not match fresh
UDP ownship telemetry` (paired frame 188 ms behind UDP, above the unchanged
150 ms limit). Release was acknowledged `not_in_contact`; generation 5 paused.

The 3 s "Start Message" sound/text was tested as the hitch cause. V9
(`logs/refuel_v9/DCS-AI-Refuel-v9.miz`, SHA-256 `a6e8c0ae…6b98`; V8 with only
trigger 1's two actions removed, verified by `.lab/derive_v9_no_start_message.py`)
was rehearsed disarmed five times after a fresh DCS start:

| Generation | Native frame gap/work, ms | UDP/feed age, ms | Result |
|---:|---:|---:|---|
| 2 | 14.8 / 13.2 | 78 / 78 | shadow_ready |
| 3 | 54.2 / 52.7 | 93 / 79 | shadow_ready |
| 4 | 12.0 / 11.1 | 94 / 78 | shadow_ready |
| 5 | 164.5 / 161.4 (0.9 s) | 79 / 265 | blocked |
| 6 | 214.8 / 213.3 (12.3 s) | 235 / 235 | blocked |

The start message is not the cause. Across V8 and V9, the first resets after a
fresh DCS process are clean, and later resets hitch at varying times; DCS memory
grew from about 8.9 to 12.9 GB over the series. Operating procedure for armed
trials: restart DCS (guarded launcher) so the trial's own reset is generation 2.
The underlying DCS cause is not identified.

### Third armed trial: native radio and clearance, closure stalled

On a freshly started DCS (V9, generation 2) the third exact confirmation was
used once (`logs/refuel_third_contact_20261004/`). Armed at 1.0 s; stable
precontact dwell and **Intent sent at 58.3 s**; **Ready sent at 74.7 s** and
observed; **Arco cleared contact; CLOSURE began at 77.8 s**. This is the first
live controlled radio exchange and clearance. Closure then stalled: from about
96 to 128 s the receiver held (−54.8, −12.6) m, 1.6 m below the moving target,
with a constant +0.042 pitch command and no vertical response. The 1.5 m
alignment gate paused target progression. At 134.7 s the tanker began its turn
(the V8/V9 tanker leg is 28 km, about 132 s) and its roll-in rate 0.04047 rad/s
exceeded the unchanged 0.040 guard. The controller latched FAULT, the bridge
acknowledged `not_in_contact`, and generation 2 paused. No contact occurred.

Live response measurement (about 9,000 acknowledged samples from the V6, first
and third trials): stick commands between about −0.035 and +0.045 produce no
vertical response; response begins near ±0.05. The open-loop fit's 0.024
deadband underestimated this. The pitch law now has a bounded vertical-speed
integral (`pitch_integral_gain` 0.0015, limit 0.08) that integrates only near
steady state (|error| < 1 m/s, |vertical acceleration| < 0.3 m/s²) and never
farther into saturation. In the simulator with a 0.045 deadband the previous
law never makes contact (reproducing the live stall); the new law completes the
straight sequence. It completes 20/20 identified-plant variations with deadbands
0.02–0.05 and keeps all slow-plant startup cases holding at 120 and 240 s
(gains of 0.0025 or more fail those). The loop's identified family now samples
deadband 0.02–0.05. **428 tests** pass.

V10 (`logs/refuel_v10/DCS-AI-Refuel-v10.miz`, SHA-256 `bfb152ba…3c8e`) is V9 with
the tanker's first leg extended from 28 to 60 km (about 284 s straight), via
`.lab/derive_v10_long_tanker_leg.py`; the builder's decoder proves exactly route
point 2 x/y changed. Its disarmed rehearsal
`logs/refueling_v10_shadow_20261004/` passed with the integral loaded: 263
frames, 155 arming-ready samples, native 52/50 ms, ages 125/110 ms.

### Fourth armed trial: simulation-rate guard

V10, fresh DCS (`logs/refuel_fourth_contact_20261004/`). Armed at 1 s and held
precontact; at 61.3 s, in WAIT_CLEARANCE and before the radio exchange, the
session disarmed with `DCS simulation rate left the guarded 1x range (0.57x
measured)`. The rate was estimated over under a second across a native hitch.
Freshness is now judged in simulation time (0.25 s) with a separate wall-clock
hang limit (0.5 s), and while a refueling profile is active the rate guard
uses a 3 s window. Release acknowledged `not_in_contact`.

### Fifth armed trial: first live contact, transfer, disconnect and separation

V10, fresh DCS, clean jet, `--fuel-gain .05`
(`logs/refuel_fifth_contact_20261004/`). Ready observed at 78.9 s, cleared
and CLOSURE at 81.8 s, **contact at 161.8 s**, sustained fuel flow, dedicated
disconnect requested at 169.4 s and observed natively at 169.6 s, then
separation; control released through normal completion at 222.5 s
(`not_in_contact`). It is the first live straight sequence, but the
independent assessor failed it:

- Two threshold misses: filtered fuel gain 0.0498 of 0.05, and separation dwell
  2.991 of 3 s. The controller now completes slightly past each threshold
  (`FUEL_TARGET_MARGIN` 0.002, `SEPARATION_DWELL_MARGIN_S` 0.25).
- One missing acknowledgement and an observation gap. Continuity checks are now
  aligned with the runtime limits.
- A startup overshoot: from 6 to 29.5 s, before any Ready call, the receiver
  drifted up to about 5 m forward of precontact. Trials now set an initial
  throttle trim per condition (`--throttle-trim`: 0.35 clean, 0.48 three tanks).

Re-scored with the current assessor, only the overshoot (and the absent turn)
still fail. That result is correct.

### V11 full refuel: three external tanks, 2,000 lb internal

V11 (`logs/refuel_v11/DCS-AI-Refuel-v11.miz`, SHA-256 `e03b1186…6000`) is V10
with three external tanks, 2,000 lb internal fuel and a 150 km first tanker
leg (`.lab/derive_v11_full_refuel.py`). Total fuel starts at fraction 1.247 of
internal capacity; the measured full load is 1.968. Trials use
`--fuel-target 1.962 --throttle-trim .48 --duration 600`
(`MAX_FLIGHT_DURATION_S` is now 600 s).

- **Attempt 1** (`logs/refuel_full_v11_1_20261004/`). The heavy jet oscillated
  about precontact, and at 101.5 s a 0.304 s paired-frame interval latched
  `invalid refueling control interval`. Changes before attempt 2:
  - `MAX_CONTROL_INTERVAL_S` raised to 0.5 s.
  - A heavy plant was identified from this trace
    (`logs/refueling_plant_id_20261003/heavy-v11-fit.json`): slower pitch and
    thrust response.
  - The simulator now models 0.10–0.25 s command latency.
  - Retuned defaults: pitch velocity gain 0.088, throttle P/I 0.12/0.008,
    vertical position gain 0.25, separation vertical gain 0.15 at 1.0 m/s,
    contact wait 30 s.
  - Separation now ends on a safe zone (aft, below, laterally contained, not
    closing) instead of a precision station.
  - The offline pipeline `logs/refueling_c016_wait30_pipeline_20261004/` passed:
    886 attempts, every suite 32/32. Simulator: 16/16 heavy and clean full
    sequences with 0.15–0.25 s latency, stick dead zones and 15° turns.
- **Attempt 2** (`logs/refuel_full_v11_2_20261004/`). Disarmed at 4.2 s, in
  STABILIZE, with `refueling feed does not match fresh UDP ownship telemetry`.
  A single 0.22 s native frame (UDP 3.895 → 4.116 s) left the log feed
  0.273 s behind UDP, over the 0.25 s pairing limit. A trailing feed is the same
  event as a feed interval, so the pairing now accepts a feed up to
  `MAX_CONTROL_INTERVAL_S` behind UDP. While it catches up, the last guidance is
  reissued under the unchanged 0.25 s bridge lifetime. A leading feed stays
  limited to 0.25 s. Assessor continuity also uses 0.5 s, and acknowledgements
  still fall within 0.125 s. Test:
  `test_log_feed_trailing_udp_across_one_hitch_reissues_guidance`; **431 tests**
  pass.
- **Attempt 3** (`logs/refuel_full_v11_3_20261004/`), fresh DCS: **status
  `flight_passed`; the independent assessment passes the straight sequence.**

  | Event | Model time, s |
  |---|---:|
  | Armed | 1.1 |
  | Intent sent | 38.8 |
  | Ready sent / observed | 55.3 / 55.4 |
  | Cleared, CLOSURE | 58.3 |
  | Contact | 143.8 |
  | TRANSFER | 145.9 |
  | Disconnect requested / native | 252.7 / 252.9 |
  | Released (COMPLETE) | 283.0 |

  - Fuel went from 1.224 at contact to 1.966: about 5,300 lb in 107 s, 99.9 %
    of the measured full load.
  - Contact offset medians were (−23.86, −9.49, 0.08) m, against the AI
    calibration (−23.66, −8.20, 0.00).
  - 13,358 acknowledged samples, none missing. Precontact dwell 3.28 s;
    separation dwell 3.29 s.
  - Native frame gaps reached 0.228 s. The largest UDP-to-feed lag was 0.234 s,
    so the new lag tolerance was not needed.
  - Release acknowledged `not_in_contact`; generation 2 paused.
  - Every check passed except `fuel_transfer_during_tanker_turn`: the V11 tanker
    flies straight for the whole attempt.

## Outstanding live evidence

- Fuel transfer during a tanker turn. The V9 roll-in rate (0.0405 rad/s)
  exceeded the 0.040 rad/s guard. A turning fixture needs a tanker leg ending
  mid-transfer (about 37 km for the V11 timeline) and a reviewed decision on
  that guard. It requires a fresh exact confirmation.
- Repeatability of the straight full refuel, and the clean-jet straight
  sequence with the current trim.
- Live exercise of the breakaway release while in contact. Every release so far
  happened out of contact.
- A player contact capture to confirm the AI-derived contact geometry.
- Axis response across the wider operating envelope. Bridge conventions are
  pitch +1, roll +1, rudder +1, inverted thrust.
- The DCS cause of native hitches after repeated resets. Operating procedure is
  still a fresh DCS start before each armed trial. No live authorization remains
  outstanding.

The refueling control frame has no map or airport coordinates. That supports
geometric portability; only Persian Gulf has been exercised live so far.
