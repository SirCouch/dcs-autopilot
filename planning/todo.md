# Plan: a self-contained AI pilot for any airfield, runway, tanker and mission

Status: approved on 2026-10-04 (branch `portable-pilot`; landing track first; JEV
as shadow advisor only). Progress is ticked below.

## Goal

The F-16 pilot should land at any suitable fixed-wing runway on any DCS map, and
refuel from any compatible tanker, in any single-player mission at any time. It
must need no specific airport, runway, `.miz`, slot, trainer mission or
hand-measured trim.

Out of scope:
- Multiplayer automation (AGENTS.md).
- Carriers and FARPs (not F-16 operations).
- Aircraft other than the F-16C_50, for now.

## Principle: discover, express relative, learn trim

1. **Discover.** Read every input from live DCS: all airbases and runways on the
   map, wind at the field, field elevation and slope, and all tankers with their
   type, callsign, frequency, track, altitude and speed. Do not ship tables of
   places.
2. **Express everything relative to what was discovered.** Every decision
   threshold and target lives in the runway frame (height above threshold,
   distance from threshold, runway widths) or the tanker frame. The same table
   then works at Al Dhafra, in Kola or in Nevada.
3. **Learn trim online.** Integral action and estimators learn the throttle and
   pitch trim for today's weight, loadout, temperature and field elevation.
   Constants measured on one Al Dhafra pass or one tanker trial become initial
   guesses, not answers.

The "decision matrix" is deterministic Python: facts, then a declarative rule
table, then a decision. `landing_policy.final_limits` and `advisory_matrix.py`
already follow this pattern.
- **PID** is the fast control law. It does not make decisions.
- **JEV** stays an optional shadow advisor. It may join the decision path only
  after it beats the rules baseline on an untouched multi-airport test set (see
  `docs/jev-integration-review.md`). Its only measured result so far is 0%
  recall on Al Dhafra data.

## Phase 0: safety net (offline)

- [x] Decide how to handle the large uncommitted working tree: baseline commit
  `b36c38e` on `portable-pilot`, 431 tests passing.
- [x] Portable scenario generator for tests (`tests/test_portable_scenarios.py`):
  - runways from every installed theatre, covering elevations −100 to 4,500 m,
    lengths, widths, slopes and wind (head, cross, tail);
  - tankers on straight and orbit legs at several altitudes and speeds.
  - Extend `tests/test_airport_portability.py`.
- [x] Acceptance: the current controllers run through the generator, and the
  per-scenario metrics are recorded as the baseline.

## Phase 1: portable flying (PID, from `.lab/pid`)

- [x] Promote `.lab/pid/pid.py` to `src/dcs_ai_pilot/pid.py` with unit tests:
  - anti-windup;
  - bumpless gain change;
  - derivative on the measurement.
- [x] PI throttle in FlightController (cruise only; landing and recovery are pinned
  to proportional-only until they are evaluated).
  - Offline result: removes the 17–37 kt steady-state speed error on the
    identified jets.
  - The trim becomes the integrator's initial value.
- [ ] Learned throttle trim in landing and recovery.
  - Replaces `LANDING_THROTTLE_TRIM` 0.35 and recovery's 0.60.
  - Seed it from the last cruise integrator value when available.
- [x] Cruise `pitch_rate_damping` 3.0 (offline; the live shadow and supervised
  climb are still to do).
  - The current loop has about 0° phase margin on the identified plants;
    recovery's live-proven value is 3.0.
  - Shadow mode first, then a supervised climb and level-off.
- [x] Zoned vertical-speed integrator, after damping is in. The final choice
  is a 10 m zone with ki 0.005; a 60 m zone slowed the level-off.
- [ ] Refactor the landing and refueling hand-rolled integrators onto `PID`.
  Acceptance: bit-identical replay.
- [ ] Later: schedule gains on TAS/IAS (density altitude) where the scenario
  generator shows degradation at high fields.

## Phase 2: portable landing decisions

- [x] **Full-map runway catalogue** (hook v6 directory; offline, pending live check).
  - Page the full list instead of the nearest 12 (Python cap 24).
  - Make it selectable by name from anywhere on the map, and keep it valid while
    flying toward a distant field.
- [x] **Wind-aware runway choice** (offline, pending live check).
  - Read wind at the threshold (`atmosphere.getWind` in the hook).
  - Choose the runway by headwind, with crosswind and tailwind limits.
  - Report "no suitable runway" instead of guessing.
- [x] **Runway suitability** (stopping distance from the controller's own touchdown
  and braking model; offline).
  - Estimate F-16 landing distance from weight (existing AoA weight estimate),
    density altitude and slope, against the available length.
  - Reject unsuitable fields with a reason.
  - Unknown displaced threshold gives a conservative aim point.
  - [x] A missing `land.getHeight` becomes an error, not 0 (the runway is dropped).
- [x] **Traffic side.** Choose it from terrain and parallel runways. Default to
  left only when there is no information. (Hook v6 samples pattern-area terrain;
  `auto` is now the default; an explicit side is still checked against terrain.)
- [x] **Height references.** Done through `mission.gate_height_ft`, used by the tracker,
  the landing gates, the session's upwind limit and the JEV facts layer.
  - Pattern and approach gates use height above threshold. The current gates are
    radar AGL: arming 1,000–2,500 ft, SHORT_FINAL 150 ft, flare 50 ft and the
    stabilized-approach table.
  - Radar AGL is kept only for terrain-protection guards.
  - Add a typed field-relative height so the two cannot be mixed.
- [x] **Declarative landing decision table.**
  - Go-around rules are now `landing_decisions.GO_AROUND_RULES`, with a test per row
    and the table shown in status.
  - Phase transitions stay as the tracker's mirrored grader gates, which are
    runway-relative after the height change.
  - The profile is renamed `F16-OVERHEAD`; the facts layer accepts the old name.
  - Losing the trainer in an airborne pattern phase continues on the synchronized
    mirror; ground phases keep the strict debrief handoff.
  - Express phase transitions and go-around gates as one runway-relative table,
    with tests for each row.
  - Rename the profile from `93rd-F16-LT-PG` to a generic overhead profile.
  - The F16LT trainer becomes an optional enrichment only. Losing trainer state
    mid-pattern must not fault recovery when the generic tracker can continue.
- [x] **Remove site-tuned limits.** The sink guards now scale with field density
  altitude, and a known weight raises the human 205-KCAS ceiling to on-speed.
  - `session.py` uses 16 m/s "Al Dhafra sink".
  - The 205 KCAS human final-speed ceiling should become a weight-based
    approach-speed schedule.
- [ ] Later: terrain-aware arrival and missed approach. A terrain check along
  the arrival and go-around tracks uses `land.getHeight`, or the decoded
  terrain-class grids from the parent repository as context.

## Phase 5: landing that accounts for elevation, wind and load (2026-10-05)

User direction: runway length is only one factor. Field elevation, wind,
airframe load and everything else the jet can sense must shape the landing.
Use all onboard sensors and the DCS game files; PID laws absorb what the
models miss. Each step is offline-tested before any live flight.

Evidence gathered first (2026-10-05):
- Telemetry today: position, attitude, ground velocity, body rates, g, IAS,
  TAS, vertical speed, AoA, Mach, radar AGL, gear. Wind at the jet, fuel,
  stores, pressure, sideslip and flap/speedbrake/wheel-brake state are not
  exported. Threshold wind reaches runway choice only, never the control laws.
- Weight: AoA/CAS estimate only. Runway choice always assumes 30,000 lb.
- Density: ISA from field elevation only.
- Landing throttle: proportional, fixed 0.35 trim.
- Game files (`CoreMods\aircraft\F-16C\F-16C.lua`, `F-16C\FM\config.lua`,
  `AircraftWeaponPack`, the F-16C guide): empty 9,026 kg, internal fuel
  3,249 kg, max 19,187 kg; main brakes 8,500 N·m per wheel on a 0.352 m
  radius, glide friction 0.55, anti-skid; on-speed AoA 11-13 degrees,
  touchdown at 13 degrees maximum; crab to touchdown, then rudder to align.
- Live braking measured 3.34 m/s^2 at light weight; brake torque, not
  friction, limits it, so heavier jets stop slower.

### 5.1 Sensors (export v3, offline then live)
- [x] Export fuel (`LoGetEngineInfo` internal/external kg), wind at the jet
  (`LoGetVectorWindVelocity`), static pressure, sideslip, and
  speedbrake/flaps/wheel-brake state (`LoGetMechInfo`).
- [x] Export stores once a second: per station, the store name
  (`LoGetPayloadInfo` + `LoGetNameByType`) and count.
- [x] Parse into `Telemetry` (optional fields; v2 packets still accepted).
  Installed in DCS 2026-10-05 (6a228eb).
- [x] Live check, 2026-10-06 (read-only probe, then two armed runs):
  - Stores: names such as `fuel_tank_370gal`, `alq-184long`, `CATM-9M`,
    `AIM-120C`; all recognised.
  - Fuel: `fuel_internal` is total fuel, drop tanks included, as a fraction
    of the 3,249-kg internal capacity; `fuel_external` reads 0. Read as kg it
    gave 22,200 lb instead of 30,700 (fixed in abcc281).
  - `LoGetTrueAirSpeed` is the inertial speed, so (IAS/TAS)^2 swung
    0.75-1.30 with the wind. True airspeed is now |velocity - wind|;
    density then reads 0.955 at 30 C near sea level (96279c3).
  - Pressure: `LoGetBasicAtmospherePressure` returns nil.
  - Wind: the mission `dir` is the direction the wind blows toward (the
    briefing shows "340, Meteo 160"). At 1,300 ft it was 15 m/s, twice the
    7 m/s set at the ground.

### 5.2 State estimation (`airframe.py`, offline)
- [x] Gross weight = empty + fuel + stores + pylons, from game-file masses;
  cross-check against the AoA/CAS/g aerodynamic estimate.
- [x] Air density from measured IAS/TAS; ISA from elevation only as fallback.
- [x] Wind at the jet: smoothed vector, runway-frame head/cross components,
  gust amplitude over a sliding window.

### 5.3 Control laws (offline, then live)
- [x] Approach speed: on-speed CAS for the measured weight and target AoA, plus
  half the steady headwind and the full gust (capped); the stability gates
  follow this reference.
- [x] Throttle: PI on IAS through `pid.PID`, integral as learned trim (replaces
  the fixed 0.35 on final).
- [x] Crosswind: crab on final (judge track, not heading, in the stability
  gates), rudder de-crab in the flare.
- [x] Rollout: braking deceleration from brake torque, weight and friction;
  stopping distance from touchdown ground speed (wind and density included).
- [x] Runway choice and the long-landing rule use the same weight, density and
  wind. Also: wind correction angle on final and downwind; runway slope in
  the rollout stop (4975e54, 44f2e13, 492802c).
- [x] Final turn on measured lift (96279c3), after live run 1 (2026-10-06,
  slot 1, 30,600 lb, 24-kt head and 15-kt cross at pattern height) went
  around 57 degrees off heading at 500 ft. With the weight measured, the
  turn target fell to the 1-g on-speed (179 KCAS); the jet slowed to 192,
  sat at the 14-14.7-degree AoA limit at 40-45 degrees bank and sank
  2,400 fpm. The 2026-10-04 pass with the same load (weight unknown, so a
  205-kt target) turned at 205-211 KCAS and landed.
  - The estimator learns gear-down lift in flight from g, weight, CAS and
    AoA (live 1.035-1.045 x F16LT's model).
  - Turn speed holds 12.5 degrees AoA in a 45-degree bank (211 KCAS at
    30,700 lb), tapering to final speed; bank is capped where the wing
    reaches 13 degrees AoA.
  - Downwind spacing is the design turn's diameter, less the crosswind drift
    during the turn, never under the grader's 1.2 NM; downwind speed is the
    turn entry speed if faster than 200 kt.
  - The final-turn radius is computed through the air, with the drift over
    the remaining arc.
  - Without export v3 (grader weight only) the flown law is unchanged.
  - `tests/lift_turn_plant.py` replays the live entry: the old law goes
    around at the AoA limit, the new law reaches FINAL. The plant is about
    10 degrees pessimistic against the 2026-10-04 success, so it ranks laws
    but does not predict pass/fail.

### 5.4 Test matrix
- [x] Offline: weight (light, heavy with tanks), elevation (sea level,
  1,500-1,750 m), wind (calm, 20-kt head, 15-kt cross, gusts, 5-kt tail)
  across the approach and ground plants.
  `tests/test_landing_conditions_matrix.py`: 24 cases pass; found and fixed
  the missing crosswind crab.
- [ ] Live, each a supervised landing with the arming phrase. Mission
  `93rd-F16-conditions-20261005.miz` (wind from 160 / 7 m/s at the ground,
  30 C; slot 1 standard, 2 heavy, 6 light at Al Dhafra 13; 4 Kerman 16;
  5 Lavan 11 light). Runs so far (slot 1, 30,700 lb):
  - run 1: final-turn go-around (above);
  - run 2 (96279c3): learned lift 1.035, density 0.955, 209-kt downwind;
    released on the downwind by a receiver-side stall (DCS ran 1x).
  - run 3 (96279c3): final turn good, then 80-150 ft low on final; touched
    down 1.2 km short (a97d982: undershoot go-around rule, energy throttle,
    firmer low-side path correction).
  - runs 4-5: arm refused / envelope at the 2,400-fpm air-start dive; the
    reset-hook round trip moved before resume (1104bc8).
  - runs 6-7: released by receiver-side stalls (0.63x; "command expired" at
    140 ft in a go-around); run 7 went around on the undershoot rule at
    157 ft, 45-80 ft low with the stick near its holding point.
    Fixed: 3-s rate window (434dbb2), learned final pitch trim (2f0275f),
    drain-to-newest and control timing (e9773d9), dcs.log read on its own
    thread (b7ee565; its longest read then measured 312 ms).
  - run 8 (2026-10-08): on centerline to touchdown, then weathervaned off the
    runway (65 m at 112 kt, rudder capped at 0.25); fixed by crosswind
    rollout steering (aae90e9) and rollout continuation if the trainer's
    state vanishes (6878138).
  - run 9: LANDED AND STOPPED. 30,446 lb measured, 11.9-kt head / 7.5-kt
    cross at the field, final target 181 kt; FINAL at 386 ft 70 m off;
    touchdown 33 m past the threshold at 153 kt ground speed; rollout within
    1.9 m of centerline; brakes from 95 kt at 2,289 m; stopped at 2,650 m,
    826 m left. Open: touchdown early (aim 305 m) and fast (11-degree target).
  - runs 10-12, Kerman 16 (1,751 m, 30 C, density 0.81 measured; spacing
    widened to 1.67 NM by itself): run 10 rolled out of the final turn 155 ft
    low and went around correctly on the undershoot rule (2e0acb4 keeps the
    turn trim when low); run 11 released in the air-start dive (1e999cf
    density-scales the recovery guard and allows the arm transient); run 12
    LANDED AND STOPPED: touchdown 270 m (aim 305), rollout within 7.4 m,
    brakes from 97 kt, 394 m left of 3,652 m.
  - runs 13-14, slot 2 (34,991 lb measured): run 13 sank out of the break at
    the AoA limit (c5d029a caps break bank by lift and lines up the initial);
    run 14 flew the final turn at the lift cap with the stick saturated and
    reached 500 ft 39 degrees short (go-around). Offline variants (design AoA
    11.5, cap 12, later speed taper, bank relief when low) did not help on
    the plant. Open: a heavyweight procedure (extended pattern or straight-in
    above about 33,000 lb), as F-16 pilots fly heavy jets.
  - runs 15-16, slot 6 light (24,300 lb): run 15 crossed the path at 300 ft
    still 2.3 m/s too fast down, outside the trim's zone, and went around
    on the undershoot rule at 92 ft (972f631: the trim learns sink errors to
    3.5 m/s); run 16 LANDED AND STOPPED: final target 162 kt, touchdown
    189 m, stopped at 2,211 m, 1,265 m left.
  - runs 17-18, Lavan 11 (2,510 m, light, 10-kt crosswind): run 17 floated
    1.1 km at the flare's 0.20 throttle and went around on the long-landing
    rule (aab8282: idle when floating or fast); run 18 LANDED AND STOPPED:
    touchdown 130 m (aim 301 m), brakes from 95 kt at 1,784 m, stopped at
    2,089 m, 421 m left.
  - runs 19-22: slot 1 regression LANDED AND STOPPED (run 19, 846 m left).
    Slot 2 heavy (34,700 lb): cd7cb1c designs a heavy jet's turn at a lower
    AoA (12.5 at 31,000 lb to 11.0 at 35,000); run 20 completed the turn but
    accelerated into the 300-ft speed gate (51c7984: speed first when fast at
    a normal AoA); run 21 went around on the undershoot floor while its path
    reached the runway (7698548: the rule needs a short flight path above
    150 ft); run 22 LANDED AND STOPPED: final target 193 kt, touchdown 65 m,
    rollout within 16.7 m, brakes from 93 kt, 407 m left.
  - Matrix COMPLETE: all five conditions (30,700 lb in wind, Kerman high/hot,
    24,300 lb light, Lavan 2,510 m with crosswind, 34,700 lb heavy) landed
    and stopped live. Still to re-fly with the last three changes: Kerman
    and Lavan (interrupted 2026-10-08 when the user started a game).
  - sea level, calm, light (baseline);
  - high field (Kerman 1,751 m or Shiraz 1,487 m);
  - headwind with gusts, and a crosswind;
  - heavy: full internal fuel with external tanks and stores.
  - Record touchdown speed and point, braking onset, stop margin, and the
    weight, density and wind the controller used.

### 5.6 Right runway, crosswind track, any mission (2026-10-08, 6d036bc)
- [x] Root cause of "landed on the wrong runway twice" (slot 2, Al Dhafra):
  DCS names both strips 13/31 with headings 0.004 deg apart; the catalogue
  key (airbase, designator, heading) merged the right strip away, so the
  selector never saw it and steered 1.3 km left onto the other. Abu Dhabi
  Intl's pair lost a strip the same way. Merge now compares thresholds
  (150 m); selection takes the parallel strip whose extended centerline the
  jet is on; traffic goes outside, away from the other strip.
- [x] Crosswind drift: straight legs flew runway heading uncrabbed on a
  12-21 s heading loop (100-140 m left of the initial live, 15 kt aloft
  crosswind). Every straight leg now crabs on the measured wind; alignment
  uses the initial's 0.03 deg/m intercept; course-hold gain = TAS/(g*6 s),
  capped 3.5. Offline replay: 100 m -> under 5 m.
- [x] Any .miz: the pilot's own export-telemetry phase tracker drives every
  phase; a trainer script is reported (`live_trainer_phase`), never obeyed.
- [x] Live slot 2 (34,800 lb) LANDED AND STOPPED on the RIGHT 13 (2026-10-08
  20:46, 3505a89): touchdown 107 m, 4 m off centerline, brakes from 94 kt,
  405 m left. Four attempts to get there, each a new generic fault:
  1. 757a0a9: right traffic needed a 185-degree crabbed final turn; the
     controller took the shorter (wrong) way. Pattern turns now go the
     traffic way past 180 degrees.
  2. 28943e3: the wind-narrowed break left the downwind 600 m inside its
     schedule and any spacing past 1.2 NM counted as established; the
     tight turn ran out of lift (13.5 deg AoA, stick at limit, throttle
     cut by the tapering speed target), 300 ft low. Now: extend the
     downwind to within 0.1 NM of schedule (bounded 2 NM past the perch),
     0.03 deg/m spacing intercept with course-hold gain, design bank from
     lift when the 230-kt cap binds (41 deg at 34,800 lb), thrust for
     height at the AoA limit in the turn. Lift-plant replay of the live
     downwind: go-around -> final at 589 ft, 61 m.
  3. 3505a89: a fixed 230-kt established gate never passed at the heavy
     jet's 230-kt target (230.4-230.5); a 922-ms dcs.log read then aged the
     relay state and disarmed. Gate follows the target (+5 kt); the
     recovery no longer needs relay state once armed (gets None, not stale).
- [x] 173f4e2: slot 1 regression disarmed at the DOWNWIND phase boundary
  (BREAK_ROLLOUT stage at its 45-degree cap, envelope 45, bank 45.2). The
  envelope allows the roll-out cap + 10 while the roll-out is in progress.
- [ ] Live: re-fly slot 1 (left 13, regression), then slot 6, Kerman (4)
  and Lavan (5). The F16LT trainer now only grades (it scored the heavy
  1.62-NM downwind 0/100; its touchdown point disagrees with ours by
  ~820 ft, likely its own threshold).

### 5.5 Open: final-turn roll-out timing (right traffic, Abu Dhabi)
- [ ] Two of three live Abu Dhabi patterns (right traffic) arrived at FINAL
  11-15 degrees short of runway heading, overshot centerline 80-91 m, and
  one went around at the 300-ft band. Root cause: the tangent bank plan and
  the time-to-gate roll-out lead ignore each other once the jet runs late.
- Tried offline (2026-10-05), all reverted: a capture-bank floor (any cap
  trades overshoot for a >25-degree FINAL gate), a 2-width buffer (fragile
  across +/-10 kt), and an anticipating law (bank that ends the turn,
  roll-out included, on target) which captured cleanly but finished the
  roll-out below the 300-ft band.
- `TrackAwareTurnSimState` is more pessimistic than live (it fails the
  current law at 205 kt, where live Al Dhafra landed), so fit a turn model
  to live right-traffic turns before tuning further.

## Phase 3: portable refueling decisions

- [x] **Tanker discovery tool** (read-only MCP `list_tankers`; refueling hook v6
  logs a 1 Hz directory of every friendly tanker at any range).
  - List every tanker in the mission at any distance, with type, callsign,
    frequency, altitude, speed and track.
  - Drop the requirement to type an exact unit name.
- [x] **Per-tanker-type station table** in the repository, with provenance
  (`refueling_stations.py`, `calibrations/kc135-f16c50-contact.json`):
  - KC-135 boom stations and calibrated contact (−23.66, −8.20, 0) m, moved out
    of the gitignored `logs/`.
  - Drogue tankers are reported as incompatible with the F-16, not attempted.
  - Replace the scattered `"KC-135"` and `F-16C_50` literals with this table.
- [x] **MCP parity.** `prepare_refueling_profile` gains calibration, trim, fuel
  target and turn-rate parameters. Trim defaults to learning.
- [x] **Fix the fuel target.** An absolute target counts only if it is still ahead
  at contact; otherwise the jet fills until flow stops. `target_fuel_fraction` 0.85 of internal fuel
  disconnects at once with external tanks. Use the relative fuel gain or
  full-tank detection.
- [x] **Radio robustness** (partly). Addressed clearances bind without the 2 km
  isolation rule, and the radio flag is evidence-based. The English subtitle parser
  remains the fallback where DCS hides the structured callbacks.
  - Use the structured path where available.
  - Bind the tanker without "no other aircraft within 2 km".
  - Do not depend on English subtitles where possible.
  - Remove the literal `radio_observer_available: true`.
- [x] **Rendezvous and join-up**, a new phase (`refueling_rendezvous.py`, MCP
  `prepare_tanker_rendezvous`; offline only, live shadow still to do).
  - Intercept the tanker track from any distance, then move to observation and
    precontact.
  - Offline simulator first, then shadow.
- [~] **Orbit and racetrack** (offline evidence; live qualification still to do).
  - A steady orbit turns below 0.027 rad/s up to 30 degrees of bank, but a
    2 deg/s roll-in adds about 0.035 rad/s, so the total-rate check faults at
    every roll-in.
  - The opt-in `max_tanker_roll_rate_rps` (e.g. 0.06) splits the roll out;
    20-25 degree orbits then complete transfer offline.
  - The default is unchanged until qualified live. Qualify station keeping and transfer in tanker
  turns; revisit the 0.040 rad/s cap.

## Phase 4: live qualification (needs the user's arming phrase for each trial)

- [ ] Landings: shadow, then supervised, across maps, both runway directions,
  elevations, slopes, winds, weights and traffic sides. Record the full set
  listed in the README.
- [ ] Refueling: altitudes, speeds, loadouts, straight and orbit legs, and
  join-up from distance.
- [ ] Report coverage explicitly. A simulator pass does not stand in for a
  missing live result.

## Order

Phase 0 → Phase 1 (PI throttle first) → Phase 2 → Phase 3, with Phase 4
trials after each phase. Each step is small, simulator-tested and shadow-tested
before any live control, per AGENTS.md (Gall's Law: keep the working system
working while extending it).
