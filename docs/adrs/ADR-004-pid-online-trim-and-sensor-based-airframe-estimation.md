# ADR-004: Promote Reusable PID Integrators and Sensor-Based Airframe Estimation Over Site-Tuned Constants

- **Status**: Accepted | Date: 2026-10-08
- **Context**: Early controller iterations relied on fixed Al Dhafra sea-level calm-air constants (0.62 cruise throttle trim, 0.35 landing trim, fixed 205-KCAS final cap, assumed 30,000 lb weight, ISA density only). Across weight/elevation/wind variations (light 24,300 lb, heavy 34,800 lb with external tanks, Kerman 1,751 m / 30 C hot/high, Lavan 2,510 m crosswind), fixed trims produced 17–37 kt steady-state speed errors, 412 ft heavy-jet overshoots, and AoA-limited final turns.
- **Decision**:
  1. Promote a dependency-free reusable `PID` primitive (`src/dcs_ai_pilot/pid.py`) with conditional anti-windup, derivative-on-measurement, and bumpless gain changes, using fixed trim constants only as initial integrator seeds.
  2. Export onboard sensors in `DCSAIPilotExport.lua` v3 (fuel fractions, stores payload, wind vector, mechanism states) and compute gross weight, true airspeed (`|velocity - wind|`), measured air density ratio, wind/gust vectors, mass-dependent brake-torque deceleration, and online gear-down lift ratio in `AirframeEstimator` (`src/dcs_ai_pilot/airframe.py`).
  3. Keep offline system identification (`refueling_identify.py`) and bounded parameter search (`refueling_loop.py`) strictly read-only: selected candidates are frozen artifacts requiring held-out multi-plant validation and supervised DCS shadow trials before manual promotion to live defaults.
- **Alternatives Rejected**:
  - *Lookup tables per airfield / loadout*: Rejected because static tables do not generalize across arbitrary DCS maps, weather, temperatures, and fuel burns.
  - *Auto-installing parameter-search winners into live defaults*: Rejected under Gate 3/6 because reduced kinematic plants do not validate real DCS aerodynamics or wake turbulence.
- **Consequences & Mitigations**:
  - *Downsides accepted*: Sensor-dependent laws require graceful fallback to ISA density / assumed 30,000 lb weight when older v2 telemetry packets arrive without fuel/wind/stores fields.
  - *Reversibility*: High (export v2 backward compatibility retained; cruise/landing/refueling gains versioned in dataclasses with offline regression suites).
  - *Revisit trigger*: Re-verify live shadow + supervised climb/level-off for cruise PI/damping and complete remaining multi-airport live qualification matrix (Kerman, Lavan, right-traffic final-turn roll-out) per `planning/todo.md`.
