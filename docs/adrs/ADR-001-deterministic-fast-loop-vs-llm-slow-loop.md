# ADR-001: Keep LLM/MCP Planning Strictly Outside the Deterministic 20 Hz Axis Loop

- **Status**: Accepted | Date: 2026-10-08
- **Context**: LLM API calls (OpenAI Responses API, MCP agent turns, TypeSafe Jev) exhibit 200 ms to multi-second latency, stochastic outputs, and transient network failures, whereas stable virtual F-16 flight control in DCS World requires deterministic 20 Hz updates and immediate envelope protection. Allowing model outputs direct access to raw axes, cockpit devices, weapons, or multiplayer sessions would create unacceptable control and safety hazards.
- **Decision**:
  1. Partition control strictly into a **slow, bounded high-level planning loop** (MCP tools from any LLM/coding harness or optional `OpenAIPlanner` setting heading/altitude/airspeed directives or selecting landing/refueling profiles) and a **fast deterministic local Python controller** (`FlightController`, `LandingProfileExecutor`, `RefuelingController`) communicating with `DCSAIPilotExport.lua` over localhost-only UDP (`127.0.0.1`).
  2. Enforce non-bypassable safety invariants: disarmed by default, exact confirmation phrase (`ARM DCS AI PILOT`), `0.25 s` DCS-model-time command TTL, DCS-side session token retirement on fault/expiry/disarm, truthful DCS-ACK authority overlay, and strict exclusion of weapons, targeting, countermeasures, and multiplayer automation.
  3. Require pinned model identifiers, untrusted objective sanitization, FinOps/latency audit logging, and a 3-strike / immediate auth-error circuit breaker in `OpenAIPlanner` and `PilotRuntime` that fails over to holding the last validated deterministic directive.
- **Alternatives Rejected**:
  - *Direct LLM-to-axis or cockpit-macro tool exposure*: Rejected due to API jitter, hallucinated reversals, and inability to guarantee 0.25 s command expiry or envelope invariants.
  - *Status quo without planner circuit breakers / FinOps logging*: Rejected at Gate 4 because API outages caused unbounded retry loops every 5 s with no token/cost audit trail.
- **Consequences & Mitigations**:
  - *Downsides accepted*: Higher engineering effort to maintain deterministic flight laws in Python; the slow planner cannot perform sub-second stick corrections.
  - *Reversibility*: High for slow-loop planner backends (swappable behind `Planner` protocol); deliberately irreversible for safety invariants (localhost binding, confirmation phrase, no weapons).
  - *Revisit trigger*: Any proposal to add a new aircraft profile or external planner backend must pass offline simulator regressions and Gate 4/5/6 audits before shadow testing.
