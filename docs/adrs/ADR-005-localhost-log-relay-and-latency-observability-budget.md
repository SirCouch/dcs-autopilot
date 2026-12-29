# ADR-005: Use Dedicated-Thread Read-Only `dcs.log` Relay and Enforce Timing/Stall Budgets

- **Status**: Accepted | Date: 2026-10-08
- **Context**: Modern DCS builds discard cross-state Lua return values in restricted scripting configurations, blocking direct mission-to-export state exchange unless `.miz` files are modified. Polling `dcs.log` synchronously on the 20 Hz control thread caused 312–922 ms I/O stalls during live flights, tripping command-expiry and simulation-rate guards. Native DCS frame stalls (>150 ms) have also been observed independently of Python control.
- **Decision**:
  1. Keep all ownship telemetry and expiring control commands on localhost UDP (`34390`/`34391`), and relay read-only mission/runway/tanker catalog records via structured markers in DCS's existing `dcs.log`, tailed on a dedicated background thread (`BackgroundMissionLog`) so slow disk reads never block the fast control loop.
  2. Enforce a rolling 3-second simulation-rate window (`0.75x–1.25x`), drain UDP queues to the newest packet (`_drain_receiver`), track Python GC pauses (`GC_TIMER`), and re-check refueling freshness (150 ms limit) after log reads using original receipt timestamps.
  3. Adopt a formal per-stage real-time latency budget for supervised flight:
     - UDP receive + parse + drain: `< 5 ms` (p99)
     - Deterministic control + safety gate + encode + send: `< 10 ms` (p99)
     - Background `dcs.log` poll (off hot path): non-blocking; recovery survives stale relay once armed
     - Slow planner (`OpenAIPlanner`) / shadow observer (`typesafe watch`): off hot path, `<= 5 s`–`12 s` timeout, zero blocking of axis loop, circuit-breaker bounded.
- **Alternatives Rejected**:
  - *Editing `.miz` archives to inject UDP sockets into mission scripts*: Rejected because it mutates user mission files and breaks unmodified-mission portability.
  - *Relaxing command TTL above 0.25 s or disabling freshness guards*: Rejected because short expiry and fail-closed freshness are primary safety invariants against stalled control.
- **Consequences & Mitigations**:
  - *Downsides accepted*: Requires installing user hooks into Saved Games `Scripts/Hooks/` and merging the narrow `dcs/dcs_ai_pilot_autoexec.cfg` stanza; updating Lua hooks requires a DCS restart.
  - *Reversibility*: Medium (isolated behind `MissionLogSource` / `RefuelingFeed` adapters; can switch to direct IPC if DCS exposes a supported cross-state socket API).
  - *Revisit trigger*: If `GC_TIMER` or hook timing diagnostics show recurring >150 ms stalls during live refueling trials, investigate DCS frame pacing / log rotation before expanding live autonomous envelopes.
