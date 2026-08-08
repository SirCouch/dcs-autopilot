# Security and safety

- The DCS bridge binds both UDP sockets to `127.0.0.1` only.
- Live control is disarmed by default. The CLI requires `--arm`; the Codex tool
  requires the user's exact `ARM DCS AI PILOT` confirmation phrase plus fresh
  F-16 telemetry in the documented airborne envelope.
- Commands carry a random process session, monotonic sequence, and 0.25-second
  DCS-model-time expiry. Lua ignores malformed, stale, and out-of-order packets.
- The model can set only bounded heading, altitude, and airspeed targets or
  prepare the fixed 93rd landing profile. It has no raw-axis, targeting, or
  weapon tool. Landing gear and wheel brakes are generated only by the local
  profile state machine.
- The installer changes only its marked `Export.lua` loader and recognized
  exporter/mission-hook files, backing up `Export.lua` first.
- The persistent Codex session latches back to disarmed on stale telemetry,
  aircraft changes, DCS model-time resets, or socket/controller errors. It
  never automatically re-arms after a fault.
- The authority overlay claims active control only when telemetry contains a
  still-active DCS-side acknowledgement for the same random session. It times
  out rather than preserving a stale claim.

Do not report an API key in an issue or commit it to the repository. Revoke a
key immediately if it is exposed. Test code changes offline, then in DCS shadow
mode, then armed in a high-altitude single-player practice mission.
