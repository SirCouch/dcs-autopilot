# Security and safety

- The DCS bridge binds both UDP sockets to `127.0.0.1` only.
- Live control is disarmed by default and requires the `--arm` CLI flag.
- Commands carry a random process session, monotonic sequence, and 0.25-second
  DCS-model-time expiry. Lua ignores malformed, stale, and out-of-order packets.
- The model can set only bounded heading, altitude, and airspeed targets. It has
  no raw-axis, cockpit, targeting, or weapon tool.
- The installer changes only its marked `Export.lua` loader and recognized
  exporter file, backing up `Export.lua` first.

Do not report an API key in an issue or commit it to the repository. Revoke a
key immediately if it is exposed. Test code changes offline, then in DCS shadow
mode, then armed in a high-altitude single-player practice mission.
