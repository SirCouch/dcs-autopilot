"""Read exact F16LT state relayed by the external hook through ``dcs.log``."""

from __future__ import annotations

import time
from pathlib import Path
from threading import Event, Lock, Thread

from .mission import MissionPacketError, MissionState, RunwayDirectory, parse_mission_state

RELAY_MARKER = "DCS_AI_PILOT_STATE|"
DIRECTORY_MARKER = "DCS_AI_PILOT_DIRECTORY|"
MISSION_LOAD_MARKER = "Dispatcher (Main): loadMission "
LOG_SEQUENCE_START = 1_000_000_000


class MissionLogSource:
    """Tail the newest DCS log without holding or modifying the file.

    Recent DCS builds can execute user-hook calls in mission scripting but may
    discard their return values. The Saved Games hook therefore injects a
    read-only runtime logger into the authoritative F16LT environment. It emits
    the same compact fields as the UDP mission protocol without opening or
    modifying a ``.miz`` file. Ownship telemetry and all control commands remain
    on the localhost UDP bridge.

    Hook v6 also logs a paged directory of every runway on the map; completed
    generations are kept in ``directory`` until the mission reloads.
    """

    def __init__(self, paths: list[Path] | tuple[Path, ...] | None = None) -> None:
        if paths is None:
            saved_games = Path.home() / "Saved Games"
            paths = sorted(saved_games.glob("DCS*/Logs/dcs.log"))
        self.paths = tuple(Path(path) for path in paths)
        self.path: Path | None = None
        self.offset = 0
        self._carry = ""
        self._sequence = LOG_SEQUENCE_START
        self.last_error: str | None = None
        self.directory = RunwayDirectory()

    def _select_path(self) -> Path | None:
        existing: list[tuple[int, Path]] = []
        for path in self.paths:
            try:
                existing.append((path.stat().st_mtime_ns, path))
            except OSError:
                continue
        return max(existing, default=(0, None), key=lambda item: item[0])[1]

    def _inactive(self, reason: str, received_at: float) -> MissionState:
        self._sequence += 1
        return parse_mission_state(
            "F16LTM1|active=0|state_source=F16LT%20external%20runtime%20hook%20"
            f"dcs.log%20relay|reason={reason}|sequence={self._sequence}",
            received_at=received_at,
        )

    def poll(self, *, received_at: float | None = None) -> MissionState | None:
        """Return only newly observed relay state, or ``None`` when unchanged."""

        observed_at = time.monotonic() if received_at is None else received_at
        selected = self._select_path()
        if selected is None:
            self.path = None
            self.offset = 0
            self._carry = ""
            self.directory.reset()
            return None
        if selected != self.path:
            self.path = selected
            self.offset = 0
            self._carry = ""
            self.directory.reset()

        try:
            size = selected.stat().st_size
            if size < self.offset:
                self.offset = 0
                self._carry = ""
                self.directory.reset()
            with selected.open("r", encoding="utf-8", errors="replace") as stream:
                stream.seek(self.offset)
                chunk = stream.read()
                self.offset = stream.tell()
        except OSError as exc:
            self.last_error = str(exc)
            return None
        if not chunk:
            return None

        text = self._carry + chunk
        lines = text.splitlines(keepends=True)
        self._carry = ""
        if lines and not lines[-1].endswith(("\n", "\r")):
            self._carry = lines.pop()

        latest: MissionState | None = None
        for line in lines:
            if MISSION_LOAD_MARKER in line:
                latest = self._inactive("mission reloading", observed_at)
                self.directory.reset()
                continue
            directory_at = line.find(DIRECTORY_MARKER)
            if directory_at >= 0:
                self.directory.accept(line[directory_at + len(DIRECTORY_MARKER) :].strip())
                continue
            marker_at = line.find(RELAY_MARKER)
            if marker_at < 0:
                continue
            payload = line[marker_at + len(RELAY_MARKER) :].strip()
            if not payload:
                continue
            self._sequence += 1
            try:
                latest = parse_mission_state(
                    f"F16LTM1|{payload}|sequence={self._sequence}",
                    received_at=observed_at,
                )
            except MissionPacketError as exc:
                self.last_error = str(exc)
                continue
            self.last_error = None
        return latest


class BackgroundMissionLog:
    """Read dcs.log on a thread of its own; ``poll`` never touches the file.

    Live 2026-10-08 a dcs.log read on the control thread took 125 ms and the
    longest gap between commands reached 188 ms, against DCS's 250-ms command
    lifetime. ``poll`` now hands over the newest relay state read here.
    """

    def __init__(self, source: MissionLogSource, interval_s: float = 0.2) -> None:
        self.source = source
        self.interval_s = interval_s
        self.longest_read_s = 0.0
        self._lock = Lock()
        self._pending: MissionState | None = None
        self._stop = Event()
        self._thread = Thread(target=self._run, name="dcs-log-reader", daemon=True)
        self._thread.start()

    @property
    def directory(self) -> RunwayDirectory:
        return self.source.directory

    @property
    def last_error(self) -> str | None:
        return self.source.last_error

    def _run(self) -> None:
        while not self._stop.is_set():
            started = time.monotonic()
            try:
                result = self.source.poll(received_at=started)
            except Exception as exc:  # noqa: BLE001 - keep reading; report the error
                self.source.last_error = str(exc)
                result = None
            self.longest_read_s = max(self.longest_read_s, time.monotonic() - started)
            if result is not None:
                with self._lock:
                    self._pending = result
            self._stop.wait(self.interval_s)

    def poll(self, *, received_at: float | None = None) -> MissionState | None:
        """The newest state read since the last call, or ``None``."""
        del received_at  # The reader stamps each state when it reads the line.
        with self._lock:
            result, self._pending = self._pending, None
        return result

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)
