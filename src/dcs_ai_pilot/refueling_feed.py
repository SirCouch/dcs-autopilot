"""Fresh refueling frames and a read-only live controller rehearsal.

There is deliberately no socket, arming method, or aircraft action here. A live
session can later consume this feed while retaining its own authority checks.
"""

from __future__ import annotations

import json
import math
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path

from .models import Telemetry
from .protocol import parse_telemetry
from .refueling import RefuelingObservation, parse_refueling
from .refueling_control import RefuelingConfig, RefuelingController
from .refueling_shadow import RADIO_MARKER, RELAY_MARKER


@dataclass(frozen=True, slots=True)
class RefuelingFrame:
    ownship: Telemetry
    observation: RefuelingObservation
    received_at: float


def parse_frame(packet: str, received_at: float) -> RefuelingFrame:
    observation = parse_refueling(packet)
    ownship = parse_telemetry(json.dumps(json.loads(packet).get("ownship")).encode())
    if not observation.offline or ownship.aircraft != observation.receiver_type:
        raise ValueError("refueling frame requires matching offline ownship")
    if abs(ownship.model_time - observation.model_time) > 0.01:
        raise ValueError("ownship and tanker observations are not synchronized")
    return RefuelingFrame(ownship, observation, received_at)


class RefuelingFeed:
    """Tail only newly appended frames for one exact tanker; faults stay latched."""

    def __init__(self, path: Path, tanker_id: str) -> None:
        if not isinstance(tanker_id, str) or not tanker_id.strip():
            raise ValueError("an exact tanker unit name is required")
        self.path, self.tanker_id = path, tanker_id
        self._stream = path.open("rb")
        self._stream.seek(0, 2)
        self._identity = path.stat().st_ino
        self._carry = b""
        self.latest: RefuelingFrame | None = None
        self.error: str | None = None
        self.radio_events: deque[dict] = deque(maxlen=128)

    def close(self) -> None:
        self._stream.close()

    def poll(self, *, now: float | None = None) -> RefuelingFrame | None:
        if self.error:
            raise ValueError(f"refueling feed fault remains latched: {self.error}")
        try:
            return self._poll(time.monotonic() if now is None else now)
        except (OSError, ValueError) as exc:
            self.latest = None
            self.error = str(exc)
            raise ValueError(self.error) from exc

    def _poll(self, now: float) -> RefuelingFrame | None:
        status = self.path.stat()
        if status.st_ino != self._identity or status.st_size < self._stream.tell():
            raise ValueError("DCS log rotated or truncated; start a new refueling feed")
        if status.st_size - self._stream.tell() > 262_144:
            raise ValueError("refueling log backlog exceeded the live read limit")
        chunk = self._stream.read(262_144)
        if not chunk:
            return None
        lines = (self._carry + chunk).split(b"\n")
        self._carry = lines.pop()
        if len(self._carry) > 16_384:
            raise ValueError("oversized incomplete refueling log line")
        newest = None
        for line in lines:
            if RADIO_MARKER.encode() in line:
                event = json.loads(line.split(RADIO_MARKER.encode(), 1)[1])
                if not isinstance(event, dict):
                    raise ValueError("invalid refueling radio event")
                self.radio_events.append(event)
                continue
            if RELAY_MARKER.encode() not in line:
                continue
            packet = line.split(RELAY_MARKER.encode(), 1)[1].strip().decode("utf-8")
            frame = parse_frame(packet, now)
            obs = frame.observation
            if obs.tanker.unit_id != self.tanker_id:
                continue
            previous = self.latest.observation if self.latest else None
            if previous is not None:
                if (obs.mission_id, obs.receiver_id) != (previous.mission_id, previous.receiver_id):
                    raise ValueError("mission or receiver changed; start a new refueling feed")
                if obs.sequence == previous.sequence and obs.model_time == previous.model_time:
                    continue
                if obs.sequence <= previous.sequence or obs.model_time <= previous.model_time:
                    raise ValueError("refueling timeline reset or frames arrived out of order")
            self.latest = newest = frame
        return newest

    def require_fresh(self, *, now: float | None = None, max_age_s: float = 0.15) -> RefuelingFrame:
        timestamp = time.monotonic() if now is None else now
        if not math.isfinite(max_age_s) or not 0 < max_age_s <= 0.5:
            raise ValueError("refueling freshness limit must be in (0, 0.5] seconds")
        if self.error:
            raise ValueError(f"refueling feed fault remains latched: {self.error}")
        if self.latest is None:
            raise ValueError("fresh refueling frame required: none received")
        age = timestamp-self.latest.received_at
        if not 0 <= age <= max_age_s:
            raise ValueError(f"fresh refueling frame required: age {age:.6f}s, limit {max_age_s}s")
        return self.latest


def watch(path: Path, output: Path, *, tanker_id: str, duration_s: float = 30,
          config: RefuelingConfig | None = None) -> dict:
    """Rehearse decisions on new real frames. Never send commands or infer Ready."""
    if not math.isfinite(duration_s) or not 0 < duration_s <= 3600:
        raise ValueError("watch duration must be in (0, 3600] seconds")
    output.parent.mkdir(parents=True, exist_ok=True)
    controller = RefuelingController(config)
    feed = RefuelingFeed(path, tanker_id)
    count, error, started, last_time = 0, None, False, None
    deadline = time.monotonic() + duration_s
    try:
        with output.open("x", encoding="utf-8") as stream:
            while time.monotonic() < deadline:
                frame = feed.poll()
                if frame is None:
                    if started:
                        feed.require_fresh(max_age_s=controller.config.max_feed_wall_age_s)
                    time.sleep(0.01)
                    continue
                record = {"mode": "refueling_shadow", "armed": False,
                          "live_dcs_qualified": False, "model_time": frame.ownship.model_time}
                if not started and not frame.observation.ready_precontact:
                    record["stage"] = "WAIT_READY_PRECONTACT"
                else:
                    dt = .05 if last_time is None else frame.ownship.model_time-last_time
                    guidance = controller.update(frame.ownship, frame.observation, dt=dt)
                    record.update(guidance.as_dict())
                    started, last_time = True, frame.ownship.model_time
                stream.write(json.dumps(record, allow_nan=False) + "\n")
                stream.flush()
                count += 1
    except (OSError, ValueError) as exc:
        error = str(exc)
    finally:
        feed.close()
    return {"mode": "refueling_shadow", "armed": False, "samples": count,
            "live_dcs_qualified": False,
            "stage": "FAULT" if error else controller.stage if started else "WAIT_READY_PRECONTACT",
            "error": error, "output": str(output)}
