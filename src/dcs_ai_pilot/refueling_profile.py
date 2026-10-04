"""Refueling feed/controller integration for the existing guarded flight session.

The default live preparation is a ten-second precontact-only experiment. It
cannot advance toward contact, even after clearance. Full refueling uses the
same adapter but still needs aircraft-pair calibration in DCS.
"""

from __future__ import annotations

import math
from dataclasses import asdict, replace

from .models import AxisCommand, Telemetry
from .refueling import add, norm, relative_state, scale, sub
from .refueling_control import (
    MAX_CONTROL_INTERVAL_S,
    RefuelingConfig,
    RefuelingController,
    receiver_envelope_failure,
)
from .refueling_feed import RefuelingFeed, RefuelingFrame
from .refueling_radio import RefuelingRadioSequence


class RefuelingProfile:
    def __init__(self, feed: RefuelingFeed, *, config: RefuelingConfig | None = None,
                 maximum_duration_s: float = 10, radio_mission: str | None = None) -> None:
        if (isinstance(maximum_duration_s, bool) or not math.isfinite(maximum_duration_s)
                or not 1 <= maximum_duration_s <= 600):
            raise ValueError("refueling duration must be between 1 and 600 seconds")
        if radio_mission is not None and (
            not isinstance(radio_mission, str) or not radio_mission.strip()
            or len(radio_mission) > 4096 or any(ord(c) < 32 for c in radio_mission)
        ):
            raise ValueError("automatic radio requires an exact mission filename")
        self.feed = feed
        self.controller = RefuelingController(config or RefuelingConfig(precontact_only=True))
        self.maximum_duration_s = maximum_duration_s
        self._last_sequence: int | None = None
        self._last_model_time: float | None = None
        self._started_at: float | None = None
        self._started_model_time: float | None = None
        self._released = False
        self.radio_mission = radio_mission
        self.radio_sequence: RefuelingRadioSequence | None = None
        self.radio_attempts: dict[str, float] = {}
        self.radio_results: dict[str, dict] = {}
        self.radio_error: str | None = None
        self.shadow_wait_reason: str | None = "waiting for fresh paired telemetry"
        self.release_context: dict | None = None

    def close(self) -> None:
        self.feed.close()

    def poll(self, now: float) -> None:
        self.feed.poll(now=now)
        while self.feed.radio_events:
            event = self.feed.radio_events.popleft()
            if self.radio_sequence is not None and not self._released:
                self.radio_sequence.observe(event)

    def _frame(self, own: Telemetry, now: float) -> RefuelingFrame:
        failure = receiver_envelope_failure(own)
        if failure:
            raise ValueError(failure)
        frame = self.feed.require_fresh(
            now=now, max_age_s=self.controller.config.max_feed_wall_age_s,
        )
        delta = own.model_time - frame.ownship.model_time
        # The log feed can trail UDP across one native hitch (0.273 s live on
        # V11). Until it catches up, update() reissues the last guidance with a
        # fresh bridge lifetime, the same hold the controller accepts for a
        # feed interval; a lag beyond that interval or a leading feed latches.
        if (own.aircraft != frame.ownship.aircraft or not own.controllable
                or own.velocity_mps is None
                or not -self.controller.config.max_sample_age_s <= delta
                <= MAX_CONTROL_INTERVAL_S):
            raise ValueError("refueling feed does not match fresh UDP ownship telemetry")
        # A timestamp alone cannot identify the occupied receiver. Compare its
        # independently received pose after bounded translation compensation.
        expected = add(frame.ownship.position_m, scale(frame.ownship.velocity_mps, delta))
        if (norm(sub(own.position_m, expected)) > 5
                or norm(sub(own.velocity_mps, frame.ownship.velocity_mps)) > 5):
            raise ValueError("refueling receiver differs from UDP ownship position or velocity")
        if not own.refueling_disconnect_supported:
            raise ValueError("DCS bridge does not advertise guarded refueling support")
        return frame

    def arming_failure(self, own: Telemetry, now: float) -> str | None:
        """Inspect a fresh starting state without advancing the real controller."""
        try:
            self.poll(now)
            frame = self._frame(own, now)
            return self._starting_failure(frame)
        except ValueError as exc:
            return str(exc)

    def _starting_failure(self, frame: RefuelingFrame) -> str | None:
        if frame.observation.door_open is not True or frame.observation.contact is not False:
            return "arming requires observed AIR REFUEL open and no existing contact"
        if self.radio_mission is not None and (
            self.radio_attempts or frame.observation.ready_precontact
        ):
            return "automatic radio requires a fresh attempt without a prior Ready call"
        candidate = RefuelingController(self.controller.config)
        guidance = candidate.update(frame.ownship, frame.observation, dt=.05)
        if guidance.stage not in {"STABILIZE", "WAIT_CLEARANCE"}:
            return "establish the precontact corridor before arming refueling"
        return None

    def begin(self, own: Telemetry, now: float) -> None:
        if self.radio_mission is not None:
            frame = self._frame(own, now)
            self.radio_sequence = RefuelingRadioSequence(frame.observation.receiver_id)
            self.feed.radio_events.clear()
        self.controller.reset()
        self.shadow_wait_reason = None
        self.release_context = None
        self._released = False
        self._last_sequence = self._last_model_time = None
        self._started_at, self._started_model_time = now, own.model_time

    def stop(self) -> None:
        if self._started_at is not None and not self._released:
            # Withdrawing authority while engaged relies on the bridge's
            # breakaway release; keep the evidence for the runner's check.
            frame = self.feed.latest
            self.release_context = {
                "stage": self.controller.stage,
                "contact_observed": bool(frame is not None and frame.observation.contact),
                "observation_model_time": None if frame is None else frame.ownship.model_time,
            }
        self._started_at = self._started_model_time = None
        self._released = True

    def envelope_failure(self, own: Telemetry, now: float) -> str | None:
        try:
            frame = self._frame(own, now)
        except ValueError as exc:
            return str(exc)
        if self.radio_error:
            return self.radio_error
        intent_at = self.radio_attempts.get("intent")
        if (intent_at is not None and not frame.observation.ready_precontact
                and own.model_time-intent_at > 45):
            return "native refueling radio sequence timed out; no automatic retry"
        if self._started_at is not None and (
            now - self._started_at >= self.maximum_duration_s
            or own.model_time - self._started_model_time >= self.maximum_duration_s
        ):
            return "refueling trial duration reached; control released"
        if self.controller.stage == "FAULT":
            return self.controller.reason
        if self.controller.stage == "COMPLETE":
            return "refueling separation complete; control released"
        return None

    def _radio_station(self, own: Telemetry, now: float) -> RefuelingFrame | None:
        """Require a current stable hold, not a previously reached position."""
        if (self.radio_mission is None or self._released or self._started_at is None
                or self.radio_sequence is None or self.controller.stage != "WAIT_CLEARANCE"):
            return None
        frame = self._frame(own, now)
        obs = frame.observation
        if obs.door_open is not True or obs.contact is not False:
            return None
        # Both independent samples must still be at station. The UDP aircraft
        # can have drifted since the paired log frame without violating the
        # wider 5 m identity check; that must not authorize a Ready call.
        current_tanker = replace(obs.tanker, position_m=add(
            obs.tanker.position_m, scale(obs.tanker.velocity_mps,
                                         own.model_time-frame.ownship.model_time)))
        for relative in (relative_state(frame.ownship, obs.tanker),
                         relative_state(own, current_tanker)):
            if (norm(sub(relative.position_m, self.controller.config.precontact_m)) >= 2
                    or norm(relative.velocity_mps) >= .4):
                return None
        return frame

    def next_radio_action(self, own: Telemetry, now: float) -> str | None:
        frame = self._radio_station(own, now)
        if frame is None or self.radio_error or frame.observation.ready_precontact:
            return None
        if "intent" not in self.radio_attempts:
            return "intent"
        if ("ready" not in self.radio_attempts
                and self.radio_sequence.can_call_ready(frame.ownship.model_time)):
            return "ready"
        return None

    def validate_radio_dispatch(self, action: str, own: Telemetry, now: float,
                                native_state: dict) -> None:
        """Recheck immediately before the worker's one nonblocking packet send."""
        frame = self._radio_station(own, now)
        if (frame is None or action not in self.radio_attempts or self.radio_error
                or native_state["player"] != frame.observation.receiver_id
                or frame.observation.ready_precontact):
            raise ValueError("refueling radio station or receiver changed before dispatch")
        if action == "ready" and not self.radio_sequence.can_call_ready(own.model_time):
            raise ValueError("addressed tanker reply must finish before Ready Precontact")
        if action == "intent":
            self.radio_sequence.intent_dispatched_at = frame.ownship.model_time

    def update(self, own: Telemetry, now: float) -> AxisCommand:
        if self._released:
            # Preserve the actual terminal outcome. Subsequent uncontrolled
            # coasting is not part of the completed/faulted trial. A deliberate
            # arm calls begin(), which resets both controller and this latch.
            return AxisCommand()
        if self._started_at is None and self.controller.last_guidance is None:
            # Initial exports can precede the log or contain transient velocity
            # outside the arming corridor. Start shadow guidance at the same
            # gate as a deliberate arm. Once guidance has begun, any fault still
            # latches; neither a started nor released trial can use this wait.
            try:
                frame = self._frame(own, now)
                self.shadow_wait_reason = self._starting_failure(frame)
            except ValueError as exc:
                self.shadow_wait_reason = str(exc)
                return AxisCommand()
            if self.shadow_wait_reason:
                return AxisCommand()
        else:
            frame = self._frame(own, now)
        if frame.observation.sequence != self._last_sequence:
            dt = (.05 if self._last_model_time is None
                  else frame.ownship.model_time - self._last_model_time)
            # Keep both measurements at the same source timestamp. UDP remains
            # an independent freshness/identity/envelope and acknowledgement gate.
            guidance = self.controller.update(frame.ownship, frame.observation, dt=dt)
            self._last_sequence, self._last_model_time = (
                frame.observation.sequence, frame.ownship.model_time,
            )
            return guidance.command
        guidance = self.controller.last_guidance
        if guidance is None or self.controller.stage == "FAULT":
            raise ValueError("refueling guidance unavailable; deliberate re-arm required")
        return guidance.command

    @property
    def disconnect_requested(self) -> bool:
        guidance = self.controller.last_guidance
        return bool(guidance and guidance.disconnect_requested)

    def status(self, now: float) -> dict:
        frame = self.feed.latest
        guidance = self.controller.last_guidance
        return {
            "prepared": True, "live_dcs_qualified": False,
            "released": self._released,
            "mode": "precontact_only" if self.controller.config.precontact_only else "refuel",
            "tanker_id": self.feed.tanker_id, "log_path": str(self.feed.path),
            "maximum_duration_s": self.maximum_duration_s,
            "max_tanker_angular_rate_rps": self.controller.config.max_tanker_angular_rate_rps,
            "remaining_s": None if self._started_at is None else max(
                0, self.maximum_duration_s - (now-self._started_at)),
            "feed_age_s": None if frame is None else max(0, now-frame.received_at),
            "feed_error": self.feed.error,
            "shadow_wait_reason": self.shadow_wait_reason,
            "stage": self.controller.stage, "reason": self.controller.reason,
            "fuel_transfer_observed": self.controller.fuel_transfer_observed,
            "filtered_fuel_fraction": self.controller.filtered_fuel_fraction,
            "release": None if self.release_context is None else dict(self.release_context),
            "automatic_radio": {
                "enabled": self.radio_mission is not None, "mission": self.radio_mission,
                "attempts": dict(self.radio_attempts), "results": dict(self.radio_results),
                "error": self.radio_error,
                "ready_after": None if self.radio_sequence is None
                else self.radio_sequence.ready_after,
            },
            "observation": None if frame is None else asdict(frame.observation),
            "guidance": None if guidance is None else guidance.as_dict(),
        }
