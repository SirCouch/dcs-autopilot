"""Sequence two native simulator radio calls using independent callback evidence."""

from __future__ import annotations

import math
import re
from dataclasses import dataclass


@dataclass
class RefuelingRadioSequence:
    receiver_id: str
    intent_dispatched_at: float | None = None
    callsigns: tuple[str, str] | None = None
    ready_after: float | None = None
    intent_observed_at: float | None = None

    def observe(self, event: dict) -> None:
        """Never treat dispatch, a cockpit lamp, or another receiver as a reply."""
        when, duration = event.get("model_time"), event.get("duration", 0)
        if (self.intent_dispatched_at is None or event.get("callback") != "onRadioMessage"
                or event.get("receiver_id") != self.receiver_id
                or not isinstance(when, (int, float)) or isinstance(when, bool)
                or not math.isfinite(when) or when < self.intent_dispatched_at
                or when-self.intent_dispatched_at > 30
                or not isinstance(duration, (int, float)) or isinstance(duration, bool)
                or not math.isfinite(duration) or not 0 <= duration <= 30):
            return
        message = event.get("payload")
        if not isinstance(message, str):
            return
        intent = re.fullmatch(r"PLAYER: ([\w-]+), ([\w ]+), request rejoin", message)
        if intent and self.callsigns is None:
            self.callsigns = intent.groups()
            self.intent_observed_at = when
        elif self.callsigns and when >= self.intent_observed_at:
            tanker, receiver = self.callsigns
            prefix = f"TANKER ({tanker}): {receiver}, {tanker}, proceed to pre-contact"
            if message == prefix or message.startswith(prefix+" at "):
                self.ready_after = when+duration+.1

    def can_call_ready(self, model_time: float) -> bool:
        return self.ready_after is not None and model_time >= self.ready_after
