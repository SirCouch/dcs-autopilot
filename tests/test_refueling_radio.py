import unittest

from dcs_ai_pilot.refueling_radio import RefuelingRadioSequence


def event(message, when=2, duration=1, **kwargs):
    return dict(callback="onRadioMessage", receiver_id="1", payload=message,
                model_time=when, duration=duration) | kwargs


INTENT = "PLAYER: Arco1-1, Colt 1, request rejoin"
PROCEED = "TANKER (Arco1-1): Colt 1, Arco1-1, proceed to pre-contact at 26000 at velocity 270"


class RefuelingRadioTests(unittest.TestCase):
    def test_ready_requires_observed_intent_addressed_reply_and_finished_audio(self):
        sequence = RefuelingRadioSequence("1")
        sequence.observe(event(INTENT))
        self.assertIsNone(sequence.callsigns)
        sequence.intent_dispatched_at = 1.25
        sequence.observe(event(PROCEED, 1.5))
        self.assertFalse(sequence.can_call_ready(5))
        sequence.observe(event(INTENT))
        sequence.observe(event(PROCEED, 3, 2.5))
        self.assertFalse(sequence.can_call_ready(5.59))
        self.assertTrue(sequence.can_call_ready(5.61))

    def test_wrong_receiver_tanker_stale_command_or_invalid_timestamp_cannot_advance(self):
        for wrong in (
            event(INTENT, receiver_id="2"), event(INTENT, 1),
            event(INTENT, callback="onRadioCommand"), event(INTENT, float("nan")),
            event(INTENT, duration=float("inf")), event(INTENT, 35),
        ):
            sequence = RefuelingRadioSequence("1", intent_dispatched_at=1.25)
            sequence.observe(wrong)
            sequence.observe(event(PROCEED, 3))
            self.assertFalse(sequence.can_call_ready(10), wrong)
        for message in (PROCEED.replace("Arco1-1", "Shell1-1"),
                        PROCEED.replace("Colt 1", "Colt 2"),
                        PROCEED.replace("proceed to pre-contact", "chicks in tow"),
                        "PLAYER: ready pre-contact"):
            sequence = RefuelingRadioSequence("1", intent_dispatched_at=1.25)
            sequence.observe(event(INTENT))
            sequence.observe(event(message, 3))
            self.assertFalse(sequence.can_call_ready(10), message)
