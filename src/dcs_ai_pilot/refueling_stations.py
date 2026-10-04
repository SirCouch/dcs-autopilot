"""Refueling stations by tanker type, and receiver compatibility.

The F-16C refuels only from a flying boom. In stock DCS that means the KC-135;
the drogue tankers are reported as incompatible rather than attempted.

Stations are DCS unit-origin offsets in the tanker frame (forward, up,
right), in metres. A station is valid only for its tanker/receiver pair, so a
new boom tanker needs its own calibrated contact before it can be used.
"""

from __future__ import annotations

from dataclasses import dataclass
from functools import cache
from pathlib import Path

from .models import Vec3
from .refueling_calibration import load_contact_calibration

RECEIVER_TYPE = "F-16C_50"
BOOM = "boom"
DROGUE = "drogue"
CALIBRATION_DIR = Path(__file__).with_name("calibrations")

# DCS unit type names of stock tankers and their refueling method.
TANKER_METHODS: dict[str, str] = {
    "KC-135": BOOM,
    "KC135MPRS": DROGUE,
    "KC130": DROGUE,
    "S-3B Tanker": DROGUE,
    "IL-78M": DROGUE,
}


@dataclass(frozen=True, slots=True)
class TankerStation:
    tanker_type: str
    precontact_m: Vec3
    contact_m: Vec3
    separation_m: Vec3
    contact_provenance: dict

    def summary(self) -> dict[str, object]:
        def vector(value: Vec3) -> dict[str, float]:
            return {"x": value.x, "y": value.y, "z": value.z}

        return {
            "tanker_type": self.tanker_type,
            "precontact_m": vector(self.precontact_m),
            "contact_m": vector(self.contact_m),
            "separation_m": vector(self.separation_m),
            "contact_provenance": self.contact_provenance,
        }


# Boom stations with an accepted contact calibration for this receiver.
# KC-135 precontact and separation are the stations flown live in V6 and V11.
# The contact comes from the accepted calibration of DCS AI F-16C_50 holds in
# the V2/V3 Tacview recordings (live V11 contact median: -23.86, -9.49, 0.08).
_CALIBRATED: dict[str, tuple[Vec3, str, Vec3]] = {
    "KC-135": (Vec3(-65.0, -12.0, 0.0), "kc135-f16c50-contact.json", Vec3(-110.0, -28.0, 0.0)),
}


def compatibility(tanker_type: str, receiver_type: str = RECEIVER_TYPE) -> str | None:
    """Why this tanker cannot refuel this receiver, or None when it can."""

    if receiver_type != RECEIVER_TYPE:
        return f"refueling supports only the {RECEIVER_TYPE} receiver"
    method = TANKER_METHODS.get(tanker_type)
    if method == DROGUE:
        return f"{tanker_type} is a drogue tanker; the F-16C needs a boom"
    if tanker_type not in _CALIBRATED:
        return f"no calibrated boom station for tanker type {tanker_type!r}"
    return None


@cache
def station_for(tanker_type: str) -> TankerStation:
    reason = compatibility(tanker_type)
    if reason is not None:
        raise ValueError(reason)
    precontact, calibration_file, separation = _CALIBRATED[tanker_type]
    contact, provenance = load_contact_calibration(
        CALIBRATION_DIR / calibration_file, tanker_id="")
    provenance = {**provenance, "path": f"dcs_ai_pilot/calibrations/{calibration_file}"}
    return TankerStation(tanker_type, precontact, contact, separation, provenance)
