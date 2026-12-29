"""Optional, read-only TypeSafe judgments over an allowlisted flight summary.

This module has no flight-session, actuator, or UDP command dependencies. Advice
never constitutes arming authorization or replaces a deterministic flight guard.
"""

from __future__ import annotations

import json
import logging
import math
import os
import re
import sys
import time
import urllib.error
import urllib.request
from dataclasses import asdict, dataclass
from typing import Any

logger = logging.getLogger(__name__)

MODEL = "jev-1.13.0"
_MODEL_PIN = re.compile(r"jev-(?:0|[1-9][0-9]*)\.(?:0|[1-9][0-9]*)\.(?:0|[1-9][0-9]*)")
ENDPOINT = "https://api.typesafe.ai/v1/systemone"
INPUT_USD_PER_MILLION = 0.042  # Published 2026-09-30; an estimate, not an invoice.
APPROACH_STAGES = frozenset({"FINAL_TURN", "FINAL", "SHORT_FINAL", "FLARE"})
CONCERNS = ("none", "alignment", "energy", "descent", "configuration", "unknown")
TELEMETRY_FIELDS = (
    "altitude_ft_agl", "airspeed_kts", "vertical_speed_fpm", "pitch_deg", "bank_deg",
    "aoa_deg", "ground_speed_kts",
)


class AdvisorError(ValueError):
    """Sanitized transport/contract error, safe to put in a local report."""


def finite(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (float, int)):
        return None
    return float(value) if math.isfinite(value) else None


def api_key_available() -> str:
    """Read the configured key, including a newly set Windows user variable.

    Never search unrelated files or emit the key in diagnostics.
    """
    key = os.environ.get("TYPESAFE_API_KEY", "").strip()
    if not key and sys.platform == "win32":
        import winreg

        try:
            with winreg.OpenKey(winreg.HKEY_CURRENT_USER, "Environment") as environment:
                value, _kind = winreg.QueryValueEx(environment, "TYPESAFE_API_KEY")
                key = value.strip() if isinstance(value, str) else ""
        except OSError:
            pass
    return key


def flight_state(history: list[dict[str, Any]]) -> dict[str, Any]:
    """Use only present/past telemetry; exclude outcome, axes, IDs and rationale."""
    if not history:
        raise AdvisorError("flight history is empty")
    current = history[-1]
    telemetry = current.get("telemetry") or {}
    stage = current.get("stage")
    if stage not in APPROACH_STAGES:
        raise AdvisorError("adviser only evaluates airborne approach stages")
    now = finite(telemetry.get("model_time_s"))
    if now is None:
        raise AdvisorError("model time is missing or invalid")
    past = []
    for row in history:
        t = finite((row.get("telemetry") or {}).get("model_time_s"))
        if t is None or t > now:
            raise AdvisorError("history contains invalid or future samples")
        if t >= now - 5.0:
            past.append(row)
    # Input order matters: a reset or out-of-order sample must not become a trend.
    times = [row["telemetry"]["model_time_s"] for row in past]
    if any(b <= a for a, b in zip(times, times[1:], strict=False)):
        raise AdvisorError("history crosses a time reset or contains duplicate samples")
    suffixes = {(row.get("proof") or {}).get("session_suffix") for row in past}
    if len(suffixes) > 1:
        raise AdvisorError("history crosses a flight session")
    first = past[0]["telemetry"]
    dt = now - first["model_time_s"]
    values = {name: finite(telemetry.get(name)) for name in TELEMETRY_FIELDS}
    missing = [name for name in TELEMETRY_FIELDS if values[name] is None]
    gear = telemetry.get("gear_down")
    values["gear_down"] = gear if isinstance(gear, bool) else None
    relative = current.get("relative") or {}
    target = current.get("target") or {}
    trends = {}
    for name in ("airspeed_kts", "vertical_speed_fpm", "bank_deg", "altitude_ft_agl"):
        a, b = finite(first.get(name)), values[name]
        trends[f"{name}_change_per_s"] = (
            round((b - a) / dt, 3) if dt >= 1.0 and a is not None and b is not None else None
        )
    track = finite((relative.get("motion") or {}).get("runway_track_error_deg"))
    speed_target = finite(target.get("airspeed_kts"))
    speed = values["airspeed_kts"]
    aircraft = telemetry.get("aircraft")
    return {
        "simulation": "offline DCS F-16 approach; advisory evaluation only",
        "aircraft": "F-16C_50" if aircraft == "F-16C_50" else "unknown",
        "phase": stage,
        "history_duration_s": round(dt, 3),
        "current": values,
        "runway": {
            "along_nm": finite(relative.get("along_nm")),
            "lateral_nm": finite(relative.get("lateral_nm")),
            "lineup_deg": finite(relative.get("lineup_deg")),
            "glidepath_deg": finite(relative.get("glidepath_deg")),
            "track_error_deg": track,
        },
        "guidance": {
            "target_airspeed_kts": speed_target,
            "airspeed_error_kts": (
                round(speed - speed_target, 2)
                if speed is not None and speed_target is not None else None
            ),
            "target_agl_ft": finite(current.get("target_agl_ft")),
        },
        "trends": trends,
        "missing_fields": missing,
    }


def questions(horizon_s: float = 10.0) -> dict[str, Any]:
    return {
        "go_around_soon": {
            "type": "noul",
            "instructions": (
                f"Estimate whether the running approach controller will enter GO_AROUND in "
                f"the next {horizon_s:g} simulation seconds, using only this present/past "
                "summary. Predict the recorded controller event, not whether a human ought "
                "to go around. No outcome is supplied. Consider trends, phase, alignment, "
                "energy and configuration together. A banked descending FINAL_TURN is "
                "normal until rollout; a wings-level FINAL is different. The controller "
                "uses progressively tighter alignment, bank and speed limits below 500, "
                "300 and 150 ft AGL, and can go around after a bounce. A high speed or "
                "sink alone does not prove an imminent event. Missing data means uncertainty."
            ),
            "criteria": {
                "true": "The controller is likely to enter GO_AROUND within the stated horizon.",
                "false": "The controller is likely to continue without that event in the horizon.",
            },
        },
        "main_concern": {
            "type": "choice",
            "instructions": (
                "Select the strongest developing approach concern, considering the phase "
                "and recent trends. This is a diagnostic category, never a control command."
            ),
            "criteria": {
                "none": "No clear developing concern for this phase.",
                "alignment": "Runway interception, centerline or track alignment is deteriorating.",
                "energy": "Airspeed or height relative to the approach is becoming unsuitable.",
                "descent": "Descent rate or vertical trend suggests poor approach recovery.",
                "configuration": "Landing configuration is unsuitable for the current phase.",
                "unknown": "Available evidence is inadequate or conflicting.",
            },
        },
    }


@dataclass(frozen=True)
class Advice:
    model: str
    go_around_probability: float
    main_concern: str
    concern_probabilities: dict[str, float]
    concern_confidence: float
    latency_ms: float
    input_tokens: int
    output_tokens: int

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


def _probability(value: Any) -> float:
    number = finite(value)
    if number is None or not 0.0 <= number <= 1.0:
        raise AdvisorError("TypeSafe returned an invalid probability")
    return number


def parse_advice(body: Any, *, model: str, latency_ms: float) -> Advice:
    try:
        if not isinstance(body, dict) or body.get("model") != model:
            raise AdvisorError("TypeSafe response model does not match the pinned model")
        answers = body["answers"]
        risk, concern = answers["go_around_soon"], answers["main_concern"]
        if risk["type"] != "noul" or concern["type"] != "choice":
            raise AdvisorError("TypeSafe returned unexpected answer types")
        dist = concern["probabilities"]
        if not isinstance(dist, dict) or set(dist) != set(CONCERNS):
            raise AdvisorError("TypeSafe returned unexpected concern options")
        dist = {name: _probability(value) for name, value in dist.items()}
        if not math.isclose(sum(dist.values()), 1.0, abs_tol=0.015):
            raise AdvisorError("TypeSafe probabilities do not sum to one")
        choice = concern["choice"]
        if choice not in dist or dist[choice] + 0.005 < max(dist.values()):
            raise AdvisorError("TypeSafe selected an inconsistent concern")
        counts = [body["usage"][key] for key in ("input_tokens", "output_tokens")]
        if any(isinstance(n, bool) or not isinstance(n, int) or n < 0 for n in counts):
            raise AdvisorError("TypeSafe returned invalid token usage")
        return Advice(
            model, _probability(risk["noul"]), choice, dist,
            _probability(concern["confidence"]), latency_ms, *counts,
        )
    except (KeyError, TypeError) as exc:
        raise AdvisorError("TypeSafe response does not match the adviser contract") from exc


class _NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        # A redirect must never forward the API credential to another host.
        return None


def validate_jev_model(model: Any) -> str:
    if not isinstance(model, str) or _MODEL_PIN.fullmatch(model) is None:
        raise AdvisorError("Pin an exact versioned Jev model for reproducible evaluation")
    return model


class _TypeSafeTransport:
    """Shared authenticated, redirect-disabled transport for TypeSafe adapters."""

    def __init__(
        self, *, api_key: str | None = None, model: str = MODEL, timeout_s: float = 5.0,
    ) -> None:
        if api_key is not None and not isinstance(api_key, str):
            raise AdvisorError(
                "Set TYPESAFE_API_KEY securely in the process or Windows user environment"
            )
        self.key = api_key if api_key is not None else api_key_available()
        if (
            not self.key
            or any(not 33 <= ord(character) <= 126 for character in self.key)
        ):
            raise AdvisorError(
                "Set TYPESAFE_API_KEY securely in the process or Windows user environment"
            )
        if finite(timeout_s) is None or timeout_s <= 0:
            raise AdvisorError("TypeSafe timeout must be positive and finite")
        self.model = validate_jev_model(model)
        self.timeout_s = float(timeout_s)
        self.opener = urllib.request.build_opener(_NoRedirect())

    def post_json(
        self, payload: bytes, *, max_response_bytes: int = 512_000
    ) -> tuple[bytes, float]:
        request = urllib.request.Request(
            ENDPOINT,
            data=payload,
            headers={"Authorization": f"Bearer {self.key}", "Content-Type": "application/json"},
            method="POST",
        )
        started = time.perf_counter()
        with self.opener.open(request, timeout=self.timeout_s) as response:
            raw = response.read(max_response_bytes + 1)
        latency_ms = round((time.perf_counter() - started) * 1000, 3)
        if len(raw) > max_response_bytes:
            raise AdvisorError("TypeSafe response exceeds the response limit")
        return raw, latency_ms


class TypeSafeAdvisor:
    def __init__(
        self, *, api_key: str | None = None, model: str = MODEL, timeout_s: float = 5.0,
    ) -> None:
        self._transport = _TypeSafeTransport(api_key=api_key, model=model, timeout_s=timeout_s)
        self.model = self._transport.model
        self.timeout_s = self._transport.timeout_s

    @property
    def _opener(self) -> Any:
        return self._transport.opener

    @_opener.setter
    def _opener(self, value: Any) -> None:
        self._transport.opener = value

    def evaluate(self, state: dict[str, Any], *, horizon_s: float = 10.0) -> Advice:
        if finite(horizon_s) is None or horizon_s <= 0:
            raise AdvisorError("prediction horizon must be positive and finite")
        payload = json.dumps(
            {"model": self.model, "state": state, "questions": questions(horizon_s)},
            allow_nan=False, separators=(",", ":"),
        ).encode("utf-8")
        if len(payload) > 64_000:
            raise AdvisorError("adviser request exceeds its compact-state limit")
        try:
            raw, latency_ms = self._transport.post_json(payload, max_response_bytes=512_000)
            body = json.loads(raw)
        except AdvisorError:
            raise
        except urllib.error.HTTPError as exc:
            # Do not log server bodies, headers or exception reprs (may contain secrets).
            raise AdvisorError(f"TypeSafe HTTP {exc.code}; no retry of stale telemetry") from None
        except (OSError, urllib.error.URLError) as exc:
            raise AdvisorError(f"TypeSafe request failed ({type(exc).__name__})") from None
        except (UnicodeError, json.JSONDecodeError):
            raise AdvisorError("TypeSafe returned invalid JSON") from None
        return parse_advice(body, model=self.model, latency_ms=latency_ms)
