"""Identify the independent plant's response parameters from live DCS traces.

Read-only. Inputs are recorded trials: the independent paired native capture
(``attempt-001.ndjson``) and the session rows holding the commands DCS
acknowledged (``attempt-001-session.ndjson``). Only acknowledged intervals are
used, because outside them the axes were not ours.

The fit uses open-loop prediction: each window starts from the measured state
and the plant model integrates the recorded commands for a few seconds. Fit on
some trials, score on held-out trials, and compare with the default plant. The
result parameterises ``run_scenario``; it is still a reduced model, not a DCS
flight model, and never changes the live controller.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path
from statistics import median

from .refueling import relative_state
from .refueling_feed import parse_frame
from .refueling_shadow import RELAY_MARKER

IDENTIFICATION_SCHEMA = "DCSAI_REFUEL_PLANT_ID/1"
WINDOW_S = 3.0
STRIDE_S = 1.5
MAX_GAP_S = 0.15
COMMAND_TTL_S = 0.25

# Searchable parameters and their bounds, matching RefuelingPlant validation.
VERTICAL_BOUNDS = {
    "pitch_rate_gain_dps": (2.0, 30.0),
    "pitch_response_s": (0.02, 3.0),
    "flight_path_response_s": (0.25, 3.0),
    "trim_alpha_deg": (1.0, 6.0),
    "negative_pitch_effectiveness": (0.2, 1.5),
    "pitch_deadband": (0.0, 0.06),
}
FORWARD_BOUNDS = {
    "thrust_effectiveness": (0.1, 1.5),
    "trim_bias": (-0.45, 0.30),
    "thrust_response_s": (0.02, 3.0),
}
DEFAULT_VERTICAL = {"pitch_rate_gain_dps": 10.0, "pitch_response_s": 0.02,
                    "flight_path_response_s": 1.5, "trim_alpha_deg": 4.0,
                    "negative_pitch_effectiveness": 1.0, "pitch_deadband": 0.0}
DEFAULT_FORWARD = {"thrust_effectiveness": 1.0, "trim_bias": 0.0, "thrust_response_s": 0.02}


@dataclass(frozen=True, slots=True)
class Sample:
    time: float
    pitch_command: float
    throttle_command: float
    vertical_speed: float
    speed: float          # receiver true airspeed
    pitch: float          # body pitch angle, rad
    bank: float
    tanker_speed: float   # receiver TAS minus along-track closure
    ias_ratio: float


def _acknowledged(row: dict) -> bool:
    proof = row.get("control_proof") or {}
    return (row.get("armed") is True and row.get("control_active") is True
            and proof.get("acknowledged") is True and proof.get("session_matches") is True)


def load_trial(directory: Path) -> tuple[list[list[Sample]], dict]:
    """Return contiguous acknowledged segments and provenance for one trial."""
    setup = json.loads((directory/"setup.json").read_text(encoding="utf-8"))
    tanker_id = setup.get("tanker_id")
    capture_path = directory/"attempt-001.ndjson"
    session_path = directory/"attempt-001-session.ndjson"
    commands = []
    with session_path.open(encoding="utf-8") as stream:
        for line in stream:
            row = json.loads(line)
            time = (row.get("telemetry") or {}).get("model_time_s")
            axes = row.get("last_axes") or {}
            if (_acknowledged(row) and isinstance(time, (int, float))
                    and isinstance(axes.get("pitch"), (int, float))
                    and isinstance(axes.get("throttle"), (int, float))):
                commands.append((float(time), float(axes["pitch"]), float(axes["throttle"])))
    commands.sort()
    frames = {}
    with capture_path.open(encoding="utf-8") as stream:
        for line in stream:
            if RELAY_MARKER not in line:
                continue
            try:
                frame = parse_frame(line.split(RELAY_MARKER, 1)[1].strip(), 0)
            except (ValueError, TypeError, KeyError):
                continue
            obs, own = frame.observation, frame.ownship
            if obs.tanker.unit_id != tanker_id or own.tas_mps is None or own.pitch_rad is None:
                continue
            frames[own.model_time] = frame
    segments, current = [], []
    index = 0
    for time in sorted(frames):
        while index+1 < len(commands) and commands[index+1][0] <= time:
            index += 1
        command = commands[index] if commands and commands[index][0] <= time else None
        if command is None or time-command[0] > COMMAND_TTL_S or time > commands[-1][0]:
            if current:
                segments.append(current)
            current = []
            continue
        frame = frames[time]
        own = frame.ownship
        closure = relative_state(own, frame.observation.tanker).velocity_mps.x
        sample = Sample(time, command[1], command[2], own.vertical_speed_mps, own.tas_mps,
                        own.pitch_rad, own.bank_rad or 0.0, own.tas_mps-closure,
                        (own.ias_mps or own.tas_mps)/own.tas_mps)
        if current and time-current[-1].time > MAX_GAP_S:
            segments.append(current)
            current = []
        current.append(sample)
    if current:
        segments.append(current)
    provenance = {
        "directory": str(directory.resolve()), "tanker_id": tanker_id,
        "capture_sha256": hashlib.sha256(capture_path.read_bytes()).hexdigest(),
        "session_sha256": hashlib.sha256(session_path.read_bytes()).hexdigest(),
        "acknowledged_commands": len(commands),
        "samples": sum(len(segment) for segment in segments),
        "segments": len(segments),
    }
    return segments, provenance


def windows(segments: list[list[Sample]]) -> list[list[Sample]]:
    result = []
    for segment in segments:
        start = 0
        while start < len(segment):
            end = start
            while end+1 < len(segment) and segment[end+1].time-segment[start].time <= WINDOW_S:
                end += 1
            if segment[end].time-segment[start].time >= WINDOW_S*.8 and start > 0:
                result.append(segment[start-1:end+1])  # one prior sample seeds rates
            next_start = start
            while (next_start < len(segment)
                   and segment[next_start].time-segment[start].time < STRIDE_S):
                next_start += 1
            if next_start == start:
                break
            start = next_start
    return result


def _lag(dt: float, tau: float) -> float:
    return 1.0 if tau <= 0 else 1-math.exp(-dt/tau)


def vertical_error(params: dict, cases: list[list[Sample]]) -> float:
    """Mean squared open-loop error of vertical speed (m/s) and pitch (deg)."""
    total, count = 0.0, 0
    gain = math.radians(params["pitch_rate_gain_dps"])
    alpha = math.radians(params["trim_alpha_deg"])
    for window in cases:
        prior, first = window[0], window[1]
        pitch, vs = first.pitch, first.vertical_speed
        rate = (first.pitch-prior.pitch)/max(1e-3, first.time-prior.time)
        for previous, sample in zip(window[1:], window[2:], strict=False):
            dt = sample.time-previous.time
            command = previous.pitch_command
            stick = math.copysign(max(0.0, abs(command)-params["pitch_deadband"]), command)
            effect = params["negative_pitch_effectiveness"] if stick < 0 else 1.0
            rate += (gain*stick*effect-rate) * _lag(dt, params["pitch_response_s"])
            pitch += rate*dt
            equilibrium = previous.speed*math.tan(pitch-alpha/max(.5, math.cos(previous.bank)))
            vs += (equilibrium-vs)/params["flight_path_response_s"]*dt
            total += (vs-sample.vertical_speed)**2 + math.degrees(pitch-sample.pitch)**2
            count += 1
    return total/count if count else math.inf


def forward_error(params: dict, cases: list[list[Sample]]) -> float:
    """Mean squared open-loop error of receiver airspeed (m/s)."""
    total, count = 0.0, 0
    for window in cases:
        prior, first = window[0], window[1]
        speed = first.speed
        acceleration = (first.speed-prior.speed)/max(1e-3, first.time-prior.time)
        for previous, sample in zip(window[1:], window[2:], strict=False):
            dt = sample.time-previous.time
            requested = (18*params["thrust_effectiveness"]
                         * (previous.throttle_command-.6-params["trim_bias"])
                         - .01*(speed-previous.tanker_speed) - .2*abs(previous.bank))
            acceleration += (requested-acceleration) * _lag(dt, params["thrust_response_s"])
            speed += acceleration*dt
            total += (speed-sample.speed)**2
            count += 1
    return total/count if count else math.inf


def fit(error, start: dict, bounds: dict, cases: list[list[Sample]], *, passes: int = 5,
        points: int = 11) -> tuple[dict, float]:
    """Deterministic bounded coordinate descent with a shrinking search span."""
    best = dict(start)
    best_error = error(best, cases)
    span = 1.0
    for _ in range(passes):
        for name, (low, high) in bounds.items():
            width = (high-low)*span
            centre = best[name]
            candidates = {min(high, max(low, centre-width/2+width*k/(points-1)))
                          for k in range(points)}
            for value in sorted(candidates):
                trial = {**best, name: value}
                trial_error = error(trial, cases)
                if trial_error < best_error-1e-12:
                    best, best_error = trial, trial_error
        span *= .45
    return best, best_error


def identify(train: list[Path], test: list[Path]) -> dict:
    """Fit on ``train`` trials and score open-loop prediction on held-out ``test``."""
    if not train or not test or set(train) & set(test):
        raise ValueError("identification needs disjoint, nonempty train and test trials")
    loaded = {path: load_trial(path) for path in [*train, *test]}
    train_cases = [w for path in train for w in windows(loaded[path][0])]
    if len(train_cases) < 5:
        raise ValueError("too few acknowledged windows to identify the plant")
    vertical, _ = fit(vertical_error, DEFAULT_VERTICAL, VERTICAL_BOUNDS, train_cases)
    forward, _ = fit(forward_error, DEFAULT_FORWARD, FORWARD_BOUNDS, train_cases)

    def score(path: Path) -> dict:
        cases = windows(loaded[path][0])
        return {
            "windows": len(cases),
            "default_vertical_mse": vertical_error(DEFAULT_VERTICAL, cases),
            "identified_vertical_mse": vertical_error(vertical, cases),
            "default_forward_mse": forward_error(DEFAULT_FORWARD, cases),
            "identified_forward_mse": forward_error(forward, cases),
        }

    scores = {"train": {str(path): score(path) for path in train},
              "test": {str(path): score(path) for path in test}}
    samples = [s for path in train for segment in loaded[path][0] for s in segment]
    tested = scores["test"].values()
    improved = all(row["identified_vertical_mse"] < row["default_vertical_mse"]
                   and row["identified_forward_mse"] < row["default_forward_mse"]
                   for row in tested)
    scenario = {"pitch_model": "rate", **vertical, **forward,
                "tanker_speed_mps": min(250.0, max(100.0, median(s.tanker_speed
                                                                 for s in samples))),
                "ias_ratio": min(1.0, max(.5, median(s.ias_ratio for s in samples)))}
    return {
        "schema": IDENTIFICATION_SCHEMA,
        "accepted": improved,
        "reason": None if improved else
        "identified parameters did not beat the default plant on every held-out trial",
        "scenario": scenario,
        "scores": scores,
        "trials": {str(path): loaded[path][1] for path in [*train, *test]},
        "method": {"window_s": WINDOW_S, "stride_s": STRIDE_S, "command_ttl_s": COMMAND_TTL_S,
                   "objective": "open-loop vertical speed (m/s) + pitch (deg) and airspeed (m/s)",
                   "search": "bounded deterministic coordinate descent"},
        "limitations": [
            "Reduced longitudinal model; lateral axis and boom dynamics not identified",
            "Fitted within the closed-loop excitation of the recorded trials only",
            "Never installed into live controller defaults",
        ],
    }


def write_identification(train: list[Path], test: list[Path], output: Path) -> dict:
    result = identify(train, test)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("x", encoding="utf-8") as stream:
        stream.write(json.dumps(result, indent=2, allow_nan=False) + "\n")
    return result


def load_identified_scenario(path: Path) -> tuple[dict, str]:
    """Return an accepted identification's ``run_scenario`` parameters and digest."""
    data = path.read_bytes()
    record = json.loads(data)
    if not isinstance(record, dict) or record.get("schema") != IDENTIFICATION_SCHEMA:
        raise ValueError("unsupported plant identification schema")
    if record.get("accepted") is not True:
        raise ValueError("plant identification was not accepted on held-out trials")
    scenario = record.get("scenario")
    bounds = {**VERTICAL_BOUNDS, **FORWARD_BOUNDS,
              "tanker_speed_mps": (100.0, 250.0), "ias_ratio": (.5, 1.0)}
    if not isinstance(scenario, dict) or scenario.get("pitch_model") != "rate" or any(
        isinstance(scenario.get(name), bool) or not isinstance(scenario.get(name), (int, float))
        or not low <= scenario[name] <= high for name, (low, high) in bounds.items()
    ):
        raise ValueError("plant identification parameters are missing or out of bounds")
    return dict(scenario), hashlib.sha256(data).hexdigest()
