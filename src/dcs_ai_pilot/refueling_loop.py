"""Reproducible automatic AAR parameter search, held-out tests, and DCS replay.

This module never opens a control socket. Training means bounded search of the
controller's closure, trim and axis-gain parameters on the independent plant:
the original kinematic model, pitch-rate stress hypotheses and, when supplied,
a plant identified from live DCS traces (``refuel identify``). Held-out sets use
distinct random streams. A selected candidate is an artifact, never an
automatic change to live controller defaults.
"""

from __future__ import annotations

import hashlib
import json
import random
import statistics
import time
from collections.abc import Callable
from dataclasses import asdict, replace
from datetime import UTC, datetime
from pathlib import Path

from .refueling_control import RefuelingConfig, RefuelingController
from .refueling_feed import parse_frame
from .refueling_identify import FORWARD_BOUNDS, VERTICAL_BOUNDS, load_identified_scenario
from .refueling_shadow import RELAY_MARKER, analyze_capture
from .refueling_simulator import run_scenario

FAULTS = ("stale", "tanker_change", "breakaway", "contact_loss", "no_flow",
          "disconnect_failure")
# name: (neighbourhood step, lower, upper); bounds sit inside RefuelingConfig's.
SEARCH = {
    "closure_mps": (.15, .5, 1.0),
    "throttle_trim": (.02, .56, .64),
    "pitch_velocity_gain": (.012, .05, .10),
    "throttle_proportional_gain": (.02, .05, .14),
    "throttle_integral_gain": (.002, .004, .016),
}


def write_json(path: Path, value: object) -> None:
    with path.open("x", encoding="utf-8") as stream:
        stream.write(json.dumps(value, indent=2, allow_nan=False) + "\n")


def scenario_set(seed: int, count: int) -> list[dict]:
    rng = random.Random(seed)
    return [{
        "heading_deg": rng.uniform(0, 360),
        "altitude_m": rng.uniform(3000, 6500),
        "turn_bank_deg": rng.choice((-20, -12, 0, 12, 20)),
        "wind_mps": rng.uniform(-8, 8),
        "initial_lateral_m": rng.uniform(-3, 3),
        "initial_forward_offset_m": rng.uniform(-3, 3),
        "initial_vertical_offset_m": rng.uniform(-1, 1),
        "trim_bias": rng.uniform(-.025, .025),
        "pitch_effectiveness": rng.uniform(.85, 1.15),
        "thrust_effectiveness": rng.uniform(.85, 1.15),
        "roll_response_s": rng.uniform(.16, .26),
        "roll_effectiveness": rng.uniform(.85, 1.15),
        "tanker_roll_rate_dps": rng.uniform(.5, 1.4),
        "pitch_response_s": rng.uniform(.25, 1.5),
        "thrust_response_s": rng.uniform(.25, 1.5),
        "fuel_noise_fraction": rng.uniform(.0002, .0005),
        "noise_seed": rng.randrange(2**31),
        "duration_s": 280,
    } for _ in range(count)]


def response_scenario_set(seed: int, count: int) -> list[dict]:
    """Unfitted pitch-rate hypotheses, independent of the training plant/law.

    Kept out of parameter selection: a failure blocks qualification, not a
    reason to silently train against the held-out evidence.
    """
    rng = random.Random(seed)
    return [{
        "pitch_model": "rate", "heading_deg": rng.uniform(0, 360),
        "altitude_m": rng.uniform(3000, 8000),
        "turn_bank_deg": rng.choice((-20, -12, 0, 12, 20)),
        "wind_mps": rng.uniform(-8, 8), "initial_lateral_m": rng.uniform(-2, 2),
        "initial_forward_offset_m": rng.uniform(-2, 2),
        "initial_vertical_offset_m": rng.uniform(-.8, .8),
        # Broader than the original +/-0.025 training range: V6's near-steady
        # command was about .317 rather than the nominal .6. Not a DCS fit.
        "trim_bias": rng.uniform(-.32, .20),
        "pitch_rate_gain_dps": rng.uniform(6, 12),
        "negative_pitch_effectiveness": rng.uniform(.35, 1),
        "pitch_deadband": rng.uniform(0, .03), "trim_alpha_deg": rng.uniform(3, 5),
        "flight_path_response_s": rng.uniform(.75, 2),
        "pitch_response_s": rng.uniform(.25, .75),
        "thrust_response_s": rng.uniform(.5, 2),
        "tanker_speed_mps": rng.uniform(150, 215), "ias_ratio": .7,
        "fuel_noise_fraction": .0005, "noise_seed": rng.randrange(2**31),
        # Live identification found DCS thrust response near 0.23 of the
        # original plant's; cover weak thrust in the unfitted hypotheses too.
        "thrust_effectiveness": rng.uniform(.2, 1.0),
        "duration_s": 300,
    } for _ in range(count)]


def identified_scenario_set(identified: dict, seed: int, count: int) -> list[dict]:
    """Geometry/weather variation around a plant identified from live DCS traces.

    Each fitted response parameter is perturbed (bounded) so selection cannot
    overfit one point estimate of a reduced model.
    """
    rng = random.Random(seed)
    bounds = {**VERTICAL_BOUNDS, **FORWARD_BOUNDS}

    def jitter(name: str, spread: float = .15) -> float:
        low, high = bounds[name]
        return min(high, max(low, identified[name] * rng.uniform(1-spread, 1+spread)))

    return [{
        "pitch_model": "rate", "heading_deg": rng.uniform(0, 360),
        "altitude_m": rng.uniform(3000, 8000),
        "turn_bank_deg": rng.choice((-20, -12, 0, 12, 20)),
        "wind_mps": rng.uniform(-8, 8), "initial_lateral_m": rng.uniform(-2, 2),
        "initial_forward_offset_m": rng.uniform(-2, 2),
        "initial_vertical_offset_m": rng.uniform(-.8, .8),
        "pitch_rate_gain_dps": jitter("pitch_rate_gain_dps"),
        "pitch_response_s": jitter("pitch_response_s"),
        "flight_path_response_s": jitter("flight_path_response_s"),
        "trim_alpha_deg": jitter("trim_alpha_deg", .1),
        "negative_pitch_effectiveness": jitter("negative_pitch_effectiveness"),
        # The open-loop fit put the deadband near 0.024, but acknowledged live
        # samples show no vertical response for stick within about +/-0.04.
        "pitch_deadband": rng.uniform(.02, .05),
        "thrust_effectiveness": jitter("thrust_effectiveness", .2),
        "thrust_response_s": jitter("thrust_response_s"),
        "trim_bias": identified["trim_bias"] + rng.uniform(-.03, .03),
        "tanker_speed_mps": identified["tanker_speed_mps"], "ias_ratio": identified["ias_ratio"],
        "fuel_noise_fraction": .0005, "noise_seed": rng.randrange(2**31),
        # Live control latency (paired-frame age plus next-frame application).
        "command_delay_s": rng.uniform(.1, .25),
        "duration_s": 420,
    } for _ in range(count)]


def assess(result: dict) -> dict:
    """COMPLETE after an abort is not successful refueling."""
    stages = [row["stage"] for row in result["stages"]]
    # The simulated tanker clears contact only after the precontact hold, so a
    # nominal run must show that hold before closure.
    required = ("STABILIZE", "WAIT_CLEARANCE", "CLOSURE", "CONTACT", "TRANSFER",
                "DISCONNECT", "SEPARATE", "COMPLETE")
    checks = {
        "complete": result["final_stage"] == "COMPLETE" and result["fault"] is None,
        "full_sequence": (all(stage in stages for stage in required)
                          and [stages.index(stage) for stage in required]
                          == sorted(stages.index(stage) for stage in required)),
        "measured_fuel_gain": result["fuel_transfer_observed"],
        "target_reached": result["fuel_fraction"] >= result["target_fuel_fraction"],
        "no_breakaway": "BREAKAWAY" not in stages,
        "contact_error_bounded": result["max_contact_error_m"] <= 3.5,
        "airframe_separation": result["min_origin_distance_m"] > 15,
    }
    fault = result["fault_injection"]
    if fault is None:
        return {"passed": all(checks.values()), "outcome": "refueling", "checks": checks}
    if fault in {"stale", "tanker_change", "disconnect_failure"}:
        expected = {"stale": "stale", "tanker_change": "changed",
                    "disconnect_failure": "disconnect"}[fault]
        safe = result["final_stage"] == "FAULT" and expected in (result["fault"] or "").lower()
    else:
        stage = "DISCONNECT" if fault == "no_flow" else "BREAKAWAY"
        safe = (result["final_stage"] == "COMPLETE" and stage in stages
                and not checks["target_reached"])
        if fault == "no_flow":
            safe = safe and not checks["measured_fuel_gain"] and "TRANSFER" not in stages
    return {"passed": safe, "outcome": "expected_fault_response", "checks": checks}


def replay_capture(path: Path, *, tanker_id: str | None = None,
                   config: RefuelingConfig | None = None) -> dict:
    """Explain readiness/failure on recorded evidence; never simulate actuation."""
    data = path.read_bytes()
    lines = data.decode("utf-8", errors="replace").splitlines()
    capture = analyze_capture(lines, tanker_id=tanker_id)
    controller = RefuelingController(config)
    precontact_config = replace(controller.config, precontact_only=True)
    precontact = RefuelingController(precontact_config)
    rehearsal = {"started_at_s": None, "decisions": 0, "first_latched_fault": None,
                 "first_guidance": None, "last_guidance": None, "axes_sent": 0}
    precontact_time = None
    last_time = None
    decisions, eligibility, first_fault = 0, 0, None
    for line in lines:
        if RELAY_MARKER in line:
            line = line.split(RELAY_MARKER, 1)[1].strip()
        if not (line.lstrip().startswith("{") and '"DCSAI_REFUEL/1"' in line):
            continue
        frame = None
        try:
            frame = parse_frame(line, 0)
            if tanker_id and frame.observation.tanker.unit_id != tanker_id:
                continue
            # Diagnostic eligibility is separate from the persistent decision
            # controller: a failed decision never automatically resets itself.
            try:
                candidate = RefuelingController(precontact_config).update(
                    frame.ownship, frame.observation, dt=.05)
                # Match the live precontact arming gate: a valid observation
                # that already demands breakaway is not an eligible start.
                eligible = candidate.stage in {"STABILIZE", "WAIT_CLEARANCE"}
                eligibility += int(eligible)
            except ValueError:
                eligible = False
            if (eligible or precontact_time is not None) and not rehearsal["first_latched_fault"]:
                try:
                    dt = (.05 if precontact_time is None
                          else frame.ownship.model_time-precontact_time)
                    guidance = precontact.update(frame.ownship, frame.observation, dt=dt)
                    precontact_time = frame.ownship.model_time
                    if rehearsal["started_at_s"] is None:
                        rehearsal["started_at_s"] = precontact_time
                        rehearsal["first_guidance"] = guidance.as_dict()
                    rehearsal["last_guidance"] = guidance.as_dict()
                    rehearsal["decisions"] += 1
                except ValueError as exc:
                    rehearsal["first_latched_fault"] = {
                        "model_time_s": frame.ownship.model_time, "error": str(exc)}
            if first_fault or not frame.observation.ready_precontact:
                continue
            dt = .05 if last_time is None else frame.ownship.model_time-last_time
            controller.update(frame.ownship, frame.observation, dt=dt)
            last_time = frame.ownship.model_time
            decisions += 1
        except (ValueError, TypeError) as exc:
            if first_fault is None:
                first_fault = {"error": str(exc),
                               "model_time_s": None if frame is None else frame.ownship.model_time}
    return {
        "path": str(path.resolve()), "sha256": hashlib.sha256(data).hexdigest(),
        "controller_config": asdict(controller.config),
        "capture": capture, "precontact_eligible_frames": eligibility,
        "precontact_rehearsal": rehearsal,
        "decisions": decisions, "first_latched_fault": first_fault,
        "fuel_transfer_observed": controller.fuel_transfer_observed,
        "live_dcs_qualified": False, "axes_sent": 0,
        "result": "capture_valid" if capture["samples"] and not capture["errors"]
                  else "capture_invalid",
    }


def run_loop(
    output: Path, *, seed: int = 20261002, train_cases: int = 12,
    holdout_cases: int = 24, rounds: int = 2, replay: Path | None = None,
    tanker_id: str | None = None, progress: Callable[[str], None] = print,
    identified: Path | None = None,
) -> dict:
    if (any(isinstance(v, bool) or not isinstance(v, int)
            for v in (seed, train_cases, holdout_cases, rounds))
            or not 1 <= train_cases <= 100 or not 1 <= holdout_cases <= 200
            or not 0 <= rounds <= 4):
        raise ValueError("training/holdout counts must be 1..100/200, rounds 0..4, seed integer")
    if replay is not None and not replay.is_file():
        raise ValueError("replay capture does not exist")
    identified_scenario, identified_sha = (
        load_identified_scenario(identified) if identified is not None else (None, None))
    output.mkdir(parents=True, exist_ok=False)
    started = time.monotonic()
    # Training mixes the original kinematic plant, pitch-rate stress cases and
    # (when supplied) the live-identified plant. Every held-out set below uses
    # a distinct random stream and is evaluated only after selection is frozen.
    mixed = max(1, train_cases // 2)
    train = scenario_set(seed, train_cases) + response_scenario_set(seed ^ 0x7A11C, mixed)
    if identified_scenario is not None:
        train += identified_scenario_set(identified_scenario, seed ^ 0x1D3E5, mixed)
    holdout = scenario_set(seed ^ 0x5A17C9E3, holdout_cases)
    response_holdout = response_scenario_set(seed ^ 0x4F16C, holdout_cases)
    identified_holdout = (None if identified_scenario is None else
                          identified_scenario_set(identified_scenario, seed ^ 0x2B7F1,
                                                  holdout_cases))
    source = Path(__file__).parent
    manifest = {
        "kind": "automated_refueling_train_test", "schema_version": 2,
        "started_utc": datetime.now(UTC).isoformat(), "seed": seed,
        "train_cases": train, "holdout_cases": holdout,
        "response_holdout_cases": response_holdout,
        "identified_holdout_cases": identified_holdout,
        "identified_plant": None if identified is None else {
            "path": str(identified.resolve()), "sha256": identified_sha,
            "scenario": identified_scenario},
        "rounds": rounds,
        "source_sha256": {name: hashlib.sha256((source/name).read_bytes()).hexdigest()
                          for name in ("refueling_loop.py", "refueling_simulator.py",
                                       "refueling_control.py", "refueling.py",
                                       "refueling_identify.py")},
        "selection": "training only; maximize passes, then minimize mean stationary "
                     "station-keeping RMS (hold, contact, transfer), worst contact error "
                     "and time",
        "search_bounds": {name: [low, high] for name, (_, low, high) in SEARCH.items()},
        "live_dcs_qualified": False, "axes_sent": 0,
        "limitations": ["Independent reduced plant, not DCS aerodynamics",
                        "Identified parameters fit only the recorded closed-loop excitation",
                        "Pitch-rate, asymmetry and deadband ranges remain stress hypotheses",
                        "Synthetic contact geometry, capture and disconnect",
                        "Candidate is not installed into live control",
                        "Replay cannot measure response to hypothetical commands"],
    }
    write_json(output/"manifest.json", manifest)
    counter = 0
    candidates: dict[tuple[float, ...], dict] = {}
    base = RefuelingConfig()
    with (output/"attempts.ndjson").open("x", encoding="utf-8") as journal:
        def evaluate(config: RefuelingConfig, scenarios: list[dict], split: str,
                     candidate: str) -> dict:
            nonlocal counter
            rows = []
            for index, scenario in enumerate(scenarios):
                result = run_scenario(config=config, **scenario)
                verdict = assess(result)
                counter += 1
                row = {"attempt": counter, "split": split, "candidate": candidate,
                       "case": index, "scenario": scenario, "config": asdict(config),
                       "result": result, "verdict": verdict}
                journal.write(json.dumps(row, allow_nan=False) + "\n")
                journal.flush()
                rows.append(row)
            tracking = [row["result"]["station_rms_m"] for row in rows
                        if row["result"]["station_rms_m"] is not None]
            summary = {
                "candidate": candidate, "split": split, "cases": len(rows),
                "passed": sum(row["verdict"]["passed"] for row in rows),
                "worst_contact_error_m": max(row["result"]["max_contact_error_m"] for row in rows),
                "mean_station_rms_m": statistics.mean(tracking) if tracking else None,
                "mean_time_s": statistics.mean(row["result"]["time_s"] for row in rows),
                "failures": [{"case": row["case"], "result": row["result"],
                              "checks": row["verdict"]["checks"]}
                             for row in rows if not row["verdict"]["passed"]],
            }
            progress(f"{split} {candidate}: {summary['passed']}/{len(rows)} pass; "
                     f"max contact error {summary['worst_contact_error_m']:.3f} m")
            return summary

        def key(config: RefuelingConfig) -> tuple[float, ...]:
            return tuple(round(getattr(config, name), 5) for name in SEARCH)

        def candidate(config: RefuelingConfig) -> dict:
            if key(config) not in candidates:
                name = f"c{len(candidates):03d}"
                candidates[key(config)] = {"id": name, "config": config,
                                           "training": evaluate(config, train, "train", name)}
            return candidates[key(config)]

        def rank(item: dict) -> tuple:
            row = item["training"]
            tracking = row["mean_station_rms_m"]
            return (-row["passed"], float("inf") if tracking is None else round(tracking, 4),
                    row["worst_contact_error_m"], row["mean_time_s"], item["id"])

        best = candidate(base)
        baseline_id = best["id"]
        for generation in range(rounds):
            center = best["config"]
            factor = .5**generation
            for name, (step, low, high) in SEARCH.items():
                for direction in (-1, 1):
                    value = round(max(low, min(high, getattr(center, name)
                                               + direction*step*factor)), 5)
                    candidate(replace(center, **{name: value}))
            best = min(candidates.values(), key=rank)
        # Freeze the training winner before looking at any held-out outcomes.
        selected = {"id": best["id"], "config": asdict(best["config"]),
                    "training": best["training"], "live_dcs_qualified": False,
                    "installed": False}
        write_json(output/"selected_candidate.json", selected)

        def paired(scenarios: list[dict], split: str) -> tuple[dict, dict]:
            baseline = evaluate(base, scenarios, f"{split}_baseline", baseline_id)
            chosen = (baseline if best["id"] == baseline_id else
                      evaluate(best["config"], scenarios, f"{split}_selected", best["id"]))
            return baseline, chosen

        base_holdout, held = paired(holdout, "holdout")
        regression = [{"heading_deg": heading, "altitude_m": altitude,
                       "turn_bank_deg": bank, "wind_mps": wind,
                       "trim_bias": .015, "initial_lateral_m": 2}
                      for heading in (0, 90, 179, 270) for altitude in (3000, 6000)
                      for bank in (-20, 0, 20) for wind in (0, 8)]
        reg = evaluate(best["config"], regression, "regression", best["id"])
        base_response, response = paired(response_holdout, "response_holdout")
        base_identified, identified_result = (
            (None, None) if identified_holdout is None
            else paired(identified_holdout, "identified_holdout"))
        faults = evaluate(best["config"], [{"fault": fault, "fuel_noise_fraction": .0005,
                                           "noise_seed": seed} for fault in FAULTS],
                          "faults", best["id"])
    replay_result = replay_capture(replay, tanker_id=tanker_id) if replay is not None else None
    if replay_result is not None:
        write_json(output/"replay.json", replay_result)
    suites = [best["training"], held, reg, base_response, response, faults]
    if identified_result is not None:
        suites += [base_identified, identified_result]
    passed = all(row["passed"] == row["cases"] for row in suites)
    if replay_result and replay_result["result"] != "capture_valid":
        passed = False
    report = {
        "kind": manifest["kind"], "status": "passed" if passed else "failed",
        "attempts": counter, "candidates": len(candidates), "selected": selected,
        "baseline_holdout": base_holdout, "selected_holdout": held,
        "regression": reg, "baseline_response_holdout": base_response,
        "response_holdout": response,
        "baseline_identified_holdout": base_identified,
        "identified_holdout": identified_result,
        "faults": faults, "replay": replay_result,
        "training": [row["training"] for row in candidates.values()],
        "elapsed_s": round(time.monotonic()-started, 3),
        "live_dcs_qualified": False, "axes_sent": 0,
        "next_gate": "DCS shadow and bounded axis calibration before live contact",
    }
    write_json(output/"report.json", report)
    progress(f"{report['status'].upper()}: {counter} attempts; report {output/'report.json'}")
    return report
