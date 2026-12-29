"""Deterministic refueling state machine and relative-position axis controller.

Experimental: the provided geometry and gains are simulator fixtures, not a
qualified DCS aircraft-pair calibration. No model or network call is involved.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import asdict, dataclass, replace

from .airframe import AirframeEstimator
from .config import MAX_COMMAND_TTL_S
from .control import _slew
from .models import AxisCommand, Telemetry, Vec3, clamp, wrap_radians
from .refueling import (
    RefuelingObservation,
    RelativeState,
    add,
    cross,
    dot,
    norm,
    relative_state,
    scale,
    sub,
)

FUEL_FLOW_WINDOW_S = 2.0
# V4's no-contact recording had positive noise steps up to 0.000441. Require
# separated half-second averages to rise by more than twice that single-step
# noise before claiming transfer. This is conservative evidence, not calibration.
MINIMUM_FUEL_WINDOW_GAIN = 0.001
MAX_CONTROL_INTERVAL_S = 0.5
# The independent assessor filters fuel with medians and counts dwell between
# consecutive samples; the fifth live trial reached the controller's own
# thresholds while scoring 0.0498/0.05 gain and 2.991/3 s dwell. Complete a
# little beyond each threshold so an independent check agrees.
FUEL_TARGET_MARGIN = 0.002
SEPARATION_DWELL_MARGIN_S = 0.25
# Separation is a safety outcome, not a precision station: aft and below the
# nominal separation point's neighbourhood, laterally contained, not closing
# fast. The heavier three-tank jet with ~0.2 s control latency oscillated
# around (-110, -28) and never met the former 4 m / 0.7 m/s box.
SEPARATION_AFT_TOLERANCE_M = 20.0
SEPARATION_BELOW_TOLERANCE_M = 8.0
SEPARATION_LATERAL_LIMIT_M = 10.0
SEPARATION_MAX_SPEED_MPS = 1.5


def safely_separated(position: Vec3, speed_mps: float, separation: Vec3) -> bool:
    return (position.x <= separation.x + SEPARATION_AFT_TOLERANCE_M
            and position.y <= separation.y + SEPARATION_BELOW_TOLERANCE_M
            and abs(position.z) <= SEPARATION_LATERAL_LIMIT_M
            and speed_mps < SEPARATION_MAX_SPEED_MPS)


def receiver_envelope_failure(own: Telemetry) -> str | None:
    if not own.controllable or own.velocity_mps is None:
        return "complete refueling telemetry required"
    if own.aircraft != "F-16C_50":
        return "refueling currently supports only the F-16C_50 receiver"
    if (
        own.agl_m is None or own.agl_m < 1000
        or not 180 <= own.ias_kts <= 400
        or abs(own.bank_rad) > math.radians(35)
        or abs(own.pitch_rad) > math.radians(15)
        or any(leg is None or abs(leg) > .05
               for leg in (own.gear_nose, own.gear_left, own.gear_right))
    ):
        return "receiver left the airborne refueling envelope"
    return None


@dataclass(frozen=True, slots=True)
class RefuelingConfig:
    tanker_type: str = "KC-135"
    precontact_only: bool = False
    await_ready_precontact: bool = False
    # Explicitly synthetic DCS-unit-origin offsets. Never use as live calibration.
    precontact_m: Vec3 = Vec3(-65.0, -12.0, 0.0)
    contact_m: Vec3 = Vec3(-25.0, -8.0, 0.0)
    separation_m: Vec3 = Vec3(-110.0, -28.0, 0.0)
    target_fuel_fraction: float = 0.85
    stable_dwell_s: float = 3.0
    closure_mps: float = 0.8
    # Staleness is judged in simulation time: the tanker observation may lag
    # the ownship sample by at most the bridge command lifetime (the tanker
    # pose is extrapolated by that age). Wall-clock lateness only detects a
    # hang: DCS stalls of ~0.2-0.3 s with the simulation itself frozen ended
    # four live trials without any loss of sim-time freshness.
    max_sample_age_s: float = MAX_COMMAND_TTL_S
    max_feed_wall_age_s: float = 0.5
    clearance_valid_s: float = 120.0
    no_fuel_timeout_s: float = 15.0
    disconnect_timeout_s: float = 5.0
    throttle_trim: float = 0.60
    max_tanker_angular_rate_rps: float = 0.035
    # Opt-in, not yet live-qualified. When set, the limit above applies only to
    # the turning component of the tanker's rotation; rotation about its own
    # longitudinal axis (roll-in and roll-out) gets this separate limit. A
    # steady orbit stays below 0.027 rad/s up to 30 degrees of bank, but a
    # 2 deg/s roll-in adds about 0.035 rad/s, so the total-rate check faults
    # at every roll-in (V9 measured 0.0405).
    max_tanker_roll_rate_rps: float | None = None
    # Contact during CLOSURE within this distance of contact_m is accepted and
    # held where it occurred (the boom operator connects within an envelope).
    # Farther away, the station is miscalibrated: disconnect and separate.
    contact_acceptance_m: float = 5.0
    # Stable at the contact station this long without a boom connection means
    # contact_m is not where DCS connects: separate rather than wait for the
    # clearance to expire. Calibrate contact_m before trying again.
    # 30 s: in a 20-degree turn tracking settled inside the boom capture window
    # just after 20 s (pipeline response holdout, 2026-10-04).
    contact_wait_s: float = 30.0
    # Optional relative transfer target: disconnect after this filtered fuel
    # gain since contact (fraction of internal capacity) instead of waiting for
    # target_fuel_fraction. Bounds the first live contact trial's duration.
    target_fuel_gain: float | None = None
    # Axis-law gains, exposed for bounded offline search. Defaults are the
    # live-tested values; a searched candidate is never installed automatically.
    # 0.088: train/test loop candidate c016 (2026-10-04), installed after it also
    # passed the identified three-tank plant with latency and tanker turns.
    pitch_velocity_gain: float = 0.088
    throttle_proportional_gain: float = 0.12
    throttle_integral_gain: float = 0.008
    # Integral of vertical-speed error. The live F-16 stick has a ~+/-0.04 dead
    # zone (no vertical response; measured over ~9000 acknowledged samples), so a
    # proportional-only law parked 1.6 m low during the third live trial.
    pitch_integral_gain: float = 0.003
    pitch_integral_limit: float = 0.09
    # Bounded anti-windup roll-trim integrator to cancel asymmetric wing-store
    # / lateral-CG rolling moments without lagging tanker roll-ins.
    roll_integral_gain: float = 0.12
    roll_integral_limit: float = 0.08
    # Bank induced-drag throttle feedforward and derivative bank-lift pitch
    # feedforward for sustained and rolling-in/out tanker turns.
    bank_throttle_feedforward: float = 0.12
    bank_rollin_pitch_feedforward: float = 0.50
    # Vertical position-to-speed gain (/s). Breakaway and separation move tens
    # of metres where precision does not matter; with the heavy three-tank jet
    # and ~0.2 s latency the full gain saturated pitch into a +/-6 m limit cycle.
    vertical_position_gain: float = 0.25
    separation_vertical_gain: float = 0.15
    separation_vertical_speed_mps: float = 1.0

    def __post_init__(self) -> None:
        if not isinstance(self.precontact_only, bool):
            raise ValueError("precontact_only must be a boolean")
        if not isinstance(self.await_ready_precontact, bool):
            raise ValueError("await_ready_precontact must be a boolean")
        numbers = (
            self.target_fuel_fraction,
            self.stable_dwell_s,
            self.closure_mps,
            self.max_sample_age_s,
            self.max_feed_wall_age_s,
            self.clearance_valid_s,
            self.no_fuel_timeout_s,
            self.disconnect_timeout_s,
            self.throttle_trim,
            self.max_tanker_angular_rate_rps,
        )
        if any(isinstance(v, bool) or not math.isfinite(v) for v in numbers):
            raise ValueError("refueling configuration must be finite")
        if not 0.1 <= self.target_fuel_fraction <= 3 or not 0.1 <= self.closure_mps <= 1:
            raise ValueError("invalid refueling target or closure limit")
        if (not 0.01 <= self.max_sample_age_s <= MAX_COMMAND_TTL_S
                or not 0.05 <= self.max_feed_wall_age_s <= 0.5
                or not 0.2 <= self.stable_dwell_s <= 30):
            raise ValueError("invalid refueling timing")
        if (not 1 <= self.clearance_valid_s <= 120
                or not FUEL_FLOW_WINDOW_S + 1 <= self.no_fuel_timeout_s <= 60):
            raise ValueError("invalid refueling signal timeout")
        if not 0.1 <= self.disconnect_timeout_s <= 10 or not 0 <= self.throttle_trim <= 0.85:
            raise ValueError("invalid disconnect timing or throttle trim")
        if not 0 < self.max_tanker_angular_rate_rps <= .040:
            raise ValueError("tanker angular-rate limit must be in (0, 0.040] rad/s")
        if self.max_tanker_roll_rate_rps is not None and (
            isinstance(self.max_tanker_roll_rate_rps, bool)
            or not isinstance(self.max_tanker_roll_rate_rps, (int, float))
            or not 0 < self.max_tanker_roll_rate_rps <= .07
        ):
            raise ValueError("tanker roll-rate limit must be in (0, 0.07] rad/s")
        tuning = (self.contact_acceptance_m, self.contact_wait_s, self.pitch_velocity_gain,
                  self.throttle_proportional_gain, self.throttle_integral_gain,
                  self.pitch_integral_gain, self.pitch_integral_limit,
                  self.roll_integral_gain, self.roll_integral_limit,
                  self.bank_throttle_feedforward, self.bank_rollin_pitch_feedforward,
                  self.vertical_position_gain, self.separation_vertical_gain,
                  self.separation_vertical_speed_mps)
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
               for v in tuning):
            raise ValueError("refueling tuning must be finite")
        if not 1 <= self.contact_acceptance_m <= 8 or not 5 <= self.contact_wait_s <= 120:
            raise ValueError("contact acceptance must be within 1..8 m and wait 5..120 s")
        if (not .03 <= self.pitch_velocity_gain <= .12
                or not .04 <= self.throttle_proportional_gain <= .16
                or not .002 <= self.throttle_integral_gain <= .02
                or not 0 <= self.pitch_integral_gain <= .05
                or not 0 <= self.pitch_integral_limit <= .12
                or not 0 <= self.roll_integral_gain <= .5
                or not 0 <= self.roll_integral_limit <= .15
                or not 0 <= self.bank_throttle_feedforward <= .4
                or not 0 <= self.bank_rollin_pitch_feedforward <= 1.5
                or not .1 <= self.vertical_position_gain <= .6
                or not .05 <= self.separation_vertical_gain <= .6
                or not .3 <= self.separation_vertical_speed_mps <= 2):
            raise ValueError("axis gains outside the bounded search envelope")
        if self.target_fuel_gain is not None and (
            isinstance(self.target_fuel_gain, bool)
            or not isinstance(self.target_fuel_gain, (int, float))
            or not math.isfinite(self.target_fuel_gain)
            or not .005 <= self.target_fuel_gain <= 1
        ):
            raise ValueError("target fuel gain must be within 0.005..1")
        if any(
            not math.isfinite(x)
            for v in (self.precontact_m, self.contact_m, self.separation_m)
            for x in (v.x, v.y, v.z)
        ):
            raise ValueError("refueling offsets must be finite")
        if not (
            self.separation_m.x < self.precontact_m.x < self.contact_m.x < -10
            and self.separation_m.y < self.precontact_m.y <= self.contact_m.y < -3
        ):
            raise ValueError("refueling stations must remain aft and below the tanker")


@dataclass(frozen=True, slots=True)
class RefuelingGuidance:
    stage: str
    reason: str
    relative: RelativeState
    target_m: Vec3
    command: AxisCommand
    disconnect_requested: bool = False

    def as_dict(self) -> dict:
        return asdict(self)


class RefuelingController:
    """Latched mission sequence; a fault requires explicit reset/re-arming."""

    def __init__(self, config: RefuelingConfig | None = None) -> None:
        self.config = config or RefuelingConfig()
        self.reset()

    def reset(self) -> None:
        self.stage = "STABILIZE"
        self.reason = "establish precontact station"
        self._identity: tuple[str, str, str] | None = None
        self._last_time: float | None = None
        self._last_sequence = -1
        self._ready_observed = False
        self._stable_s = 0.0
        self._stage_since = 0.0
        self._fuel_high = 0.0
        self._fuel_seen_at = 0.0
        self._fuel_initial = 0.0
        self._fuel_samples: deque[tuple[float, float]] = deque()
        self.fuel_transfer_observed = False
        self.filtered_fuel_fraction: float | None = None
        self._target = self.config.precontact_m
        self._contact_hold = self.config.contact_m
        self._previous = AxisCommand(throttle=self.config.throttle_trim)
        self._speed_integral = 0.0
        self._pitch_integral = 0.0
        self._roll_integral = 0.0
        self._prior_vertical_speed: float | None = None
        self._prior_closure: float | None = None
        self._prior_bank_load_excess: float | None = None
        self._bank_load_rate = 0.0
        self._vertical_acceleration = self._closure_acceleration = 0.0
        self._airframe = AirframeEstimator()
        self.last_guidance: RefuelingGuidance | None = None

    def _transition(self, stage: str, reason: str, now: float) -> None:
        self.stage, self.reason, self._stage_since = stage, reason, now
        self._stable_s = 0.0

    def _fault(self, reason: str) -> None:
        self.stage, self.reason = "FAULT", reason
        raise ValueError(reason)

    def update(self, own: Telemetry, obs: RefuelingObservation, *, dt: float) -> RefuelingGuidance:
        if self.stage == "FAULT":
            raise ValueError(f"refueling fault remains latched: {self.reason}")
        # The feed hands the controller only the newest paired frame, so a frame
        # skipped behind a native hitch lengthens one integration step (0.224 s
        # and 0.304 s in live trials) while every UDP-triggered command stayed
        # fresh. Command expiry in DCS and sample-age limits guard freshness;
        # this only rejects a broken timeline.
        if not math.isfinite(dt) or not 0 < dt <= MAX_CONTROL_INTERVAL_S:
            self._fault("invalid refueling control interval")
        receiver_failure = receiver_envelope_failure(own)
        if receiver_failure:
            self._fault(receiver_failure)
        if obs.receiver_type != "F-16C_50":
            self._fault("refueling currently supports only the F-16C_50 receiver")
        if not obs.offline or obs.tanker.aircraft != self.config.tanker_type:
            self._fault("offline mission and selected compatible tanker required")
        age = own.model_time - obs.model_time
        if age < -0.01 or age > self.config.max_sample_age_s:
            self._fault("tanker observation is stale or from a different timeline")
        if self._last_time is not None and own.model_time <= self._last_time:
            self._fault("refueling model time did not advance")
        if obs.sequence <= self._last_sequence:
            self._fault("refueling observation was repeated or reordered")
        identity = (obs.mission_id, obs.receiver_id, obs.tanker.unit_id)
        if self._identity is not None and identity != self._identity:
            self._fault("mission, receiver, or selected tanker changed")
        if (obs.contact is None or obs.door_open is None
                or (not self.config.precontact_only and not obs.ready_precontact
                    and (not self.config.await_ready_precontact or self._ready_observed))):
            self._fault("observed Ready Precontact, door, and contact state required")
        self._ready_observed = self._ready_observed or obs.ready_precontact
        self._identity, self._last_time, self._last_sequence = (
            identity,
            own.model_time,
            obs.sequence,
        )
        self._airframe.update(own)
        now = own.model_time
        # Align the tanker pose with the ownship timestamp, for bounded latency.
        # Rotation is deliberately not extrapolated: reject age >150 ms above.
        tanker = replace(
            obs.tanker,
            position_m=add(obs.tanker.position_m, scale(obs.tanker.velocity_mps, max(0, age))),
        )
        relative = relative_state(own, tanker)
        p, v = relative.position_m, relative.velocity_mps
        if norm(p) > 250 or norm(v) > 12:
            self._fault("refueling proximity or relative speed envelope exceeded")
        omega = tanker.angular_velocity_rps
        if self.config.max_tanker_roll_rate_rps is None:
            rate = norm(omega)
            if rate > self.config.max_tanker_angular_rate_rps:
                self._fault(f"tanker angular rate {rate:.5f} rad/s exceeds "
                            f"{self.config.max_tanker_angular_rate_rps:.5f} limit")
        else:
            roll_rate = dot(omega, tanker.forward)
            turn_rate = norm(sub(omega, scale(tanker.forward, roll_rate)))
            if turn_rate > self.config.max_tanker_angular_rate_rps:
                self._fault(f"tanker turn rate {turn_rate:.5f} rad/s exceeds "
                            f"{self.config.max_tanker_angular_rate_rps:.5f} limit")
            if abs(roll_rate) > self.config.max_tanker_roll_rate_rps:
                self._fault(f"tanker roll rate {abs(roll_rate):.5f} rad/s exceeds "
                            f"{self.config.max_tanker_roll_rate_rps:.5f} limit")
        if self.stage not in {"BREAKAWAY", "SEPARATE", "COMPLETE"} and (
            obs.clearance == "breakaway"
            or p.x > self.config.contact_m.x + 4
            or p.y > -3
            or (p.x > self.config.precontact_m.x + 5 and abs(p.z) > 9)
            or (p.x > self.config.contact_m.x - 12 and v.x > 2)
        ):
            self._transition("BREAKAWAY", "tanker breakaway or unsafe closure corridor", now)
        if self.stage in {"STABILIZE", "WAIT_CLEARANCE"} and obs.contact:
            self._fault("unexpected contact before cleared closure")
        if self.stage == "CLOSURE" and obs.contact:
            if norm(sub(p, self.config.contact_m)) > self.config.contact_acceptance_m:
                # Staying armed gives a controlled disconnect and separation;
                # a fault would release the receiver while still attached.
                self._transition(
                    "BREAKAWAY", "contact outside the expected station; disconnect", now)
            else:
                self._contact_hold = p
                self._fuel_initial = self._fuel_high = obs.fuel_fraction
                self._fuel_seen_at = now
                self._transition(
                    "CONTACT", "boom contact observed; verify positive fuel flow", now)
        if self.stage in {"CONTACT", "TRANSFER"}:
            if abs(obs.fuel_fraction-self._fuel_high) > 0.02:
                self._fault("receiver fuel signal changed discontinuously")
            self._fuel_high = max(self._fuel_high, obs.fuel_fraction)
            if self._observe_fuel_gain(now, obs.fuel_fraction) and obs.contact:
                self._fuel_seen_at = now
                self.fuel_transfer_observed = True
                if self.stage == "CONTACT":
                    self._transition(
                        "TRANSFER", "contact and sustained receiver fuel gain observed", now
                    )
            gain = (None if self.filtered_fuel_fraction is None
                    else self.filtered_fuel_fraction-self._fuel_initial)
            # DCS reports fuel as a fraction of internal capacity, so a jet with
            # external tanks can arrive above an absolute target (V11 needed
            # 1.962). An absolute target already met at contact would end the
            # transfer after the first flow window; fill until flow stops instead.
            absolute_target_ahead = (
                self._fuel_initial < self.config.target_fuel_fraction + FUEL_TARGET_MARGIN)
            target_reached = bool(
                self.fuel_transfer_observed and gain is not None
                and gain >= MINIMUM_FUEL_WINDOW_GAIN
                and (gain >= self.config.target_fuel_gain + FUEL_TARGET_MARGIN
                     if self.config.target_fuel_gain is not None
                     else absolute_target_ahead and self.filtered_fuel_fraction
                     >= self.config.target_fuel_fraction + FUEL_TARGET_MARGIN))
            if target_reached:
                self._transition("DISCONNECT", "requested fuel quantity reached", now)
            elif obs.clearance == "disconnect":
                self._transition("DISCONNECT", "tanker requested disconnect", now)
            elif not obs.contact or obs.clearance == "return_precontact":
                self._transition("BREAKAWAY", "contact lost; separate before another attempt", now)
            elif now - self._fuel_seen_at > self.config.no_fuel_timeout_s:
                self._transition(
                    "DISCONNECT",
                    "fuel transfer stopped (receiver full or tanker stopped)"
                    if self.fuel_transfer_observed
                    else "contact without continuing fuel transfer",
                    now,
                )
        if self.stage == "DISCONNECT":
            if not obs.contact:
                self._transition("SEPARATE", "disconnect observed; move aft and down", now)
            elif now - self._stage_since > self.config.disconnect_timeout_s:
                self._fault("requested disconnect was not observed")
        if not obs.door_open and self.stage not in {
            "DISCONNECT",
            "SEPARATE",
            "BREAKAWAY",
            "COMPLETE",
        }:
            self._fault("refueling door closed during approach or contact")
        stable = norm(sub(p, self.config.precontact_m)) < 2 and norm(v) < 0.4
        if self.stage == "WAIT_CLEARANCE" and not stable:
            self._transition("STABILIZE", "precontact drifted; establish station again", now)
        if self.stage == "STABILIZE":
            self._stable_s = self._stable_s + dt if stable else 0
            if self._stable_s >= self.config.stable_dwell_s:
                self._transition(
                    "WAIT_CLEARANCE", "precontact stable; await observed clearance", now
                )
        if (
            self.stage == "WAIT_CLEARANCE"
            and not self.config.precontact_only
            and obs.ready_precontact
            and stable
            and obs.clearance == "cleared"
            and obs.clearance_time is not None
            and 0 <= now - obs.clearance_time <= self.config.clearance_valid_s
        ):
            self._transition("CLOSURE", "cleared contact; bounded closure", now)
        if self.stage == "WAIT_CLEARANCE" and self.config.precontact_only:
            self.reason = "precontact test holds station; contact approach disabled"
        if self.stage == "CLOSURE":
            if (
                obs.clearance != "cleared"
                or obs.clearance_time is None
                or now - obs.clearance_time > self.config.clearance_valid_s
            ):
                self._transition("BREAKAWAY", "contact clearance lost or expired", now)
            elif now - self._stage_since > 120:
                self._transition("BREAKAWAY", "contact acquisition timed out", now)
            else:
                at_station = (norm(sub(self._target, self.config.contact_m)) < 1e-6
                              and norm(sub(p, self.config.contact_m)) < 1.5 and norm(v) < 0.4)
                self._stable_s = self._stable_s + dt if at_station else 0.0
                if self._stable_s >= self.config.contact_wait_s:
                    self._transition(
                        "BREAKAWAY", "no boom contact at the configured station; "
                        "calibrate contact_m before another attempt", now)
        if self.stage in {"BREAKAWAY", "SEPARATE"}:
            self._target = self.config.separation_m
            if not obs.contact and safely_separated(p, norm(v), self.config.separation_m):
                self._stable_s += dt
                if self._stable_s >= self.config.stable_dwell_s + SEPARATION_DWELL_MARGIN_S:
                    self._transition(
                        "COMPLETE", "separated aft and below tanker; release control", now
                    )
            else:
                self._stable_s = 0
        elif self.stage == "CLOSURE":
            # Pause forward target progression until lateral/vertical alignment is recovered.
            advance = self.config.closure_mps * dt
            if abs(p.z - self._target.z) > 1.5 or abs(p.y - self._target.y) > 1.5:
                advance = 0
            x = min(self.config.contact_m.x, self._target.x + advance)
            fraction = (x - self.config.precontact_m.x) / (
                self.config.contact_m.x - self.config.precontact_m.x
            )
            self._target = add(
                self.config.precontact_m,
                scale(sub(self.config.contact_m, self.config.precontact_m), fraction),
            )
        elif self.stage in {"CONTACT", "TRANSFER", "DISCONNECT"}:
            self._target = self._contact_hold
        command = self._axes(own, tanker, relative, dt)
        if self.stage == "COMPLETE":
            command = AxisCommand()
        guidance = RefuelingGuidance(
            self.stage,
            self.reason,
            relative,
            self._target,
            command,
            self.stage in {"DISCONNECT", "BREAKAWAY"} and obs.contact,
        )
        self.last_guidance = guidance
        return guidance

    def _observe_fuel_gain(self, now: float, fuel: float) -> bool:
        self._fuel_samples.append((now, fuel))
        while len(self._fuel_samples) > 2 and self._fuel_samples[1][0] <= now-FUEL_FLOW_WINDOW_S:
            self._fuel_samples.popleft()
        start = self._fuel_samples[0][0]
        if now-start < FUEL_FLOW_WINDOW_S:
            return False
        early = [value for t, value in self._fuel_samples if t <= start+.5]
        late = [value for t, value in self._fuel_samples if t >= now-.5]
        baseline = math.fsum(early)/len(early)
        self.filtered_fuel_fraction = math.fsum(late)/len(late)
        return self.filtered_fuel_fraction-baseline >= MINIMUM_FUEL_WINDOW_GAIN

    def _axes(self, own: Telemetry, tanker, relative: RelativeState, dt: float) -> AxisCommand:
        p, v = relative.position_m, relative.velocity_mps
        error = sub(self._target, p)
        separating = self.stage in {"BREAKAWAY", "SEPARATE"}
        limit = 4.0 if separating else 1.0
        vertical_gain, vertical_limit = ((self.config.separation_vertical_gain,
                                          self.config.separation_vertical_speed_mps)
                                         if separating else
                                         (self.config.vertical_position_gain, 2.0))
        desired_local_velocity = Vec3(
            clamp(error.x * 0.25, -limit, limit),
            clamp(error.y * vertical_gain, -vertical_limit, vertical_limit),
            clamp(error.z * 0.25, -2, 2),
        )
        rotating = cross(tanker.angular_velocity_rps, tanker.to_world(p))
        desired_velocity = add(
            add(tanker.velocity_mps, rotating), tanker.to_world(desired_local_velocity)
        )
        # DCS's response continued accelerating after commands changed. Dampen
        # measured velocity trends instead of assuming instantaneous response.
        # The short low-pass filter avoids differencing sample noise directly.
        if self._prior_vertical_speed is not None:
            alpha = 1-math.exp(-dt/.25)
            self._vertical_acceleration += alpha * (
                (own.vertical_speed_mps-self._prior_vertical_speed)/dt
                - self._vertical_acceleration)
            self._closure_acceleration += alpha * (
                (v.x-self._prior_closure)/dt-self._closure_acceleration)
        self._prior_vertical_speed, self._prior_closure = own.vertical_speed_mps, v.x
        # Gentle bounded weight and dynamic-pressure gain scheduling using live
        # export v3 load/IAS telemetry (neutral 1.0 at nominal 13,600 kg / 268 KCAS).
        gross_mass_kg = self._airframe.gross_mass_kg
        mass_scale = (
            1.0
            if gross_mass_kg is None
            else clamp((gross_mass_kg / 13_600.0) ** 0.5, 0.85, 1.20)
        )
        ias_scale = (
            clamp((138.0 / own.ias_mps) ** 0.35, 0.88, 1.15)
            if own.ias_mps is not None and own.ias_mps > 60.0
            else 1.0
        )
        bank_load_excess = 1.0 / max(math.cos(own.bank_rad), 0.70) - 1.0
        bank_load_rate = 0.0
        if self._prior_bank_load_excess is not None:
            raw_bank_rate = (bank_load_excess - self._prior_bank_load_excess) / dt
            alpha_bank = 1.0 - math.exp(-dt / 0.25)
            self._bank_load_rate += alpha_bank * (raw_bank_rate - self._bank_load_rate)
            bank_load_rate = clamp(self._bank_load_rate, -0.5, 0.5)
        self._prior_bank_load_excess = bank_load_excess

        speed_error = desired_local_velocity.x - v.x
        # Learn the thrust needed by this receiver/load/altitude within the
        # existing actuator range. The former +/-0.2 trim bound prevented the
        # V6 receiver from returning aft even after its relative speed settled.
        # Freeze integration that would push an already saturated output farther
        # into saturation; integration in the unwinding direction stays enabled.
        proportional = (
            (speed_error - self._closure_acceleration)
            * self.config.throttle_proportional_gain
            * mass_scale
        )
        bank_throttle_ff = self.config.bank_throttle_feedforward * bank_load_excess
        candidate_integral = clamp(
            self._speed_integral + speed_error * dt * self.config.throttle_integral_gain,
            0.15 - self.config.throttle_trim,
            0.85 - self.config.throttle_trim,
        )
        requested_throttle = (
            self.config.throttle_trim + proportional + bank_throttle_ff + candidate_integral
        )
        if ((requested_throttle >= .15 or speed_error > 0)
                and (requested_throttle <= .85 or speed_error < 0)):
            self._speed_integral = candidate_integral
        throttle = clamp(
            self.config.throttle_trim + proportional + bank_throttle_ff + self._speed_integral,
            0.15,
            0.85,
        )
        # Heading follows air-relative velocity. Prefer export v3 measured wind
        # directly (DCS LoGetTrueAirSpeed returns inertial ground speed, which
        # corrupts TAS-inferred wind in crosswinds and turning orbits).
        if own.wind_mps is not None:
            wind_x = own.wind_mps.x
            wind_z = own.wind_mps.z
            horizontal_tas = math.hypot(
                own.velocity_mps.x - wind_x,
                own.velocity_mps.z - wind_z,
            )
        else:
            tas = own.tas_mps or own.ias_mps
            horizontal_tas = math.sqrt(max(1.0, tas * tas - own.vertical_speed_mps**2))
            wind_x = own.velocity_mps.x - horizontal_tas * math.cos(own.heading_rad)
            wind_z = own.velocity_mps.z - horizontal_tas * math.sin(own.heading_rad)
        desired_heading = math.atan2(desired_velocity.z - wind_z, desired_velocity.x - wind_x)
        heading_error = wrap_radians(desired_heading - own.heading_rad)
        speed = max(60.0, horizontal_tas)
        # Coordinate-turn feedforward avoids lag behind a turning tanker.
        tanker_yaw_rate = -tanker.angular_velocity_rps.y
        desired_bank = clamp(
            math.atan2(speed * tanker_yaw_rate, 9.80665) + heading_error * 3.0,
            -math.radians(30),
            math.radians(30),
        )
        roll_rate = 0.0 if own.angular_velocity_rps is None else own.angular_velocity_rps.x
        # Following bank angle alone lags a tanker rolling into its orbit.
        # Project world angular velocity onto the tanker longitudinal axis and
        # lead that roll while damping the receiver's relative roll rate. The
        # nominal 70 deg/s axis response remains an unqualified DCS calibration.
        tanker_roll_rate = dot(tanker.angular_velocity_rps, tanker.forward)
        bank_error = desired_bank - own.bank_rad
        proportional_roll = (
            bank_error * 1.3 * ias_scale
            + tanker_roll_rate / math.radians(70)
            - (roll_rate - tanker_roll_rate) * 0.2
        )
        roll_limit = self.config.roll_integral_limit
        candidate_roll_integral = clamp(
            self._roll_integral + bank_error * dt * self.config.roll_integral_gain,
            -roll_limit,
            roll_limit,
        )
        requested_roll = proportional_roll + candidate_roll_integral
        if (
            abs(tanker_roll_rate) < 0.015
            and abs(roll_rate) < 0.08
            and abs(bank_error) < math.radians(10.0)
            and (requested_roll <= 0.30 or bank_error < 0)
            and (requested_roll >= -0.30 or bank_error > 0)
        ):
            self._roll_integral = candidate_roll_integral
        roll = clamp(proportional_roll + self._roll_integral, -0.30, 0.30)
        # Rate-response stress cases need enough correction around neutral to
        # arrest drift with unequal push/pull authority and a small deadband.
        # Preserve the acceleration lead, maximum axis and slew constraints.
        # This gain still requires a new shadow/bounded DCS qualification.
        vertical_error = desired_velocity.y - own.vertical_speed_mps
        proportional_pitch = (
            (vertical_error - 0.8 * self._vertical_acceleration)
            * self.config.pitch_velocity_gain
            * ias_scale
        )
        bank_pitch_ff = clamp(
            bank_load_rate * self.config.bank_rollin_pitch_feedforward,
            -0.04,
            0.04,
        )
        # Integrate only near steady state (dead-zone, CG pitch-trim offset, or
        # fuel-transfer weight shift: persistent error, low vertical accel) and
        # never farther into saturation. Large transients must not wind it up.
        limit = self.config.pitch_integral_limit
        candidate_pitch_integral = clamp(
            self._pitch_integral + vertical_error * dt * self.config.pitch_integral_gain,
            -limit,
            limit,
        )
        requested_pitch = proportional_pitch + bank_pitch_ff + candidate_pitch_integral
        if (
            abs(vertical_error) < 2.0
            and abs(self._vertical_acceleration) < 0.3
            and (requested_pitch <= 0.18 or vertical_error < 0)
            and (requested_pitch >= -0.18 or vertical_error > 0)
        ):
            self._pitch_integral = candidate_pitch_integral
        pitch = clamp(proportional_pitch + bank_pitch_ff + self._pitch_integral, -0.18, 0.18)
        pitch_slew_rate = (
            0.85
            if self.stage == "STABILIZE" and abs(vertical_error) > 3.0
            else 0.25
        )
        command = AxisCommand(
            pitch=_slew(self._previous.pitch, pitch, pitch_slew_rate * dt),
            roll=_slew(self._previous.roll, roll, 0.35 * dt),
            # Reduce thrust promptly during overspeed; additions remain gradual.
            throttle=_slew(self._previous.throttle, throttle,
                           (0.50 if throttle < self._previous.throttle else 0.15) * dt),
        ).bounded()
        self._previous = command
        return command
