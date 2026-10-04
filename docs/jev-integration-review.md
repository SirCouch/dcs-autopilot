code# JEV integration audit and proposed decision matrix

Reviewed September 30, 2026 Eastern / October 1, 2026 UTC against the working tree and current Typesafe documentation.

The current integration correctly implements the Typesafe HTTP contract and keeps JEV outside flight control. Its numerical forecasting task has not demonstrated useful warning performance. The next experiment should introduce a Python facts layer, independent diagnostic judgments, and a Python decision table. Exact calculations and safety decisions already expressible in code should remain in code.

This is an investigation and design proposal. Flight-control code, production questions, and the original benchmark were not changed. The accompanying example is a draft request, not an implemented or flight-qualified feature.

## What is implemented

The separate `typesafe watch` process tails the landing recorder, builds an allowlisted summary, sends two questions in one request, validates the response, and writes advice to a local log. `typesafe benchmark` evaluates frozen snapshots against later recorded controller transitions. Neither path applies control axes.

| Component | Current behavior | Source |
|---|---|---|
| State builder | Seven numeric telemetry fields, gear state, runway-relative geometry, speed target/error, and endpoint slopes over up to five seconds | [typesafe_advisor.py](../src/dcs_ai_pilot/typesafe_advisor.py), `flight_state`, line 58 |
| Questions | Noul: controller enters `GO_AROUND` within ten seconds. Choice: strongest concern among six categories | Same file, `questions`, line 128 |
| HTTP and parsing | Pinned default `jev-1.13.0`, bearer authentication, finite probability checks, response limits, no redirects or automatic retries | Same file, `parse_advice`, line 188; `TypeSafeAdvisor`, line 222 |
| Observer | Default five-second request interval; session, phase, arming, wall-time and model-time freshness checks; two-second validity limit | [advisor_watch.py](../src/dcs_ai_pilot/advisor_watch.py), lines 15 and 37 |
| Evaluation | Session-grouped splits, censored-negative exclusion, frozen questions/cases, three numerical baselines | [advisor_benchmark.py](../src/dcs_ai_pilot/advisor_benchmark.py), lines 68, 152 and 214 |

It already does more than pass raw DCS data through: values are allowlisted, invalid numbers become null, some arithmetic happens locally, and future labels are excluded. The missing layer is explicit policy-relative facts and their composition into decisions.

## Validation results

The following checks ran during this audit:

| Check | Result |
|---|---|
| `uv run --no-sync python -m unittest discover -s tests -v` | **199 tests passed**, including 14 advisor/replay/observer tests |
| Isolated official SDK 0.7.2 contract validator, without `--live` | Question schemas, complete serialized request, and tested response fields matched |
| Recompute saved benchmark from its cases and predictions | All stored metrics reproduced exactly |
| Compare artifact/source hashes | Frozen cases, questions, advisor source and benchmark source matched their recorded hashes |
| Previously recorded live contract canaries | Existing artifact records six passing literal-decision checks; these were not rerun |
| Ruff | Unavailable in the current environment; `uv run --no-sync ruff check .` could not find it |

Evidence: [fresh SDK check](../.lab/jev_audit/sdk_contract.json), [recomputed metrics and edge-case probes](../.lab/jev_audit/current_validation.json), [audit probe](../.lab/jev_audit/analyze_current.py), [original benchmark](../logs/typesafe_jev_20261001/report.json), and [historical canaries](../logs/typesafe_contract_20261001.json). The `.lab` and `logs` links refer to local audit artifacts. This audit made no new inference calls and ran no DCS flight.

The recorded replay contains 194 cases from 20 sessions. Its test split contains 56 cases from six sessions, with ten positive windows:

| Predictor at the frozen 0.5 threshold | Recall | False-positive rate | AUROC | Brier score |
|---|---:|---:|---:|---:|
| JEV | 0% | 0% | 0.690 | 0.151 |
| Linear projection | 80% | 21.7% | 0.791 | 0.214 |
| Current-envelope approximation | 0% | 0% | 0.500 | 0.179 |
| Always no event | 0% | 0% | 0.500 | 0.179 |

JEV probabilities across the complete replay range from 0.15 to 0.37. Consequently, its 82.1% test accuracy is the same as always predicting no event. JEV improves Brier score over that constant baseline, while the projection baseline has better event ranking. Neither result establishes improved landing performance. The six test sessions and correlated windows limit statistical conclusions. The concern categories have no independent accuracy labels.

Recorded calls had a median latency of 231 ms and p95 of 304 ms. Those are replay measurements; they do not measure end-to-end warning delay, observer coverage, or live stale-response discard rates. The five-second polling interval contributes additional delay.

## Comparison with the documentation

| Documentation requirement or pattern | Assessment of this implementation |
|---|---|
| JSON state plus typed questions, batched against one state | Correct. Both questions are sent together. [API](https://docs.typesafe.ai/api), [State](https://docs.typesafe.ai/concepts/state) |
| Use a versioned model when evaluating thresholds | Correct default and response check. Constructor validation only rejects two aliases and non-`jev-` strings; it also accepts `jev-invalid`. Tighten accepted version syntax or use an explicit tested-model list. [Models](https://docs.typesafe.ai/models) |
| Put the complete task in instructions; question IDs are routing keys | Correct. The current questions carry instructions and criteria. [Primitives](https://docs.typesafe.ai/primitives) |
| Keep arithmetic and exact rules in code | Partial. Slopes and speed error are computed locally, but JEV must infer geometry, applicable limits and future controller behavior. [Jev 1.13 limitations](https://docs.typesafe.ai/model-jaggedness/jev-1.13) |
| Ask one narrow judgment at a time | Weak fit. The forecast combines phase, alignment, energy, descent, configuration and future control response in one Noul. [Build guide](https://docs.typesafe.ai/concepts/how-to-build-with-system-one) |
| Compose independent outputs in code | Missing as an advisory policy. The current outputs are logged; there is no decision matrix. One strongest-concern Choice cannot preserve several simultaneous concerns. [Composite scoring](https://docs.typesafe.ai/patterns/composite-scoring) |
| Distinguish probability, ordinal severity and confidence | Current parsing correctly separates Noul probability from Choice confidence. Confidence is recorded but does not route advice. [Confidence](https://docs.typesafe.ai/confidence), [Noul](https://docs.typesafe.ai/primitives/noul) |
| Handle transient API errors with backoff | Intentional difference: current code makes no retries and stops after three consecutive errors or a 401. That avoids retrying an obsolete flight snapshot. Any future cooldown should respect service backoff and then acquire a new snapshot. Offline replay could use bounded retries separately. [API errors](https://docs.typesafe.ai/api#errors), [SDK retries](https://docs.typesafe.ai/sdk/python/api/retries) |

JEV's API can accept the current task, but Typesafe's guidance favors semantic judgments over numeric precision and multistep inference. Correct serialization does not settle that suitability question.

## Concrete gaps in the supplied evidence

1. **The forecast lacks inputs that determine its label.** `_unstable_final_reason` uses runway width, aircraft heading error, phase-specific limits, and the controller's retained speed reference. JEV receives lateral distance without width and ground-track error without aircraft heading error. Lineup angle is another distinct geometric quantity. Crosswind can separate heading from track. The adapter also omits the controller policy version, trainer phase, contact history and retained state relevant to bounce or UPWIND transitions. This makes the historical event incompletely specified by the request. See [landing.py](../src/dcs_ai_pilot/landing.py), lines 525–561 and 1343–1443, and [trace recorder](../scripts/live_al_dhafra_landing.py), line 28.

2. **The numerical comparator is explicitly approximate.** Its FINAL_TURN limits above 300 ft use 45 degrees for bank and track. The current controller uses 55 degrees bank and 35 degrees heading, includes centerline-width checks, and has a missed-intercept check above the normal altitude gate. The benchmark is honest about this, but the heuristic must not become the shared policy implementation. See `heuristic`, line 152, and the controller constants at lines 53–54.

3. **Unknown values are only partly summarized.** A probe with missing gear, runway geometry and guidance returns `missing_fields: []`, even though the actual fields remain null. That is a reporting gap, not conversion of null into a safe value. Track completeness for every required input and every derived fact.

4. **History quality differs between replay and watch.** Replay requires at least one second of history; watch can send its first eligible sample with zero history. Slopes use the oldest and newest retained samples, can cross a phase transition, and do not capture intermediate oscillation. Both outer readers segment gaps, but `flight_state` itself accepts a five-second gap. Establish one shared, phase-aware history-quality contract.

5. **Fresh does not necessarily mean still applicable.** A synthetic same-session, same-phase change from a normal approach to 75-degree bank, 80 ft AGL and 260 kt still passes `advice_is_current` within its time window. Current code is an observer, so this does not actuate anything. Before any operational consumer, invalidate advice when its applicable gate, runway, target, policy version or decision-relevant evidence changes materially. Do not require identical telemetry, which changes continuously.

6. **Observer decisions need more provenance.** Its output includes state, advice and a Boolean validity flag, but not the snapshot time, request/response times, question hash or detailed invalidation reason. Keep these in a local envelope; they do not all need to enter JEV's state.

## The proposed architecture

```mermaid
flowchart TD
    D[DCS telemetry and mission context] --> F[Python validates and computes flight facts]
    F --> G[Existing deterministic guards and controller]
    G --> A[Local axis control with existing authorization and expiry]
    F --> E[Eligible diagnostic evidence]
    E --> J[JEV: independent typed judgments in one request]
    J --> V[Python validates response, applicability and uncertainty]
    F --> M[Python decision matrix]
    V --> M
    M --> L[Advisory log or display]
    M --> P[Slow high-level planner context]
```

The existing high-level planner retains its slow planning role. JEV contributes bounded observations. The matrix is application code before and after the model call; it is not one large instruction asking JEV to choose the next maneuver. Hard guards do not wait for an API response.

This follows the workflow in the [build guide](https://docs.typesafe.ai/concepts/how-to-build-with-system-one) and [parallel fan-out pattern](https://docs.typesafe.ai/patterns/fan-out). The DCS-specific decomposition below is a proposed design, not a Typesafe-prescribed flight policy.

### First, compute a versioned facts snapshot

| Dimension | Python computes or validates | Possible JEV contribution |
|---|---|---|
| Data quality | Aircraft/profile support, finite required fields, units, age, gaps, resets, phase dwell, signal noise and history coverage | None for exact checks; missing evidence is an explicit unavailable state |
| Alignment | Signed lateral error and error in runway widths; separate heading and ground-track errors; current and next applicable margins; convergence of absolute error | Grade a mixed alignment pattern against a supplied diagnostic rubric |
| Airspeed tracking | IAS error against the actual controller target; target provenance and movement; current margins and trends of target-relative error | Grade ambiguous recovery versus persistent departure from target |
| Vertical path | Error relative to runway/aimpoint guidance; phase-specific descent reference; sink/path-error trends and projection assumptions | Grade whether the supplied pattern is settling or persistently departing |
| Configuration/contact | Required versus measured gear; missing sensing; existing contact/bounce state and go-around latch | None for exact state checks |
| Policy/context | Trainer phase and control stage, runway geometry, controller/gate/reference versions, qualified operating envelope | Interpret only the small relevant rubric or reference supplied for a judgment |

Keep numbers, units, source and validity alongside named facts locally. Send a compact subset relevant to the questions. Examples of useful named evidence are `inside_current_limit`, `moving_toward_centerline`, `target_changing`, and `history_insufficient`. An unknown measurement must remain unknown; it must not become zero or an affirmative pass. Forecast features must say what assumption produced them.

For a numerical margin, compute `limit - abs(error)` in Python when that is the applicable rule. Compute a speed margin against the actual active speed limit. Compute circular heading differences before trends. Use projected along-runway velocity for threshold-crossing estimates; total groundspeed alone is insufficient during a turn. Preserve terrain AGL and runway-relative height as separate quantities.

An observation record should retain the value, applicable limit, signed margin, named trend, validity, source window and policy version. Reuse a pure policy evaluator shared with the controller; do not invoke state-mutating guidance just to extract facts. Any future controller refactor requires the repository's offline simulator assertions.

The current `_unstable_final_reason` contains this specific gate table:

| Current AGL band | Lateral limit in runway widths | Heading-error limit | Bank limit | Base upper IAS limit |
|---|---:|---:|---:|---:|
| 300 < AGL <= 500 ft, FINAL/SHORT_FINAL | 4 | 25 degrees | 25 degrees | 220 kt |
| 300 < AGL <= 500 ft, PERCH/FINAL_TURN | 4 | 35 degrees | 55 degrees | 220 kt |
| 150 < AGL <= 300 ft | 2 | 15 degrees | 20 degrees | 200 kt |
| AGL <= 150 ft | 1 | 10 degrees | 15 degrees | 185 kt |

For this function, the upper speed limit is `max(base_limit, min(220, stabilized_reference + 10))`. Its applicable phases exclude FLARE. A PERCH/FINAL_TURN threshold overshoot beyond four runway widths is checked even above 500 ft. Bounce and trainer-UPWIND latches are separate. This describes the current repository policy; historical flights may use earlier versions, and this table is not the entire safety envelope.

### Then, ask only the judgments that need a model

Start with three independent diagnostic Scores: alignment, airspeed tracking, and vertical-path tracking. Give each three self-contained descriptive levels: established, displaced with sustained recovery, and persistent deterioration. Gate each question on its required evidence. Missing or ambiguous evidence is handled through validity and uncertainty routing outside the ordered scale; it is not a severity level.

The [example request](jev-decision-request.example.json) shows a fully structured, synthetic draft. Its facts are illustrative outputs of a proposed extractor. Its three questions are schema-checked against the official SDK; they have not been evaluated for diagnostic accuracy. No production path currently supports these Score answers: `Advice`, `parse_advice`, `questions`, and the contract validator are specialized to the existing two-question schema.

Use a Noul instead when the requirement is one precisely defined yes/no proposition. Use a Choice for one diagnostic category, including an explicit unknown/other category when needed. Keep simultaneous concerns separate. Question IDs carry no inference meaning; the complete task and field paths belong in the instructions. Score levels must describe each situation independently. [Choice](https://docs.typesafe.ai/primitives/choice), [Noul](https://docs.typesafe.ai/primitives/noul), [Score](https://docs.typesafe.ai/primitives/score), [Structured questions](https://docs.typesafe.ai/primitives/advanced).

If a named fact or a simple rule already determines a diagnostic result, compute it directly and skip that model question. Numerical telemetry alone may be better served by deterministic rules or a trained numerical predictor. JEV earns a place only if interpreting mixed evidence or supplied semantic context adds measured value.

### Finally, apply this ordered decision matrix in Python

Rows are evaluated in priority order. Outputs below are advisory statuses, not aircraft commands.

| Priority | Condition | Advisory result |
|---|---|---|
| 1 | Existing deterministic guard/latch is active | `GUARD_ACTIVE`: surface the existing reason; JEV cannot suppress or delay it |
| 2 | Required facts missing, unsupported profile, or insufficient history | `UNAVAILABLE`: do not request or interpret a complete judgment |
| 3 | API failure, invalid response, expired snapshot, or material applicability change | `UNAVAILABLE`: discard model advice; preserve deterministic monitoring |
| 4 | Any required judgment has low confidence or conflicting evidence | `REVIEW`: retain known concerns and uncertainty; do not convert uncertainty into reassurance |
| 5 | A supported individual concern exceeds its validated alert threshold | `WARN_ALIGNMENT`, `WARN_ENERGY`, or `WARN_DESCENT`; preserve multiple flags |
| 6 | Several moderate concerns cross a validated combination rule | `WARN_COMBINED` with contributing dimensions |
| 7 | Complete, applicable evidence and all required judgments below their thresholds | `MONITOR`, valid only until expiry or relevant change |

For Score output with K levels, `u_i = score_i / (K - 1)` gives an ordinal index in [0, 1]. A weighted sum `R = sum(w_i * u_i)` can rank advisory attention after individual checks, with nonnegative weights summing to one. **R is not the probability of a go-around.** Do not let averaging hide a serious individual concern or a deterministic violation. Do not multiply severity by confidence: a severe, uncertain result belongs in review, not at the bottom of a ranking. [Score semantics](https://docs.typesafe.ai/primitives/score), [Composite scoring](https://docs.typesafe.ai/patterns/composite-scoring).

Keep thresholds and weights explicit in a versioned local configuration, selected on development data. No numerical confidence cutoff or weighting is justified by the current benchmark for this new task. A Noul's probability, a Choice's winning probability, and its confidence are different signals. Independently evaluated questions are not statistically independent; do not multiply their probabilities into a claimed joint safety probability. [Confidence](https://docs.typesafe.ai/confidence), [Model limitations](https://docs.typesafe.ai/model-jaggedness/jev-1.13).

For warning stability, measure hysteresis and alert persistence using distinct fresh snapshots. Hard guards remain immediate. Expired advice must not persist merely because a later model call failed. If a slow planner receives a review item, attach its expiry and evidence; it must not treat an old advisory as a current flight instruction.

## What would validate the matrix

Preserve the existing benchmark as a historical result. Because its test set informed this redesign, collect a new untouched test set for any improvement claim.

1. **Define the target.** Keep controller-event forecasting separate from diagnosis and from correct landing decisions. Label each diagnostic dimension independently, ideally with blinded review and qualified references. Existing `GO_AROUND` labels do not validate the new Score rubric.
2. **Record sufficient context.** Store controller/policy versions, complete local facts, runway dimensions, target provenance, phase/contact history and request provenance. Stratify by runway, wind, weight/loadout and phase. Keep whole sessions and related replay variants together; test unseen conditions separately.
3. **Compare four alternatives.** Current frozen JEV forecast; the existing projection baseline; a complete Python facts/rules baseline; and the same facts plus JEV and the proposed matrix. Add a simple numerical learned predictor if sufficient training data exists. This tests JEV's incremental contribution rather than attributing better feature engineering to the model.
4. **Freeze on development data.** Select prompts, thresholds, weights and any calibrator before new test evaluation. Never tune on test misses. If learning a combiner from JEV outputs, generate training/validation features without label leakage. [Feature-discovery evaluation](https://docs.typesafe.ai/cookbooks/autoresearch_feature_discovery).
5. **Measure usefulness and failure behavior.** Report per-dimension accuracy, false alerts per flight/minute, event-level recall and lead time where relevant, abstention and usable-advice coverage, latency including polling, stale discards, and repeatability. Use session-level resampling for uncertainty. Brier score applies to a probability for a defined event, not an ordinal severity index. Confidence needs validation against observed correctness. Repeatability alone does not establish accuracy. [Consistency cookbook](https://docs.typesafe.ai/cookbooks/consistency_choice_cookbook).
6. **Exercise the boundaries offline.** Cover all gate boundaries, permitted final turns, heavy-aircraft target adaptation, heading/track separation in crosswind, missing gear/runway data, noise, oscillations, phase transitions, same-phase deterioration, bounce, resets, malformed responses and outages. Any controller or DCS protocol change must meet AGENTS.md simulator and paired Python/Lua requirements.
7. **Use a separate shadow observer for live evaluation.** Document F-16 module, weather, loadout, altitude, airspeed and axis-sign calibration. Promotion of any control-capable feature is a separate change subject to the existing confirmation, airborne-envelope, localhost, expiry and fault-disarm requirements.

The first implementation increment should therefore be the shared facts/quality contract and a rules-only replay baseline. Add the three JEV diagnostics behind a separate experimental schema only after those facts are trustworthy. Keep the existing numerical forecast intact for comparison.

## Documentation coverage and reproduction

The [complete documentation index](https://docs.typesafe.ai/llms.txt) was used to locate the relevant material beyond the two supplied links. Review covered introduction/quickstart, System One, state, all three primitives, structured questions, confidence, the build guide, fan-out/composite/confidence-routing patterns, HTTP API, models and limitations, Python SDK usage/types/retries, and relevant function-calling/consistency/feature-discovery cookbook sections. This is the Python integration and architecture audit; it is not a line-by-line review of unrelated JavaScript bindings or every industry example.

Official documents were downloaded to `.lab/jev_audit/docs/`. Reproduce the substantive offline checks with:

```powershell
uv run --no-sync python -m unittest discover -s tests -v
uv run --with typesafe-sdk==0.7.2 python scripts/validate_typesafe_contract.py --output .lab/jev_audit/sdk_contract_repeat.json
uv run --no-sync python -X utf8 .lab/jev_audit/analyze_current.py
uv run --with typesafe-sdk==0.7.2 python .lab/jev_audit/validate_example.py
```

Choose a fresh output path for the existing contract validator. No API key is needed for these checks.

## Implementation addendum — 2026-10-01 Eastern

This addendum records the experimental implementation; the historical audit,
forecast benchmark, and findings above remain unchanged. The CLI defaults to
`--mode forecast`. Selecting `--mode diagnostics` uses shared Python facts, a
rules-only decision, and the optional three-Score Jev adapter with the frozen
experimental matrix policy. Scores and matrix severity are ordinal concerns,
not `GO_AROUND` probabilities. Historical controller transitions supply neither
independent diagnostic labels nor evidence that the new rubric improves flight.

The recorder adds local `advisory_context` from `LandingGuidance.as_dict()`.
It captures authoritative runway dimensions/datum, phase, policy/profile, target
identity/source, gear reference, and current guard evidence. This is an additive
local trace field; it introduces no Lua/network protocol or control path.
Legacy traces are kept unavailable wherever this evidence was never recorded.

`diagnostic_benchmark.py` freezes `cases.ndjson`, `facts.ndjson`, `questions.json`,
`policy.json`, and `splits.json`, plus source hashes in `report.json`, before API
evaluation. Original session identifiers remain grouped across resets/gaps.
Sampling/capping do not use future outcomes. Reports retain unavailable cases
and compare rules-only with Jev/matrix decision counts, dimension evidence and
complete-diagnostic coverage, request failures, and end-to-end call latency.
No ordinal Brier score, event calibration, or diagnostic accuracy is reported.
Outputs require a fresh directory. `--dry-run` never constructs an API client.

`diagnostic_watch.py` tails only newly appended trace rows and shares the facts
builder with replay. It checks request/current age, session and semantic
applicability before and after each call; file resets, target changes, guard
changes and material same-phase evidence changes invalidate responses. Every
request records local timestamps and facts hashes. Invalidation records remove
successful status on expiry even without a replacement call. Current hard
guards retain precedence. Authentication failure or three consecutive errors
stop requests; no retries are made. `--rules-only` needs no key or API construction.

The initial matrix uses experimental ordinal thresholds of 0.75 for moderate
concern and 1.5 for a warning, with minimum confidence 0.65. A single moderate
dimension preserves its attention flag under `MONITOR`; two moderate dimensions
produce `WARN_COMBINED`, and any severe dimension produces its warning. These
cutoffs have not been calibrated or validated against independent diagnoses.
All observer records expose expiry times, prior success is revoked before a new
blocking request, and rules-only snapshots expire even without new trace rows.

Reproduction commands (choose fresh output names):

```powershell
uv run --no-sync python -m unittest discover -s tests -p test_diagnostic_integration.py -v
uv run dcs-ai-pilot typesafe benchmark --mode diagnostics --dry-run --output logs/jev_matrix_rules_new
uv run dcs-ai-pilot typesafe watch --mode diagnostics --rules-only --duration 120
```

The diagnostic observer remains an offline-tested, separate read-only process.
This implementation does not provide an untouched labeled diagnostic test set,
flight qualification, a confidence calibration, or permission to control DCS.

Offline integration evidence is saved in
`logs/jev_matrix_offline_20261002T003922850158Z/` (2026-10-01 Eastern).
The legacy replay retains 262 samples, all `UNAVAILABLE` because authoritative
context was absent. The explicitly synthetic trace has 18 samples: two lack the
minimum history and 16 produce a usable rules baseline. A separate replay using
parsed synthetic Score responses produces 16 complete matrix decisions. All
calls in that replay are mocked; these are contract/failure-path checks, not
measured Jev performance. Neither replay makes network calls or operates DCS.

Final independent offline verification passed all 266 tests, whole-repository
Ruff, and SDK 0.7.2 mocked contract checks. The final source hashes and replay
are recorded in [the verification report](../.lab/jev_matrix_verification.json)
and [the fresh offline evidence](../logs/jev_matrix_offline_20261002T004920578353Z/offline_evidence.json).
The replay preserves 262 unavailable legacy cases and 16 complete synthetic
mocked decisions; it makes no diagnostic accuracy or flight qualification claim.
