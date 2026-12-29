# ADR-002: Make Export-Telemetry Phase Mirror Authoritative Over Mission Trainer Scripts

- **Status**: Accepted | Date: 2026-10-08
- **Context**: Early landing development coupled controller phase transitions (`INITIAL`, `BREAK`, `DOWNWIND`, `PERCH`, `FINAL_TURN`, `FINAL`, `SHORT_FINAL`, `TOUCHDOWN`, `ROLLOUT`) directly to the 93rd F16LT mission script. Live flights showed that trainer phase jumps could fire prematurely or vanish on debrief, and mission-specific scripting prevented landing in unmodified `.miz` missions across arbitrary DCS terrains. Additionally, live controller updates (crosswind ground-track evaluation on `FINAL`/`SHORT_FINAL`, predicted rollout lateral checks in `turn_300_to_500_ft`) introduced training/eval-serving skew against `approach_facts.py` while `LANDING_POLICY_VERSION` remained stuck at `v1`.
- **Decision**:
  1. Make the local export-telemetry phase tracker (`F16LTPhaseTracker`) authoritative for all pattern phases so the controller works on any unmodified single-player `.miz` using live `Airbase:getRunways()` geometry; report live F16LT trainer phase (`live_trainer_phase`) strictly as optional diagnostic enrichment.
  2. Express go-around criteria declaratively in runway-relative coordinates (`landing_decisions.GO_AROUND_RULES`) and bump `LANDING_POLICY_VERSION = "f16-stabilized-final-v2"` with pure shared alignment/lateral helpers (`effective_alignment_angle_deg`, `effective_lateral_m`) called identically by both `landing.py` and `approach_facts.py`.
  3. Keep bundled terrain maps (`theater_maps/PersianGulf.json`) strictly as optional location context, never runway authority.
- **Alternatives Rejected**:
  - *Requiring F16LT overlay `.miz` patching*: Rejected because modifying mission archives breaks portability across maps and violates read-only mission safety.
  - *Keeping separate policy logic in `landing.py` and `approach_facts.py` under `v1`*: Rejected at Gate 2 because crosswind crabs and converging final turns caused silent policy-feature skew and false alignment warnings.
- **Consequences & Mitigations**:
  - *Downsides accepted*: Older `f16-stabilized-final-v1` traces are explicitly marked `UNAVAILABLE` by the v2 diagnostic matrix rather than silently re-scored under mismatched rules.
  - *Reversibility*: Medium (versioned via `LANDING_POLICY_VERSION`; new policy revisions require a version bump and paired unit + simulator tests).
  - *Revisit trigger*: Any change to `landing_policy.py` or `GO_AROUND_RULES` must bump `LANDING_POLICY_VERSION` and prove parity in `tests/test_approach_facts.py` and `tests/test_landing_policy.py`.
