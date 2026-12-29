# ADR-003: Quarantine TypeSafe Jev to Read-Only Shadow Observation and Protect Deterministic Warnings

- **Status**: Accepted | Date: 2026-10-08
- **Context**: The TypeSafe Jev (`jev-1.13.0`) integration was evaluated on 194 flight-grouped replay snapshots across 20 Al Dhafra sessions (56 test snapshots, 6 test sessions, 10 positive `GO_AROUND` windows). At the frozen `0.5` threshold, Jev achieved **0% recall / 0.690 AUROC / 0.151 Brier**, underperforming the deterministic linear-projection heuristic (**80% recall / 0.791 AUROC / 0.214 Brier**). A redesigned 3-Score diagnostic mode (`alignment`, `energy`, `descent`) over Python-computed facts (`approach_facts.py`) still lacks independent ground-truth diagnostic labels and calibrated thresholds.
- **Decision**:
  1. Keep TypeSafe Jev strictly quarantined as an **optional, read-only, separate-process shadow observer** (`typesafe watch` / `typesafe benchmark`) with zero DCS sockets or flight-control authority.
  2. Compose Jev's HTTP transport via `_TypeSafeTransport` across `TypeSafeAdvisor` and `DiagnosticAdvisor` (eliminating the LSP-violating subclass relationship) and enforce strict semver model pinning (`jev-X.Y.Z`) in both adapters.
  3. Enforce strict safety precedence in `advisory_matrix.compose_decision`: an active deterministic guard (`GUARD_ACTIVE`) always wins, and an active deterministic warning (`WARN_*`) is **never downgraded to `REVIEW`** by model reassurance or low confidence (instead preserving `WARN_*` and setting `review_required=True`).
  4. Require session-level cluster bootstrap confidence intervals alongside point metrics in `advisor_benchmark.py`.
- **Alternatives Rejected**:
  - *Promoting Jev into the active go-around or slow-planner loop*: Rejected under Gate 3/4 because it fails to beat deterministic heuristics and lacks calibrated thresholds on an untouched test set.
  - *Allowing model disagreement to overwrite `WARN_*` with `REVIEW`*: Rejected at Gate 4 because an unvalidated 0%-recall model could mask a deterministic limit breach.
- **Consequences & Mitigations**:
  - *Downsides accepted*: Additional maintenance for two advisory modes (`--mode forecast` preserved for historical reproducibility; `--mode diagnostics` experimental).
  - *Reversibility*: High (read-only observer can be decommissioned cleanly without affecting flight control).
  - *Revisit trigger*: Only consider elevating Jev out of shadow quarantine after it beats both the deterministic rules baseline and a calibrated classical tabular model on a **new, untouched, multi-airport, independently labeled test set** with non-overlapping session-clustered CIs.
