"""Run the repository-local DCS Export.lua installer."""

from __future__ import annotations

from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from dcs_ai_pilot.installer import main  # noqa: E402


if __name__ == "__main__":
    raise SystemExit(main())
