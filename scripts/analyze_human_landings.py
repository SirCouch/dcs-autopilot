from __future__ import annotations

import argparse
import json
from importlib.resources import files
from pathlib import Path

from dcs_ai_pilot.human_landings import (
    BUNDLED_REFERENCE_NAME,
    DEFAULT_EXCLUDED_MARKERS,
    build_human_reference,
)

PROJECT_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PASS_ARCHIVE = PROJECT_ROOT / "Test_data" / "Passes-20260807.zip"
DEFAULT_TACVIEW_ARCHIVE = (
    PROJECT_ROOT
    / "Test_data"
    / "Tacview-20260807-211659-DCS-Host-93rd-F16-LT-PG-v1.zip.acmi"
)


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Build the deterministic human F16LT reference after excluding WAZE "
            "before any metric is calculated."
        )
    )
    parser.add_argument("--passes", type=Path, default=DEFAULT_PASS_ARCHIVE)
    parser.add_argument("--tacview", type=Path, default=DEFAULT_TACVIEW_ARCHIVE)
    parser.add_argument("--output", type=Path, help="write JSON here instead of stdout")
    parser.add_argument(
        "--verify",
        action="store_true",
        help="fail if the supplied archives do not reproduce the bundled reference",
    )
    args = parser.parse_args()

    reference = build_human_reference(
        args.passes,
        args.tacview,
        excluded_markers=DEFAULT_EXCLUDED_MARKERS,
    )
    rendered = json.dumps(reference, indent=2, sort_keys=True) + "\n"
    if args.verify:
        bundled = files("dcs_ai_pilot").joinpath(BUNDLED_REFERENCE_NAME).read_text(
            encoding="utf-8"
        )
        if json.loads(bundled) != reference:
            raise SystemExit("human landing reference differs from the supplied archives")
        print("PASS human landing reference matches archives; WAZE excluded")
        return 0
    if args.output is None:
        print(rendered, end="")
    else:
        args.output.write_text(rendered, encoding="utf-8", newline="\n")
        print(f"Wrote {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
