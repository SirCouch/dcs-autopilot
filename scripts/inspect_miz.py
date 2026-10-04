from __future__ import annotations

import argparse
import re
import zipfile
from pathlib import Path


def main() -> None:
    parser = argparse.ArgumentParser(description="Inspect F-16 client slots in a DCS MIZ")
    parser.add_argument("miz", type=Path, help="path to the mission")
    args = parser.parse_args()

    with zipfile.ZipFile(args.miz) as archive:
        mission = archive.read("mission").decode("utf-8", "replace")

    for index, segment in enumerate(mission.split("F-16C_50")[2:], 1):
        print(f"--- SLOT {index} ---")
        for key in ("x", "y", "alt", "heading", "name", "unitId"):
            pattern = rf'\["{key}"\]\s*=\s*([^,\r\n]+)'
            print(key, re.findall(pattern, segment[:8000])[:8])


if __name__ == "__main__":
    main()
