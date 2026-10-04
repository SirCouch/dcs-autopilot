from __future__ import annotations

import argparse
import zipfile
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUTPUT = PROJECT_ROOT / ".miz_extract" / "F16LT.lua"
SOURCE_MARKER = "F16LT = F16LT or {}"
TEXT_PREFIX = '["text"] = "'


def decode_lua_quoted_string(source: str, opening_quote: int) -> tuple[str, int]:
    """Decode the subset of Lua string escapes emitted by DCS mission files."""
    result: list[str] = []
    index = opening_quote + 1
    while index < len(source):
        char = source[index]
        if char == '"':
            return "".join(result), index
        if char != "\\":
            result.append(char)
            index += 1
            continue

        index += 1
        if index >= len(source):
            raise ValueError("unterminated escape at end of mission file")
        escaped = source[index]
        if escaped == "\r":
            if index + 1 < len(source) and source[index + 1] == "\n":
                index += 1
            result.append("\n")
        elif escaped == "\n" or escaped == "n":
            result.append("\n")
        elif escaped == "r":
            result.append("\r")
        elif escaped == "t":
            result.append("\t")
        elif escaped in {'"', "'", "\\"}:
            result.append(escaped)
        elif escaped.isdigit():
            digits = escaped
            while (
                len(digits) < 3
                and index + 1 < len(source)
                and source[index + 1].isdigit()
            ):
                index += 1
                digits += source[index]
            result.append(chr(int(digits, 10)))
        else:
            result.extend(("\\", escaped))
        index += 1
    raise ValueError("unterminated Lua string")


def extract_grader(mission: str) -> str:
    marker_positions: list[int] = []
    cursor = 0
    while True:
        position = mission.find(SOURCE_MARKER, cursor)
        if position < 0:
            break
        marker_positions.append(position)
        cursor = position + len(SOURCE_MARKER)

    if not marker_positions:
        raise ValueError("F16LT source marker not found")

    marker = marker_positions[-1]
    prefix = mission.rfind(TEXT_PREFIX, 0, marker)
    if prefix < 0:
        raise ValueError("enclosing DCS trigger text not found")
    opening_quote = prefix + len(TEXT_PREFIX) - 1
    decoded, _ = decode_lua_quoted_string(mission, opening_quote)
    if SOURCE_MARKER not in decoded:
        raise ValueError("decoded trigger text does not contain F16LT source")
    return decoded


def main() -> None:
    parser = argparse.ArgumentParser(description="Extract the embedded F16LT grader from a MIZ")
    parser.add_argument("miz", type=Path, help="path to the F16LT training mission")
    parser.add_argument("-o", "--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()

    with zipfile.ZipFile(args.miz) as archive:
        mission = archive.read("mission").decode("utf-8", "replace")
    grader = extract_grader(mission)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(grader, encoding="utf-8", newline="\n")
    print(f"Extracted {grader.count(chr(10)) + 1} lines to {args.output}")


if __name__ == "__main__":
    main()
