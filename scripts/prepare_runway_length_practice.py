"""Copy the F-16 practice mission with slots moved onto other runways' initials.

For runway-length testing: each chosen client slot (by unitId) is placed 5.5 NM
before a runway threshold on its extended centerline, on runway heading,
517 m above the field: the same initial-style start as the original
Al Dhafra slot. Runway geometry comes from the live DCS directory that mission
hook v6 logs, never from a hand-typed table. The original mission is never
edited. A JSON sidecar records the placements and hashes.
"""

from __future__ import annotations

import argparse
import hashlib
import io
import json
import math
import shutil
import subprocess
import tempfile
import zipfile
from pathlib import Path

from dcs_ai_pilot.mission import RunwayCatalogEntry
from dcs_ai_pilot.mission_log import MissionLogSource

NM_M = 1852.0
INITIAL_DISTANCE_NM = 5.5
HEIGHT_ABOVE_FIELD_M = 517.4  # the original slot: 533.4 m MSL over a 16 m field

LUA = r"""
local scope = {}
assert(loadfile(arg[1], "t", scope))()
local mission = assert(scope.mission)
local placements = {}
for index = 3, #arg, 5 do
    placements[tonumber(arg[index])] = {
        x = tonumber(arg[index + 1]), y = tonumber(arg[index + 2]),
        alt = tonumber(arg[index + 3]), heading = tonumber(arg[index + 4]),
    }
end
local moved = {}
for _, side in pairs(mission.coalition or {}) do
    for _, country in pairs(side.country or {}) do
        for _, group in pairs((country.plane or {}).group or {}) do
            for _, unit in pairs(group.units or {}) do
                local place = placements[unit.unitId]
                if place then
                    local playable = unit.skill == "Client" or unit.skill == "Player"
                    assert(unit.type == "F-16C_50" and playable,
                           "only playable F-16 slots may be moved")
                    unit.x, unit.y, unit.alt, unit.alt_type = place.x, place.y, place.alt, "BARO"
                    unit.heading, unit.psi = place.heading, -place.heading
                    local route = assert(group.route and group.route.points, "slot route required")
                    route[1].x, route[1].y = place.x, place.y
                    route[1].alt, route[1].alt_type = place.alt, "BARO"
                    -- DCS takes an airborne player's initial direction from the
                    -- first route leg, not unit.heading (refueling fixture finding).
                    assert(route[2], "slot needs an initial route leg")
                    route[2].x = place.x + 25000 * math.cos(place.heading)
                    route[2].y = place.y + 25000 * math.sin(place.heading)
                    route[2].alt, route[2].alt_type = place.alt, "BARO"
                    moved[#moved + 1] = {unitId = unit.unitId, name = unit.name, group = group.name,
                                         x = place.x, y = place.y, alt = place.alt,
                                         heading = place.heading, speed = unit.speed}
                end
            end
        end
    end
end
local function encode(value, json)
    local kind = type(value)
    if kind == "string" then
        if not json then return string.format("%q", value) end
        return '"' .. string.gsub(value, '[%z\1-\31\\"]', function(c)
            return string.format("\\u%04x", string.byte(c))
        end) .. '"'
    elseif kind == "number" or kind == "boolean" then return tostring(value)
    elseif kind == "nil" then return json and "null" or "nil" end
    assert(kind == "table")
    local fields, keys = {}, {}
    for key in pairs(value) do keys[#keys+1] = key end
    table.sort(keys, function(a,b) return tostring(a)<tostring(b) end)
    for _, key in ipairs(keys) do
        local prefix = json and (encode(tostring(key), true)..":") or ("["..encode(key,false).."]=")
        fields[#fields+1] = prefix .. encode(value[key], json)
    end
    return "{" .. table.concat(fields, ",") .. "}"
end
local count = 0
for _ in pairs(placements) do count = count + 1 end
assert(#moved == count, "every requested slot must exist exactly once")
local output = assert(io.open(arg[2], "w"))
output:write("mission = ", encode(mission, false), "\n")
output:close()
print(encode({moved = moved, theatre = mission.theatre, weather = mission.weather}, true))
"""


def initial_point(entry: RunwayCatalogEntry) -> dict[str, float]:
    runway = entry.runway
    heading = runway.heading_rad
    distance = INITIAL_DISTANCE_NM * NM_M
    return {
        "x": runway.threshold_x_m - distance * math.cos(heading),
        "y": runway.threshold_z_m - distance * math.sin(heading),
        "alt": runway.threshold_y_m + HEIGHT_ABOVE_FIELD_M,
        "heading": heading,
    }


def find_runway(catalog: tuple[RunwayCatalogEntry, ...], airbase: str, designator: str,
                length_m: float | None) -> RunwayCatalogEntry:
    matches = [entry for entry in catalog
               if entry.runway.airbase == airbase and entry.runway.designator == designator
               and (length_m is None or abs(entry.runway.length_m - length_m) < 5.0)]
    if len(matches) != 1:
        raise ValueError(f"expected one {airbase} {designator} runway"
                         f"{'' if length_m is None else f' of {length_m:.0f} m'}, "
                         f"found {len(matches)}")
    return matches[0]


def prepare(source: Path, output: Path, log: Path,
            placements: list[tuple[int, str, str, float | None]]) -> dict:
    if output.exists():
        raise ValueError(f"refusing to overwrite existing practice mission: {output}")
    logs = MissionLogSource([log])
    logs.poll(received_at=0.0)
    catalog = logs.directory.entries
    if not catalog:
        raise ValueError("no runway directory in the DCS log; load a mission with hook v6 first")
    resolved = []
    for unit_id, airbase, designator, length_m in placements:
        entry = find_runway(catalog, airbase, designator, length_m)
        resolved.append((unit_id, entry, initial_point(entry)))
    lua = shutil.which("texlua")
    if lua is None:
        raise ValueError("texlua is required to edit the mission table")
    source_bytes = source.read_bytes()
    with tempfile.TemporaryDirectory(prefix="dcs-runway-length-") as temporary:
        directory = Path(temporary)
        original, modified, script = (directory / name for name in ("mission", "modified",
                                                                    "prepare.lua"))
        script.write_text(LUA, encoding="utf-8")
        with zipfile.ZipFile(io.BytesIO(source_bytes)) as archive:
            original.write_bytes(archive.read("mission"))
        arguments = [lua, str(script), str(original), str(modified)]
        for unit_id, _, point in resolved:
            arguments += [str(unit_id), repr(point["x"]), repr(point["y"]), repr(point["alt"]),
                          repr(point["heading"])]
        result = subprocess.run(arguments, text=True, capture_output=True, check=True)
        metadata = json.loads(result.stdout)
        output.parent.mkdir(parents=True, exist_ok=True)
        with zipfile.ZipFile(io.BytesIO(source_bytes)) as archive, \
                zipfile.ZipFile(output, "x") as destination:
            for item in archive.infolist():
                destination.writestr(
                    item, modified.read_bytes() if item.filename == "mission"
                    else archive.read(item))
    metadata.update({
        "source": str(source),
        "source_sha256": hashlib.sha256(source_bytes).hexdigest(),
        "output": str(output),
        "output_sha256": hashlib.sha256(output.read_bytes()).hexdigest(),
        "runways": [
            {"unit_id": unit_id, "airbase": entry.runway.airbase,
             "designator": entry.runway.designator, "length_m": entry.runway.length_m,
             "heading_deg": entry.runway.heading_deg, "threshold_elevation_m":
             entry.runway.threshold_y_m, "initial_point": point}
            for unit_id, entry, point in resolved
        ],
    })
    output.with_suffix(".json").write_text(json.dumps(metadata, indent=2) + "\n",
                                           encoding="utf-8")
    return metadata


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--log", type=Path,
                        default=Path.home() / "Saved Games" / "DCS.openbeta" / "Logs" / "dcs.log")
    parser.add_argument("--place", action="append", required=True,
                        metavar="UNIT_ID:AIRBASE:DESIGNATOR[:LENGTH_M]",
                        help="move a client slot onto a runway's initial; repeatable")
    args = parser.parse_args()
    placements = []
    for text in args.place:
        parts = text.split(":")
        if len(parts) not in (3, 4):
            raise SystemExit(f"invalid --place {text!r}")
        placements.append((int(parts[0]), parts[1], parts[2],
                           float(parts[3]) if len(parts) == 4 else None))
    metadata = prepare(args.source, args.output, args.log, placements)
    print(json.dumps({key: metadata[key] for key in ("output", "output_sha256", "runways")},
                     indent=2))


if __name__ == "__main__":
    main()
