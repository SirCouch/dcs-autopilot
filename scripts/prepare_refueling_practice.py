"""Copy the installed ED refueling mission into a reproducible shadow fixture.

The player start and initial route leg are moved near the KC-135. An optional
tanker leg provides an earlier turn for calibration; turn timing still requires
observation in DCS. Original mission and installed game content are never edited.
An opt-in diagnostic comparison removes active unrelated aircraft only.
No axes, cockpit actions or radio calls are sent. Emits exact fixture metadata.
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

LUA = r"""
local scope = {}
assert(loadfile(arg[1], "t", scope))()
local mission = assert(scope.mission)
local aft, below = assert(tonumber(arg[3])), assert(tonumber(arg[4]))
local speedDelta = assert(tonumber(arg[5]))
local tankerLeg = arg[6] and tonumber(arg[6])
local removeBackground = arg[7] == "true"
-- MissionOptionsView binds the UNLIMITED FUEL checkbox to forcedOptions.fuel.
-- The source's embedded options may enable it even if the user's setting does
-- not. A refueling qualification must observe consumption and transfer.
mission.forcedOptions = mission.forcedOptions or {}
mission.forcedOptions.fuel = false
local players, tankers = {}, {}
for _, side in pairs(mission.coalition or {}) do
    for _, country in pairs(side.country or {}) do
        for _, group in pairs((country.plane or {}).group or {}) do
            for _, unit in pairs(group.units or {}) do
                if unit.type == "F-16C_50"
                    and (unit.skill == "Player" or unit.skill == "Client") then
                    players[#players+1] = {unit=unit, group=group}
                end
                if unit.type == "KC-135" then tankers[#tankers+1] = {unit=unit, group=group} end
            end
        end
    end
end
assert(#players == 1, "expected exactly one playable F-16 in ED mission")
assert(#tankers == 1, "expected exactly one KC-135 in ED mission")
local removedBackground
if removeBackground then
    removedBackground = {}
    local groupIds, unitIds, groupNames, unitNames = {}, {}, {}, {}
    local removedIds, removedUnits, removedNames = {}, {}, {}
    local function identity(value, name, ids, names)
        assert(type(value) == "number" and value > 0 and value < math.huge
               and value == math.floor(value) and not ids[value],
               "background comparison requires unique positive integer identities")
        assert(type(name) == "string" and name ~= "" and not names[name],
               "background comparison requires unique nonempty identity names")
        ids[value], names[name] = true, true
    end
    for sideName, side in pairs(mission.coalition or {}) do
        for countryIndex, country in pairs(side.country or {}) do
            for _, category in ipairs({"plane", "helicopter"}) do
                if country[category] then
                    local retained, indices = {}, {}
                    for index in pairs(country[category].group or {}) do
                        assert(type(index) == "number", "aircraft group indices must be numeric")
                        indices[#indices+1] = index
                    end
                    table.sort(indices)
                    for _, index in ipairs(indices) do
                        local group = country[category].group[index]
                        identity(group.groupId, group.name, groupIds, groupNames)
                        assert(group.lateActivation == nil
                               or type(group.lateActivation) == "boolean",
                               "background comparison requires boolean lateActivation")
                        assert(group.uncontrolled == nil or type(group.uncontrolled) == "boolean",
                               "background comparison requires boolean uncontrolled")
                        local start = group.start_time or 0
                        assert(type(start) == "number" and start >= 0 and start < math.huge,
                               "background comparison requires finite nonnegative start time")
                        local playable, count = false, 0
                        for _, unit in pairs(group.units or {}) do
                            identity(unit.unitId, unit.name, unitIds, unitNames)
                            assert(type(unit.skill) == "string", "aircraft skill must be explicit")
                            playable = playable or unit.skill == "Player" or unit.skill == "Client"
                            count = count + 1
                        end
                        assert(count > 0, "background comparison requires nonempty aircraft groups")
                        if group ~= players[1].group and group ~= tankers[1].group and not playable
                            and not group.lateActivation and not group.uncontrolled
                            and start == 0 then
                            removedBackground[#removedBackground+1] = {
                                side=sideName, country_index=countryIndex, category=category,
                                original_index=index, group=group}
                            removedIds[group.groupId], removedNames[group.name] = true, true
                            for _, unit in pairs(group.units) do
                                removedUnits[unit.unitId], removedNames[unit.name] = true, true
                            end
                        else retained[#retained+1] = group end
                    end
                    country[category].group = retained
                end
            end
        end
    end
    -- Reject known external references rather than leaving dangling activation
    -- actions or rewriting unrelated triggers in this diagnostic comparison.
    local function checkReferences(value, key)
        if type(value) == "table" then
            for childKey, child in pairs(value) do checkReferences(child, childKey) end
        elseif type(value) == "number" then
            assert(not ((key == "group" or key == "groupId") and removedIds[value]),
                   "remaining mission references a removed aircraft group")
            assert(not ((key == "unit" or key == "unitId" or key == "linkUnit")
                       and removedUnits[value]),
                   "remaining mission references a removed aircraft unit")
        elseif type(value) == "string" then
            for name in pairs(removedNames) do
                assert(not string.find(value, name, 1, true),
                       "remaining mission names a removed aircraft identity")
            end
            for call, argument in string.gmatch(value, "([%w_%.:]+)%s*%(%s*(%d+)%s*[,)]") do
                local id = tonumber(argument)
                local referenced
                if call == "a_activate_group" or call == "a_group_off"
                    or call == "a_group_on" or call == "a_deactivate_group" then
                    referenced = removedIds[id]
                elseif call == "a_unit_argument" or call == "c_unit_in_zone"
                    or call == "c_unit_alive" or call == "c_unit_dead" then
                    referenced = removedUnits[id]
                else referenced = removedIds[id] or removedUnits[id] end
                assert(not referenced,
                       "remaining mission script may reference a removed aircraft identity")
            end
        end
    end
    checkReferences(mission)
end
local receiver, tanker = players[1].unit, tankers[1].unit
local route = assert(players[1].group.route.points)
assert(route[1] and tanker.alt and tanker.heading and tanker.speed)
local originalTankerRoute
if tankerLeg then
    local tankerRoute = assert(tankers[1].group.route, "tanker route required for leg override")
    local points = assert(tankerRoute.points, "tanker route points required for leg override")
    assert(type(points[1]) == "table" and type(points[2]) == "table",
           "tanker leg override requires the first two route points")
    assert(type(points[1].x) == "number" and type(points[1].y) == "number",
           "tanker leg override requires first-point coordinates")
    local function copy(value)
        if type(value) ~= "table" then return value end
        local result = {}
        for key, entry in pairs(value) do result[key] = copy(entry) end
        return result
    end
    originalTankerRoute = copy(tankerRoute)
    -- Only shorten the second point's position along the existing heading.
    -- Preserve the first point, ETA locks, altitude, speed and Tanker/Orbit tasks.
    points[2].x = points[1].x + tankerLeg * math.cos(tanker.heading)
    points[2].y = points[1].y + tankerLeg * math.sin(tanker.heading)
end
receiver.x = tanker.x - aft * math.cos(tanker.heading)
receiver.y = tanker.y - aft * math.sin(tanker.heading)
receiver.alt = tanker.alt - below
receiver.alt_type = "BARO"
receiver.heading = tanker.heading
receiver.psi = -tanker.heading
receiver.speed = tanker.speed + speedDelta
receiver.skill = "Player"
local point = route[1]
point.x, point.y, point.alt, point.speed = receiver.x, receiver.y, receiver.alt, receiver.speed
point.alt_type, point.type, point.action = "BARO", "Turning Point", "Turning Point"
-- DCS derives an airborne player's initial direction from the first route leg,
-- even when unit.heading/psi specify another direction. Verified in the first
-- shadow Tacview: unmodified waypoint 2 spawned the F-16 ~87 degrees off tanker.
assert(route[2], "ED refueling mission needs an initial route leg")
route[2].x = receiver.x + 25000 * math.cos(tanker.heading)
route[2].y = receiver.y + 25000 * math.sin(tanker.heading)
route[2].alt, route[2].speed, route[2].alt_type = receiver.alt, receiver.speed, "BARO"
-- Remove AI wingmen from the receiver's group for the controlled qualification
-- fixture. The source mission, payload and weather are untouched.
players[1].group.units = {receiver}
-- The stock mission has a second AI F-16 flight beside the tanker. In the live
-- v3 capture Arco kept reporting "chicks in tow". Remove only other nearby
-- F-16 AI groups from this qualification copy so the boom is available.
local removedReceiverGroups = {}
for _, side in pairs(mission.coalition or {}) do
    for _, country in pairs(side.country or {}) do
        if country.plane then
            local retained = {}
            for _, group in pairs(country.plane.group or {}) do
                local remove = false
                for _, unit in pairs(group.units or {}) do
                    if group ~= players[1].group and unit.type == "F-16C_50"
                        and unit.skill ~= "Player" and unit.skill ~= "Client"
                        and (unit.x-tanker.x)^2+(unit.y-tanker.y)^2 < 2000^2 then remove=true end
                end
                if remove then removedReceiverGroups[#removedReceiverGroups+1]=group.name
                else retained[#retained+1]=group end
            end
            country.plane.group = retained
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
local output = assert(io.open(arg[2], "w"))
output:write("mission = ", encode(mission, false), "\n")
output:close()
print(encode({receiver=receiver, receiver_route=players[1].group.route,
              tanker=tanker, tanker_route=tankers[1].group.route,
              tanker_leg_m=tankerLeg, original_tanker_route=originalTankerRoute,
              removed_receiver_groups=removedReceiverGroups,
              removed_active_background_aircraft=removedBackground,
              forced_options=mission.forcedOptions,
              weather=mission.weather, theatre=mission.theatre, date=mission.date,
              start_time=mission.start_time}, true))
"""


def prepare(source: Path, output: Path, *, aft_m: float = 65, below_m: float = 12,
            receiver_speed_delta_mps: float = 0, tanker_leg_m: float | None = None,
            remove_active_background_aircraft: bool = False,
            expected_source_sha256: str | None = None) -> dict:
    if (any(isinstance(v, bool) or not math.isfinite(v) for v in (aft_m, below_m))
            or not 65 <= aft_m <= 200 or not 12 <= below_m <= 40):
        raise ValueError("fixture start requires 65..200 m aft and 12..40 m below")
    if (isinstance(receiver_speed_delta_mps, bool)
            or not math.isfinite(receiver_speed_delta_mps)
            or not -10 <= receiver_speed_delta_mps <= 10):
        raise ValueError("receiver start speed offset must be within -10..10 m/s")
    if tanker_leg_m is not None and (
        isinstance(tanker_leg_m, bool) or not isinstance(tanker_leg_m, (int, float))
        or not math.isfinite(tanker_leg_m) or not 20_000 <= tanker_leg_m <= 80_000
    ):
        raise ValueError("tanker leg must be a finite number within 20000..80000 m")
    if not isinstance(remove_active_background_aircraft, bool):
        raise ValueError("remove_active_background_aircraft must be boolean")
    if expected_source_sha256 is not None and (
        not isinstance(expected_source_sha256, str) or len(expected_source_sha256) != 64
        or any(character not in "0123456789abcdef" for character in expected_source_sha256)
    ):
        raise ValueError("expected source hash must be 64 lowercase hexadecimal characters")
    if output.exists():
        raise ValueError(f"refusing to overwrite existing practice mission: {output}")
    source_bytes = source.read_bytes()
    source_sha256 = hashlib.sha256(source_bytes).hexdigest()
    if expected_source_sha256 is not None and source_sha256 != expected_source_sha256:
        raise ValueError("source mission hash differs from the expected fixture")
    lua = shutil.which("texlua")
    if lua is None:
        raise ValueError("texlua is required to inspect the static ED mission table")
    with tempfile.TemporaryDirectory(prefix="dcs-refueling-") as temporary:
        directory = Path(temporary)
        original, modified = directory / "mission", directory / "modified"
        script = directory / "prepare.lua"
        script.write_text(LUA, encoding="utf-8")
        with zipfile.ZipFile(io.BytesIO(source_bytes)) as archive:
            original.write_bytes(archive.read("mission"))
        result = subprocess.run(
            [lua, str(script), str(original), str(modified), str(aft_m), str(below_m),
             str(receiver_speed_delta_mps)]
            + (["" if tanker_leg_m is None else str(tanker_leg_m), "true"]
               if remove_active_background_aircraft
               else ([] if tanker_leg_m is None else [str(tanker_leg_m)])),
            text=True,
            capture_output=True,
            check=True,
        )
        metadata = json.loads(result.stdout)
        metadata.update(
            {
                "source": str(source),
                "output": str(output),
                "source_sha256": source_sha256,
                "control": "shadow only; no axis authority",
                "axis_calibration": "not yet measured for refueling configuration",
                "offsets": f"synthetic start: {aft_m:g} m aft, {below_m:g} m below tanker origin",
                "initial_offset_m": {"aft": aft_m, "below": below_m},
                "receiver_speed_delta_mps": receiver_speed_delta_mps,
            }
        )
        output.parent.mkdir(parents=True, exist_ok=True)
        with zipfile.ZipFile(io.BytesIO(source_bytes)) as archive, \
                zipfile.ZipFile(output, "x") as destination:
            for item in archive.infolist():
                destination.writestr(
                    item,
                    modified.read_bytes() if item.filename == "mission" else archive.read(item),
                )
        metadata["output_sha256"] = hashlib.sha256(output.read_bytes()).hexdigest()
        output.with_suffix(".json").write_text(
            json.dumps(metadata, indent=2) + "\n", encoding="utf-8"
        )
        return metadata


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--aft-m", type=float, default=65)
    parser.add_argument("--below-m", type=float, default=12)
    parser.add_argument("--receiver-speed-delta-mps", type=float, default=0)
    parser.add_argument("--tanker-leg-m", type=float,
                        help="optional 20000..80000 m tanker leg; DCS turn timing unqualified")
    parser.add_argument("--remove-active-background-aircraft", action="store_true",
                        help="diagnostic comparison only; preserves late or delayed aircraft")
    parser.add_argument("--expected-source-sha256",
                        help="refuse changed source archives before creating output")
    args = parser.parse_args()
    metadata = prepare(args.source, args.output, aft_m=args.aft_m, below_m=args.below_m,
                       receiver_speed_delta_mps=args.receiver_speed_delta_mps,
                       tanker_leg_m=args.tanker_leg_m,
                       remove_active_background_aircraft=args.remove_active_background_aircraft,
                       expected_source_sha256=args.expected_source_sha256)
    print(
        json.dumps(
            {
                key: metadata[key]
                for key in ("output", "output_sha256", "theatre", "weather", "receiver", "tanker")
            },
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
