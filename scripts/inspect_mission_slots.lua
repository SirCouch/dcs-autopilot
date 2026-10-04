-- Read the extracted static mission table in an empty Lua environment.
local environment = {}
local chunk, errorMessage = loadfile(assert(arg[1], "extracted mission path required"), "t", environment)
assert(chunk, errorMessage)()
local mission = assert(environment.mission, "mission table missing")

local function quote(value)
    return '"' .. value:gsub('[%z\1-\31\\"]', function(character)
        if character == '\\' then return '\\\\' end
        if character == '"' then return '\\"' end
        return string.format('\\u%04x', string.byte(character))
    end) .. '"'
end

local function encode(value)
    if value == nil then return "null" end
    if type(value) == "string" then return quote(value) end
    if type(value) == "number" or type(value) == "boolean" then return tostring(value) end
    assert(type(value) == "table", "unsupported mission value")
    local keys, fields = {}, {}
    for key in pairs(value) do keys[#keys + 1] = key end
    table.sort(keys, function(left, right) return tostring(left) < tostring(right) end)
    for _, key in ipairs(keys) do
        fields[#fields + 1] = quote(tostring(key)) .. ":" .. encode(value[key])
    end
    return "{" .. table.concat(fields, ",") .. "}"
end

local result = {slots = {}, weather = mission.weather, theatre = mission.theatre,
    start_time = mission.start_time, date = mission.date}
for coalitionName, coalition in pairs(mission.coalition or {}) do
    for _, country in pairs(coalition.country or {}) do
        for _, categoryName in ipairs({"plane", "helicopter"}) do
            local category = country[categoryName] or {}
            for _, group in pairs(category.group or {}) do
                for _, unit in pairs(group.units or {}) do
                    if unit.skill == "Client" or unit.skill == "Player" then
                        result.slots[tostring(unit.unitId)] = {
                            unit_id = unit.unitId, name = unit.name, type = unit.type,
                            skill = unit.skill, coalition = coalitionName,
                            country = country.name, category = categoryName,
                            group_id = group.groupId, group_name = group.name,
                            x = unit.x, y = unit.y, altitude_m = unit.alt,
                            altitude_type = unit.alt_type, speed_mps = unit.speed,
                            heading_rad = unit.heading, payload = unit.payload,
                            route = group.route, onboard_num = unit.onboard_num,
                            livery_id = unit.livery_id,
                        }
                    end
                end
            end
        end
    end
end
print(encode(result))
