-- DCSAIPilotMissionHook v6
-- Relays F16LT state plus DCS-authoritative nearby runways without modifying a .miz.
-- v6 adds threshold wind to each runway row and a paged directory of every
-- runway on the map, so any airfield can be selected from anywhere.

local PilotHook = {
    host = "127.0.0.1",
    port = 34390,
    period_s = 0.25,
    -- Each install stages the whole relay through synchronous cross-state
    -- dispatches and recompiles it. Repeating that every 5 s coincided with
    -- 130-280 ms native frame stalls that broke refueling freshness limits.
    -- The relay is idempotent: install on a short backoff after mission load
    -- or a slot change (offsets from that event), then refresh rarely.
    installSchedule_s = {0, 2, 5, 10, 20},
    refreshPeriod_s = 120.0,
    installAttempt = 0,
    installAnchor_t = nil,
    nextPoll_t = 0,
    nextInstall_t = 0,
    sequence = 0,
    bridgeDispatched = false,
    lastError = nil,
    lastReportedError = nil,
}

package.path = package.path .. ";.\\LuaSocket\\?.lua;"
package.cpath = package.cpath .. ";.\\LuaSocket\\?.dll;"

local socketOk, socketModule = pcall(require, "socket")
local udp = socketOk and socketModule and socketModule.udp() or nil
if udp then
    udp:settimeout(0)
end

local function hookLog(level, message)
    if log and type(log.write) == "function" then
        pcall(log.write, "DCS AI Pilot Mission Hook", level or log.INFO, tostring(message))
    elseif net and type(net.log) == "function" then
        pcall(net.log, "DCS AI Pilot Mission Hook: " .. tostring(message))
    end
end

local BRIDGE_SOURCE = [=[
DCSAIPilotRunwayCatalog = DCSAIPilotRunwayCatalog or {
    rows = {},
    generated_t = -1e9,
    point = nil,
    source = "none",
}

local Catalog = DCSAIPilotRunwayCatalog

-- Every runway on the map, logged in pages at mission start and then rarely.
-- Per-tick state carries only the nearest rows; runway geometry never moves.
DCSAIPilotRunwayDirectory = DCSAIPilotRunwayDirectory or {
    emitted_t = -1e9,
    generation = 0,
}

local Directory = DCSAIPilotRunwayDirectory
local DIRECTORY_PERIOD_S = 300
local DIRECTORY_PAGE_ROWS = 12

local function norm360(degrees)
    local value = degrees % 360
    return value < 0 and value + 360 or value
end

local function angleDiff(left, right)
    return (left - right + 180) % 360 - 180
end

local function distance2D(left, right)
    local dx = left.x - right.x
    local dz = left.z - right.z
    return math.sqrt(dx * dx + dz * dz)
end

-- nil when DCS cannot answer: an unknown elevation must not become sea level.
local function terrainHeight(north, east)
    if land and type(land.getHeight) == "function" then
        local ok, height = pcall(land.getHeight, { x = north, y = east })
        if ok and type(height) == "number" then
            return height
        end
    end
    return nil
end

-- Highest terrain (m MSL) on each side of a landing direction, sampled where
-- an overhead pattern flies: 0.7 and 1.4 NM abeam, from 1.5 NM before the
-- threshold to 1 NM past the far end. Cached per direction for the mission,
-- because terrain never moves. A side is nil when any sample is unknown.
DCSAIPilotRunwayTerrain = DCSAIPilotRunwayTerrain or {}
local TerrainCache = DCSAIPilotRunwayTerrain
local PATTERN_NM = 1852

local function patternTerrain(runway)
    local threshold = runway and runway.threshold
    local heading = tonumber(runway and runway.heading_deg)
    if not threshold or not threshold.x or not threshold.z or not heading then
        return {}
    end
    local key = tostring(runway.airbase) .. "|" .. tostring(runway.name) .. "|"
        .. tostring(math.floor(heading * 10 + 0.5))
    if TerrainCache[key] then
        return TerrainCache[key]
    end
    local length = tonumber(runway.length_m) or 0
    local radians = math.rad(heading)
    local forwardX, forwardZ = math.cos(radians), math.sin(radians)
    local rightX, rightZ = -math.sin(radians), math.cos(radians)
    local result = {}
    for _, side in ipairs({ { name = "left", sign = -1 }, { name = "right", sign = 1 } }) do
        local highest, known = -1e9, true
        for _, along in ipairs({ -1.5 * PATTERN_NM, 0, length, length + PATTERN_NM }) do
            for _, lateral in ipairs({ 0.7 * PATTERN_NM, 1.4 * PATTERN_NM }) do
                local height = terrainHeight(
                    threshold.x + forwardX * along + side.sign * rightX * lateral,
                    threshold.z + forwardZ * along + side.sign * rightZ * lateral
                )
                if height == nil then
                    known = false
                elseif height > highest then
                    highest = height
                end
            end
        end
        if known then
            result[side.name] = highest
        end
    end
    TerrainCache[key] = result
    return result
end

-- Wind 10 m above the threshold as a world-frame velocity (the direction the
-- air moves toward), or nil when this build has no atmosphere API.
local function windAt(runway)
    local threshold = runway and runway.threshold
    if not threshold or not threshold.x or not threshold.z
        or not atmosphere or type(atmosphere.getWind) ~= "function"
    then
        return nil
    end
    local elevation = tonumber(runway.thresholdElev_m) or terrainHeight(threshold.x, threshold.z)
    if not elevation then
        return nil
    end
    local ok, wind = pcall(atmosphere.getWind, {
        x = threshold.x, y = elevation + 10, z = threshold.z,
    })
    if ok and type(wind) == "table" and type(wind.x) == "number"
        and type(wind.z) == "number"
    then
        return wind
    end
    return nil
end

local function reciprocalName(name)
    local number = tonumber(string.match(tostring(name), "^%s*(%d+)"))
    local suffix = string.match(tostring(name), "%d+%s*([LRC])") or ""
    if not number then
        return tostring(name) .. "-R"
    end
    local reciprocal = number + 18
    if reciprocal > 36 then
        reciprocal = reciprocal - 36
    end
    local flip = { L = "R", R = "L", C = "C" }
    return string.format("%02d%s", reciprocal, flip[suffix] or "")
end

local function genericDirectionalRunway(airbaseName, name, heading, center, length, width)
    local radians = math.rad(norm360(heading))
    local forwardX, forwardZ = math.cos(radians), math.sin(radians)
    local threshold = {
        x = center.x - forwardX * length * 0.5,
        z = center.z - forwardZ * length * 0.5,
    }
    local departureEnd = {
        x = center.x + forwardX * length * 0.5,
        z = center.z + forwardZ * length * 0.5,
    }
    return {
        airbase = airbaseName,
        name = tostring(name),
        heading_deg = norm360(heading),
        width_m = width,
        usableLength_m = length,
        length_m = length,
        thresholdOffset_m = 0,
        threshold = threshold,
        thresholdElev_m = terrainHeight(threshold.x, threshold.z),
        endElev_m = terrainHeight(departureEnd.x, departureEnd.z),
        source = "DCS_API",
    }
end

local function allAirbases()
    if F16LT and F16LT.Runway and type(F16LT.Runway.allAirbases) == "function" then
        local ok, bases = pcall(F16LT.Runway.allAirbases)
        if ok and type(bases) == "table" and next(bases) ~= nil then
            return bases, "F16LT_API"
        end
    end

    local byName = {}
    local function absorb(bases)
        if type(bases) ~= "table" then
            return
        end
        for _, airbase in pairs(bases) do
            local ok, name = pcall(airbase.getName, airbase)
            if ok and name then
                byName[tostring(name)] = airbase
            end
        end
    end

    if world and type(world.getAirbases) == "function" then
        local ok, bases = pcall(world.getAirbases)
        if ok then
            absorb(bases)
        end
    end
    if next(byName) == nil and coalition and type(coalition.getAirbases) == "function"
        and coalition.side
    then
        for _, side in ipairs({
            coalition.side.NEUTRAL,
            coalition.side.BLUE,
            coalition.side.RED,
        }) do
            local ok, bases = pcall(coalition.getAirbases, side)
            if ok then
                absorb(bases)
            end
        end
    end
    local output = {}
    for _, airbase in pairs(byName) do
        output[#output + 1] = airbase
    end
    return output, "DCS_API"
end

local function runwaysForAirbase(airbase, preferredSource)
    if preferredSource == "F16LT_API" and F16LT and F16LT.Runway
        and type(F16LT.Runway.getRunwaysForAirbase) == "function"
    then
        local ok, entry = pcall(F16LT.Runway.getRunwaysForAirbase, airbase)
        if ok and entry and type(entry.runways) == "table" then
            local rows = {}
            for _, runway in pairs(entry.runways) do
                runway.source = "F16LT_API"
                rows[#rows + 1] = runway
            end
            return rows
        end
    end

    local okName, airbaseName = pcall(airbase.getName, airbase)
    if not okName or not airbaseName then
        return {}
    end
    local method = airbase.getRunways or (Airbase and Airbase.getRunways)
    if type(method) ~= "function" then
        return {}
    end
    local okRaw, raw = pcall(method, airbase)
    if not okRaw or type(raw) ~= "table" then
        return {}
    end
    local rows = {}
    for _, runway in pairs(raw) do
        local length = tonumber(runway.length) or 0
        local width = tonumber(runway.width) or 0
        local course = tonumber(runway.course)
        local center = runway.position
        if length >= 900 and width > 0 and course and center and center.x and center.z then
            local heading = norm360(math.deg(-course))
            local name = tostring(runway.Name or runway.name or string.format(
                "%02d",
                math.floor(heading / 10)
            ))
            local designator = tonumber(string.match(name, "^%s*(%d+)"))
            if designator and math.abs(angleDiff(heading, designator * 10)) > 60 then
                heading = norm360(heading - 180)
            end
            rows[#rows + 1] = genericDirectionalRunway(
                tostring(airbaseName), name, heading, center, length, width
            )
            rows[#rows + 1] = genericDirectionalRunway(
                tostring(airbaseName), reciprocalName(name), heading + 180,
                center, length, width
            )
        end
    end
    return rows
end

local function playerPoint(wantedPlayerName)
    if not coalition or type(coalition.getPlayers) ~= "function" or not coalition.side then
        return nil
    end
    for _, side in ipairs({ coalition.side.BLUE, coalition.side.RED, coalition.side.NEUTRAL }) do
        local ok, units = pcall(coalition.getPlayers, side)
        if ok and type(units) == "table" then
            for _, unit in pairs(units) do
                local okName, name = pcall(unit.getPlayerName, unit)
                if okName and tostring(name or "") == tostring(wantedPlayerName or "") then
                    local okPoint, point = pcall(unit.getPoint, unit)
                    if okPoint then
                        local okAir, inAir = pcall(unit.inAir, unit)
                        if okAir and type(inAir) == "boolean" then
                            return point, inAir
                        end
                        return point
                    end
                end
            end
        end
    end
    return nil
end

local function refreshCatalog(point)
    if not point then
        Catalog.rows = {}
        Catalog.source = "no ownship point"
        return Catalog
    end
    local now = timer and type(timer.getTime) == "function" and timer.getTime() or 0
    if Catalog.point and now - Catalog.generated_t < 5
        and distance2D(Catalog.point, point) < 10 * 1852
    then
        return Catalog
    end
    local bases, source = allAirbases()
    local rows = {}
    for _, airbase in pairs(bases) do
        for _, runway in pairs(runwaysForAirbase(airbase, source)) do
            if runway.threshold and runway.threshold.x and runway.threshold.z then
                runway.distance_m = distance2D(runway.threshold, point)
                rows[#rows + 1] = runway
            end
        end
    end
    table.sort(rows, function(left, right)
        if left.distance_m == right.distance_m then
            return tostring(left.airbase) .. tostring(left.name)
                < tostring(right.airbase) .. tostring(right.name)
        end
        return left.distance_m < right.distance_m
    end)
    while #rows > 12 do
        table.remove(rows)
    end
    -- Sampled here, not per relay: trainer runway tables are shared, so wind
    -- is kept beside the rows rather than written into them.
    local winds = {}
    for index, runway in ipairs(rows) do
        winds[index] = windAt(runway) or false
    end
    Catalog.rows = rows
    Catalog.winds = winds
    Catalog.generated_t = now
    Catalog.point = { x = point.x, y = point.y, z = point.z }
    Catalog.source = source
    return Catalog
end

local function encode(value)
    if value == nil then
        return ""
    end
    local text = tostring(value)
    text = string.gsub(text, "%%", "%%25")
    text = string.gsub(text, "|", "%%7C")
    text = string.gsub(text, "\r", "%%0D")
    text = string.gsub(text, "\n", "%%0A")
    return text
end

local function rowComponent(value)
    local text = tostring(value or "")
    text = string.gsub(text, "%%", "%%25")
    text = string.gsub(text, ",", "%%2C")
    return text
end

-- Twelve geometry columns (unchanged since v5), then wind north/east in m/s,
-- then the highest pattern-area terrain left and right of the landing
-- direction in m MSL.
local function runwayRow(runway, wind, source)
    local terrain = patternTerrain(runway)
    return table.concat({
        rowComponent(runway.airbase),
        rowComponent(runway.name),
        rowComponent(runway.heading_deg),
        rowComponent(runway.width_m),
        rowComponent(runway.usableLength_m or runway.length_m),
        rowComponent(runway.length_m),
        rowComponent(runway.thresholdOffset_m or 0),
        rowComponent(runway.threshold and runway.threshold.x),
        rowComponent(runway.thresholdElev_m),
        rowComponent(runway.threshold and runway.threshold.z),
        rowComponent(runway.endElev_m),
        rowComponent(runway.source or source),
        rowComponent(wind and wind.x),
        rowComponent(wind and wind.z),
        rowComponent(terrain.left),
        rowComponent(terrain.right),
    }, ",")
end

local function emitDirectory()
    if type(env) ~= "table" or type(env.info) ~= "function" then
        return
    end
    local now = timer and type(timer.getTime) == "function" and timer.getTime() or 0
    if now - Directory.emitted_t < DIRECTORY_PERIOD_S then
        return
    end
    Directory.emitted_t = now
    Directory.generation = Directory.generation + 1
    -- Geometry is built once per mission (two terrain lookups per direction);
    -- later emissions only resample wind, keeping the frame cost small.
    if not Directory.rows then
        local bases, source = allAirbases()
        local built = {}
        for _, airbase in pairs(bases) do
            for _, runway in pairs(runwaysForAirbase(airbase, source)) do
                if runway.threshold and runway.threshold.x and runway.threshold.z then
                    built[#built + 1] = runway
                end
            end
        end
        table.sort(built, function(left, right)
            return tostring(left.airbase) .. "|" .. tostring(left.name)
                < tostring(right.airbase) .. "|" .. tostring(right.name)
        end)
        Directory.rows = built
        Directory.source = source
    end
    local rows, source = Directory.rows, Directory.source
    local pages = math.max(1, math.ceil(#rows / DIRECTORY_PAGE_ROWS))
    local theatre = env.mission and env.mission.theatre or ""
    for page = 1, pages do
        local fields = {
            "generation=" .. Directory.generation,
            "page=" .. page,
            "pages=" .. pages,
            "count=" .. #rows,
            "source=" .. encode(source),
            "theatre=" .. encode(theatre),
            "emitted_t=" .. encode(now),
        }
        local first = (page - 1) * DIRECTORY_PAGE_ROWS + 1
        for index = first, math.min(#rows, page * DIRECTORY_PAGE_ROWS) do
            fields[#fields + 1] = "runway_" .. index .. "="
                .. encode(runwayRow(rows[index], windAt(rows[index]), source))
        end
        pcall(env.info, "DCS_AI_PILOT_DIRECTORY|" .. table.concat(fields, "|"), false)
    end
end

DCSAIPilotExternalState = function(wantedPlayerName)
    local fields = { "F16LTM1" }

    local function add(name, value)
        fields[#fields + 1] = tostring(name) .. "=" .. encode(value)
    end

    local function addBoolean(name, value)
        add(name, value and 1 or 0)
    end

    local function addRunwayCatalog(catalog)
        add("nearby_runway_count", #catalog.rows)
        add("nearby_runway_source", catalog.source)
        add("nearby_runway_generated_t", catalog.generated_t)
        for index, runway in ipairs(catalog.rows) do
            local wind = catalog.winds and catalog.winds[index] or nil
            add("nearby_runway_" .. tostring(index),
                runwayRow(runway, wind or nil, catalog.source))
        end
    end

    add("state_source", "F16LT external runtime hook dcs.log relay")
    if env and env.mission then
        add("theatre", env.mission.theatre)
    end

    local selected = nil
    local onlyPlayer = nil
    local count = 0
    if type(F16LT) == "table" and type(F16LT.Registry) == "table" then
        for _, candidate in pairs(F16LT.Registry.players or {}) do
            count = count + 1
            onlyPlayer = candidate
            if tostring(candidate.playerName or "") == tostring(wantedPlayerName or "") then
                selected = candidate
            end
        end
    end
    if not selected and count == 1 then
        selected = onlyPlayer
    end

    local sample = selected and selected.lastSample or nil
    local livePoint, ownshipInAir = playerPoint(wantedPlayerName)
    local point = (sample and sample.p) or livePoint
    addRunwayCatalog(refreshCatalog(point))
    if ownshipInAir ~= nil then
        addBoolean("ownship_in_air", ownshipInAir)
    end

    if type(F16LT) ~= "table" or type(F16LT.Registry) ~= "table" then
        add("active", 0)
        add("reason", "F16LT not loaded")
        return table.concat(fields, "|")
    end
    if not selected then
        add("active", 0)
        add("version", F16LT.VERSION)
        add("reason", "local pilot not registered")
        return table.concat(fields, "|")
    end

    local pass = selected.pass
    local runway = selected.runway
        or (selected.circuit and selected.circuit.runway)
        or (pass and pass.runway)

    add("active", 1)
    add("version", F16LT.VERSION)
    add("player", selected.playerName)
    add("unit", selected.unitName)
    add("unit_type", selected.unitType)
    add("phase", selected.phase)
    add("phase_entered", selected.phaseEntered_t)
    add("profile", selected.profile)
    add("arm_dwell", selected.arm and selected.arm.dwell_s)

    if runway then
        add("runway_airbase", runway.airbase)
        add("runway_name", runway.name)
        add("runway_heading", runway.heading_deg)
        add("runway_width", runway.width_m)
        add("runway_length", runway.usableLength_m or runway.length_m)
        add("runway_raw_length", runway.length_m)
        add("runway_threshold_offset", runway.thresholdOffset_m)
        add("runway_threshold_x", runway.threshold and runway.threshold.x)
        add("runway_threshold_z", runway.threshold and runway.threshold.z)
        add("runway_threshold_elevation", runway.thresholdElev_m)
        add("runway_end_elevation", runway.endElev_m)
    end

    if sample then
        add("sample_t", sample.t)
        add("sample_x", sample.p and sample.p.x)
        add("sample_y", sample.p and sample.p.y)
        add("sample_z", sample.p and sample.p.z)
        add("sample_heading", sample.heading_deg)
        add("sample_pitch", sample.pitch_deg)
        add("sample_bank", sample.bank_deg)
        add("sample_vx", sample.vel and sample.vel.x)
        add("sample_vy", sample.vel and sample.vel.y)
        add("sample_vz", sample.vel and sample.vel.z)
        add("sample_cas", sample.cas_kt)
        add("sample_tas", sample.tas_kt)
        add("sample_mach", sample.mach)
        add("sample_vs", sample.vs_fpm)
        add("sample_aoa", sample.aoa_deg)
        add("sample_agl", sample.agl_m)
        add("sample_g", sample.gEstimate)
        addBoolean("sample_gear_down", sample.gearDown == true)
    end

    if pass then
        add("break_entry_cas", pass.breakEntryCas_kt)
        add("final_overshoot", pass.maxFinalOvershoot_m)
        add("landing_weight", pass.estimatedLandingWeight_lb)
        add("landing_weight_source_phase", pass.landingWeightSourcePhase)
        local touchdown = pass.touchdown
        if touchdown then
            add("touchdown_t", touchdown.t)
            add("touchdown_tdz", touchdown.tdz_ft)
            add("touchdown_sink", touchdown.sink_fpm)
            add("touchdown_centerline", touchdown.centerline_ft)
            add("touchdown_drift", touchdown.drift_kt)
            add("touchdown_aoa", touchdown.aoa_deg)
            add("touchdown_bank", touchdown.bank_deg)
            add("touchdown_cas", touchdown.cas_kt)
        end
    end

    return table.concat(fields, "|")
end

DCSAIPilotExternalRelay = function(wantedPlayerName)
    local packet = DCSAIPilotExternalState(wantedPlayerName)
    if type(packet) ~= "string" or type(env) ~= "table"
        or type(env.info) ~= "function"
    then
        return false
    end
    if string.sub(packet, 1, 8) == "F16LTM1|" then
        packet = string.sub(packet, 9)
    end
    local ok = pcall(env.info, "DCS_AI_PILOT_STATE|" .. packet, false)
    pcall(emitDirectory)
    return ok
end
return "DCS_AI_PILOT_BRIDGE_READY"
]=]

local function luaQuote(value)
    return string.format("%q", tostring(value or ""))
end

local function reportBridgeError(reason)
    local message = tostring(reason or "bridge unavailable")
    if message == "" then
        message = "mission bridge returned an empty error"
    end
    if message ~= PilotHook.lastReportedError then
        hookLog(log and (log.WARNING or log.ERROR), "mission bridge inactive: " .. message)
        PilotHook.lastReportedError = message
    end
    return message
end

local function stateDispatch(stateName, code)
    if not net or type(net.dostring_in) ~= "function" then
        return false, "net.dostring_in unavailable"
    end
    local ok, result = pcall(net.dostring_in, stateName, code)
    if not ok then
        return false, tostring(result)
    end
    -- Some current DCS builds execute the trusted local code but discard its
    -- return value as ``"", false``.  A successful pcall therefore means only
    -- that dispatch was attempted; correctness is proven by the structured
    -- mission-side log line, never by this cross-state return value.
    return true, nil
end

local function missionScriptDispatch(code)
    -- Prefer the supported direct bridge when this build exposes it.
    if type(a_do_script) == "function" then
        local ok, result = pcall(a_do_script, code)
        if not ok then
            return false, tostring(result)
        end
        return true, nil
    end

    -- The autoexec permission named "mission" grants the historical internal
    -- target "scripting". Dispatch the idempotent code there and also try the
    -- older mission/a_do_script wrapper. Duplicates are safe, while attempting
    -- both covers builds that expose only one path and discard all returns.
    local scriptingAttempted, scriptingError = stateDispatch("scripting", code)
    local wrapper = table.concat({
        "if type(a_do_script) == 'function' then a_do_script(",
        luaQuote(code),
        ") end",
    })
    local missionAttempted, missionError = stateDispatch("mission", wrapper)
    if scriptingAttempted or missionAttempted then
        return true, nil
    end
    return false, string.format(
        "scripting path: %s; mission path: %s",
        tostring(scriptingError),
        tostring(missionError)
    )
end

local function installBridge()
    -- Stage indexed chunks so duplicate dispatch through two compatibility
    -- paths cannot append or corrupt the source. No return value is required.
    local stagingName = "__DCSAIPilotBridgeChunks"
    local chunkSize = 1500
    local chunkIndex = 0
    local offset = 1
    local initialized, initError = missionScriptDispatch(stagingName .. "={}")
    if not initialized then
        return false, initError
    end
    while offset <= #BRIDGE_SOURCE do
        chunkIndex = chunkIndex + 1
        local sourceChunk = string.sub(BRIDGE_SOURCE, offset, offset + chunkSize - 1)
        local assignment = string.format(
            "%s[%d]=%s",
            stagingName,
            chunkIndex,
            luaQuote(sourceChunk)
        )
        local dispatched, err = missionScriptDispatch(assignment)
        if not dispatched then
            return false, err or (
                "bridge staging could not dispatch byte " .. tostring(offset)
            )
        end
        offset = offset + chunkSize
    end

    local activate = table.concat({
        "local source=table.concat(", stagingName, " or {});",
        stagingName, "=nil;",
        "local compiler=loadstring or load;",
        "if type(compiler)=='function' then ",
        "local chunk=compiler(source);if chunk then pcall(chunk) end end",
    })
    local dispatched, err = missionScriptDispatch(activate)
    if not dispatched then
        return false, err
    end
    if not PilotHook.bridgeDispatched then
        hookLog(log and log.INFO, "return-free F16LT runtime relay dispatched")
    end
    PilotHook.bridgeDispatched = true
    PilotHook.lastError = nil
    PilotHook.lastReportedError = nil
    return true, nil
end

local function send(packet)
    if not udp or type(packet) ~= "string" then
        return
    end
    pcall(udp.sendto, udp, packet, PilotHook.host, PilotHook.port)
end

local function inactive(reason)
    PilotHook.sequence = PilotHook.sequence + 1
    local safeReason = tostring(reason or "inactive")
    safeReason = string.gsub(safeReason, "%%", "%%25")
    safeReason = string.gsub(safeReason, "|", "%%7C")
    send(string.format(
        "F16LTM1|active=0|sequence=%d|reason=%s",
        PilotHook.sequence,
        safeReason
    ))
end

local function localPlayerName()
    if not net or type(net.get_my_player_id) ~= "function" then
        return ""
    end
    local okId, playerId = pcall(net.get_my_player_id)
    if not okId or playerId == nil then
        return ""
    end
    local okName, name = pcall(net.get_player_info, playerId, "name")
    return okName and name or ""
end

local function pollTrainer()
    local code = table.concat({
        "if type(DCSAIPilotExternalRelay)=='function' then ",
        "DCSAIPilotExternalRelay(", luaQuote(localPlayerName()), ") end",
    })
    local dispatched, err = missionScriptDispatch(code)
    if not dispatched then
        PilotHook.lastError = err or "mission relay dispatch unavailable"
        inactive(reportBridgeError(PilotHook.lastError))
    end
end

local function restartInstallSchedule()
    PilotHook.installAttempt = 0
    PilotHook.installAnchor_t = nil
    PilotHook.nextInstall_t = 0
end

function PilotHook.onMissionLoadEnd()
    PilotHook.bridgeDispatched = false
    PilotHook.nextPoll_t = 0
    restartInstallSchedule()
end

function PilotHook.onSimulationFrame()
    local now = DCS and DCS.getRealTime and DCS.getRealTime() or 0
    if PilotHook.installAnchor_t == nil then
        PilotHook.installAnchor_t = now
    end
    if now >= PilotHook.nextInstall_t then
        local installed, err = installBridge()
        if not installed then
            PilotHook.lastError = err or "mission relay injection unavailable"
            reportBridgeError(PilotHook.lastError)
        end
        PilotHook.installAttempt = PilotHook.installAttempt + 1
        local offset = PilotHook.installSchedule_s[PilotHook.installAttempt + 1]
        PilotHook.nextInstall_t = offset and (PilotHook.installAnchor_t + offset)
            or (now + PilotHook.refreshPeriod_s)
    end
    if now < PilotHook.nextPoll_t then
        return
    end
    PilotHook.nextPoll_t = now + PilotHook.period_s
    pollTrainer()
end

function PilotHook.onPlayerChangeSlot(id)
    if not net or id == net.get_my_player_id() then
        PilotHook.nextPoll_t = 0
        restartInstallSchedule()
    end
end

function PilotHook.onSimulationStop()
    inactive("simulation stopped")
    PilotHook.bridgeDispatched = false
end

if DCS and type(DCS.setUserCallbacks) == "function" then
    DCS.setUserCallbacks(PilotHook)
    hookLog(log and log.INFO, "no-.miz runtime synchronization hook loaded")
    if not udp then
        hookLog(log and log.WARNING, "LuaSocket unavailable; log relay remains enabled")
    end
end
