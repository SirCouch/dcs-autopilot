-- Mocked DCS runtime verification for DCSAIPilotMissionHook.lua.

local hookPath = assert(arg[1], "hook path required")
-- Optional: write every logged line as dcs.log text for the Python parity test.
local fixturePath = arg[2]
local loggedLines = {}
local sent = {}
local relayLines = {}
local directoryLines = {}
local surfaceLines = {}
local missionTime = 0.0
local callbacks = nil
local realTime = 10.0
local ownshipInAir = true
local ownshipPoint = { x = -216000.0, y = 180.0, z = -168000.0 }

package.loaded["socket"] = nil
package.preload["socket"] = function()
    return {
        udp = function()
            local client = {}
            function client:settimeout(_seconds) return true end
            function client:sendto(payload, host, port)
                sent[#sent + 1] = { payload = payload, host = host, port = port }
                return #payload
            end
            return client
        end,
    }
end

log = { INFO = "INFO", ERROR = "ERROR", write = function() return true end }
DCS = {
    getRealTime = function() return realTime end,
    setUserCallbacks = function(value) callbacks = value end,
}

local function compileIn(source, environment)
    local chunk, compileError
    if loadstring and setfenv then
        chunk, compileError = loadstring(source)
        if chunk then setfenv(chunk, environment) end
    else
        chunk, compileError = load(source, "mock DCS state", "t", environment)
    end
    return chunk, compileError
end

local missionScriptEnvironment = setmetatable({}, { __index = _G })
local missionStateEnvironment = setmetatable({}, { __index = _G })
missionScriptEnvironment.loadstring = function(source)
    return compileIn(source, missionScriptEnvironment)
end
missionScriptEnvironment.env = {
    mission = { theatre = "PersianGulf" },
    info = function(message, _showMessageBox)
        loggedLines[#loggedLines + 1] = message
        if string.sub(message, 1, 23) == "DCS_AI_PILOT_DIRECTORY|" then
            directoryLines[#directoryLines + 1] = message
        elseif string.sub(message, 1, 29) == "DCS_AI_PILOT_AIRFIELD_SURFACE" then
            surfaceLines[#surfaceLines + 1] = message
        else
            relayLines[#relayLines + 1] = message
        end
    end,
}
missionScriptEnvironment.timer = {
    getTime = function() return missionTime end,
}
-- World-frame wind velocity (toward south-east here); tostring-stable values.
missionScriptEnvironment.atmosphere = {
    getWind = function(_point) return { x = -5.5, y = 0.0, z = 2.25 } end,
}
missionScriptEnvironment.land = {
    SurfaceType = { LAND = 1, SHALLOW_WATER = 2, WATER = 3, ROAD = 4, RUNWAY = 5 },
    getSurfaceType = function(point)
        if math.abs(point.x - (-210000.0)) < 2200 and math.abs(point.y - (-174000.0)) < 2200 then
            return 5
        end
        return 1
    end,
    getHeight = function(point)
        -- A 900.5 m ridge just south of Far Field 01 (north 120000, east 300000).
        if point.x > 110000 and point.x < 119500 and math.abs(point.y - 300000) < 6000 then
            return 900.5
        end
        -- A 650.5 m peak east of Far Field 02 (north 140000, east 300000):
        -- clear of pattern abeam samples (0.7 NM = 1296 m), inside departure of 09
        -- and arrival of 27.
        if math.abs(point.x - 140000) < 1000 and point.y > 303500 and point.y < 312000 then
            return 650.5
        end
        -- A 480.5 m mesa north of Twin Field's northern parallel runway 13.
        if point.x > 251200 and point.x < 254500 and math.abs(point.y - 300000) < 6000 then
            return 480.5
        end
        return 15.0 + (point.x + point.y) * 0.000001
    end,
}
local testAirbase = {
    getName = function() return "Al Dhafra, AFB" end,
    getPoint = function() return { x = -210000.0, y = 16.0, z = -174000.0 } end,
    getParking = function()
        return {
            { Term_Index = 12, Term_Type = 72, vTerminalPos = { x = -210200.0, y = 16.0, z = -174400.0 } },
        }
    end,
    getRunways = function()
        return {
            {
                Name = "13L",
                course = -math.rad(128.0),
                length = 3660.0,
                width = 46.0,
                position = { x = -210000.0, y = 16.0, z = -174000.0 },
            },
        }
    end,
}
-- Fourteen distant single-runway fields: the nearest-12 state drops most of
-- them, so only the paged directory can offer every airfield on the map.
local allTestAirbases = { testAirbase }
for index = 1, 14 do
    local north = 100000.0 + index * 20000.0
    allTestAirbases[#allTestAirbases + 1] = {
        getName = function() return string.format("Far Field %02d", index) end,
        getPoint = function() return { x = north, y = 500.0, z = 300000.0 } end,
        getRunways = function()
            return {
                {
                    Name = "09",
                    course = -math.rad(90.0),
                    length = 2500.0,
                    width = 45.0,
                    position = { x = north, y = 500.0, z = 300000.0 },
                },
            }
        end,
    }
end
missionScriptEnvironment.world = {
    getAirbases = function() return allTestAirbases end,
}
missionScriptEnvironment.coalition = {
    side = { NEUTRAL = 0, RED = 1, BLUE = 2 },
    getAirbases = function() return allTestAirbases end,
    getPlayers = function(side)
        if side ~= 2 then return {} end
        return {
            {
                getPlayerName = function() return "Test|Pilot" end,
                inAir = function() return ownshipInAir end,
                getPoint = function()
                    return ownshipPoint
                end,
            },
        }
    end,
}
local missionCalls = 0
local scriptingCalls = 0
local maximumCallLength = 0

-- Match the observed DCS build: no direct a_do_script in the user-hook or
-- outer mission state, while net.dostring_in("scripting", ...) executes the
-- code and then discards its return as the misleading pair "", false.
a_do_script = nil

net = {
    get_my_player_id = function() return 7 end,
    get_player_info = function(playerId, field)
        assert(playerId == 7 and field == "name")
        return "Test|Pilot"
    end,
    dostring_in = function(state, source)
        maximumCallLength = math.max(maximumCallLength, #source)
        if state == "scripting" then
            scriptingCalls = scriptingCalls + 1
            if #source > 4096 then return "", false end
            local chunk, compileError = compileIn(source, missionScriptEnvironment)
            if not chunk then return tostring(compileError), false end
            local ok = pcall(chunk)
            if not ok then return "", false end
            return "", false
        end
        assert(state == "mission")
        missionCalls = missionCalls + 1
        local chunk, compileError = compileIn(source, missionStateEnvironment)
        if not chunk then return tostring(compileError), false end
        local ok, result = pcall(chunk)
        if not ok then return tostring(result), false end
        return tostring(result), true
    end,
}

missionScriptEnvironment.F16LT = {
    VERSION = "0.3.0",
    Registry = {
        players = {
            Viper11 = {
                playerName = "Test|Pilot",
                unitName = "Viper11",
                unitType = "F-16C_50",
                phase = "FINAL_TURN",
                phaseEntered_t = 123.4,
                profile = "OVERHEAD",
                arm = { dwell_s = 5.0 },
                runway = {
                    airbase = "Al Dhafra",
                    name = "31L",
                    heading_deg = 310.25,
                    width_m = 45.0,
                    length_m = 3250.0,
                    usableLength_m = 3200.0,
                    thresholdOffset_m = 50.0,
                    threshold = { x = -215000.5, z = 67500.25 },
                    thresholdElev_m = 16.4,
                    endElev_m = 18.2,
                },
                lastSample = {
                    t = 130.0,
                    p = { x = -216000.0, y = 180.0, z = 68000.0 },
                    vel = { x = 61.0, y = -3.2, z = -44.0 },
                    heading_deg = 290.0,
                    pitch_deg = 4.0,
                    bank_deg = 44.5,
                    cas_kt = 168.0,
                    tas_kt = 176.0,
                    mach = 0.28,
                    vs_fpm = -630.0,
                    aoa_deg = 11.2,
                    agl_m = 165.0,
                    gEstimate = 1.20,
                    gearDown = true,
                },
                pass = {
                    breakEntryCas_kt = 345.0,
                    maxFinalOvershoot_m = 7.5,
                    estimatedLandingWeight_lb = 28750.0,
                    landingWeightSourcePhase = "Downwind",
                    touchdown = {
                        t = 140.0,
                        tdz_ft = 1000.0,
                        sink_fpm = 90.0,
                        centerline_ft = 1.0,
                        drift_kt = 0.3,
                        aoa_deg = 13.0,
                        bank_deg = 0.2,
                        cas_kt = 142.0,
                    },
                },
            },
        },
    },
}

assert(loadfile(hookPath))()
assert(callbacks, "hook did not register DCS callbacks")
callbacks.onMissionLoadEnd()
callbacks.onSimulationFrame()

assert(#sent == 0, "return-free relay should not duplicate active state over UDP")
assert(#relayLines == 1, "expected one structured mission log relay")
local first = relayLines[1]
assert(
    string.sub(first, 1, 19) == "DCS_AI_PILOT_STATE|",
    "wrong structured-log prefix: " .. tostring(first)
)
assert(
    string.find(first, "|active=1", 1, true),
    "trainer was not active: " .. first
)
assert(string.find(first, "state_source=F16LT external runtime hook dcs.log relay", 1, true))
assert(string.find(first, "|player=Test%7CPilot", 1, true), "player was not encoded")
assert(string.find(first, "|phase=FINAL_TURN", 1, true), "phase missing")
assert(string.find(first, "|theatre=PersianGulf", 1, true), "theatre missing")
assert(string.find(first, "|ownship_in_air=1", 1, true), "airborne observation missing")
assert(string.find(first, "|runway_name=31L", 1, true), "runway missing")
assert(string.find(first, "|runway_raw_length=3250", 1, true), "raw length missing")
assert(string.find(first, "|runway_end_elevation=18.2", 1, true), "end elevation missing")
assert(string.find(first, "|sample_cas=168", 1, true), "sample missing")
assert(string.find(first, "|landing_weight=28750", 1, true), "landing weight missing")
assert(string.find(first, "|touchdown_tdz=1000", 1, true), "pass state missing")
assert(string.find(first, "|nearby_runway_count=12", 1, true), "catalog not capped at 12")
assert(string.find(first, "|nearby_runway_source=DCS_API", 1, true), "catalog source missing")
assert(
    string.find(first, "Al Dhafra%252C AFB,13L,128", 1, true),
    "catalog row missing inner/outer encoding: " .. first
)
assert(string.find(first, ",DCS_API,-5.5,2.25", 1, true), "nearby row wind missing: " .. first)

-- Directory: every runway direction on the map, 12 rows per page.
assert(#directoryLines == 3, "expected 3 directory pages, got " .. #directoryLines)
for page, line in ipairs(directoryLines) do
    assert(string.find(line, "|generation=1|page=" .. page .. "|pages=3|count=30|", 1, true),
        "directory page header wrong: " .. line)
end
local directoryText = table.concat(directoryLines, " ")
assert(string.find(directoryText, "|runway_30=", 1, true), "last directory row missing")
assert(not string.find(directoryText, "|runway_31=", 1, true), "directory row overflow")
assert(string.find(directoryText, "Far Field 14,09,90", 1, true), "distant field missing")
assert(string.find(directoryText, "Far Field 14,27,270", 1, true), "reciprocal missing")
assert(string.find(directoryText, ",DCS_API,-5.5,2.25", 1, true), "directory wind missing")
-- Pattern terrain: runway 09 lands east, so the southern ridge is on its right
-- and on the left of the reciprocal 27. Far Field 02 has a 650.5 m eastern peak
-- on the departure corridor of 09 and the arrival corridor of 27.
assert(string.find(directoryText, "Far Field 01,09,90[^|]-,DCS_API,%-5%.5,2%.25,15%.[%d]+,900%.5"),
    "right-side pattern terrain missing: " .. directoryText)
assert(string.find(directoryText, "Far Field 01,27,270[^|]-,DCS_API,%-5%.5,2%.25,900%.5,15%.[%d]+"),
    "left-side pattern terrain missing: " .. directoryText)
assert(string.find(directoryText, "Far Field 02,09,90[^|]-,DCS_API,%-5%.5,2%.25,15%.[%d]+,15%.[%d]+,15%.[%d]+,650%.5"),
    "departure corridor terrain missing on Far Field 02 09: " .. directoryText)
assert(string.find(directoryText, "Far Field 02,27,270[^|]-,DCS_API,%-5%.5,2%.25,15%.[%d]+,15%.[%d]+,650%.5,15%.[%d]+"),
    "arrival corridor terrain missing on Far Field 02 27: " .. directoryText)

-- Parallel-runway terrain cache isolation: two parallel strips with identical
-- name "13" separated by 2 km must not collide in TerrainCache.
local twinBase = {
    getName = function() return "Twin Field" end,
    getPoint = function() return { x = 250000.0, y = 20.0, z = 300000.0 } end,
    getRunways = function()
        return {
            {
                Name = "13",
                course = -math.rad(90.0),
                length = 3000.0,
                width = 45.0,
                position = { x = 248000.0, y = 20.0, z = 300000.0 },
            },
            {
                Name = "13",
                course = -math.rad(90.0),
                length = 3000.0,
                width = 45.0,
                position = { x = 250000.0, y = 20.0, z = 300000.0 },
            },
        }
    end,
}
local prevBases = allTestAirbases
allTestAirbases = { twinBase }
missionScriptEnvironment.DCSAIPilotRunwayDirectory.rows = nil
missionScriptEnvironment.DCSAIPilotRunwayDirectory.emitted_t = -1e9
missionScriptEnvironment.DCSAIPilotExternalRelay("Test|Pilot")
local twinLine = directoryLines[#directoryLines]
assert(string.find(twinLine, "Twin Field,13,90[^|]-,248000[^|]-,DCS_API,%-5%.5,2%.25,15%.[%d]+,15%.[%d]+"),
    "southern parallel 13 should not inherit northern mesa: " .. twinLine)
assert(string.find(twinLine, "Twin Field,13,90[^|]-,250000[^|]-,DCS_API,%-5%.5,2%.25,480%.5,15%.[%d]+"),
    "northern parallel 13 missing its own left-side mesa: " .. twinLine)
allTestAirbases = prevBases
missionScriptEnvironment.DCSAIPilotRunwayDirectory.rows = nil
missionScriptEnvironment.DCSAIPilotRunwayDirectory.emitted_t = missionTime
-- Drop the extra twin directory line from the count assertions below.
table.remove(directoryLines)
table.remove(relayLines)
table.remove(loggedLines)
table.remove(loggedLines)
missionScriptEnvironment.DCSAIPilotRunwayDirectory.generation = 1
assert(scriptingCalls >= 2, "return-discarding scripting path was not exercised")
assert(missionCalls >= 1, "mission compatibility dispatch was not exercised")
assert(maximumCallLength < 4096, "bridge injection exceeded DCS's safe call size")
assert(F16LT == nil, "test leaked F16LT into the user-hook environment")

callbacks.onSimulationFrame()
assert(#relayLines == 1, "poll rate limit did not hold")

assert(#directoryLines == 3, "directory re-emitted inside its period")

realTime = 10.3
missionTime = 301.0
ownshipInAir = false
ownshipPoint = { x = -210200.0, y = 16.0, z = -174400.0 }
missionScriptEnvironment.F16LT = nil
assert(#surfaceLines == 0, "surface scan must not emit while airborne")
callbacks.onSimulationFrame()
assert(#relayLines == 2, "inactive structured relay missing")
assert(#directoryLines == 6, "directory not re-emitted after its period")
assert(string.find(directoryLines[4], "|generation=2|page=1|", 1, true), "generation missing")
assert(string.find(relayLines[2], "|active=0", 1, true), "inactive state missing")
assert(string.find(relayLines[2], "|ownship_in_air=0", 1, true), "ground contact missing")
assert(string.find(relayLines[2], "|reason=F16LT not loaded", 1, true), "reason missing")
assert(
    string.find(relayLines[2], "|nearby_runway_count=12", 1, true),
    "generic no-F16LT runway catalogue missing"
)
assert(#surfaceLines == 1, "expected one airfield surface scan while on ground, got " .. #surfaceLines)
assert(string.find(surfaceLines[1], '"schema":"DCSAI_SURFACE/1"', 1, true), surfaceLines[1])
assert(string.find(surfaceLines[1], '"airbase":"Al Dhafra, AFB"', 1, true), surfaceLines[1])
assert(string.find(surfaceLines[1], '"id":12,"type":72', 1, true), surfaceLines[1])
assert(string.find(surfaceLines[1], '"rle":"', 1, true), surfaceLines[1])

-- Relay installation runs on a short backoff after load/slot change and then
-- only every 120 s; repeated whole-source injection stalled native frames.
local installs = 0
local priorDostring = net.dostring_in
net.dostring_in = function(state, source)
    if state == "scripting" and source == "__DCSAIPilotBridgeChunks={}" then
        installs = installs + 1
    end
    return priorDostring(state, source)
end
callbacks.onMissionLoadEnd()
realTime = 100.0
callbacks.onSimulationFrame()
assert(installs == 1, "mission load did not install the relay immediately")
for _, t in ipairs({101.0, 102.0, 103.0, 105.0, 110.0, 120.0}) do
    realTime = t
    callbacks.onSimulationFrame()
end
assert(installs == 5, "backoff schedule 0/2/5/10/20 s not followed: " .. installs)
for t = 121, 239 do
    realTime = t
    callbacks.onSimulationFrame()
end
assert(installs == 5, "relay was re-injected inside the refresh period: " .. installs)
realTime = 240.0
callbacks.onSimulationFrame()
assert(installs == 6, "periodic refresh missing")
callbacks.onPlayerChangeSlot(7)
realTime = 240.5
callbacks.onSimulationFrame()
assert(installs == 7, "slot change did not restart the install schedule")
local relaysBefore = #relayLines
realTime = 241.0
callbacks.onSimulationFrame()
assert(#relayLines == relaysBefore + 1, "state relay polling stopped under the backoff")
net.dostring_in = priorDostring

if fixturePath then
    local file = assert(io.open(fixturePath, "w"))
    for _, line in ipairs(loggedLines) do
        file:write("2026-10-04 00:00:00.000 INFO    SCRIPTING (Main): ", line, string.char(10))
    end
    file:close()
end

print("PASS DCS AI Pilot mission hook mock runtime")
