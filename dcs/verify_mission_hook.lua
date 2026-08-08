-- Mocked DCS runtime verification for DCSAIPilotMissionHook.lua.

local hookPath = assert(arg[1], "hook path required")
local sent = {}
local callbacks = nil
local realTime = 10.0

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
local missionCalls = 0
local aDoScriptCalls = 0

missionStateEnvironment.a_do_script = function(source)
    aDoScriptCalls = aDoScriptCalls + 1
    local chunk, compileError = compileIn(source, missionScriptEnvironment)
    if not chunk then error(compileError) end
    return chunk()
end
a_do_script = missionStateEnvironment.a_do_script

net = {
    get_my_player_id = function() return 7 end,
    get_player_info = function(playerId, field)
        assert(playerId == 7 and field == "name")
        return "Test|Pilot"
    end,
    dostring_in = function(state, source)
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
                    usableLength_m = 3200.0,
                    threshold = { x = -215000.5, z = 67500.25 },
                    thresholdElev_m = 16.4,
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

assert(#sent == 1, "expected one mission-state packet")
local first = sent[1]
assert(first.host == "127.0.0.1" and first.port == 34390, "wrong UDP destination")
assert(string.sub(first.payload, 1, 8) == "F16LTM1|", "wrong protocol prefix")
assert(string.find(first.payload, "|active=1", 1, true), "trainer was not active")
assert(string.find(first.payload, "|player=Test%7CPilot", 1, true), "player was not encoded")
assert(string.find(first.payload, "|phase=FINAL_TURN", 1, true), "phase missing")
assert(string.find(first.payload, "|runway_name=31L", 1, true), "runway missing")
assert(string.find(first.payload, "|sample_cas=168", 1, true), "sample missing")
assert(string.find(first.payload, "|touchdown_tdz=1000", 1, true), "pass state missing")
assert(string.find(first.payload, "|sequence=1", 1, true), "sequence missing")
assert(missionCalls == 0, "direct a_do_script path was not preferred")
assert(aDoScriptCalls >= 2, "mission scripting environment was not queried")
assert(F16LT == nil, "test leaked F16LT into the user-hook environment")

callbacks.onSimulationFrame()
assert(#sent == 1, "poll rate limit did not hold")

realTime = 10.2
missionScriptEnvironment.F16LT = nil
callbacks.onSimulationFrame()
assert(#sent == 2, "inactive heartbeat missing")
assert(string.find(sent[2].payload, "|active=0", 1, true), "inactive state missing")
assert(string.find(sent[2].payload, "|reason=F16LT not loaded", 1, true), "reason missing")

print("PASS DCS AI Pilot mission hook mock runtime")
