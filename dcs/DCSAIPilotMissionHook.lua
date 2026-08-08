-- DCSAIPilotMissionHook v1
-- Copies the authoritative F16LT player/runway/phase state to the AI pilot.

local PilotHook = {
    host = "127.0.0.1",
    port = 34390,
    period_s = 0.10,
    nextPoll_t = 0,
    sequence = 0,
    bridgeInstalled = false,
    lastError = nil,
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
DCSAIPilotExternalState = function(wantedPlayerName)
    local fields = { "F16LTM1" }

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

    local function add(name, value)
        fields[#fields + 1] = tostring(name) .. "=" .. encode(value)
    end

    local function addBoolean(name, value)
        add(name, value and 1 or 0)
    end

    if type(F16LT) ~= "table" or type(F16LT.Registry) ~= "table" then
        add("active", 0)
        add("reason", "F16LT not loaded")
        return table.concat(fields, "|")
    end

    local selected = nil
    local onlyPlayer = nil
    local count = 0
    for _, candidate in pairs(F16LT.Registry.players or {}) do
        count = count + 1
        onlyPlayer = candidate
        if tostring(candidate.playerName or "") == tostring(wantedPlayerName or "") then
            selected = candidate
        end
    end
    if not selected and count == 1 then
        selected = onlyPlayer
    end
    if not selected then
        add("active", 0)
        add("version", F16LT.VERSION)
        add("reason", "local pilot not registered")
        return table.concat(fields, "|")
    end

    local sample = selected.lastSample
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
        add("runway_threshold_x", runway.threshold and runway.threshold.x)
        add("runway_threshold_z", runway.threshold and runway.threshold.z)
        add("runway_threshold_elevation", runway.thresholdElev_m)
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
return "DCS_AI_PILOT_BRIDGE_READY"
]=]

local function luaQuote(value)
    return string.format("%q", tostring(value or ""))
end

local function stateCall(stateName, code)
    if not net or type(net.dostring_in) ~= "function" then
        return nil, "net.dostring_in unavailable"
    end
    local ok, result, success = pcall(net.dostring_in, stateName, code)
    if not ok then
        return nil, tostring(result)
    end
    if success == false then
        return nil, tostring(result)
    end
    if type(result) ~= "string" then
        return nil, "scripting query returned no string"
    end
    return result, nil
end

local function missionScriptCall(code)
    if type(a_do_script) == "function" then
        local ok, result = pcall(a_do_script, code)
        if not ok then
            return nil, tostring(result)
        end
        if type(result) ~= "string" then
            return nil, "a_do_script returned no string"
        end
        return result, nil
    end
    local wrapper = table.concat({
        "if type(a_do_script) ~= 'function' then ",
        "return 'DCS_AI_PILOT_BRIDGE_ERROR:a_do_script unavailable' end ",
        "return a_do_script(",
        luaQuote(code),
        ")",
    })
    return stateCall("mission", wrapper)
end

local function ensureBridge()
    if PilotHook.bridgeInstalled then
        return true
    end
    local result, err = missionScriptCall(BRIDGE_SOURCE)
    if result ~= "DCS_AI_PILOT_BRIDGE_READY" then
        PilotHook.lastError = err or tostring(result)
        return false
    end
    PilotHook.bridgeInstalled = true
    PilotHook.lastError = nil
    hookLog(log and log.INFO, "F16LT scripting bridge installed")
    return true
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
    if not ensureBridge() then
        inactive(PilotHook.lastError or "bridge unavailable")
        return
    end
    local code = "return DCSAIPilotExternalState(" .. luaQuote(localPlayerName()) .. ")"
    local packet, err = missionScriptCall(code)
    if not packet or string.sub(packet, 1, 8) ~= "F16LTM1|" then
        PilotHook.bridgeInstalled = false
        inactive(err or "trainer query failed")
        return
    end
    PilotHook.sequence = PilotHook.sequence + 1
    send(packet .. "|sequence=" .. tostring(PilotHook.sequence))
end

function PilotHook.onMissionLoadEnd()
    PilotHook.bridgeInstalled = false
    PilotHook.nextPoll_t = 0
end

function PilotHook.onSimulationFrame()
    local now = DCS and DCS.getRealTime and DCS.getRealTime() or 0
    if now < PilotHook.nextPoll_t then
        return
    end
    PilotHook.nextPoll_t = now + PilotHook.period_s
    pollTrainer()
end

function PilotHook.onPlayerChangeSlot(id)
    if not net or id == net.get_my_player_id() then
        PilotHook.nextPoll_t = 0
    end
end

function PilotHook.onSimulationStop()
    inactive("simulation stopped")
    PilotHook.bridgeInstalled = false
end

if not udp then
    hookLog(log and log.ERROR, "LuaSocket unavailable; mission synchronization disabled")
elseif DCS and type(DCS.setUserCallbacks) == "function" then
    DCS.setUserCallbacks(PilotHook)
    hookLog(log and log.INFO, "mission synchronization hook loaded")
end
