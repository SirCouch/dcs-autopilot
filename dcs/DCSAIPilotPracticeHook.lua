-- DCSAIPilotPracticeHook v4
-- Offline mission lifecycle only. No axes, arbitrary Lua, mission paths, or re-arming.
-- v4 adds offline-only F-16C client slot switching (e.g. IQT-1 -> IQT-2).

local Hook = {}
local PREFIX = "DCSAIPRACTICE/2"
local tickets = {}
local ticketCounter = 0
local generation = 0
local loading = false
local resetState = "idle"
local resetError = ""
local resetMission = nil
local pauseAfterLoad = false
local resetDeadline = nil
local resetGeneration = nil
local restoreSlot = nil
local resumeDeadline = nil
local spawnRequested = false
local selectionRequested = false
local warmupUntil = nil
local slotSwitchTarget = nil
local slotSwitchStage = nil
local slotSwitchDeadline = nil
local slotDismissFrames = 0

package.path = package.path .. ";.\\LuaSocket\\?.lua;"
package.cpath = package.cpath .. ";.\\LuaSocket\\?.dll;"
local socketOk, socketModule = pcall(require, "socket")
local udp = socketOk and socketModule and socketModule.udp() or nil
if not udp then return end
udp:settimeout(0)
if not udp:setsockname("127.0.0.1", 34393) then
    udp:close()
    return
end

local function call(fn, ...)
    if type(fn) ~= "function" then return nil end
    local ok, value = pcall(fn, ...)
    if ok then return value end
    return nil
end

local function now()
    return call(DCS and DCS.getRealTime) or 0
end

local function offline()
    return DCS and call(DCS.isMultiplayer) == false
        and call(DCS.isServer) == true and call(DCS.isTrackPlaying) == false
end

local function mission()
    return call(DCS and DCS.getMissionFilename) or ""
end

local function playerUnit()
    local value = call(DCS and DCS.getPlayerUnit)
    if type(value) == "string" or type(value) == "number" then return tostring(value) end
    return ""
end

local function aircraftPresent()
    local ownship = call(Export and Export.LoGetSelfData)
    return type(ownship) == "table" and ownship.Name == "F-16C_50"
end

local function validSlot(unit)
    if unit == "" then return false end
    for _, coalition in ipairs({ "blue", "red" }) do
        local slots = call(DCS and DCS.getAvailableSlots, coalition)
        for _, slot in pairs(type(slots) == "table" and slots or {}) do
            if tostring(slot.unitId) == unit and slot.type == "F-16C_50" then return true end
        end
    end
    return false
end

local function failReset(message)
    resetState, resetError = "failed", message
    pauseAfterLoad, resetDeadline, resumeDeadline = false, nil, nil
    if offline() and type(DCS.setPause) == "function" then pcall(DCS.setPause, true) end
end

local function dismissFlightDialogs()
    -- Use the same hide actions as the native OK/Fly buttons. Calling Back
    -- would clear the selected slot; selecting/spawning alone leaves the
    -- modal dialogs covering the cockpit and intercepting normal input.
    local dismissed = {}
    for _, name in ipairs({ "ChoiceOfCoalitionDialog", "ChoiceOfRoleDialog", "BriefingDialog" }) do
        local dialog = package.loaded[name]
        if type(dialog) == "table" and call(dialog.getVisible) == true then
            local ok = type(dialog.hide) == "function" and pcall(dialog.hide)
            dismissed[#dismissed + 1] = name .. ":" .. tostring(ok)
            if not ok or call(dialog.getVisible) ~= false then return false end
        end
    end
    local mpRole = package.loaded["MultiplayerSelectRole"]
    if type(mpRole) == "table" then
        if type(mpRole.hideInSelectRoleMode) == "function" then pcall(mpRole.hideInSelectRoleMode) end
        if type(mpRole.hideAllDialogs) == "function" then pcall(mpRole.hideAllDialogs) end
        if type(mpRole.hide) == "function" then pcall(mpRole.hide) end
        dismissed[#dismissed + 1] = "MultiplayerSelectRole"
    end
    local legacyRole = package.loaded["mul_select_role"]
    if type(legacyRole) == "table" and type(legacyRole.show) == "function" then
        pcall(legacyRole.show, false)
        dismissed[#dismissed + 1] = "mul_select_role"
    end
    if #dismissed > 0 and log and type(log.write) == "function" then
        pcall(log.write, "DCS AI Pilot Practice Hook", log.INFO, "dismissed dialogs: " .. table.concat(dismissed, ","))
    end
    return true
end

local function escape(value)
    return (tostring(value):gsub("[%%|=\r\n]", function(character)
        return string.format("%%%02X", string.byte(character))
    end))
end

local function reply(id, host, port, ok, message, ticket)
    local packet = table.concat({
        PREFIX, id, "ok=" .. (ok and "1" or "0"),
        "generation=" .. tostring(generation),
        "paused=" .. (call(DCS and DCS.getPause) == true and "1" or "0"),
        "offline=" .. (offline() and "1" or "0"),
        "loading=" .. (loading and "1" or "0"),
        "reset_available=" .. (DCS and type(DCS.restartMission) == "function"
            and type(DCS.setPause) == "function" and "1" or "0"),
        "reset_state=" .. resetState,
        "player_unit=" .. escape(playerUnit()),
        "restore_unit=" .. escape(restoreSlot or ""),
        "aircraft_present=" .. (aircraftPresent() and "1" or "0"),
        "mission=" .. escape(mission()), "error=" .. escape(message or resetError),
        "ticket=" .. (ticket or ""),
    }, "|")
    udp:sendto(packet, host, port)
end

local function validToken(value)
    return type(value) == "string" and #value == 32 and value:match("^[0-9a-f]+$")
end

local function finishReset()
    if not pauseAfterLoad then return end
    if loading or not resetGeneration or generation <= resetGeneration then return end
    if not offline() then
        pauseAfterLoad = false
        resetState, resetError = "failed", "offline mission required after restart"
        return
    end
    if mission() ~= resetMission or not restoreSlot or not validSlot(restoreSlot) then
        failReset("the original F-16 slot is unavailable after restart")
        return
    end
    local ok, result = pcall(DCS.setPause, true)
    if not ok or result == false or call(DCS.getPause) ~= true then
        resetState, resetError = "failed", "DCS did not confirm pause after restart"
        pauseAfterLoad = false
        return
    end
    resetState, resetError = "ready", ""
    resetDeadline = nil
end

function Hook.onMissionLoadBegin()
    generation = generation + 1
    loading = true
    tickets = {}
    if resetState ~= "pending" then
        resetState, resetError = "idle", ""
        pauseAfterLoad, resetMission = false, nil
        restoreSlot, resumeDeadline = nil, nil
    end
end

function Hook.onMissionLoadEnd()
    loading = false
    finishReset()
end

function Hook.onSimulationStart()
    finishReset()
end

function Hook.onMissionLoadError(message)
    if resetState == "pending" then
        resetState, resetError = "failed", tostring(message or "mission load failed")
        pauseAfterLoad, resetDeadline = false, nil
    end
end

local function finishResume()
    if resetState ~= "resuming" then return end
    if not offline() or loading or mission() ~= resetMission
        or generation ~= resetGeneration + 1 or not validSlot(restoreSlot or "")
    then
        failReset("mission or F-16 slot changed while restoring the cockpit")
        return
    end
    if now() > resumeDeadline then
        failReset("DCS did not restore the F-16 cockpit within 10 seconds")
        return
    end
    -- Mission-start scripts initialize on model-time timers. Run the empty
    -- world first so a low airborne spawn does not descend while its runway
    -- feed is still loading. No aircraft or flight axes are created here.
    local modelTime = call(DCS.getModelTime)
    if type(modelTime) ~= "number" or modelTime < warmupUntil then return end
    if not selectionRequested then
        selectionRequested = true
        local ok, result = pcall(DCS.setPlayerUnit, restoreSlot)
        if not ok or result == false then
            failReset("DCS F-16 slot selection failed")
        end
        return
    end
    -- Slot selection and Fly are separate GUI actions. Give selection a frame
    -- to settle, then request Fly once; a successful API call is not proof of spawn.
    if playerUnit() ~= restoreSlot then return end
    if not spawnRequested then
        if not dismissFlightDialogs() then
            failReset("DCS did not dismiss the flight-start dialog")
            return
        end
        spawnRequested = true
        local ok, result = pcall(DCS.spawnPlayer)
        if not ok or result == false then
            failReset("DCS player spawn failed")
            return
        end
    end
    if aircraftPresent() then
        local ok, result = pcall(DCS.setPause, false)
        if not ok or result == false or call(DCS.getPause) ~= false then
            failReset("DCS did not confirm resume after spawning")
            return
        end
        resumeDeadline = nil
        resetState, resetError = "idle", ""
    end
end

local function finishSlotSwitch()
    if not slotSwitchStage or not slotSwitchTarget then return end
    if not offline() or loading or (slotSwitchDeadline and now() > slotSwitchDeadline) then
        slotSwitchTarget, slotSwitchStage, slotSwitchDeadline, slotDismissFrames = nil, nil, nil, 0
        return
    end
    dismissFlightDialogs()
    if slotSwitchStage == "select" then
        local okSel, selRes = pcall(DCS.setPlayerUnit, slotSwitchTarget)
        if not okSel or selRes == false then
            slotSwitchTarget, slotSwitchStage, slotSwitchDeadline, slotDismissFrames = nil, nil, nil, 0
            return
        end
        slotSwitchStage = "spawn"
        return
    elseif slotSwitchStage == "spawn" then
        if playerUnit() ~= slotSwitchTarget then return end
        dismissFlightDialogs()
        local okSpawn, spawnRes = pcall(DCS.spawnPlayer)
        if not okSpawn or spawnRes == false then
            slotSwitchTarget, slotSwitchStage, slotSwitchDeadline, slotDismissFrames = nil, nil, nil, 0
            return
        end
        slotSwitchStage = "dismiss"
        slotDismissFrames = 0
        return
    elseif slotSwitchStage == "dismiss" then
        if aircraftPresent() then
            slotDismissFrames = slotDismissFrames + 1
            if slotDismissFrames >= 15 then
                slotSwitchTarget, slotSwitchStage, slotSwitchDeadline, slotDismissFrames = nil, nil, nil, 0
            end
        end
    end
end

local function handle(packet, host, port)
    if host ~= "127.0.0.1" or #packet > 256 then return end
    local id, action, suffix = packet:match("^DCSAIPRACTICE/2|([0-9a-f]+)|([a-z]+)(.*)$")
    if not validToken(id) then return end
    local current = now()
    if action == "status" and suffix == "" then
        local count = 0
        for token, ticket in pairs(tickets) do
            if current > ticket.expires then tickets[token] = nil else count = count + 1 end
        end
        -- A read ticket is a one-use, one-second lease for this socket and mission.
        local challenge = nil
        if count < 32 then
            ticketCounter = ticketCounter + 1
            -- Every status dispatch gets a new challenge, even a duplicate UDP
            -- request. Replayed reads cannot resurrect a consumed action ticket.
            challenge = id:sub(1, 16) .. string.format("%016x", ticketCounter)
            tickets[challenge] = {
                host = host, port = port, expires = current + 1.0,
                generation = generation, mission = mission(),
            }
        end
        reply(id, host, port, true, nil, challenge)
        return
    end
    local token, extraArg = suffix:match("^|([0-9a-f]+)|([0-9a-zA-Z_%-]+)$")
    if not token then
        token = suffix:match("^|([0-9a-f]+)$")
    end
    local ticket = token and tickets[token] or nil
    if token then tickets[token] = nil end -- consume before validation or any callback
    if not validToken(token) or not ticket or ticket.host ~= host or ticket.port ~= port
        or current > ticket.expires or ticket.generation ~= generation
        or ticket.mission ~= mission()
    then
        reply(id, host, port, false, "expired or consumed practice ticket; read status again")
        return
    end
    if not offline() or mission() == "" or loading or resetState == "pending" then
        reply(id, host, port, false, "a loaded offline practice mission is required")
        return
    end
    if resetState == "resuming" and action ~= "pause" then
        reply(id, host, port, false, "F-16 cockpit restoration is pending")
        return
    end
    if action == "reset" then
        if type(DCS.setPause) ~= "function" or type(DCS.restartMission) ~= "function" then
            reply(id, host, port, false, "native DCS pause/restart API unavailable")
            return
        end
        local selected = playerUnit()
        if not validSlot(selected) then
            reply(id, host, port, false, "select an F-16 client slot before resetting")
            return
        end
        restoreSlot = selected
        resetMission = mission()
        resetGeneration = generation
        resetState, resetError = "pending", ""
        pauseAfterLoad, resetDeadline = true, current + 60
        -- Acknowledge dispatch before DCS blocks the GUI thread to reload.
        reply(id, host, port, true)
        local ok, result = pcall(DCS.restartMission)
        if not ok or result == false then
            resetState, resetError = "failed", "native DCS restart request failed"
            pauseAfterLoad, resetDeadline = false, nil
        end
    elseif action == "pause" or action == "resume" then
        if type(DCS.setPause) ~= "function" then
            reply(id, host, port, false, "DCS pause API unavailable")
            return
        end
        if action == "resume" and resetState == "ready" and aircraftPresent()
            and playerUnit() ~= restoreSlot
        then
            reply(id, host, port, false, "occupied F-16 differs from the saved reset slot")
            return
        end
        if action == "resume" and not aircraftPresent() then
            if resetState ~= "ready" or mission() ~= resetMission
                or not restoreSlot or not validSlot(restoreSlot)
            then
                reply(id, host, port, false, "no occupied F-16 or restorable reset slot")
                return
            end
            if type(DCS.setPlayerUnit) ~= "function" or type(DCS.spawnPlayer) ~= "function"
                or type(call(DCS.getModelTime)) ~= "number"
            then
                reply(id, host, port, false, "DCS single-player slot/spawn/time API unavailable")
                return
            end
            if not dismissFlightDialogs() then
                failReset("DCS did not dismiss the flight-start dialog")
                reply(id, host, port, false)
                return
            end
            pauseAfterLoad, resetDeadline = false, nil
            resetState, resetError = "resuming", ""
            resumeDeadline, spawnRequested = current + 10, false
            selectionRequested, warmupUntil = false, 3.0
        end
        local paused = action == "pause"
        local ok, result = pcall(DCS.setPause, paused)
        if not ok or result == false or call(DCS.getPause) ~= paused then
            if resetState == "resuming" then failReset("DCS did not confirm requested pause state") end
            reply(id, host, port, false, "DCS did not confirm requested pause state")
            return
        end
        if action == "pause" and resetState == "resuming" then
            failReset("cockpit restoration cancelled by pause")
        elseif action == "resume" and resetState ~= "resuming" then
            dismissFlightDialogs()
            pauseAfterLoad = false
            resetState, resetError = "idle", ""
        end
        reply(id, host, port, true)
    elseif action == "slot" then
        if not extraArg or not validSlot(extraArg) then
            reply(id, host, port, false, "requested F-16 client slot is unavailable")
            return
        end
        if type(DCS.setPlayerUnit) ~= "function" or type(DCS.spawnPlayer) ~= "function" then
            reply(id, host, port, false, "DCS single-player slot/spawn API unavailable")
            return
        end
        dismissFlightDialogs()
        restoreSlot = extraArg
        slotSwitchTarget = extraArg
        slotSwitchStage = "select"
        slotSwitchDeadline = current + 10
        slotDismissFrames = 0
        finishSlotSwitch()
        reply(id, host, port, true)
    else
        reply(id, host, port, false, "unknown practice action")
    end
end

function Hook.onSimulationFrame()
    if resetDeadline and now() > resetDeadline then
        resetState, resetError = "failed", "DCS did not finish restarting within 60 seconds"
        pauseAfterLoad, resetDeadline = false, nil
    end
    finishResume()
    finishSlotSwitch()
    -- A manual mission change must not inherit a pending pause or a reset ticket.
    if pauseAfterLoad and not loading and resetState == "ready" and mission() ~= resetMission then
        pauseAfterLoad, resetMission = false, nil
        restoreSlot, resumeDeadline = nil, nil
        resetState = "idle"
    end
    for _ = 1, 16 do
        local packet, host, port = udp:receivefrom()
        if not packet then break end
        local ok = pcall(handle, packet, host, port)
        if not ok and (resetState == "pending" or resetState == "resuming") then
            failReset("practice hook callback failed")
        end
    end
end

if DCS and type(DCS.setUserCallbacks) == "function" then
    DCS.setUserCallbacks(Hook)
end
