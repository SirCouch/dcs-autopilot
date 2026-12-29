-- Offline verification of the practice hook's wire protocol and lifecycle.
local hookPath = assert(arg[1], "hook path required")
local callbacks, incoming, sent = nil, {}, {}
local realTime, paused, multiplayer, track = 10, false, false, false
local modelTime = 0
local filename = "C:\\Missions\\Practice | 50%.miz"
local restarts, pauses, spawns = 0, 0, 0
local ownship = { Name = "F-16C_50" }
local selectedUnit, pendingUnit = "7", nil
local selections = 0
local delaySelection, delaySpawn = false, false
local roleVisible, briefingVisible = false, false
local dialogHides = 0
package.loaded["ChoiceOfRoleDialog"] = {
    getVisible = function() return roleVisible end,
    hide = function() dialogHides = dialogHides + 1; roleVisible = false; paused = false end,
}
package.loaded["BriefingDialog"] = {
    getVisible = function() return briefingVisible end,
    hide = function() dialogHides = dialogHides + 1; briefingVisible = false end,
}
local slots = { { unitId = "7", type = "F-16C_50" }, { unitId = "8", type = "F-16C_50" } }
local socketClosed = false

package.loaded["socket"] = nil
package.preload["socket"] = function()
    return { udp = function()
        local udp = {}
        function udp:settimeout(value) assert(value == 0) end
        function udp:setsockname(host, port)
            assert(host == "127.0.0.1" and port == 34393)
            return true
        end
        function udp:close() socketClosed = true end
        function udp:receivefrom()
            if #incoming == 0 then return nil, "timeout" end
            local item = table.remove(incoming, 1)
            return item.packet, item.host, item.port
        end
        function udp:sendto(packet, host, port)
            assert(host == "127.0.0.1")
            sent[#sent + 1] = { packet = packet, port = port }
            return #packet
        end
        return udp
    end }
end
DCS = {
    getRealTime = function() return realTime end,
    getModelTime = function() return modelTime end,
    isMultiplayer = function() return multiplayer end,
    isServer = function() return true end,
    isTrackPlaying = function() return track end,
    getMissionFilename = function() return filename end,
    getPause = function() return paused end,
    setPause = function(value) pauses = pauses + 1; paused = value end,
    restartMission = function()
        restarts = restarts + 1; modelTime = 0; roleVisible = true
    end,
    getPlayerUnit = function() return selectedUnit end,
    getAvailableSlots = function(side) return side == "blue" and slots or {} end,
    setPlayerUnit = function(unit)
        selections = selections + 1
        assert(unit == "7", "must restore the exact original slot")
        if delaySelection then pendingUnit = unit else selectedUnit = unit end
        briefingVisible = true
    end,
    spawnPlayer = function()
        spawns = spawns + 1
        assert(selectedUnit == "7", "Fly before slot selection")
        assert(not roleVisible and not briefingVisible, "Fly while a modal still covers the cockpit")
        if not delaySpawn then ownship = { Name = "F-16C_50" } end
    end,
    setUserCallbacks = function(value) callbacks = value end,
}
Export = { LoGetSelfData = function() return ownship end }
dofile(hookPath)
assert(callbacks and not socketClosed)

local sequence = 0
local function send(action, ticket, host, port)
    sequence = sequence + 1
    local id = string.format("%032x", sequence)
    incoming[#incoming + 1] = {
        packet = "DCSAIPRACTICE/2|" .. id .. "|" .. action .. (ticket and "|" .. ticket or ""),
        host = host or "127.0.0.1", port = port or 42000,
    }
    local before = #sent
    callbacks.onSimulationFrame()
    local response = #sent > before and sent[#sent].packet or ""
    return action == "status" and response:match("|ticket=([0-9a-f]+)") or id, response
end
local function has(packet, field, value)
    assert(packet:find("|" .. field .. "=" .. value, 1, true), packet)
end

-- Status is read-only with respect to DCS and escapes the exact mission name.
local ticket, packet = send("status")
has(packet, "ok", "1")
has(packet, "generation", "0")
has(packet, "mission", "C:\\Missions\\Practice %7C 50%25.miz")
has(packet, "player_unit", "7")
has(packet, "aircraft_present", "1")
assert(restarts == 0 and pauses == 0 and spawns == 0 and selections == 0)
assert(dialogHides == 0)
local _, ignored = send("status", nil, "192.0.2.2")
assert(ignored == "")

-- A native reset must actually finish a new load before it is ready.
_, packet = send("reset", ticket)
has(packet, "reset_state", "pending")
assert(restarts == 1 and pauses == 0)
callbacks.onSimulationStart() -- no new load: cannot falsely complete the reset
_, packet = send("status")
has(packet, "reset_state", "pending")
callbacks.onMissionLoadBegin()
callbacks.onMissionLoadEnd()
callbacks.onSimulationStart()
_, packet = send("status")
has(packet, "generation", "1")
has(packet, "reset_state", "ready")
has(packet, "paused", "1")
has(packet, "restore_unit", "7")
assert(restarts == 1)

-- A duplicate status datagram must issue a different ticket, never resurrect one.
local oldTicket, statusPacket = send("status")
send("pause", oldTicket)
local oldId = statusPacket:match("^DCSAIPRACTICE/2|([0-9a-f]+)|")
incoming[#incoming + 1] = {
    packet = "DCSAIPRACTICE/2|" .. oldId .. "|status", host = "127.0.0.1", port = 42000,
}
callbacks.onSimulationFrame()
assert(sent[#sent].packet:match("|ticket=([0-9a-f]+)") ~= oldTicket)
_, packet = send("reset", oldTicket)
has(packet, "ok", "0")
assert(restarts == 1)

-- Duplicate, expired, wrong-socket and cross-mission tickets cannot mutate state.
_, packet = send("reset", ticket)
has(packet, "ok", "0")
ticket = send("status")
realTime = realTime + 1.01
_, packet = send("reset", ticket)
has(packet, "ok", "0")
ticket = send("status")
_, packet = send("reset", ticket, nil, 42001)
has(packet, "ok", "0")
ticket = send("status")
filename = "C:\\Missions\\Changed.miz"
_, packet = send("reset", ticket)
has(packet, "ok", "0")
assert(restarts == 1)

-- Explicit offline checks fail closed for multiplayer, tracks and missing APIs.
for _, kind in ipairs({ "multiplayer", "track", "unknown" }) do
    multiplayer, track = kind == "multiplayer", kind == "track"
    local saved = DCS.isMultiplayer
    if kind == "unknown" then DCS.isMultiplayer = nil end
    ticket = send("status")
    for _, action in ipairs({ "reset", "pause", "resume" }) do
        ticket = send("status")
        _, packet = send(action, ticket)
        has(packet, "ok", "0")
    end
    DCS.isMultiplayer = saved
end
multiplayer, track = false, false
assert(restarts == 1 and spawns == 0)

ticket = send("status")
_, packet = send("arm", ticket)
has(packet, "ok", "0")
local nativeRestart = DCS.restartMission
DCS.restartMission = nil
ticket = send("status")
_, packet = send("reset", ticket)
has(packet, "ok", "0")
DCS.restartMission = nativeRestart

-- Native restart clears Client slot selection; selection and spawn are asynchronous.
ticket = send("status")
send("reset", ticket)
callbacks.onMissionLoadBegin()
ownship, selectedUnit = nil, ""
callbacks.onMissionLoadEnd()
delaySelection, delaySpawn = true, true
ticket = send("status")
_, packet = send("resume", ticket)
has(packet, "ok", "1")
has(packet, "paused", "0")
has(packet, "reset_state", "resuming")
has(packet, "aircraft_present", "0")
assert(not roleVisible, "resume must dismiss the native role dialog without using Back")
assert(selections == 0 and pendingUnit == nil and spawns == 0)
-- No slot selection or spawn while the empty mission initializes.
modelTime = 2.99
callbacks.onSimulationFrame()
assert(selections == 0 and spawns == 0)
modelTime = 3
callbacks.onSimulationFrame()
assert(selections == 1 and pendingUnit == "7" and spawns == 0)
callbacks.onSimulationFrame()
assert(spawns == 0)
selectedUnit = pendingUnit
callbacks.onSimulationFrame()
assert(spawns == 1)
assert(not briefingVisible and dialogHides == 2)
_, packet = send("status")
has(packet, "reset_state", "resuming")
assert(spawns == 1, "must not retry Fly while waiting for the cockpit")
ownship = { Name = "F-16C_50" }
_, packet = send("status")
has(packet, "reset_state", "idle")
has(packet, "aircraft_present", "1")
delaySelection, delaySpawn = false, false
ticket = send("status")
send("pause", ticket)
assert(paused)
ticket = send("status")
send("resume", ticket)
assert(not paused and spawns == 1)

-- A successful spawn API call without an aircraft times out and pauses.
ticket = send("status")
send("reset", ticket)
callbacks.onMissionLoadBegin()
ownship, selectedUnit = nil, ""
callbacks.onMissionLoadEnd()
delaySpawn = true
ticket = send("status")
send("resume", ticket)
modelTime = 3
callbacks.onSimulationFrame()
callbacks.onSimulationFrame()
assert(spawns == 2)
realTime = realTime + 10.1
_, packet = send("status")
has(packet, "reset_state", "failed")
has(packet, "paused", "1")
has(packet, "aircraft_present", "0")
ticket = send("status")
_, packet = send("resume", ticket)
has(packet, "ok", "0")
assert(spawns == 2 and paused)
delaySpawn = false

-- Do not guess from multiple F-16 slots or restore a slot removed by mission edits.
selectedUnit = ""
local priorRestarts = restarts
ticket = send("status")
_, packet = send("reset", ticket)
has(packet, "ok", "0")
assert(restarts == priorRestarts)
selectedUnit = "7"
ticket = send("status")
send("reset", ticket)
callbacks.onMissionLoadBegin()
local savedSlots = slots
slots = { { unitId = "8", type = "F-16C_50" } }
callbacks.onMissionLoadEnd()
_, packet = send("status")
has(packet, "reset_state", "failed")
assert(paused)
slots = savedSlots

-- Pausing cancels an in-progress restore; it cannot later spawn on its own.
ticket = send("status")
send("reset", ticket)
callbacks.onMissionLoadBegin()
ownship, selectedUnit = nil, ""
callbacks.onMissionLoadEnd()
delaySelection = true
ticket = send("status")
send("resume", ticket)
ticket = send("status")
send("pause", ticket)
selectedUnit = pendingUnit
callbacks.onSimulationFrame()
assert(paused and spawns == 2)
delaySelection = false

-- If model time never advances, warm-up cannot select or spawn an aircraft.
ticket = send("status")
send("reset", ticket)
callbacks.onMissionLoadBegin()
ownship, selectedUnit = nil, ""
callbacks.onMissionLoadEnd()
local priorSelections, priorSpawns = selections, spawns
ticket = send("status")
send("resume", ticket)
realTime = realTime + 10.1
_, packet = send("status")
has(packet, "reset_state", "failed")
has(packet, "paused", "1")
assert(selections == priorSelections and spawns == priorSpawns)
selectedUnit = "7"

-- Load errors and missing completion callbacks are observable failures.
ticket = send("status")
send("reset", ticket)
callbacks.onMissionLoadError("offline test load error")
_, packet = send("status")
has(packet, "reset_state", "failed")
has(packet, "error", "offline test load error")
ticket = send("status")
send("reset", ticket)
realTime = realTime + 60.1
_, packet = send("status")
has(packet, "reset_state", "failed")
DCS.restartMission = function() error("native restart failure") end
ticket = send("status")
send("reset", ticket)
_, packet = send("status")
has(packet, "reset_state", "failed")
has(packet, "error", "native DCS restart request failed")

-- Offline slot switching selects the F-16 slot, spawns across frames, and hides all flight dialogs.
local coalitionVisible = true
package.loaded.ChoiceOfCoalitionDialog = {
    getVisible = function() return coalitionVisible end,
    hide = function() coalitionVisible = false end,
}
roleVisible = true
briefingVisible = true
ownship, selectedUnit = nil, ""
local beforeSlotSelections, beforeSlotSpawns = selections, spawns
ticket = send("status")
_, packet = send("slot", ticket .. "|7")
has(packet, "ok", "1")
assert(not coalitionVisible and not roleVisible, "slot must dismiss open coalition and role dialogs")
assert(selections == beforeSlotSelections + 1, "slot must call DCS.setPlayerUnit")
callbacks.onSimulationFrame()
assert(spawns == beforeSlotSpawns + 1, "slot must call DCS.spawnPlayer on next frame after selection")
assert(not briefingVisible, "slot must dismiss BriefingDialog when spawning")
briefingVisible = true
ownship = { Name = "F-16C_50" }
for _ = 1, 16 do callbacks.onSimulationFrame() end
assert(not briefingVisible, "slot switch must dismiss late-appearing BriefingDialog after spawn")

print("PASS practice hook: localhost, read-only status, expiring one-use tickets, offline lifecycle")
