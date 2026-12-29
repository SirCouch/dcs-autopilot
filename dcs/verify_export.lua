-- Standalone mock verification for DCSAIPilotExport.lua.

package.loaded["socket"] = nil

local telemetryPackets = {}
local commandSocket = nil
local commands = {}
local modelTime = 10.0
local wallClock = 100.0
local beforeDelay, afterDelay = 0, 0
local upstreamCalls, timingRecords = 0, {}
local clockUnavailable = false

package.preload["socket"] = function()
    return {
        gettime = function()
            if clockUnavailable then error("mock wall clock unavailable") end
            return wallClock
        end,
        udp = function()
            local udp = {received = {}}
            function udp:settimeout(_value)
                return true
            end
            function udp:setpeername(_host, _port)
                return true
            end
            function udp:setsockname(_host, port)
                if port == 34391 then
                    commandSocket = self
                end
                return true
            end
            function udp:send(packet)
                table.insert(telemetryPackets, packet)
                return #packet
            end
            function udp:receive()
                if #self.received == 0 then
                    return nil, "timeout"
                end
                return table.remove(self.received, 1)
            end
            function udp:close()
                return true
            end
            return udp
        end,
    }
end

log = {
    INFO = 1,
    ERROR = 2,
    write = function(_channel, level, message)
        if string.find(message, "DCS_AI_PILOT_EXPORT_TIMING|", 1, true) then
            timingRecords[#timingRecords+1] = message
        end
        if level == 2 then
            io.stderr:write(tostring(message), "\n")
        end
    end,
}
LoGetModelTime = function() return modelTime end
LoGetSelfData = function()
    return {
        Name = "F-16C_50",
        Position = {x = 1, y = 3000, z = 2},
        Heading = 1.0,
        Pitch = 0.05,
        Bank = -0.1,
    }
end

-- Existing callbacks must still run exactly once in their original order.
LuaExportBeforeNextFrame = function()
    upstreamCalls = upstreamCalls+1
    wallClock = wallClock+beforeDelay
end
LuaExportAfterNextFrame = function()
    upstreamCalls = upstreamCalls+1
    wallClock = wallClock+afterDelay
end
LoGetVectorVelocity = function() return {x = 0, y = 1, z = 150} end
LoGetAngularVelocity = function() return {x = 0.01, y = 0.02, z = 0.03} end
LoGetAccelerationUnits = function() return {x = 0.0, y = 1.0, z = 0.0} end
LoGetIndicatedAirSpeed = function() return 150 end
LoGetTrueAirSpeed = function() return 155 end
LoGetVerticalVelocity = function() return 1 end
LoGetAngleOfAttack = function() return 2.86478897565 end
LoGetMachNumber = function() return 0.45 end
LoGetAltitudeAboveGroundLevel = function() return 2900 end
LoGetAircraftDrawArgumentValue = function(_argument) return 0 end
LoGetEngineInfo = function() return {fuel_internal = 2500.5, fuel_external = 1100} end
LoGetVectorWindVelocity = function() return {x = -3, y = 0, z = 4} end
LoGetBasicAtmospherePressure = function() return 760 end
LoGetAngleOfSideSlip = function() return 0.5 end
LoGetMechInfo = function()
    return {
        gear = {status = 1, value = 1}, flaps = {status = 1, value = 0.5},
        speedbrakes = {status = 0, value = 0.25}, wheelbrakes = {status = 0, value = 0},
    }
end
LoGetPayloadInfo = function()
    return {Stations = {
        {count = 1, weapon = {level1 = 4, level2 = 4, level3 = 7, level4 = 24}},
        {count = 0, weapon = {level1 = 4, level2 = 4, level3 = 7, level4 = 24}},
        {count = 1, weapon = {level1 = 1, level2 = 3, level3 = 43, level4 = 105}},
    }}
end
LoGetNameByType = function(level1, _level2, _level3, level4)
    if level1 == 4 and level4 == 24 then return "AIM-9M" end
    return "Fuel tank 370 gal"
end
LoSetCommand = function(identifier, value)
    table.insert(commands, {identifier = identifier, value = value})
end

local source = arg[1] or "DCSAIPilotExport.lua"
dofile(source)
assert(type(LuaExportStart) == "function")
assert(type(LuaExportBeforeNextFrame) == "function")
assert(type(LuaExportAfterNextFrame) == "function")

LuaExportStart()
assert(commandSocket, "command UDP socket was not bound")
LuaExportAfterNextFrame()
assert(#telemetryPackets == 1, "expected one telemetry packet")
assert(string.find(telemetryPackets[1], '"source":"DCSAIPilot"', 1, true))
assert(string.find(telemetryPackets[1], '"version":4', 1, true))
assert(string.find(telemetryPackets[1], '"engine":{', 1, true), telemetryPackets[1])
assert(string.find(telemetryPackets[1], '"cockpit":', 1, true), telemetryPackets[1])
assert(string.find(telemetryPackets[1], '"fuel_kg":{"internal":2500.5,"external":1100}', 1, true), telemetryPackets[1])
assert(string.find(telemetryPackets[1], '"wind_mps":{"x":-3,"y":0,"z":4}', 1, true))
assert(string.find(telemetryPackets[1], '"pressure_mmhg":760', 1, true))
assert(string.find(telemetryPackets[1], '"sideslip_raw":0.5', 1, true))
assert(string.find(
    telemetryPackets[1], '"mech":{"gear":1,"flaps":0.5,"speedbrakes":0.25,"wheelbrakes":0}', 1, true
), telemetryPackets[1])
assert(string.find(
    telemetryPackets[1],
    '"payload":[{"station":1,"name":"AIM-9M","count":1},{"station":3,"name":"Fuel tank 370 gal","count":1}]',
    1, true
), telemetryPackets[1])
assert(string.find(telemetryPackets[1], '"aircraft":"F-16C_50"', 1, true))
assert(string.find(telemetryPackets[1], '"control_ack":{"active":false', 1, true))
local aoaValue = tonumber(string.match(telemetryPackets[1], '"aoa_rad":([%+%-]?[%d%.eE]+)'))
assert(aoaValue and math.abs(aoaValue - 0.05) < 1e-9, telemetryPackets[1])

table.insert(
    commandSocket.received,
    "DCSAI/2|deadbeef|1|10.250000|1|0.200000|-0.300000|0.100000|0.750000|1|1"
)
LuaExportBeforeNextFrame()
assert(#commands == 6, "armed command should apply axes, gear, and wheel brake")
assert(commands[1].identifier == 2001 and commands[1].value == 0.2)
assert(commands[2].identifier == 2002 and commands[2].value == -0.3)
assert(commands[3].identifier == 2003 and commands[3].value == 0.1)
assert(commands[4].identifier == 2004 and commands[4].value == -0.5)
assert(commands[5].identifier == 68, "gear toggle was not applied")
assert(commands[6].identifier == 74, "wheel brake was not applied")

modelTime = 10.05
LuaExportAfterNextFrame()
assert(#telemetryPackets == 2, "expected acknowledged telemetry packet")
assert(not string.find(telemetryPackets[2], '"payload"', 1, true), "stores repeat at most once a second")
assert(string.find(telemetryPackets[2], '"control_ack":{"active":true', 1, true))
assert(string.find(telemetryPackets[2], '"session":"deadbeef"', 1, true))
assert(string.find(telemetryPackets[2], '"sequence":1', 1, true))
assert(string.find(telemetryPackets[2], '"gear_down":true', 1, true))
assert(string.find(telemetryPackets[2], '"wheel_brake":true', 1, true))

modelTime = 10.3
LuaExportBeforeNextFrame()
assert(#commands == 10, "expired command should release axes and wheel brake")
assert(commands[10].identifier == 75, "wheel brake release missing")
LuaExportStop()

-- An expired/stopped command cannot regain authority after a clock reset.
modelTime = 0.0
LuaExportStart()
local callsBefore = #commands
LuaExportBeforeNextFrame()
assert(not DCSAIPilotExport.wasApplying, "clock reset revived expired control")
assert(#commands == callsBefore, "a retained command moved axes after restart")

local function queue(session, sequence, expiry, armed, brake)
    table.insert(commandSocket.received, string.format(
        "DCSAI/2|%s|%d|%s|%d|0.2|-0.3|0.1|0.75|-1|%d",
        session, sequence, tostring(expiry), armed and 1 or 0, brake and 1 or 0
    ))
end

-- Shadow packets are read-only with respect to the aircraft controls.
queue("aa00", 1, 0.25, false, false)
LuaExportBeforeNextFrame()
assert(#commands == callsBefore, "shadow mode released the human pilot's axes")

for index, expiry in ipairs({"1e999", "-1e999", "1.0"}) do
    queue("bb" .. tostring(index), 1, expiry, true, false)
    LuaExportBeforeNextFrame()
    assert(not DCSAIPilotExport.wasApplying, "accepted an invalid command lifetime")
    assert(DCSAIPilotExport.command == nil, "retained an invalid command lifetime")
end

queue("cc01", 1, 0.25, true, true)
LuaExportBeforeNextFrame()
assert(DCSAIPilotExport.wasApplying, "fresh deliberate arm session should apply")
local normalSetCommand = LoSetCommand
LoSetCommand = function(identifier, value)
    if identifier == 2002 then error("mock actuator fault") end
    return normalSetCommand(identifier, value)
end
modelTime = 0.1
LuaExportBeforeNextFrame()
assert(not DCSAIPilotExport.wasApplying, "actuator fault did not disarm")
assert(DCSAIPilotExport.command == nil, "actuator fault retained armed command")
assert(DCSAIPilotExport.releasePending, "failed neutralization must be retried")
assert(not DCSAIPilotExport.wheelBrakeApplied, "actuator fault left wheel brakes applied")
LuaExportAfterNextFrame()
assert(string.find(telemetryPackets[#telemetryPackets], '"fault":', 1, true),
    "DCS fault was not acknowledged to Python")

LoSetCommand = normalSetCommand
modelTime = 0.15
queue("cc01", 2, 0.4, true, true)
LuaExportBeforeNextFrame()
assert(not DCSAIPilotExport.releasePending, "neutralization retry did not finish")
assert(not DCSAIPilotExport.wasApplying, "faulted session automatically rearmed")
queue("dd02", 1, 0.4, true, true)
LuaExportBeforeNextFrame()
assert(DCSAIPilotExport.wasApplying, "new authorized session could not recover")

modelTime = 0.41
LuaExportBeforeNextFrame()
assert(DCSAIPilotExport.command == nil, "expiry must discard the command")
assert(not DCSAIPilotExport.wheelBrakeApplied, "expiry must release wheel brakes")
queue("dd02", 2, 0.65, true, false)
LuaExportBeforeNextFrame()
assert(not DCSAIPilotExport.wasApplying, "expired session automatically rearmed")

queue("ee03", 1, 0.65, true, false)
LuaExportBeforeNextFrame()
assert(DCSAIPilotExport.wasApplying)
modelTime = 0.0
LuaExportBeforeNextFrame()
assert(not DCSAIPilotExport.wasApplying, "backwards model time retained live authority")
assert(DCSAIPilotExport.command == nil)
queue("ee03", 2, 0.25, true, false)
LuaExportBeforeNextFrame()
assert(not DCSAIPilotExport.wasApplying, "reset session accepted queued control")
queue("ff04", 1, 0.25, true, false)
LuaExportBeforeNextFrame()
assert(DCSAIPilotExport.wasApplying)
queue("ff04", 2, 0.25, false, false)
LuaExportBeforeNextFrame()
queue("ff04", 3, 0.25, true, false)
LuaExportBeforeNextFrame()
assert(not DCSAIPilotExport.wasApplying, "disarmed session accepted delayed armed packets")

-- V3 adds only the dedicated F-16 AIR REFUEL close action. It must retain the
-- same short expiry, shadow behavior, session retirement and fault latch.
local cockpitActions, contact, door, failDisconnect = {}, 1, 1, false
GetDevice = function(device)
    if device == 0 then return {get_argument_value=function(_, index)
        if index == 555 then return door end
        if index == 114 then return contact end
    end} end
    assert(device == 4, "disconnect must use the dedicated fuel device")
    return {performClickableAction=function(_, command, value)
        assert(command == 3008 and value == 0, "disconnect action must only close AIR REFUEL")
        if failDisconnect then error("mock disconnect actuator failure") end
        cockpitActions[#cockpitActions+1] = command
        door = 0
    end}
end
local function queueRefuel(session, sequence, expiry, armed, intent, gear, brake)
    table.insert(commandSocket.received, string.format(
        "DCSAI/3|%s|%d|%s|%d|0.2|-0.3|0.1|0.75|%d|%d|%s",
        session, sequence, tostring(expiry), armed and 1 or 0, gear or -1,
        brake or 0, tostring(intent)
    ))
end
for _, intent in ipairs({"2", "-1", "true", "", "0|1"}) do
    queueRefuel("fa00", 1, .25, true, intent)
    LuaExportBeforeNextFrame()
    assert(not DCSAIPilotExport.wasApplying, "malformed V3 intent was accepted")
end
queueRefuel("fa00", 1, .25, true, 0, 1, 0)
LuaExportBeforeNextFrame()
assert(not DCSAIPilotExport.wasApplying, "refueling accepted gear intent")
queueRefuel("fa00", 1, .25, true, 1, -1, 1)
LuaExportBeforeNextFrame()
assert(not DCSAIPilotExport.wasApplying, "refueling accepted wheel brakes")
queueRefuel("fa01", 1, .25, false, 1)
LuaExportBeforeNextFrame()
queueRefuel("fa02", 1, 0, true, 1)
LuaExportBeforeNextFrame()
assert(#cockpitActions == 0, "shadow or expired intent acted on refueling switch")
queueRefuel("fa03", 1, .25, true, 1)
LuaExportBeforeNextFrame()
assert(#cockpitActions == 1 and DCSAIPilotExport.wasApplying)
modelTime = .06
queueRefuel("fa03", 2, .25, true, 1)
LuaExportBeforeNextFrame()
LuaExportAfterNextFrame()
assert(#cockpitActions == 1, "continuous disconnect intent repeated the cockpit action")
assert(string.find(telemetryPackets[#telemetryPackets], '"refueling_disconnect_applied":true', 1, true))
assert(string.find(telemetryPackets[#telemetryPackets], '"refueling_disconnect_supported":true', 1, true))
modelTime = .3
LuaExportBeforeNextFrame()
assert(not DCSAIPilotExport.wasApplying and not DCSAIPilotExport.refuelingDisconnectApplied)
door, failDisconnect = 1, true
queueRefuel("fa04", 1, .55, true, 1)
LuaExportBeforeNextFrame()
assert(not DCSAIPilotExport.wasApplying and DCSAIPilotExport.faultReason,
       "disconnect actuator failure must latch disarmed")
failDisconnect = false
queueRefuel("fa04", 2, .55, true, 1)
LuaExportBeforeNextFrame()
assert(#cockpitActions == 1, "faulted disconnect session rearmed")
-- Outside the envelope the receiver is still disconnected (staying attached is
-- the worse outcome), but authority ends: the axes are released and latched.
LoGetAircraftDrawArgumentValue = function(index) return index == 5 and .2 or 0 end
queueRefuel("fa05", 1, .55, true, 1)
LuaExportBeforeNextFrame()
assert(#cockpitActions == 2 and door == 0, "out-of-envelope contact was not disconnected")
assert(not DCSAIPilotExport.wasApplying and DCSAIPilotExport.faultReason
       and string.find(DCSAIPilotExport.faultReason, "outside envelope", 1, true),
       "partial gear extension must end disconnect control")
LoGetAircraftDrawArgumentValue = function() return 0 end
contact, door = 0, 1
queueRefuel("fa06", 1, .55, true, 1)
LuaExportBeforeNextFrame()
assert(#cockpitActions == 2 and DCSAIPilotExport.wasApplying,
       "natural disconnect must not operate the refueling switch")

-- Any refueling release while engaged is a breakaway: disconnect, ease thrust.
local releaseRecords = {}
local priorLogWrite = log.write
log.write = function(channel, level, message)
    if string.find(message, "DCS_AI_PILOT_REFUEL_RELEASE|", 1, true) then
        releaseRecords[#releaseRecords+1] = message
    end
    return priorLogWrite(channel, level, message)
end
local function lastThrottle(from)
    local value = nil
    for index = from+1, #commands do
        if commands[index].identifier == 2004 then value = commands[index].value end
    end
    return value
end
local function ackField(field)
    LuaExportAfterNextFrame()
    return string.match(telemetryPackets[#telemetryPackets], '"' .. field .. '":("?[%w_%.%-]*"?)')
end

-- (a) Command expiry during contact without any disconnect intent.
contact, door, modelTime = 1, 1, 1.0
queueRefuel("fb01", 1, 1.2, true, 0)
LuaExportBeforeNextFrame()
assert(DCSAIPilotExport.wasApplying and #cockpitActions == 2)
local beforeRelease = #commands
modelTime = 1.3
LuaExportBeforeNextFrame()
assert(#cockpitActions == 3 and door == 0, "expiry in contact left the receiver attached")
local eased = lastThrottle(beforeRelease)
assert(eased and math.abs(eased - (1.0 - 2.0 * 0.55)) < 1e-9,
       "refueling release did not ease thrust from 0.75 to 0.55")
assert(ackField("refueling_release") == '"disconnected"', telemetryPackets[#telemetryPackets])
assert(string.find(releaseRecords[#releaseRecords], '"disconnect":"disconnected"', 1, true))

-- (b) Python-initiated disarm packet in the same session while engaged.
contact, door, modelTime = 1, 1, 2.0
queueRefuel("fb02", 1, 2.2, true, 0)
LuaExportBeforeNextFrame()
queueRefuel("fb02", 2, 2.2, false, 0)
LuaExportBeforeNextFrame()
assert(#cockpitActions == 4 and not DCSAIPilotExport.wasApplying,
       "a Python disarm in contact left the receiver attached")
assert(not DCSAIPilotExport.faultReason, "a requested disarm is not a bridge fault")

-- (c) Excess bank with a disconnect request still disconnects, then latches.
contact, door, modelTime = 1, 1, 3.0
local normalSelfData = LoGetSelfData
LoGetSelfData = function()
    local own = normalSelfData()
    own.Bank = math.rad(50)
    return own
end
queueRefuel("fb03", 1, 3.2, true, 1)
LuaExportBeforeNextFrame()
assert(#cockpitActions == 5 and not DCSAIPilotExport.wasApplying,
       "excess bank prevented disconnect or retained control")
-- (d) Out of envelope without contact: no cockpit action, still latched.
contact, door, modelTime = 0, 1, 3.5
queueRefuel("fb04", 1, 3.7, true, 1)
LuaExportBeforeNextFrame()
assert(#cockpitActions == 5 and not DCSAIPilotExport.wasApplying
       and DCSAIPilotExport.faultReason, "out-of-envelope disconnect request kept control")
assert(string.find(releaseRecords[#releaseRecords], '"disconnect":"not_in_contact"', 1, true))
LoGetSelfData = normalSelfData

-- (e) Low applied thrust is never increased by the release.
contact, door, modelTime = 0, 1, 4.0
table.insert(commandSocket.received, "DCSAI/3|fb05|1|4.2|1|0|0|0|0.1|-1|0|0")
LuaExportBeforeNextFrame()
beforeRelease = #commands
modelTime = 4.3
LuaExportBeforeNextFrame()
eased = lastThrottle(beforeRelease)
assert(eased and math.abs(eased - (1.0 - 2.0 * 0.1)) < 1e-9, "release increased low thrust")

-- (f) Shadow refueling packets never acted: no release actions.
local beforeShadow, recordsBeforeShadow = #commands, #releaseRecords
contact, door, modelTime = 1, 1, 5.0
queueRefuel("fb06", 1, 5.2, false, 1)
LuaExportBeforeNextFrame()
assert(#commands == beforeShadow and #cockpitActions == 5
       and #releaseRecords == recordsBeforeShadow, "shadow refueling packet acted on release")

-- (g) Landing (V2) release is unchanged: no thrust or refueling-switch action.
modelTime = 6.0
queue("fb07", 1, 6.2, true, false)
LuaExportBeforeNextFrame()
local beforeLanding = #commands
modelTime = 6.3
LuaExportBeforeNextFrame()
assert(lastThrottle(beforeLanding) == nil and #cockpitActions == 5
       and #releaseRecords == recordsBeforeShadow,
       "landing release changed thrust or the refueling switch")
log.write = priorLogWrite
LuaExportStop()

-- Diagnose an upstream stall separately from a gap between native callbacks.
-- These measurements cannot apply controls, acknowledge authority or relax TTL.
modelTime, wallClock = 0, 100
LuaExportStart()
local priorCommands, priorCallbacks, priorTiming = #commands, upstreamCalls, #timingRecords
LuaExportBeforeNextFrame()
LuaExportAfterNextFrame()
modelTime, wallClock, beforeDelay, afterDelay = .2, 100.4, .08, .02
LuaExportBeforeNextFrame()
LuaExportAfterNextFrame()
assert(#commands == priorCommands, "timing diagnostics moved disarmed axes")
assert(upstreamCalls == priorCallbacks+4, "timing changed callback chaining")
assert(#timingRecords == priorTiming+1, "native timing evidence was not emitted")
local timing = timingRecords[#timingRecords]
for _, field in ipairs({
    '"schema":"DCSAI_EXPORT_TIMING/1"', '"clock":"socket.gettime"',
    '"frames":2', '"frame_gap_s":0.400000', '"frame_model_gap_s":0.200000',
    '"frame_work_s":0.100000', '"between_callbacks_s":0.000000',
    '"previous_before_s":0.080000', '"previous_after_s":0.020000',
    '"pilot_before_s":0.000000', '"pilot_after_s":0.000000', '"control_active":false',
}) do assert(string.find(timing, field, 1, true), timing) end

-- A missing diagnostic clock must leave telemetry and old callbacks working.
clockUnavailable = true
modelTime, beforeDelay, afterDelay = .3, 0, 0
priorCallbacks = upstreamCalls
local priorPackets = #telemetryPackets
LuaExportBeforeNextFrame()
LuaExportAfterNextFrame()
assert(upstreamCalls == priorCallbacks+2 and #telemetryPackets == priorPackets+1)
assert(#commands == priorCommands and #timingRecords == priorTiming+1)
clockUnavailable = false
wallClock, modelTime = 90, .4
LuaExportBeforeNextFrame()
LuaExportAfterNextFrame()
assert(#timingRecords == priorTiming+1, "wall clock reset emitted a spurious gap")
-- A stall inside the native frame must be recorded before the next Before call.
-- A fault-driven pause can stop that next callback from ever occurring.
wallClock, modelTime = 90.01, .41
LuaExportBeforeNextFrame()
wallClock = wallClock+.2
LuaExportAfterNextFrame()
assert(#timingRecords == priorTiming+2, "native frame stall was lost until a later callback")
timing = timingRecords[#timingRecords]
assert(string.find(timing, '"frame_work_s":0.200000', 1, true), timing)
assert(string.find(timing, '"between_callbacks_s":0.200000', 1, true), timing)
assert(#commands == priorCommands, "native timing measurement acquired authority")
wallClock, modelTime = 90.22, .42
LuaExportBeforeNextFrame()
LuaExportAfterNextFrame()
wallClock = 190.22 -- Already paused for 100 seconds before mission exit.
LuaExportStop()
timing = timingRecords[#timingRecords]
assert(string.find(timing, '"frame_work_s":0.000000', 1, true),
    "mission exit counted the preceding pause as native frame work: " .. timing)

-- DCSAI/4 guarded non-combat cockpit action allowlist & ground-envelope tests.
local v4Actions = {}
local priorGetDevice = GetDevice
local priorAgl = LoGetAltitudeAboveGroundLevel
local priorVel = LoGetVectorVelocity
GetDevice = function(id)
    if id == 0 then
        return {
            get_argument_value = function(_self, argId)
                if argId == 510 then return 1.0 end
                if argId == 114 then return 1.0 end
                if argId == 93 then return 0.72 end
                return 0.0
            end,
        }
    end
    return {
        performClickableAction = function(_self, cmd, val)
            v4Actions[#v4Actions + 1] = {dev = id, cmd = cmd, val = val}
        end,
    }
end
LoGetAltitudeAboveGroundLevel = function() return 2.0 end
LoGetVectorVelocity = function() return {x = 0, y = 0, z = 0} end
modelTime = 50.0
LuaExportStart()
-- (1) Allowlisted ground startup switch (MAIN PWR: dev 3, cmd 3001, val 1.0) executes once.
commandSocket.received[#commandSocket.received + 1] =
    "DCSAI/4|a401|1|50.200000|1|0|0|0|0|1|1|3|3001|1.0"
LuaExportBeforeNextFrame()
LuaExportBeforeNextFrame() -- same sequence deduplicates; must not double-click
assert(#v4Actions == 1 and v4Actions[1].dev == 3 and v4Actions[1].cmd == 3001,
    "allowlisted startup cockpit click failed or duplicated")
assert(DCSAIPilotExport.cockpitActionApplied == true, "cockpitActionApplied not set")
-- (2) Weapon / Master Arm click (MMC dev 19, MasterArmSw=3002) is strictly rejected.
commandSocket.received[#commandSocket.received + 1] =
    "DCSAI/4|a401|2|50.200000|1|0|0|0|0|1|1|19|3002|1.0"
LuaExportBeforeNextFrame()
assert(#v4Actions == 1, "Master Arm switch was not blocked by allowlist")
assert(DCSAIPilotExport.faultReason == "disallowed cockpit action",
    "unexpected fault reason: " .. tostring(DCSAIPilotExport.faultReason))
-- (3) CMDS (dev 32) and HOTAS weapon release (dev 16, cmd 3022) strictly rejected.
commandSocket.received[#commandSocket.received + 1] =
    "DCSAI/4|a402|1|50.200000|1|0|0|0|0|1|1|32|3001|1.0"
LuaExportBeforeNextFrame()
assert(#v4Actions == 1 and DCSAIPilotExport.faultReason == "disallowed cockpit action")
commandSocket.received[#commandSocket.received + 1] =
    "DCSAI/4|a403|1|50.200000|1|0|0|0|0|1|1|16|3022|1.0"
LuaExportBeforeNextFrame()
assert(#v4Actions == 1 and DCSAIPilotExport.faultReason == "disallowed cockpit action")
-- (4) Ground-only switch rejected when airborne (agl > 15 m).
LoGetAltitudeAboveGroundLevel = function() return 500.0 end
LoGetVectorVelocity = function() return {x = 150, y = 0, z = 0} end
commandSocket.received[#commandSocket.received + 1] =
    "DCSAI/4|a404|1|50.200000|1|0|0|0|0|0|0|3|3001|1.0"
LuaExportBeforeNextFrame()
assert(#v4Actions == 1 and DCSAIPilotExport.faultReason == "ground cockpit action requested outside ground envelope",
    "ground-only switch allowed airborne: " .. tostring(DCSAIPilotExport.faultReason))
-- (5) Airborne-permitted non-combat action (AIR REFUEL switch dev 4, cmd 3008) succeeds.
commandSocket.received[#commandSocket.received + 1] =
    "DCSAI/4|a405|1|50.200000|1|0|0|0|0|0|0|4|3008|1.0"
LuaExportBeforeNextFrame()
assert(#v4Actions == 2 and v4Actions[2].dev == 4 and v4Actions[2].cmd == 3008)
-- (6) v4 telemetry reports cockpit indicators cleanly.
modelTime = 50.1
LuaExportAfterNextFrame()
local lastV4 = telemetryPackets[#telemetryPackets]
assert(string.find(lastV4, '"main_pwr":1', 1, true), lastV4)
assert(string.find(lastV4, '"nws_engaged":1', 1, true), lastV4)
assert(string.find(lastV4, '"oil_pct":72', 1, true), lastV4)
-- (7) DCSAI/5 closed-test IQT/MQT combat bridge is rejected by default.
DCSAIPilotExport.iqtCombatEnabled = false
local v5Base = #v4Actions
commandSocket.received[#commandSocket.received + 1] =
    "DCSAI/5|a501|1|50.250000|1|0|0|0|0|0|0|19|3002|1.0"
LuaExportBeforeNextFrame()
assert(#v4Actions == v5Base and DCSAIPilotExport.faultReason == "IQT combat cockpit bridge is not enabled",
    "DCSAI/5 must be rejected without explicit opt-in: " .. tostring(DCSAIPilotExport.faultReason))
-- (8) With opt-in enabled, DCSAI/5 allows F-16 combat switches, while DCSAI/4 STILL blocks them.
DCSAIPilotExport.iqtCombatEnabled = true
commandSocket.received[#commandSocket.received + 1] =
    "DCSAI/4|a502|1|50.250000|1|0|0|0|0|0|0|19|3002|1.0"
LuaExportBeforeNextFrame()
assert(#v4Actions == v5Base and DCSAIPilotExport.faultReason == "disallowed cockpit action",
    "DCSAI/4 must still reject combat switches even with IQT opt-in")
commandSocket.received[#commandSocket.received + 1] =
    "DCSAI/5|a503|1|50.250000|1|0|0|0|0|0|0|19|3002|1.0"
LuaExportBeforeNextFrame()
assert(#v4Actions == v5Base + 1 and v4Actions[#v4Actions].dev == 19 and v4Actions[#v4Actions].cmd == 3002)
-- (9) Disarming an active DCSAI/5 session automatically releases HOTAS buttons and safes Master Arm & Laser.
commandSocket.received[#commandSocket.received + 1] =
    "DCSAI/5|a503|2|50.250000|0|0|0|0|0|0|0|0|0|0.0"
LuaExportBeforeNextFrame()
local safedMasterArm, safedLaser, releasedWpnRel = false, false, false
for i = v5Base + 2, #v4Actions do
    local a = v4Actions[i]
    if a.dev == 19 and a.cmd == 3002 and a.val == 0.0 then safedMasterArm = true end
    if a.dev == 22 and a.cmd == 3004 and a.val == 0.0 then safedLaser = true end
    if a.dev == 16 and a.cmd == 3022 and a.val == 0.0 then releasedWpnRel = true end
end
assert(safedMasterArm and safedLaser and releasedWpnRel, "DCSAI/5 disarm did not safe Master Arm / Laser / WPN REL")
DCSAIPilotExport.iqtCombatEnabled = false

LuaExportStop()
GetDevice = priorGetDevice
LoGetAltitudeAboveGroundLevel = priorAgl
LoGetVectorVelocity = priorVel

print("PASS DCS AI Pilot Export.lua mock, expiry, reset, actuator-fault, timing, and IQT DCSAI/5 regressions")
