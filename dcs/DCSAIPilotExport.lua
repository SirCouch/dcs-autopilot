-- DCSAIPilotExport v2
-- Ownship telemetry and guarded localhost-only axis-command bridge.

DCSAIPilotExport = DCSAIPilotExport or {}
local Bridge = DCSAIPilotExport

if Bridge._installed then
    return
end
Bridge._installed = true

Bridge.host = "127.0.0.1"
Bridge.telemetryPort = 34390
Bridge.commandPort = 34391
Bridge.period_s = 0.05
Bridge.pitchCommandSign = 1.0 -- Change only if a module maps command 2001 in reverse.
Bridge.rollCommandSign = 1.0
Bridge.rudderCommandSign = 1.0
Bridge.gearToggleCommand = rawget(_G, "iCommandPlaneGear") or 68
Bridge.wheelBrakeOnCommand = rawget(_G, "iCommandPlaneWheelBrakeOn") or 74
Bridge.wheelBrakeOffCommand = rawget(_G, "iCommandPlaneWheelBrakeOff") or 75
Bridge.sequence = 0
Bridge.lastSend_t = -1000
Bridge.lastHeartbeat_t = -1000
Bridge.telemetryUdp = nil
Bridge.commandUdp = nil
Bridge.command = nil
Bridge.lastSession = nil
Bridge.lastCommandSequence = -1
Bridge.wasApplying = false
Bridge.lastApplied = nil
Bridge.lastGearDesired = nil
Bridge.gearToggleIssued = false
Bridge.wheelBrakeApplied = false

local socketOk, socketModule = pcall(require, "socket")

local function writeLog(level, message)
    if log and type(log.write) == "function" then
        pcall(log.write, "DCS AI Pilot", level or log.INFO, tostring(message))
    end
end

local function runProtected(label, callback)
    local ok, result = pcall(callback)
    if not ok then
        writeLog(log and log.ERROR, label .. ": " .. tostring(result))
    end
    return ok, result
end

local function callValue(callback)
    if type(callback) ~= "function" then
        return nil
    end
    local ok, value = pcall(callback)
    return ok and value or nil
end

local function clamp(value, lower, upper)
    return math.max(lower, math.min(upper, value))
end

local function jsonNumber(value)
    if type(value) ~= "number" or value ~= value or value == math.huge or value == -math.huge then
        return "null"
    end
    return string.format("%.12g", value)
end

local function jsonString(value)
    local text = tostring(value or "")
    text = string.gsub(text, "\\", "\\\\")
    text = string.gsub(text, '"', '\\"')
    text = string.gsub(text, "[%z\1-\31]", "")
    return '"' .. text .. '"'
end

local function vectorJson(value)
    if type(value) ~= "table" then
        return "null"
    end
    return string.format(
        '{"x":%s,"y":%s,"z":%s}',
        jsonNumber(value.x),
        jsonNumber(value.y),
        jsonNumber(value.z)
    )
end

local function controlAckJson()
    local applied = Bridge.lastApplied
    if not applied then
        return '{"active":false,"session":null,"sequence":null}'
    end
    local gearJson = "null"
    if applied.gear == 0 then
        gearJson = "false"
    elseif applied.gear == 1 then
        gearJson = "true"
    end
    return table.concat({
        '{"active":', Bridge.wasApplying and "true" or "false",
        ',"session":', jsonString(applied.session),
        ',"sequence":', tostring(applied.sequence),
        ',"pitch":', jsonNumber(applied.pitch),
        ',"roll":', jsonNumber(applied.roll),
        ',"rudder":', jsonNumber(applied.rudder),
        ',"throttle":', jsonNumber(applied.throttle),
        ',"gear_down":', gearJson,
        ',"wheel_brake":', applied.wheelBrake and "true" or "false", '}'
    })
end

local function ensureSockets()
    if not socketOk or not socketModule or type(socketModule.udp) ~= "function" then
        return false
    end
    if not Bridge.telemetryUdp then
        local ok, udp = pcall(socketModule.udp)
        if ok and udp then
            pcall(udp.settimeout, udp, 0)
            local peerOk, peerResult = pcall(
                udp.setpeername, udp, Bridge.host, Bridge.telemetryPort
            )
            if peerOk and peerResult then
                Bridge.telemetryUdp = udp
            else
                pcall(udp.close, udp)
            end
        end
    end
    if not Bridge.commandUdp then
        local ok, udp = pcall(socketModule.udp)
        if ok and udp then
            pcall(udp.settimeout, udp, 0)
            local bindOk, bindResult = pcall(
                udp.setsockname, udp, Bridge.host, Bridge.commandPort
            )
            if bindOk and bindResult then
                Bridge.commandUdp = udp
            else
                pcall(udp.close, udp)
            end
        end
    end
    return Bridge.telemetryUdp ~= nil and Bridge.commandUdp ~= nil
end

local function sendPacket(packet)
    if not ensureSockets() or not Bridge.telemetryUdp then
        return
    end
    local ok = pcall(Bridge.telemetryUdp.send, Bridge.telemetryUdp, packet)
    if not ok then
        pcall(Bridge.telemetryUdp.close, Bridge.telemetryUdp)
        Bridge.telemetryUdp = nil
    end
end

local function heartbeat(modelTime)
    if modelTime - Bridge.lastHeartbeat_t < 1.0 then
        return
    end
    Bridge.lastHeartbeat_t = modelTime
    sendPacket(string.format(
        '{"source":"DCSAIPilot","kind":"telemetry","version":2,'
            .. '"sequence":%d,"model_time":%s,"aircraft":null,"control_ack":%s}',
        Bridge.sequence,
        jsonNumber(modelTime),
        controlAckJson()
    ))
end

local function collectAndSend()
    local modelTime = callValue(LoGetModelTime) or 0
    if modelTime < Bridge.lastSend_t then
        Bridge.lastSend_t = -1000
    end
    if modelTime - Bridge.lastSend_t < Bridge.period_s then
        return
    end
    Bridge.lastSend_t = modelTime
    Bridge.sequence = Bridge.sequence + 1

    local selfData = callValue(LoGetSelfData)
    if type(selfData) ~= "table" or type(selfData.Position) ~= "table" then
        heartbeat(modelTime)
        return
    end
    local velocity = callValue(LoGetVectorVelocity)
    local angularVelocity = callValue(LoGetAngularVelocity)
    local acceleration = callValue(LoGetAccelerationUnits)
    local ias = callValue(LoGetIndicatedAirSpeed)
    local tas = callValue(LoGetTrueAirSpeed)
    local verticalSpeed = callValue(LoGetVerticalVelocity)
    -- The live F-16 export returns geometric AoA in degrees even though the
    -- legacy DCS Export.lua reference labels LoGetAngleOfAttack as radians.
    -- Keep the wire field truthful and normalize it before transmission.
    local aoaDegrees = callValue(LoGetAngleOfAttack)
    local aoa = type(aoaDegrees) == "number" and math.rad(aoaDegrees) or nil
    local mach = callValue(LoGetMachNumber)
    local agl = callValue(LoGetAltitudeAboveGroundLevel)
    local gearNose = callValue(function()
        return LoGetAircraftDrawArgumentValue(0)
    end)
    local gearRight = callValue(function()
        return LoGetAircraftDrawArgumentValue(3)
    end)
    local gearLeft = callValue(function()
        return LoGetAircraftDrawArgumentValue(5)
    end)

    sendPacket(table.concat({
        '{"source":"DCSAIPilot","kind":"telemetry","version":2',
        ',"sequence":', tostring(Bridge.sequence),
        ',"model_time":', jsonNumber(modelTime),
        ',"aircraft":', jsonString(selfData.Name),
        ',"position_m":', vectorJson(selfData.Position),
        ',"attitude_rad":{"heading":', jsonNumber(selfData.Heading),
        ',"pitch":', jsonNumber(selfData.Pitch),
        ',"bank":', jsonNumber(selfData.Bank), '}',
        ',"velocity_mps":', vectorJson(velocity),
        ',"angular_velocity_rps":', vectorJson(angularVelocity),
        ',"acceleration_g":', vectorJson(acceleration),
        ',"ias_mps":', jsonNumber(ias),
        ',"tas_mps":', jsonNumber(tas),
        ',"vertical_speed_mps":', jsonNumber(verticalSpeed),
        ',"aoa_rad":', jsonNumber(aoa),
        ',"mach":', jsonNumber(mach),
        ',"agl_m":', jsonNumber(agl),
        ',"gear":{"nose":', jsonNumber(gearNose),
        ',"right":', jsonNumber(gearRight),
        ',"left":', jsonNumber(gearLeft), '}',
        ',"control_ack":', controlAckJson(), '}',
    }))
end

local numberPattern = "([%+%-]?[%d%.eE]+)"
local function parseCommand(packet)
    local pattern = "^DCSAI/2|([0-9a-f]+)|(%d+)|" .. numberPattern
        .. "|([01])|" .. numberPattern .. "|" .. numberPattern
        .. "|" .. numberPattern .. "|" .. numberPattern .. "|([%-]?%d+)|([01])$"
    local session, sequence, expires, armed, pitch, roll, rudder, throttle, gear, wheelBrake =
        string.match(packet, pattern)
    if not session then
        return nil
    end
    local command = {
        session = session,
        sequence = tonumber(sequence),
        expires = tonumber(expires),
        armed = armed == "1",
        pitch = tonumber(pitch),
        roll = tonumber(roll),
        rudder = tonumber(rudder),
        throttle = tonumber(throttle),
        gear = tonumber(gear),
        wheelBrake = wheelBrake == "1",
    }
    for _, key in ipairs({"sequence", "expires", "pitch", "roll", "rudder", "throttle", "gear"}) do
        local value = command[key]
        if type(value) ~= "number" or value ~= value then
            return nil
        end
    end
    if command.gear ~= -1 and command.gear ~= 0 and command.gear ~= 1 then
        return nil
    end
    return command
end

local function receiveCommands()
    if not ensureSockets() or not Bridge.commandUdp then
        return
    end
    for _ = 1, 16 do
        local packet = Bridge.commandUdp:receive()
        if not packet then
            break
        end
        local command = parseCommand(packet)
        if command then
            local newSession = command.session ~= Bridge.lastSession
            if newSession or command.sequence > Bridge.lastCommandSequence then
                Bridge.lastSession = command.session
                Bridge.lastCommandSequence = command.sequence
                Bridge.command = command
            end
        end
    end
end

local function releaseAxes()
    if type(LoSetCommand) == "function" then
        pcall(LoSetCommand, 2001, 0.0)
        pcall(LoSetCommand, 2002, 0.0)
        pcall(LoSetCommand, 2003, 0.0)
        if Bridge.wheelBrakeApplied then
            pcall(LoSetCommand, Bridge.wheelBrakeOffCommand)
            Bridge.wheelBrakeApplied = false
        end
    end
end

local function gearPosition()
    if type(LoGetAircraftDrawArgumentValue) ~= "function" then
        return nil
    end
    local nose = callValue(function() return LoGetAircraftDrawArgumentValue(0) end)
    local right = callValue(function() return LoGetAircraftDrawArgumentValue(3) end)
    local left = callValue(function() return LoGetAircraftDrawArgumentValue(5) end)
    if type(nose) ~= "number" or type(right) ~= "number" or type(left) ~= "number" then
        return nil
    end
    if math.abs(nose) >= 0.95 and math.abs(right) >= 0.95 and math.abs(left) >= 0.95 then
        return 1
    end
    if math.abs(nose) <= 0.05 and math.abs(right) <= 0.05 and math.abs(left) <= 0.05 then
        return 0
    end
    return -1
end

local function applyGear(command)
    if command.gear == -1 then
        Bridge.lastGearDesired = nil
        Bridge.gearToggleIssued = false
        return true
    end
    if command.gear ~= Bridge.lastGearDesired then
        Bridge.lastGearDesired = command.gear
        Bridge.gearToggleIssued = false
    end
    local position = gearPosition()
    if position == command.gear or position == -1 then
        return true
    end
    if not Bridge.gearToggleIssued then
        local ok = pcall(LoSetCommand, Bridge.gearToggleCommand)
        if ok then
            Bridge.gearToggleIssued = true
        end
        return ok
    end
    return true
end

local function applyWheelBrake(command)
    if command.wheelBrake == Bridge.wheelBrakeApplied then
        return true
    end
    local ok = pcall(
        LoSetCommand,
        command.wheelBrake and Bridge.wheelBrakeOnCommand or Bridge.wheelBrakeOffCommand
    )
    if ok then
        Bridge.wheelBrakeApplied = command.wheelBrake
    end
    return ok
end

local function applyCommand()
    receiveCommands()
    local modelTime = callValue(LoGetModelTime) or 0
    local command = Bridge.command
    local active = command and command.armed and command.expires >= modelTime
    if active and type(LoSetCommand) == "function" then
        local pitchOk = pcall(LoSetCommand, 2001, clamp(command.pitch, -1, 1) * Bridge.pitchCommandSign)
        local rollOk = pcall(LoSetCommand, 2002, clamp(command.roll, -1, 1) * Bridge.rollCommandSign)
        local rudderOk = pcall(LoSetCommand, 2003, clamp(command.rudder, -1, 1) * Bridge.rudderCommandSign)
        -- DCS's exported thrust axis is inverted: +1 idle, -1 full power.
        local throttleOk = pcall(LoSetCommand, 2004, 1.0 - 2.0 * clamp(command.throttle, 0, 1))
        local gearOk = applyGear(command)
        local brakeOk = applyWheelBrake(command)
        Bridge.wasApplying = pitchOk and rollOk and rudderOk and throttleOk and gearOk and brakeOk
        if Bridge.wasApplying then
            Bridge.lastApplied = command
        end
    elseif Bridge.wasApplying then
        releaseAxes()
        Bridge.wasApplying = false
    end
end

local function startBridge()
    ensureSockets()
    writeLog(
        log and log.INFO,
        "bridge started: telemetry 127.0.0.1:34390, commands 127.0.0.1:34391"
    )
end

local function stopBridge()
    releaseAxes()
    for _, key in ipairs({"telemetryUdp", "commandUdp"}) do
        if Bridge[key] then
            pcall(Bridge[key].close, Bridge[key])
            Bridge[key] = nil
        end
    end
end

local previousLuaExportStart = LuaExportStart
LuaExportStart = function()
    if type(previousLuaExportStart) == "function" then
        runProtected("previous LuaExportStart", previousLuaExportStart)
    end
    runProtected("AI pilot start", startBridge)
end

local previousLuaExportBeforeNextFrame = LuaExportBeforeNextFrame
LuaExportBeforeNextFrame = function()
    if type(previousLuaExportBeforeNextFrame) == "function" then
        runProtected("previous LuaExportBeforeNextFrame", previousLuaExportBeforeNextFrame)
    end
    runProtected("AI pilot command", applyCommand)
end

local previousLuaExportAfterNextFrame = LuaExportAfterNextFrame
LuaExportAfterNextFrame = function()
    if type(previousLuaExportAfterNextFrame) == "function" then
        runProtected("previous LuaExportAfterNextFrame", previousLuaExportAfterNextFrame)
    end
    runProtected("AI pilot telemetry", collectAndSend)
end

local previousLuaExportStop = LuaExportStop
LuaExportStop = function()
    runProtected("AI pilot stop", stopBridge)
    if type(previousLuaExportStop) == "function" then
        runProtected("previous LuaExportStop", previousLuaExportStop)
    end
end

writeLog(log and log.INFO, "DCSAIPilotExport.lua loaded; control is disarmed by default")
