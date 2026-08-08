-- Standalone mock verification for DCSAIPilotExport.lua.

package.loaded["socket"] = nil

local telemetryPackets = {}
local commandSocket = nil
local commands = {}
local modelTime = 10.0

package.preload["socket"] = function()
    return {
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
assert(string.find(telemetryPackets[1], '"version":2', 1, true))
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

print("PASS DCS AI Pilot Export.lua mock")
