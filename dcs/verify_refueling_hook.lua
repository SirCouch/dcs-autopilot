-- Cross-language fixture, read-only API contract, offline gate, dispatch parity.
local hookPath = assert(arg[1], "hook path required")
local outputPath = arg[2]
local timingOutputPath = arg[3]
local now, modelTime, multiplayer, track = 10, 100, false, false
local callbacks, packets, dispatched, maximumLength = nil, {}, 0, 0
local diagnostics = {}
local radioPackets = {}
local tankerLines = {}
local timingPackets, wallTime, installDelay, captureDelay = {}, 1000, 0, 0
local priorSocket, priorRequire = package.loaded.socket, require
package.loaded.socket = {gettime=function() return wallTime end,
    udp=function() error("read-only timing must not create a socket") end,
    tcp=function() error("read-only timing must not create a socket") end}
log = {INFO=1, write=function(_, _, message)
    if message:find("DCS_AI_PILOT_REFUEL_HOOK_TIMING|", 1, true) then
        timingPackets[#timingPackets+1] = message
    else
        radioPackets[#radioPackets+1]=message
    end
end}
local function compileIn(source, environment)
    if loadstring and setfenv then
        local chunk, err = loadstring(source)
        if chunk then setfenv(chunk, environment) end
        return chunk, err
    end
    return load(source, "mock refueling", "t", environment)
end
local environment = setmetatable({}, {__index=_G})
environment.loadstring = function(source) return compileIn(source, environment) end
environment.env = { mission={coalition={blue={country={{plane={group={{units={
    {unitId=42, type="F-16C_50", skill="Player", name="Viper"}
}}}}}}}}}, info=function(message)
    if string.sub(message, 1, 25) == "DCS_AI_PILOT_REFUEL_DIAG|" then
        diagnostics[#diagnostics+1] = message
        return
    end
    if string.sub(message, 1, 21) == "DCS_AI_PILOT_TANKERS|" then
        tankerLines[#tankerLines+1] = string.sub(message, 22)
        return
    end
    local prefix = "DCS_AI_PILOT_REFUEL|"
    assert(string.sub(message, 1, #prefix) == prefix)
    packets[#packets+1] = string.sub(message, #prefix+1)
end }
local receiver = {
    getID=function() return 16777242 end, -- runtime ID differs from GUI slot ID
    getCallsign=function() return "Colt11" end,
    getTypeName=function() return "F-16C_50" end,
    inAir=function() return true end,
    getPosition=function() return {p={x=0,y=4000,z=0}} end,
    getCoalition=function() return 2 end,
    getFuel=function() return 0.6 end,
}
environment.Unit = {getByName=function(name) assert(name == "Viper"); return receiver end}
local tanker = {
    getID=function() return 16777243 end,
    getCallsign=function() return "Texaco11" end,
    getCoalition=function() return 2 end,
    getName=function() return 'Texaco|"1"' end,
    getTypeName=function() return "KC-135" end,
    inAir=function() return true end,
    getPosition=function()
        return {p={x=65,y=4012,z=0}, x={x=1,y=0,z=0}, y={x=0,y=1,z=0}, z={x=0,y=0,z=1}}
    end,
    getVelocity=function() return {x=150,y=0,z=0} end,
}
environment.coalition = {
    service={TANKER=7},
    getPlayers=function(side) return side == 2 and {receiver} or {} end,
    getServiceProviders=function(side, service)
        assert(side == 2 and service == 7, "must request only friendly tanker services")
        return {tanker}
    end,
}
net = {dostring_in=function(target, source)
    if source:find("__DCSAIPilotRefuelChunks", 1, true) then wallTime=wallTime+installDelay end
    if source:find("pcall(DCSAIPilotRefuelCapture,", 1, true) then wallTime=wallTime+captureDelay end
    dispatched = dispatched + 1
    maximumLength = math.max(maximumLength, #source)
    assert(#source < 4096, "DCS cross-state source limit exceeded")
    if target == "scripting" then assert(compileIn(source, environment))() end
    return "", false -- execution succeeds while the DCS return value is discarded
end}
DCS = {
    isMultiplayer=function() return multiplayer end,
    isServer=function() return true end,
    isTrackPlaying=function() return track end,
    getRealTime=function() return now end,
    getPlayerUnit=function() return "42" end,
    getMissionFilename=function() return "refueling.miz" end,
    setUserCallbacks=function(value) callbacks=value end,
}
Export = {
    LoGetPlayerPlaneId=function() return 16777242 end,
    LoGetSelfData=function()
        return {Name="F-16C_50", Position={x=0,y=4000,z=0}, Heading=0,Pitch=0,Bank=0}
    end,
    LoGetModelTime=function() return modelTime end,
    LoGetVectorVelocity=function() return {x=150,y=0,z=0} end,
    LoGetAngularVelocity=function() return {x=0,y=0,z=0} end,
    LoGetIndicatedAirSpeed=function() return 150 end,
    LoGetTrueAirSpeed=function() return 150 end,
    LoGetVerticalVelocity=function() return 0 end,
    LoGetAltitudeAboveGroundLevel=function() return 4000 end,
    LoGetAircraftDrawArgumentValue=function() return 0 end,
    GetDevice=function(id)
        if id == 36 or id == 38 then return {
            get_frequency=function() return id == 36 and 251000000 or 127000000 end,
            get_modulation=function() return 0 end, is_on=function() return true end,
            set_frequency=function() error("observer cannot tune radios") end,
        } end
        return {get_argument_value=function(_, index)
        return (index == 555 or index == 113) and 1 or 0
    end} end,
    LoSetCommand=function() error("read-only hook must not command the aircraft") end,
}
assert(loadfile(hookPath))()
assert(callbacks)
callbacks.onMissionLoadEnd()
callbacks.onSimulationFrame()
now, modelTime = now + .06, modelTime + .06
callbacks.onSimulationFrame()
assert(#packets == 1, "second pose should produce exactly one capture")
-- v6: the frame carries the tanker's real type; the radio flag is evidence,
-- false until DCS has delivered a radio callback.
assert(string.find(packets[1], '"aircraft":"KC-135"', 1, true), "tanker type from getTypeName")
assert(string.find(packets[1], '"radio_observer_available":false', 1, true),
       "radio observer must not be claimed before any callback")
assert(string.find(packets[1], '"hook_version":6', 1, true))
-- v6: a 1 Hz directory of every friendly tanker at any range.
assert(#tankerLines == 1, "expected one tanker directory line, got " .. #tankerLines)
assert(string.find(tankerLines[1], '"schema":"DCSAI_TANKERS/1"', 1, true))
assert(string.find(tankerLines[1], '"aircraft":"KC-135","callsign":"Texaco11"', 1, true))
assert(string.find(tankerLines[1], '"distance_m":66.1', 1, true), tankerLines[1])
callbacks.onRadioCommand({event=123, recipient="Texaco"})
callbacks.onRadioMessage('Texaco: cleared contact', 5)
assert(#radioPackets == 2 and string.find(radioPackets[1], '"onRadioCommand"', 1, true))
assert(radioPackets[2]:find('"receiver_radios"', 1, true)
    and radioPackets[2]:find('251000000', 1, true)
    and radioPackets[2]:find('"COM1/UHF"', 1, true), "independent cockpit radio readback")
assert(string.find(packets[#packets], '"ready_precontact":false', 1, true),
       "unqualified native callback text must not authorize control")
local radioFrameAt = #packets
local originalCallbacks = 0
Message = {wMsgLeaderReadyPreContact=11, wMsgTankerClearedContact=12,
           wMsgTankerReturnPreContact=13, wMsgTankerBreakawayBreakaway=14}
local panel = {
    onMsgStart=function() originalCallbacks=originalCallbacks+1; return "start" end,
    onMsgEvent=function() originalCallbacks=originalCallbacks+1; return "event" end,
}
package.loaded["RadioCommandDialogsPanel"] = panel
local ownComm, tankerComm = {getUnit=function() return receiver end}, {getUnit=function() return tanker end}
local function msg(event, sender, recipient)
    return {getEvent=function() return event end, getSender=function() return sender end,
            getReceiver=function() return recipient end}
end
now, modelTime = now + .06, modelTime + .06
callbacks.onSimulationFrame()
assert(#packets > radioFrameAt and string.find(packets[#packets],
       '"radio_observer_available":true', 1, true), "callback delivery is now evidenced")
assert(panel.onMsgStart(msg(11, ownComm, tankerComm), ownComm, "ready") == "start")
assert(panel.onMsgEvent(12, tankerComm) == "event")
assert(originalCallbacks == 2, "observer must preserve original callback and return values")
-- Mission API fallback is narrower than the GUI service-provider API.
environment.coalition.service, environment.coalition.getServiceProviders = nil, nil
environment.Group = {Category={AIRPLANE=0}}
environment.coalition.getGroups = function(side, category)
    assert(side == 2 and category == 0)
    return {{getUnits=function() return {tanker} end}}
end
now, modelTime = now + .06, modelTime + .06
callbacks.onSimulationFrame()
assert(string.find(packets[#packets], '"ready_precontact":true', 1, true))
assert(string.find(packets[#packets], '"clearance":"cleared"', 1, true))
local otherComm = {getUnit=function() return setmetatable({getID=function() return 555 end},
    {__index=receiver}) end}
panel.onMsgStart(msg(14, tankerComm, otherComm), otherComm, "not our breakaway")
now, modelTime = now + .06, modelTime + .06
callbacks.onSimulationFrame()
assert(string.find(packets[#packets], '"clearance":"cleared"', 1, true),
       "must ignore another receiver's radio clearance")
panel.onMsgEvent(14, tankerComm)
now, modelTime = now + .06, modelTime + .06
callbacks.onSimulationFrame()
assert(string.find(packets[#packets], '"clearance":"breakaway"', 1, true))
local before = dispatched
multiplayer = true
callbacks.onRadioMessage("ignore multiplayer", 5)
assert(#radioPackets == 2, "native radio capture must stay offline-only")
now = now + 1
callbacks.onSimulationFrame()
assert(dispatched == before, "multiplayer must not dispatch mission reads")
multiplayer, track = false, true
callbacks.onSimulationFrame()
assert(dispatched == before, "track playback must not dispatch")
track = false
Export.GetDevice = nil
now, modelTime = now + .06, modelTime + .06
callbacks.onSimulationFrame()
assert(string.find(packets[#packets], '"contact":null', 1, true), "unknown indicator must stay null")
callbacks.onMissionLoadEnd()
now, modelTime = now + .06, modelTime + .06
callbacks.onSimulationFrame()
now, modelTime = now + .06, modelTime + .06
callbacks.onSimulationFrame()
assert(string.find(packets[#packets], '"ready_precontact":false', 1, true), "mission reset revokes radio state")
-- Native callbacks use the actual live English subtitle shape. Ready alone
-- lacks a recipient: it cannot authorize anything without addressed intent,
-- exact occupied receiver callsign and an isolated, unambiguous tanker pair.
package.loaded["RadioCommandDialogsPanel"] = nil
local neighbors = {receiver, tanker}
environment.coalition.getGroups = function() return {{getUnits=function() return neighbors end}} end
local function tick()
    now, modelTime = now + .06, modelTime + .06
    callbacks.onSimulationFrame()
    return packets[#packets]
end
callbacks.onRadioMessage("PLAYER: ready pre-contact", 2.81)
assert(string.find(tick(), '"ready_precontact":false', 1, true))
callbacks.onRadioMessage("PLAYER: Texaco1-1, Colt 1, request rejoin", 6)
callbacks.onRadioMessage("TANKER (Texaco1-1): cleared contact", 3)
assert(string.find(tick(), '"ready_precontact":false', 1, true))
callbacks.onRadioMessage("PLAYER: ready pre-contact", 2.81)
callbacks.onRadioMessage("TANKER (Texaco1-1): Colt 1, Texaco1-1, chicks in tow, 1 mile trail, at 25000", 9)
assert(string.find(tick(), '"clearance":"return_precontact"', 1, true))
callbacks.onRadioMessage("TANKER (Arco1-1): cleared contact", 3)
assert(string.find(tick(), '"clearance":"return_precontact"', 1, true))
callbacks.onRadioMessage("TANKER (Texaco1-1): cleared contact", 3)
assert(string.find(tick(), '"clearance":"cleared"', 1, true))
local otherReceiver = setmetatable({getID=function() return 900 end}, {__index=receiver})
neighbors = {receiver, tanker, otherReceiver}
assert(string.find(tick(), '"ready_precontact":false', 1, true),
       "native subtitles must not authorize a pair with another possible receiver nearby")
-- An addressed clearance names this receiver, so a nearby aircraft no longer
-- blocks the binding; the tanker callsign must still be unambiguous.
callbacks.onRadioMessage("PLAYER: ready pre-contact", 2.81)
callbacks.onRadioMessage("TANKER (Texaco1-1): Colt 1, Texaco1-1, cleared contact", 3)
local addressedFrame = tick()
assert(string.find(addressedFrame, '"ready_precontact":true', 1, true),
       "addressed clearance must bind despite another aircraft nearby")
assert(string.find(addressedFrame, '"clearance":"cleared"', 1, true))
callbacks.onRadioMessage("TANKER (Texaco1-1): cleared contact", 3)
assert(string.find(tick(), '"ready_precontact":false', 1, true),
       "a later unaddressed clearance falls back to the isolation rule")
neighbors = {receiver, tanker, setmetatable({getID=function() return 901 end}, {__index=tanker})}
assert(string.find(tick(), '"ready_precontact":false', 1, true), "ambiguous tanker callsign must fail closed")
neighbors = {receiver, tanker}
callbacks.onRadioMessage("PLAYER: Texaco1-1, Ford 1, request rejoin", 6)
callbacks.onRadioMessage("PLAYER: ready pre-contact", 2.81)
assert(string.find(tick(), '"ready_precontact":false', 1, true), "wrong receiver callsign must not match")
callbacks.onMissionLoadEnd()
tick()
assert(string.find(tick(), '"ready_precontact":false', 1, true))

-- Timing remains optional, read-only and independent of the observation wire.
local function timingValue(record, field)
    return assert(tonumber(record:match('"'..field..'":([%d.eE+%-]+)')), field.." missing/invalid")
end
local function checkTiming(record)
    assert(record:find('"schema":"DCSAI_REFUEL_HOOK_TIMING/1"', 1, true))
    assert(record:find('"clock":"socket.gettime"', 1, true))
    for _, field in ipairs({"wall_time_s", "model_time_s", "frames", "work_s", "install_s",
            "observer_s", "prepare_s", "capture_s"}) do
        local value = timingValue(record, field)
        assert(value >= 0 and value == value and value < math.huge, "finite nonnegative "..field)
    end
    local frames = timingValue(record, "frames")
    assert(frames > 0 and frames == math.floor(frames), "positive integer invocation count")
end
local timingBefore = #timingPackets
callbacks.onMissionLoadEnd()
installDelay = .002
tick()
assert(#timingPackets == timingBefore+1, "slow installation must emit timing immediately")
local installed = timingPackets[#timingPackets]
checkTiming(installed)
assert(timingValue(installed, "install_s") >= .02, "installation delay is attributed")
assert(timingValue(installed, "work_s") >= timingValue(installed, "install_s")-1e-8)
assert(timingValue(installed, "capture_s") < .001, "install is not capture work")
installDelay, captureDelay = 0, .014
tick()
local captured = timingPackets[#timingPackets]
assert(#timingPackets == timingBefore+2, "slow capture must emit timing immediately")
checkTiming(captured)
assert(timingValue(captured, "capture_s") >= .0279, "both dispatch paths are measured")
assert(timingValue(captured, "install_s") == 0, "emission resets window maxima")
captureDelay = 0
local earlierTime, periodicBefore = modelTime, #timingPackets
wallTime = wallTime + 60 -- The simulator is paused; no hook work executes here.
now = now + 60
callbacks.onSimulationFrame()
assert(modelTime == earlierTime and #timingPackets == periodicBefore+1)
local paused = timingPackets[#timingPackets]
checkTiming(paused)
assert(timingValue(paused, "work_s") < .001, "paused wall time must not inflate work")
callbacks.onMissionLoadEnd()
wallTime = wallTime + 60
local resetBefore = #timingPackets
tick()
assert(#timingPackets == resetBefore, "mission reset clears the reporting interval")
wallTime = wallTime+1.1
tick()
assert(#timingPackets == resetBefore+1, "fast invocations still report once per second")
checkTiming(timingPackets[#timingPackets])
assert(timingValue(timingPackets[#timingPackets], "work_s") < .001)

local timingLogger, beforeLoggerFault = log.write, #packets
log.write = function(category, level, message)
    if message:find("DCS_AI_PILOT_REFUEL_HOOK_TIMING|", 1, true) then
        error("diagnostic logger unavailable")
    end
    return timingLogger(category, level, message)
end
captureDelay = .014
tick()
assert(#packets > beforeLoggerFault, "diagnostic logging failure must not interrupt native capture")
log.write, captureDelay = timingLogger, 0
local offlineDispatches, offlineTimings = dispatched, #timingPackets
wallTime, now = wallTime+2, now+2
multiplayer = true
callbacks.onSimulationFrame()
multiplayer, track = false, true
callbacks.onSimulationFrame()
track = false
assert(dispatched == offlineDispatches and #timingPackets == offlineTimings,
    "timing must retain offline and playback guards")

-- Missing, throwing, invalid and backwards clocks cannot suppress capture.
local measuredCallbacks = callbacks
for _, clockCase in ipairs({"absent", "throws", "nan", "backwards"}) do
    if clockCase == "absent" then
        package.loaded.socket = nil
        require = function(name) assert(name == "socket"); error("no optional socket module") end
    else
        require = priorRequire
        package.loaded.socket = {gettime=function()
            if clockCase == "throws" then error("clock unavailable") end
            if clockCase == "nan" then return 0/0 end
            wallTime=wallTime-.01
            return wallTime
        end}
    end
    assert(loadfile(hookPath))()
    callbacks.onMissionLoadEnd()
    local packetBefore, clockTimingBefore = #packets, #timingPackets
    tick()
    tick()
    assert(#packets > packetBefore, clockCase.." timing clock must not break native capture")
    assert(#timingPackets == clockTimingBefore, "invalid clock must not create timing evidence")
end
callbacks, require, package.loaded.socket = measuredCallbacks, priorRequire, priorSocket
if outputPath then
    local file = assert(io.open(outputPath, "w"))
    file:write(packets[1], "\n")
    file:close()
    -- v6 tanker directory lines, as they appear in dcs.log.
    file = assert(io.open(outputPath .. ".tankers.log", "w"))
    for _, line in ipairs(tankerLines) do
        file:write("INFO    SCRIPTING (Main): DCS_AI_PILOT_TANKERS|", line, "\n")
    end
    file:close()
end
if timingOutputPath then
    local file = assert(io.open(timingOutputPath, "w"))
    local marker = "DCS_AI_PILOT_REFUEL_HOOK_TIMING|"
    for _, record in ipairs(timingPackets) do
        assert(record:sub(1, #marker) == marker)
        file:write(record:sub(#marker+1), "\n")
    end
    file:close()
end
print("PASS refueling read-only hook and optional phase timing; Lua/Python fixture emitted; maximum dispatch "
    .. maximumLength)
