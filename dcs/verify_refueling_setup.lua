-- Native setup contract verification. No DCS or aircraft control is required.
local path = assert(arg[1])
local callbacks, incoming, sent = nil, {}, {}
local time, generationMission = 10, "C:\\test\\offline.miz"
local paused, multiplayer, track, aircraft = true, false, false, "F-16C_50"
local door, contact, gear, agl, ias = 0, 0, 0, 4000, 150
local opens, radios = 0, 0
local nativeProbes, modelTime = 0, 0
local nativeEnabled, wrongPlayer, activeService, farTanker, failAfterDispatch = true, false, true, false, false
local tankerType, tankerCoalition, tankerName = "KC-135", 2, "- Arco Tanker"
local radioCommands = {}
local targetFrequency, targetModulation, selectedRadio = 251000000, 0, nil
local radioPowered, tuneWorks, modulationWorks, intercomWorks = true, true, true, true
local frequencies, modulations = {[36]=305000000, [38]=127000000}, {[36]=0, [38]=0}
local targetCommunicator = {getFrequency=function() return targetFrequency end,
    getModulation=function() return targetModulation end}
local radioInfo = {[36]={AM=true, FM=false, displayName="COM1/UHF"},
    [38]={AM=true, FM=true, displayName="COM2/VHF"}}
local nativeDevices = {[39]={is_communicator_available=function() return intercomWorks end,
    make_setup_for_communicator=function() return intercomWorks end,
    set_communicator=function(_, id) selectedRadio=id end}}
for _, id in ipairs({36, 38}) do
    nativeDevices[id] = {is_on=function() return radioPowered end,
        is_frequency_in_range=function(_, frequency)
            return id == 36 and frequency >= 225000000 and frequency <= 399975000
                or id == 38 and frequency >= 30000000 and frequency <= 173975000
        end,
        get_frequency=function() return frequencies[id] end,
        set_frequency=function(_, value) if tuneWorks then frequencies[id]=value end end,
        get_modulation=function() return modulations[id] end,
        set_modulation=function(_, value) if modulationWorks then modulations[id]=value end end}
end
local receiver = {getID=function() return wrongPlayer and 99 or 1 end,
    getTypeName=function() return "F-16C_50" end, getCoalition=function() return 2 end,
    getPoint=function() return {x=0,y=4000,z=0} end}
local tanker = {getID=function() return 2 end, getTypeName=function() return tankerType end,
    getCoalition=function() return tankerCoalition end,
    getPoint=function() return {x=farTanker and 6000 or 130,y=4012,z=0} end,
    getCommunicator=function() return targetCommunicator end}
local sender = {getUnit=function() return receiver end, sendRawMessage=function(_, command, parameters)
    assert(command == 4125 or command == 4127, "only named refueling radio calls")
    assert(#parameters == 1 and parameters[1] == targetCommunicator, "exact addressed tanker")
    assert(selectedRadio and frequencies[selectedRadio] == targetFrequency, "correct tuned transmitter")
    assert(modulations[selectedRadio] == targetModulation, "correct modulation")
    radios=radios+1; radioCommands[#radioCommands+1]=command
    if failAfterDispatch then error("lost dispatch result") end
end}
local radioEnv = setmetatable({
    Message={wMsgLeaderIntentToRefuel=4125, wMsgLeaderReadyPreContact=4127},
    Communicator={MODULATION_AM=0, MODULATION_FM=1}, world={getPlayer=function() return receiver end},
    GetDevice=function(id) return nativeDevices[id] end,
    Unit={getByName=function(name) return name == tankerName and tanker or nil end},
    coalition={service={TANKER=1}, getServiceProviders=function(side, service)
        assert(side == 2 and service == 1); return activeService and {tanker} or {}
    end},
    RadioCommandDialogsPanel={getDataParameter=function(name)
        return ({initialized=nativeEnabled, pUnit=receiver, pComm=sender,
                 intercomId=39, communicators=radioInfo})[name]
    end, setCommunicatorId=function(id) assert(id == selectedRadio) end,
         getCommunicatorId=function() return selectedRadio end},
}, {__index=_G})
local panel = {get_argument_value=function(_, id) return id == 555 and door or contact end}
local fuel = {performClickableAction=function(_, id, value)
    assert(id == 3008 and value == 1, "only the AIR REFUEL OPEN action is permitted")
    opens, door = opens+1, 1
end}
package.loaded.socket = nil
package.preload.socket = function() return {udp=function()
    return {
        settimeout=function(_, value) assert(value == 0) end,
        setsockname=function(_, host, port) assert(host == "127.0.0.1" and port == 34394); return true end,
        close=function() end,
        receivefrom=function()
            local row = table.remove(incoming, 1)
            if row then return row[1], row[2], row[3] end
        end,
        sendto=function(_, packet, host) assert(host == "127.0.0.1"); sent[#sent+1]=packet end,
    }
end} end
package.loaded.Input = nil
package.preload.Input = function() return {getEnvTable=function() return {Actions={}} end} end
DCS = {
    getRealTime=function() return time end, getPause=function() return paused end,
    getMissionFilename=function() return generationMission end, getPlayerUnit=function() return 1 end,
    isMultiplayer=function() return multiplayer end, isServer=function() return true end,
    isTrackPlaying=function() return track end,
    setUserCallbacks=function(value) callbacks=value end,
}
Export = {
    LoGetModelTime=function() return modelTime end,
    LoGetSelfData=function() return {Name=aircraft, Bank=0, Pitch=0} end,
    LoGetAltitudeAboveGroundLevel=function() return agl end,
    LoGetIndicatedAirSpeed=function() return ias end,
    LoGetAircraftDrawArgumentValue=function() return gear end,
    GetDevice=function(id) return id == 0 and panel or id == 4 and fuel or nil end,
    LoSetCommand=function() error("setup must never use axis or shortcut commands") end,
}
net = {dostring_in=function(target, source)
    assert(#source < 4096, "DCS cross-state source limit")
    if source:find("a_do_script", 1, true) then
        assert(target == "mission"); return ""
    end
    assert(target == "server", "native radio probe has only one fixed target")
    assert(not source:find("LoSetCommand", 1, true), "probe cannot send input")
    if not source:find("DCSAAR_NATIVE_DISPATCHED", 1, true) then
        assert(not source:find("sendRawMessage(", 1, true), "probe cannot dispatch radio")
        nativeProbes=nativeProbes+1
    end
    return assert(load(source, "fixed native radio code", "t", radioEnv))(), true
end}
dofile(path)
assert(callbacks)
local serial = 0
local function send(action, ticket, host, port, name)
    serial=serial+1
    local id=string.format("%032x", serial)
    local hex = name and name:gsub(".", function(c) return string.format("%02x", c:byte()) end)
    incoming[#incoming+1]={"DCSAARSETUP/2|" .. id .. "|" .. action
        .. (ticket and "|" .. ticket or "") .. (hex and "|"..hex or ""),
        host or "127.0.0.1", port or 42000}
    local count=#sent
    callbacks.onSimulationFrame()
    local result=#sent > count and sent[#sent] or ""
    return result:match('"ticket":"([0-9a-f]+)"'), result, id
end
local function ok(packet, value)
    assert(packet:find('"ok":' .. tostring(value), 1, true), packet)
end
local ticket, packet, statusId = send("status")
ok(packet, true)
assert(opens == 0 and radios == 0)
if arg[2] then local f=assert(io.open(arg[2], "w")); f:write(packet); f:close() end
_, packet = send("status", nil, "192.0.2.1"); assert(packet == "")
_, packet = send("open"); ok(packet, false)
time=time+.251
_, packet = send("open", ticket); ok(packet, false); assert(opens == 0)
ticket=send("status")
_, packet=send("open", ticket, nil, 42001); ok(packet, false)
_, packet=send("open", ticket); ok(packet, false) -- consumed on invalid sender
ticket=send("status")
generationMission="changed.miz"
_, packet=send("open", ticket); ok(packet, false)
generationMission="C:\\test\\offline.miz"
for _, bad in ipairs({"multiplayer", "track", "aircraft", "gear", "agl", "ias", "contact", "running"}) do
    multiplayer, track, aircraft = bad == "multiplayer", bad == "track",
        bad == "aircraft" and "FA-18C_hornet" or "F-16C_50"
    gear, agl, ias, contact = bad == "gear" and .2 or 0, bad == "agl" and 50 or 4000,
        bad == "ias" and 50 or 150, bad == "contact" and 1 or 0
    paused=bad ~= "running"
    ticket=send("status"); _,packet=send("open", ticket); ok(packet, false)
    assert(opens == 0 and radios == 0)
end
multiplayer, track, aircraft, gear, agl, ias, contact, paused =
    false, false, "F-16C_50", 0, 4000, 150, 0, true
ticket=send("status"); callbacks.onMissionLoadBegin()
_,packet=send("open", ticket); ok(packet, false)
callbacks.onMissionLoadEnd()
ticket=send("status"); _,packet=send("open", ticket); ok(packet, true)
assert(packet:find('"error":""', 1, true), packet)
assert(opens == 1 and radios == 0 and door == 1)
_,packet=send("open", ticket); ok(packet, false)
ticket=send("status"); _,packet=send("open", ticket); ok(packet, true); assert(opens == 1)
ticket=send("status"); _,packet=send("intent", ticket, nil, nil, tankerName); ok(packet, false)
paused=false; modelTime=2
ticket=send("status"); assert(nativeProbes == 1)
ticket=send("status"); assert(nativeProbes == 1 and radios == 0)
_,packet=send("ready", ticket, nil, nil, tankerName); ok(packet, false) -- no Intent
ticket=send("status"); _,packet=send("intent", ticket); ok(packet, false) -- missing name
ticket=send("status"); _,packet=send("intent", ticket, nil, nil, "bad\nname"); ok(packet, false)
ticket=send("status"); _,packet=send("intent", ticket, nil, nil, tankerName); ok(packet, true)
assert(radios == 1 and radioCommands[1] == 4125)
ticket=send("status"); _,packet=send("intent", ticket, nil, nil, tankerName); ok(packet, false)
ticket=send("status"); _,packet=send("ready", ticket, nil, nil, "another tanker"); ok(packet, false)
ticket=send("status"); _,packet=send("ready", ticket, nil, nil, tankerName); ok(packet, true)
assert(radios == 2 and radioCommands[2] == 4127)
ticket=send("status"); _,packet=send("ready", ticket, nil, nil, tankerName); ok(packet, false)
for _, bad in ipairs({"unavailable", "receiver", "type", "coalition", "service", "range", "name"}) do
    callbacks.onMissionLoadBegin(); callbacks.onMissionLoadEnd()
    nativeEnabled, wrongPlayer, activeService, farTanker =
        bad ~= "unavailable", bad == "receiver", bad ~= "service", bad == "range"
    tankerType, tankerCoalition = bad == "type" and "KC130" or "KC-135", bad == "coalition" and 1 or 2
    ticket=send("status")
    _,packet=send("intent", ticket, nil, nil, bad == "name" and "unknown tanker" or tankerName)
    ok(packet, false); assert(radios == 2)
end
nativeEnabled, wrongPlayer, activeService, farTanker, tankerType, tankerCoalition =
    true, false, true, false, "KC-135", 2
callbacks.onMissionLoadBegin(); callbacks.onMissionLoadEnd()
failAfterDispatch=true
ticket=send("status"); _,packet=send("intent", ticket, nil, nil, tankerName); ok(packet, false)
assert(radios == 3)
ticket=send("status"); _,packet=send("intent", ticket, nil, nil, tankerName); ok(packet, false)
assert(radios == 3, "uncertain dispatch must not replay")
failAfterDispatch=false
callbacks.onMissionLoadBegin(); callbacks.onMissionLoadEnd()
tankerName='Arco "; error("injected"); --'
ticket=send("status"); _,packet=send("intent", ticket, nil, nil, tankerName); ok(packet, true)
assert(radios == 4, "unit names must remain data")
for _, bad in ipairs({"power", "tune", "modulation", "intercom", "range"}) do
    callbacks.onMissionLoadBegin(); callbacks.onMissionLoadEnd()
    frequencies[36], frequencies[38], modulations[38] = 305000000, 127000000, 0
    radioPowered, tuneWorks, modulationWorks, intercomWorks =
        bad ~= "power", bad ~= "tune", bad ~= "modulation", bad ~= "intercom"
    targetFrequency, targetModulation = bad == "modulation" and 125000000 or
        bad == "range" and 500000000 or 251000000, bad == "modulation" and 1 or 0
    ticket=send("status"); _,packet=send("intent", ticket, nil, nil, tankerName); ok(packet, false)
    assert(radios == 4, "no dispatch with unverified radio setup")
end
radioPowered, tuneWorks, modulationWorks, intercomWorks = true, true, true, true
callbacks.onMissionLoadBegin(); callbacks.onMissionLoadEnd()
targetFrequency, targetModulation = 125000000, 1
ticket=send("status"); _,packet=send("intent", ticket, nil, nil, tankerName); ok(packet, true)
assert(radios == 5 and selectedRadio == 38 and frequencies[36] == 305000000,
    "VHF tanker needs COM2; COM1 must not be retuned")
print("PASS refueling setup: read-only status, localhost, 250ms single-use lease, offline F-16, no axes")
