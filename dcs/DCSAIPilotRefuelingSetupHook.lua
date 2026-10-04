-- DCSAIPilotRefuelingSetupHook v2
-- Typed offline F-16 setup: AIR REFUEL OPEN, addressed Intent and Ready calls.
-- No axis commands, arbitrary command IDs/Lua, multiplayer or automatic arming.
local Hook = {}
local PREFIX, generation, loading = "DCSAARSETUP/2", 0, false
local tickets, counter, readySent = {}, 0, false
local intentSent, radioTanker, nativeAvailable, nativeReadyCommand = false, "", false, nil
local radioSetup = ""
local diagnosticGeneration = -1
local nativeDiagnosticGeneration = -1
package.path = package.path .. ";.\\LuaSocket\\?.lua;"
package.cpath = package.cpath .. ";.\\LuaSocket\\?.dll;"
local socketOk, socket = pcall(require, "socket")
local udp = socketOk and socket and socket.udp() or nil
if not udp then return end
udp:settimeout(0)
if not udp:setsockname("127.0.0.1", 34394) then udp:close(); return end

local function call(fn, ...)
    if type(fn) ~= "function" then return nil end
    local ok, value = pcall(fn, ...)
    if ok then return value end
end
local function finite(value)
    return type(value) == "number" and value == value and math.abs(value) < math.huge
end
local function now() return call(DCS and DCS.getRealTime) or 0 end
local function mission() return call(DCS and DCS.getMissionFilename) or "" end
local function player() return tostring(call(DCS and DCS.getPlayerUnit) or "") end
local function offline()
    return call(DCS and DCS.isMultiplayer) == false and call(DCS and DCS.isServer) == true
        and call(DCS and DCS.isTrackPlaying) == false
end
local function argument(id)
    local panel = call(Export and Export.GetDevice, 0)
    local value = panel and call(panel.get_argument_value, panel, id)
    return finite(value) and value or nil
end
local function lit(id)
    local value = argument(id)
    if value == nil then return nil end
    return value > .01
end
local function readyCommand()
    return nativeReadyCommand
end
local function capabilities()
    local values = {}
    for _, entry in ipairs({{"DCS", DCS}, {"Export", Export}}) do
        for key, value in pairs(entry[2] or {}) do
            local lower = tostring(key):lower()
            if type(value) == "function" and (lower:find("commun") or lower:find("message")
                or lower:find("unit") or lower:find("radio")) then
                values[#values+1] = entry[1] .. "." .. tostring(key)
            end
        end
    end
    local ok, input = pcall(require, "Input")
    local env = ok and input and call(input.getEnvTable)
    for key, value in pairs(type(env) == "table" and env.Actions or {}) do
        if tostring(key):lower():find("refuel") then
            values[#values+1] = tostring(key) .. "=" .. tostring(value)
        end
    end
    values[#values+1] = "Message=" .. type(Message)
    values[#values+1] = "Unit=" .. type(Unit)
    table.sort(values)
    return table.concat(values, ";")
end
local function probeNativeRadio()
    if nativeDiagnosticGeneration == generation or not offline() or loading then return end
    if call(DCS and DCS.getPause) ~= false
        or (call(Export and Export.LoGetModelTime) or 0) < 1 then return end
    local own = call(Export and Export.LoGetSelfData)
    if not own or own.Name ~= "F-16C_50" then return end
    nativeDiagnosticGeneration = generation
    -- The main simulation state is named server. The mission manager, mission
    -- sandbox and GUI states have returned nil for these native capabilities.
    -- This fixed probe cannot enable a target: unavailable permission fails
    -- closed. The setup installer never changes the user's permission policy.
    -- Only inspect capabilities. This fixed source never dispatches radio,
    -- initializes a panel, changes configuration, or accepts caller-supplied Lua.
    local source = [[
local ok, result = pcall(function()
    local p = RadioCommandDialogsPanel
    local get = type(p) == "table" and p.getDataParameter
    local c = type(get) == "function" and get("pComm") or nil
    local u = type(get) == "function" and get("pUnit") or nil
    return "Message="..type(Message)..";Communicator="..type(Communicator)
        ..";panel="..type(p)..";getDataParameter="..type(get)
        ..";initialized="..tostring(type(get) == "function" and get("initialized"))
        ..";player="..type(u)..";communicator="..type(c)
        ..";sendRawMessage="..type(c and c.sendRawMessage)
        ..";intent="..tostring(Message and Message.wMsgLeaderIntentToRefuel)
        ..";ready="..tostring(Message and Message.wMsgLeaderReadyPreContact)
end)
return tostring(ok).."|"..tostring(result)
]]
    local ok, value, detail = pcall(function()
        if not net or type(net.dostring_in) ~= "function" then return "API unavailable" end
        return net.dostring_in("server", source)
    end)
    nativeAvailable = ok and detail == true and type(value) == "string"
        and value:find("sendRawMessage=function", 1, true) ~= nil
        and value:find("initialized=true", 1, true) ~= nil
    nativeReadyCommand = nativeAvailable and tonumber(value:match(";ready=(%d+)")) or nil
    if log and log.write then
        log.write("DCS AI Pilot Refueling Setup", log.INFO,
            "DCS_AI_PILOT_SETUP_NATIVE_DIAG|server|"..tostring(ok).."|"..tostring(value):sub(1, 1000)
            .."|"..tostring(detail):sub(1, 200))
    end
end
local function nativeRadio(action, tankerName)
    -- Names enter fixed source through Lua's %q quoting. No caller-supplied Lua
    -- or numeric command is accepted. Named native constants follow the same
    -- communicator API as ED's RadioCommandDialogsPanel sendMessage action.
    -- F-16 devices.lua: COM1/UHF=36, COM2/VHF=38, intercom=39. Select by live
    -- tanker frequency/modulation and read the powered cockpit radio back.
    local source = string.format([[
local expectedPlayer, tankerName, action = %q, %q, %q
local p = RadioCommandDialogsPanel
if type(p) ~= "table" or type(p.getDataParameter) ~= "function"
    or type(Message) ~= "table" then return "native radio unavailable" end
local receiver, sender = p.getDataParameter("pUnit"), p.getDataParameter("pComm")
if not p.getDataParameter("initialized") or not receiver or not sender
    or tostring(receiver:getID()) ~= expectedPlayer or world.getPlayer() ~= receiver
    or sender:getUnit() ~= receiver
    or receiver:getTypeName() ~= "F-16C_50" then return "native receiver mismatch" end
local tanker = Unit.getByName(tankerName)
if not tanker or tanker:getTypeName() ~= "KC-135"
    or tanker:getCoalition() ~= receiver:getCoalition() then return "native tanker mismatch" end
local selected = false
for _, candidate in pairs(coalition.getServiceProviders(receiver:getCoalition(),
                                                       coalition.service.TANKER)) do
    if candidate:getID() == tanker:getID() then selected = true end
end
if not selected then return "unit is not an active tanker service" end
local a, b = receiver:getPoint(), tanker:getPoint()
if (a.x-b.x)^2+(a.y-b.y)^2+(a.z-b.z)^2 > 5000^2 then return "tanker outside setup range" end
local target = tanker:getCommunicator()
local command = action == "intent" and Message.wMsgLeaderIntentToRefuel
    or action == "ready" and Message.wMsgLeaderReadyPreContact
if not target or type(command) ~= "number" or type(sender.sendRawMessage) ~= "function" then
    return "named native radio command unavailable"
end
local frequency, modulation = target:getFrequency(), target:getModulation()
if type(frequency) ~= "number" or frequency ~= frequency
    or (modulation ~= Communicator.MODULATION_AM and modulation ~= Communicator.MODULATION_FM) then
    return "unknown tanker frequency or modulation"
end
local intercomId, radios = p.getDataParameter("intercomId"), p.getDataParameter("communicators")
if intercomId ~= 39 or type(radios) ~= "table" then return "F-16 radio layout unavailable" end
local intercom, selected, device = GetDevice(intercomId), nil, nil
for _, id in ipairs({36, 38}) do
    local info, candidate = radios[id], GetDevice(id)
    if info and candidate and not info.interphone and candidate:is_on()
        and candidate:is_frequency_in_range(frequency)
        and ((modulation == Communicator.MODULATION_AM and info.AM)
            or (modulation == Communicator.MODULATION_FM and info.FM))
        and intercom:is_communicator_available(id) then
        selected, device = id, candidate; break
    end
end
if not selected then return "no powered compatible F-16 radio" end
if not intercom:make_setup_for_communicator(selected) then return "intercom setup declined" end
local previousFrequency = device:get_frequency()
device:set_frequency(frequency)
if radios[selected].AM and radios[selected].FM then device:set_modulation(modulation) end
intercom:set_communicator(selected)
p.setCommunicatorId(selected)
local actualFrequency, actualModulation = device:get_frequency(), device:get_modulation()
if type(actualFrequency) ~= "number" or actualFrequency ~= actualFrequency
    or math.abs(actualFrequency-frequency) > 500 or actualModulation ~= modulation
    or not device:is_on() or p.getCommunicatorId() ~= selected
    or not intercom:is_communicator_available(selected) then
    return "cockpit radio readback does not match the tanker"
end
sender:sendRawMessage(command, {target})
return "DCSAAR_NATIVE_DISPATCHED|radio="..selected..";name="..tostring(radios[selected].displayName)
    ..";frequency_hz="..actualFrequency..";modulation="..actualModulation
    ..";tanker_frequency_hz="..frequency..";tanker_modulation="..modulation
    ..";previous_frequency_hz="..tostring(previousFrequency)
]], player(), tankerName, action)
    if #source >= 4096 then radioSetup="native source limit exceeded"; return false end
    local ok, result, success = pcall(net.dostring_in, "server", source)
    radioSetup = tostring(result):sub(1, 800)
    return ok and success == true and type(result) == "string"
        and result:find("DCSAAR_NATIVE_DISPATCHED|", 1, true) == 1
end
local function probeMissionRadio()
    if diagnosticGeneration == generation or not offline() or loading then return end
    if call(DCS and DCS.getPause) ~= false
        or (call(Export and Export.LoGetModelTime) or 0) < 1 then return end
    local own = call(Export and Export.LoGetSelfData)
    if not own or own.Name ~= "F-16C_50" then return end
    diagnosticGeneration = generation
    -- Read-only capability probe in the already enabled mission target. Never
    -- broaden autoexec permissions or send a synthetic radio callback.
    local source = [[
local ok, value = pcall(function()
    local p = world and world.getPlayer and world.getPlayer()
    local t = Unit and Unit.getByName and Unit.getByName("- Arco Tanker")
    local c = p and p.getCommunicator and p:getCommunicator()
    local tc = t and t.getCommunicator and t:getCommunicator()
    local function names(value)
        local result = {}
        local mt = getmetatable(value)
        for _, source in ipairs({type(value) == "table" and value or {},
                                 type(mt) == "table" and mt or {}}) do
            for key, item in pairs(source) do
                result[#result+1] = tostring(key)..":"..type(item)
            end
        end
        table.sort(result)
        return table.concat(result, ",")
    end
    return "player="..type(p)..";player_comm="..type(p and p.getCommunicator)
        ..";tanker="..type(t)..";tanker_comm="..type(t and t.getCommunicator)
        ..";sendRawMessage="..type(c and c.sendRawMessage)..";Message="..type(Message)
        ..";comm="..type(c).."["..names(c).."]"
        ..";tanker_comm_value="..type(tc).."["..names(tc).."]"
end)
env.info("DCS_AI_PILOT_SETUP_DIAG|"..tostring(ok).."|"..tostring(value), false)
]]
    if type(a_do_script) == "function" then pcall(a_do_script, source)
    elseif net and type(net.dostring_in) == "function" then
        pcall(net.dostring_in, "mission", "a_do_script(" .. string.format("%q", source) .. ")")
    end
end
local function quote(value)
    return '"' .. tostring(value):gsub('[%z\1-\31\\"]', function(c)
        return string.format("\\u%04x", string.byte(c))
    end) .. '"'
end
local function json(value)
    if value == nil then return "null" end
    if type(value) == "boolean" or type(value) == "number" then return tostring(value) end
    return quote(value)
end
local function reply(id, host, port, ok, error, ticket, dispatched)
    local own = call(Export and Export.LoGetSelfData)
    local fields = {
        schema=PREFIX, id=id, ok=ok, generation=generation, mission=mission(), player=player(),
        offline=offline(), paused=call(DCS and DCS.getPause) == true, loading=loading,
        aircraft=own and own.Name or "", error=error or "", ticket=ticket or "",
        dispatched=dispatched == true, ready_sent=readySent,
        intent_sent=intentSent, radio_tanker=radioTanker, native_radio_available=nativeAvailable,
        radio_setup=radioSetup,
        capabilities=capabilities(),
    }
    local parts = {}
    for key, value in pairs(fields) do parts[#parts+1] = quote(key) .. ":" .. json(value) end
    parts[#parts+1] = '"door_open":' .. json(lit(555))
    parts[#parts+1] = '"contact":' .. json(lit(114))
    parts[#parts+1] = '"ready_command":' .. json(readyCommand())
    udp:sendto("{" .. table.concat(parts, ",") .. "}", host, port)
end
local function token(value)
    return type(value) == "string" and #value == 32 and value:match("^[0-9a-f]+$")
end
local function envelopeFailure()
    if not offline() or loading or mission() == "" then return "loaded offline mission required" end
    local own = call(Export and Export.LoGetSelfData)
    local agl = call(Export and Export.LoGetAltitudeAboveGroundLevel)
    local ias = call(Export and Export.LoGetIndicatedAirSpeed)
    if not own or own.Name ~= "F-16C_50" or not player():match("^%d+$") then
        return "occupied F-16 required"
    end
    if not finite(agl) or agl < 1000 or not finite(ias)
        or ias < 180 / 1.9438444924406 or ias > 400 / 1.9438444924406
        or not finite(own.Bank) or math.abs(own.Bank) > math.rad(35)
        or not finite(own.Pitch) or math.abs(own.Pitch) > math.rad(15) then
        return "airborne refueling envelope required"
    end
    for _, index in ipairs({0, 3, 5}) do
        local gear = call(Export.LoGetAircraftDrawArgumentValue, index)
        if not finite(gear) or math.abs(gear) > .05 then return "gear up required" end
    end
    if lit(114) ~= false then return "known no-contact state required" end
end
local function handle(packet, host, port)
    if host ~= "127.0.0.1" or #packet > 512 then return end
    local id, action, suffix = packet:match("^DCSAARSETUP/2|([0-9a-f]+)|([a-z]+)(.*)$")
    if not token(id) then return end
    local time = now()
    if action == "status" and suffix == "" then
        local count = 0
        for key, value in pairs(tickets) do
            if time > value.expires then tickets[key] = nil else count = count+1 end
        end
        local ticket = nil
        if count < 32 then
            counter = counter+1
            ticket = id:sub(1, 16) .. string.format("%016x", counter)
            tickets[ticket] = {host=host, port=port, expires=time+.25, generation=generation,
                               mission=mission(), player=player()}
        end
        reply(id, host, port, true, nil, ticket)
        return
    end
    local key, encoded = suffix:match("^|([0-9a-f]+)|([0-9a-f]+)$")
    if not key then key = suffix:match("^|([0-9a-f]+)$") end
    local lease = key and tickets[key]
    if key then tickets[key] = nil end
    if not token(key) or not lease or lease.host ~= host or lease.port ~= port
        or time > lease.expires or lease.generation ~= generation
        or lease.mission ~= mission() or lease.player ~= player() then
        reply(id, host, port, false, "expired or consumed setup ticket")
        return
    end
    local failure = envelopeFailure()
    if failure then reply(id, host, port, false, failure); return end
    if action == "open" then
        if encoded then reply(id, host, port, false, "AIR REFUEL takes no tanker"); return end
        if call(DCS.getPause) ~= true then
            reply(id, host, port, false, "pause and disarm before opening AIR REFUEL"); return
        end
        local door = lit(555)
        if door == nil then reply(id, host, port, false, "unknown AIR REFUEL state"); return end
        if door then reply(id, host, port, true); return end
        local fuel = call(Export and Export.GetDevice, 4)
        local ok = fuel and type(fuel.performClickableAction) == "function"
            and pcall(fuel.performClickableAction, fuel, 3008, 1.0)
        reply(id, host, port, ok == true, ok and "" or "AIR REFUEL action unavailable", nil, ok)
    elseif action == "intent" or action == "ready" then
        local tankerName = encoded and #encoded <= 256 and #encoded % 2 == 0
            and encoded:gsub("..", function(pair) return string.char(tonumber(pair, 16)) end)
        if not tankerName or tankerName == "" or tankerName:find("[%z\1-\31\127]")
            or not tankerName:find("%S") then
            reply(id, host, port, false, "exact tanker name required"); return
        end
        if call(DCS.getPause) ~= false or lit(555) ~= true or not nativeAvailable then
            reply(id, host, port, false, "radio requires running/open/native communicator"); return
        end
        if (action == "intent" and (intentSent or readySent))
            or (action == "ready" and (not intentSent or readySent or tankerName ~= radioTanker)) then
            reply(id, host, port, false, "radio sequence already attempted or tanker changed"); return
        end
        -- Latch BEFORE dispatch: a lost acknowledgement must never cause replay.
        if action == "intent" then intentSent, radioTanker = true, tankerName else readySent = true end
        local ok = nativeRadio(action, tankerName)
        reply(id, host, port, ok,
            ok and "" or "native radio unconfirmed; do not retry: "..radioSetup, nil, ok)
    else
        reply(id, host, port, false, "unknown refueling setup action")
    end
end
function Hook.onMissionLoadBegin()
    generation, loading, readySent, tickets = generation+1, true, false, {}
    intentSent, radioTanker, nativeAvailable, nativeReadyCommand = false, "", false, nil
    radioSetup = ""
end
function Hook.onMissionLoadEnd() loading = false end
function Hook.onSimulationFrame()
    probeMissionRadio()
    probeNativeRadio()
    for _ = 1, 16 do
        local packet, host, port = udp:receivefrom()
        if not packet then break end
        pcall(handle, packet, host, port)
    end
end
if DCS and type(DCS.setUserCallbacks) == "function" then DCS.setUserCallbacks(Hook) end
