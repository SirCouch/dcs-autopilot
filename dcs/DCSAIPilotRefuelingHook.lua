-- DCSAIPilotRefuelingHook v6
-- Read-only offline F-16/tanker capture. No command socket or aircraft actions.
-- v6 reports each tanker's real type, logs a 1 Hz directory of every friendly
-- tanker at any range, and binds addressed radio clearances without requiring
-- the tanker to be isolated from other aircraft.
-- Install independently of the landing hook. Structured log relay works even
-- when DCS executes scripting calls but discards their return values.
local Hook = { nextPoll = 0, nextInstall = 0, generation = 0, nextDiagnostic = 0 }
local function call(fn, ...)
    if type(fn) ~= "function" then return nil end
    local ok, value = pcall(fn, ...)
    if ok then return value end
end
local function json(value)
    local kind = type(value)
    if kind == "nil" then return "null" end
    if kind == "boolean" then return value and "true" or "false" end
    if kind == "number" then
        if value ~= value or value == math.huge or value == -math.huge then return "null" end
        return string.format("%.9g", value)
    end
    if kind == "string" then
        return '"' .. string.gsub(value, '[%z\1-\31\\"]', function(c)
            return string.format("\\u%04x", string.byte(c))
        end) .. '"'
    end
    if kind == "table" then
        local fields = {}
        for key, entry in pairs(value) do fields[#fields + 1] = json(tostring(key)) .. ":" .. json(entry) end
        return "{" .. table.concat(fields, ",") .. "}"
    end
    return "null"
end

-- Optional read-only timing: never create a socket or use this clock for
-- control, polling, radio state, expiry, or mission identity.
local timingSocket = package and package.loaded and package.loaded.socket
if type(timingSocket) ~= "table" or type(timingSocket.gettime) ~= "function" then
    timingSocket = call(require, "socket")
end
local timingClock = type(timingSocket) == "table" and timingSocket.gettime or nil
local timingFields = {"work_s", "install_s", "observer_s", "prepare_s", "capture_s"}
local timingCurrent, timingWindow, timingLastReport = nil, nil, nil
local function finite(value)
    return type(value) == "number" and value == value and value ~= math.huge and value ~= -math.huge
end
local function timingNow()
    local value = call(timingClock)
    if finite(value) and value >= 0 then return value end
end
local function resetTiming()
    timingCurrent, timingWindow, timingLastReport = nil, nil, nil
end
local function finishPhase(field, started)
    local ended = timingNow()
    if not timingCurrent then return end
    if not started or not ended or ended < started then
        timingCurrent.invalid = true
        return
    end
    timingCurrent[field] = (timingCurrent[field] or 0) + ended-started
end
local function finishTiming(started)
    local ended = timingNow()
    local current = timingCurrent
    timingCurrent = nil
    if not current or current.invalid or not started or not ended or ended < started then
        resetTiming()
        return
    end
    if timingLastReport and ended < timingLastReport then resetTiming() end
    current.work_s = ended-started
    for _, field in ipairs(timingFields) do
        local value = current[field] or 0
        if not finite(value) or value < 0 or value > current.work_s+1e-6 then
            resetTiming()
            return
        end
    end
    if not timingWindow then timingWindow = {frames=0} end
    timingWindow.frames = timingWindow.frames + 1
    for _, field in ipairs(timingFields) do
        timingWindow[field] = math.max(timingWindow[field] or 0, current[field] or 0)
    end
    timingLastReport = timingLastReport or started
    if ended-timingLastReport < 1 and current.work_s < .020 then return end
    local modelTime = call(Export and Export.LoGetModelTime)
    if not finite(modelTime) or modelTime < 0 then return end
    -- work_s includes capture dispatch and its existing env.info logging, but
    -- excludes this diagnostic logger itself. Export native-frame timing still
    -- measures any diagnostic logging overhead in the enclosing DCS frame.
    -- Keep subsecond resolution at epoch-sized wall times; the observation
    -- formatter intentionally uses fewer significant digits for compact data.
    local record = string.format('{"schema":"DCSAI_REFUEL_HOOK_TIMING/1",'
        .. '"clock":"socket.gettime","wall_time_s":%.6f,"model_time_s":%.9g,"frames":%d,'
        .. '"work_s":%.9g,"install_s":%.9g,"observer_s":%.9g,"prepare_s":%.9g,"capture_s":%.9g}',
        ended, modelTime, timingWindow.frames, timingWindow.work_s, timingWindow.install_s,
        timingWindow.observer_s, timingWindow.prepare_s, timingWindow.capture_s)
    if log and type(log.write) == "function" then
        pcall(log.write, "DCS AI Pilot Refueling Hook", log.INFO,
            "DCS_AI_PILOT_REFUEL_HOOK_TIMING|" .. record)
    end
    timingWindow, timingLastReport = nil, ended
end

-- Observe only existing radio callbacks; never load a GUI module, tune radios,
-- send a message, or replace the original callback's behavior. The installed
-- ED RadioCommandDialogsPanel.lua documents onMsgStart/onMsgEvent and
-- communicator:getUnit(). Absence of these APIs leaves clearance unknown.
local radio = nil
local radioObserverAvailable = false
-- Evidence, not assumption: set once DCS has delivered a radio callback.
local radioCallbackObserved = false
local function offline()
    return call(DCS and DCS.isMultiplayer) == false and call(DCS and DCS.isServer) == true
        and call(DCS and DCS.isTrackPlaying) == false
end
local function observeNativeRadio(message)
    if type(message) ~= "string" or not offline() then return end
    local now = call(Export and Export.LoGetModelTime)
    local playerId = tonumber(call(DCS and DCS.getPlayerUnit))
    if not now or not playerId then return end
    -- Exact English phrases from installed Scripts/Speech/common_events.lua.
    -- The native callback's Ready call is only "PLAYER: ready pre-contact";
    -- it needs the preceding addressed intent to bind it to a tanker. The
    -- mission-side check below additionally requires unique callsigns and an
    -- isolated receiver/tanker pair before any radio state reaches Python.
    local tankerCallsign, receiverCallsign = string.match(message,
        "^PLAYER: ([%w%-]+), ([%w ]+), request rejoin$")
    if tankerCallsign then
        radio = {receiverId=playerId, tankerName=tankerCallsign, receiverCallsign=receiverCallsign,
                 native=true, ready=false, readyTime=now, clearance="unknown"}
        return
    end
    if not radio or not radio.native or radio.receiverId ~= playerId or now < radio.readyTime then return end
    if message == "PLAYER: ready pre-contact" then
        if now-radio.readyTime > 120 then radio=nil; return end
        radio.ready, radio.readyTime, radio.clearance, radio.clearanceTime = true, now, "unknown", nil
        return
    end
    if message == "PLAYER: abort refueling" then radio=nil; return end
    if not radio.ready then return end
    local sender, body = string.match(message, "^TANKER %(([%w%-]+)%): (.+)$")
    if sender ~= radio.tankerName then return end
    local addressed = radio.receiverCallsign .. ", " .. radio.tankerName .. ", "
    local isAddressed = string.sub(body, 1, #addressed) == addressed
    if isAddressed then body=string.sub(body, #addressed+1) end
    local states = {["cleared contact"]="cleared", ["return pre-contact"]="return_precontact",
                    ["disconnect"]="disconnect", ["transfer complete"]="disconnect",
                    ["breakaway, breakaway!"]="breakaway"}
    local state = states[body]
    -- "chicks in tow" and "proceed to pre-contact" never authorize contact.
    if string.find(body, "^chicks in tow,") or string.find(body, "^chiks in tow,")
        or string.find(body, "^proceed to pre%-contact") then state="return_precontact" end
    if state then radio.clearance, radio.clearanceTime, radio.addressed = state, now, isAddressed end
end
-- User hooks have isolated Lua environments. These documented native callbacks
-- work without reaching into the GUI panel's package.loaded table. Preserve
-- their raw payload as evidence alongside the constrained English parser:
-- a subtitle alone cannot authorize closure without the mission-side pair check.
local function describe(value, depth)
    local kind = type(value)
    if kind == "string" then return string.sub(value, 1, 600) end
    if kind == "number" or kind == "boolean" or kind == "nil" then return value end
    if kind ~= "table" or depth <= 0 then return {value_type=kind} end
    local result, count = {}, 0
    for key, entry in pairs(value) do
        if type(key) == "string" or type(key) == "number" then
            count = count + 1
            if count > 24 then result.truncated = true; break end
            result[tostring(key)] = describe(entry, depth-1)
        end
    end
    return result
end
local function captureReceiverRadios()
    local result = {}
    -- Read-only independent cockpit readback at each native radio callback.
    -- F-16 devices.lua: COM1/UHF=36, COM2/VHF=38. Never selects or tunes either.
    for _, id in ipairs({36, 38}) do
        local device = call(Export and Export.GetDevice, id)
        result[#result+1] = {device_id=id, name=id == 36 and "COM1/UHF" or "COM2/VHF",
            frequency_hz=device and call(device.get_frequency, device),
            modulation=device and call(device.get_modulation, device),
            powered=device and call(device.is_on, device)}
    end
    return result
end
local function captureRadioCallback(kind, message, duration)
    if not offline() then return end
    local own = call(Export and Export.LoGetSelfData)
    if not own or own.Name ~= "F-16C_50" then return end
    if log and log.write then
        log.write("DCS AI Pilot Refueling Hook", log.INFO, "DCS_AI_PILOT_REFUEL_RADIO|"
            .. json({callback=kind, model_time=call(Export.LoGetModelTime),
                receiver_id=tostring(call(DCS.getPlayerUnit) or ""),
                payload_type=type(message), payload=describe(message, 3), duration=duration,
                receiver_radios=captureReceiverRadios()}))
    end
end
function Hook.onRadioCommand(message)
    pcall(captureRadioCallback, "onRadioCommand", message)
end
function Hook.onRadioMessage(message, duration)
    radioCallbackObserved = true
    pcall(captureRadioCallback, "onRadioMessage", message, duration)
    pcall(observeNativeRadio, message)
end
local function communicatorUnit(communicator)
    return communicator and call(communicator.getUnit, communicator)
end
local function observeRadio(event, sender, receiver, implicitReceiver)
    if not offline() or type(Message) ~= "table" then return end
    local now = call(Export and Export.LoGetModelTime)
    local playerId = tonumber(call(DCS and DCS.getPlayerUnit))
    local runtimePlayerId = call(Export and Export.LoGetPlayerPlaneId)
    if not now or not playerId or not runtimePlayerId or type(event) ~= "number" then return end
    local senderUnit, receiverUnit = communicatorUnit(sender), communicatorUnit(receiver)
    if not senderUnit then return end
    local senderId = call(senderUnit.getID, senderUnit)
    if event == Message.wMsgLeaderReadyPreContact and receiverUnit and senderId == runtimePlayerId then
        if call(senderUnit.getTypeName, senderUnit) ~= "F-16C_50"
            or call(receiverUnit.getTypeName, receiverUnit) ~= "KC-135" then return end
        local side = call(senderUnit.getCoalition, senderUnit)
        if not side or side ~= call(receiverUnit.getCoalition, receiverUnit) then return end
        local tankerName = call(receiverUnit.getName, receiverUnit)
        if type(tankerName) ~= "string" then return end
        radio = {receiverId=playerId, tankerName=tankerName, readyTime=now, ready=true,
                 clearance="unknown", clearanceTime=nil}
        return
    end
    if not radio or radio.receiverId ~= playerId or now < radio.readyTime then return end
    if call(senderUnit.getTypeName, senderUnit) ~= "KC-135"
        or call(senderUnit.getName, senderUnit) ~= radio.tankerName then return end
    if not implicitReceiver and (not receiverUnit
        or call(receiverUnit.getID, receiverUnit) ~= runtimePlayerId) then return end
    local names = {
        wMsgTankerClearedContact="cleared", wMsgTankerReturnPreContact="return_precontact",
        wMsgTankerDisconnectNow="disconnect", wMsgTankerRefuelingComplete="disconnect",
        wMsgTankerBreakawayBreakaway="breakaway",
    }
    for name, clearance in pairs(names) do
        if type(Message[name]) == "number" and event == Message[name] then
            radio.clearance, radio.clearanceTime = clearance, now
            return
        end
    end
end
local function installRadioObserver()
    local panel = package.loaded["RadioCommandDialogsPanel"]
    radioObserverAvailable = type(panel) == "table" and type(Message) == "table"
        and type(panel.onMsgStart) == "function" and type(panel.onMsgEvent) == "function"
    if not radioObserverAvailable or panel.__DCSAIPilotRefuelObserved then return end
    local previousStart, previousEvent = panel.onMsgStart, panel.onMsgEvent
    panel.onMsgStart = function(message, recipient, text)
        pcall(function()
            observeRadio(message:getEvent(), message:getSender(), message:getReceiver(), false)
        end)
        return previousStart(message, recipient, text)
    end
    panel.onMsgEvent = function(event, sender)
        -- ED defines this callback as an event addressed to the local player.
        pcall(observeRadio, event, sender, nil, true)
        return previousEvent(event, sender)
    end
    panel.__DCSAIPilotRefuelObserved = true
end

local SOURCE = [==[
if not DCSAIPilotRefuelCapture then
    local previous = {}
    local sequence = 0
    local lastDiagnostic = -1
    local function diagnostic(reason, modelTime)
        if env and env.info and modelTime-lastDiagnostic >= 1 then
            env.info("DCS_AI_PILOT_REFUEL_DIAG|" .. reason, false)
            lastDiagnostic = modelTime
        end
    end
    local function vector(v)
        return string.format('{"x":%.9g,"y":%.9g,"z":%.9g}', v.x, v.y, v.z)
    end
    local function quote(s)
        return '"' .. string.gsub(tostring(s), '[%z\1-\31\\"]', function(c)
            return string.format("\\u%04x", string.byte(c))
        end) .. '"'
    end
    local function cross(a, b)
        return {x=a.y*b.z-a.z*b.y, y=a.z*b.x-a.x*b.z, z=a.x*b.y-a.y*b.x}
    end
    local function difference(a, b, dt)
        return {x=(a.x-b.x)/dt, y=(a.y-b.y)/dt, z=(a.z-b.z)/dt}
    end
    local function normalizeCallsign(value)
        if type(value) ~= "string" then return nil end
        return string.gsub(value, "[%s%-]", "")
    end
    -- Stock DCS tanker types, used only when service providers are unavailable.
    local KNOWN_TANKERS = {["KC-135"]=true, KC135MPRS=true, KC130=true,
                           ["S-3B Tanker"]=true, ["IL-78M"]=true}
    local lastDirectory = -1e9
    local function emitTankerDirectory(receiver, tankers, missionId, modelTime)
        if modelTime - lastDirectory < 1 then return end
        lastDirectory = modelTime
        local point = receiver:getPosition().p
        local rows = {}
        for _, unit in ipairs(tankers) do
            if unit:inAir() then
                local pose = unit:getPosition()
                local callsign = type(unit.getCallsign) == "function" and unit:getCallsign() or ""
                local dx, dy, dz = pose.p.x-point.x, pose.p.y-point.y, pose.p.z-point.z
                rows[#rows+1] = '{"unit_id":' .. quote(unit:getName()) .. ',"aircraft":'
                    .. quote(unit:getTypeName()) .. ',"callsign":' .. quote(callsign)
                    .. ',"position_m":' .. vector(pose.p) .. ',"velocity_mps":' .. vector(unit:getVelocity())
                    .. ',"forward":' .. vector(pose.x)
                    .. ',"distance_m":' .. string.format("%.1f", math.sqrt(dx*dx+dy*dy+dz*dz)) .. '}'
            end
        end
        env.info('DCS_AI_PILOT_TANKERS|{"schema":"DCSAI_TANKERS/1","mission_id":' .. quote(missionId)
            .. ',"model_time":' .. modelTime .. ',"receiver_position_m":' .. vector(point)
            .. ',"tankers":[' .. table.concat(rows, ",") .. ']}', false)
    end
    local function nativePairMatches(receiver, tanker, label, receiverLabel, aircraft, addressed)
        if type(receiver.getCallsign) ~= "function" or type(tanker.getCallsign) ~= "function" then return false end
        local receiverName, flight = string.match(receiver:getCallsign() or "", "^(%a+)(%d)%d$")
        if not receiverName or receiverName..flight ~= normalizeCallsign(receiverLabel) then return false end
        if normalizeCallsign(tanker:getCallsign()) ~= normalizeCallsign(label) then return false end
        local matches = 0
        local point = tanker:getPosition().p
        for _, unit in ipairs(aircraft) do
            if unit:getTypeName() == tanker:getTypeName() and type(unit.getCallsign) == "function"
                and normalizeCallsign(unit:getCallsign()) == normalizeCallsign(label) then matches=matches+1 end
            -- An unaddressed clearance could be meant for another receiver, so it
            -- binds only to an isolated pair. An addressed one names this receiver.
            if not addressed and unit:getID() ~= receiver:getID() and unit:getID() ~= tanker:getID()
                and unit:inAir() then
                local p = unit:getPosition().p
                if (p.x-point.x)^2+(p.y-point.y)^2+(p.z-point.z)^2 < 2000^2 then return false end
            end
        end
        return matches == 1
    end
    function DCSAIPilotRefuelCapture(receiverId, missionId, modelTime, ownshipJson, signalsJson,
                                    radioReceiver, radioTanker, clearance, clearanceTime,
                                    nativeRadio, receiverCallsign, clearanceAddressed)
        if not coalition or not env then return end
        local receiver = nil
        -- The GUI slot ID is the mission-editor unitId. Runtime object IDs can
        -- differ, and coalition.getPlayers may omit a single-player Player
        -- slot. Resolve that exact mission identity first; never pick the first F-16.
        for _, side in pairs((env.mission or {}).coalition or {}) do
            for _, country in pairs(side.country or {}) do
                for _, group in pairs((country.plane or {}).group or {}) do
                    for _, definition in pairs(group.units or {}) do
                        if definition.unitId == receiverId and definition.type == "F-16C_50"
                            and (definition.skill == "Player" or definition.skill == "Client") then
                            receiver = Unit.getByName(definition.name)
                        end
                    end
                end
            end
        end
        if not receiver then diagnostic("occupied receiver identity unresolved", modelTime); return end
        if receiver:getTypeName() ~= "F-16C_50" then
            diagnostic("receiver is not an airborne F-16", modelTime); return
        end
        local receiverPoint = receiver:getPosition().p
        local tankers = {}
        local aircraft = {}
        if type(coalition.getGroups) == "function" and Group and Group.Category then
            for _, group in ipairs(coalition.getGroups(receiver:getCoalition(), Group.Category.AIRPLANE) or {}) do
                for _, unit in ipairs(group:getUnits() or {}) do aircraft[#aircraft+1]=unit end
            end
        end
        if type(coalition.getServiceProviders) == "function" and coalition.service then
            tankers = coalition.getServiceProviders(receiver:getCoalition(), coalition.service.TANKER)
        else
            -- The GUI exposes service providers on some builds but mission
            -- scripting only exposes coalition groups. Limit this fallback to
            -- friendly stock tanker types; actual radio clearance is still required.
            for _, unit in ipairs(aircraft) do
                if KNOWN_TANKERS[unit:getTypeName()] then tankers[#tankers+1] = unit end
            end
        end
        tankers = tankers or {}
        pcall(emitTankerDirectory, receiver, tankers, missionId, modelTime)
        if not receiver:inAir() then
            diagnostic("receiver is not an airborne F-16", modelTime); return
        end
        local nearby = 0
        for _, tanker in ipairs(tankers) do
            -- Service provider list belongs to the receiver's coalition. Do not
            -- enumerate unrelated aircraft. Compatibility is decided in Python
            -- from the tanker's real type.
            if tanker:inAir() then
                local pose = tanker:getPosition()
                local dx, dy, dz = pose.p.x-receiverPoint.x, pose.p.y-receiverPoint.y, pose.p.z-receiverPoint.z
                if dx*dx + dy*dy + dz*dz < 2000*2000 then
                    nearby = nearby + 1
                    local id = tostring(tanker:getName())
                    local key = missionId .. ":" .. id
                    local last = previous[key]
                    previous[key] = { time=modelTime, pose=pose }
                    local dt = last and modelTime-last.time or 0
                    if dt > 0 and dt <= 0.2 then
                        local a = cross(pose.x, difference(pose.x, last.pose.x, dt))
                        local b = cross(pose.y, difference(pose.y, last.pose.y, dt))
                        local c = cross(pose.z, difference(pose.z, last.pose.z, dt))
                        local omega = {x=(a.x+b.x+c.x)/2, y=(a.y+b.y+c.y)/2, z=(a.z+b.z+c.z)/2}
                        sequence = sequence + 1
                        local matchedRadio = receiverId == radioReceiver and (
                            (not nativeRadio and id == radioTanker) or
                            (nativeRadio and nativePairMatches(receiver, tanker, radioTanker,
                                receiverCallsign, aircraft, clearanceAddressed)))
                        if nativeRadio and receiverId == radioReceiver and not matchedRadio then
                            diagnostic("native radio identity or isolated receiver/tanker pair not verified", modelTime)
                        end
                        local packet = '{"schema":"DCSAI_REFUEL/1","source":"DCS_refueling_hook",'
                            .. '"offline":true,"sequence":' .. sequence .. ',"model_time":' .. modelTime
                            .. ',"mission_id":' .. quote(missionId) .. ',"receiver_id":' .. quote(receiverId)
                            .. ',"receiver_type":"F-16C_50","fuel_fraction":' .. receiver:getFuel()
                            .. ',"ready_precontact":' .. tostring(matchedRadio)
                            .. ',"clearance":' .. quote(matchedRadio and clearance or "unknown")
                            .. ',"clearance_time":' .. (matchedRadio and clearanceTime or "null") .. ','
                            .. signalsJson .. ',"ownship":' .. ownshipJson
                            .. ',"tanker":{"unit_id":' .. quote(id) .. ',"aircraft":' .. quote(tanker:getTypeName()) .. ','
                            .. '"position_m":' .. vector(pose.p) .. ',"velocity_mps":' .. vector(tanker:getVelocity())
                            .. ',"forward":' .. vector(pose.x) .. ',"up":' .. vector(pose.y)
                            .. ',"right":' .. vector(pose.z) .. ',"angular_velocity_rps":' .. vector(omega) .. '}}'
                        env.info("DCS_AI_PILOT_REFUEL|" .. packet, false)
                    end
                end
            end
        end
        if nearby == 0 then diagnostic("no friendly airborne tanker within 2000 m", modelTime) end
    end
end
]==]

local function dispatch(code)
    if type(a_do_script) == "function" then pcall(a_do_script, code); return end
    if not net or type(net.dostring_in) ~= "function" then return end
    pcall(net.dostring_in, "scripting", code)
    pcall(net.dostring_in, "mission", "if type(a_do_script)=='function' then a_do_script("
        .. string.format("%q", code) .. ") end")
end
local function install()
    dispatch("__DCSAIPilotRefuelChunks={}")
    for offset = 1, #SOURCE, 1200 do
        dispatch(string.format("__DCSAIPilotRefuelChunks[%d]=%q", math.floor((offset-1)/1200)+1,
            string.sub(SOURCE, offset, offset+1199)))
    end
    dispatch("local s=table.concat(__DCSAIPilotRefuelChunks or {});__DCSAIPilotRefuelChunks=nil;"
        .. "local f=(loadstring or load)(s);if f then f() end")
end
local function argument(index)
    local device = call(Export and Export.GetDevice, 0)
    local value = device and call(device.get_argument_value, device, index)
    if type(value) ~= "number" or value ~= value then return nil end
    return value
end
local function lit(index)
    local value = argument(index)
    if value == nil then return nil end
    return value > 0.01
end
function Hook.onMissionLoadEnd()
    Hook.generation = Hook.generation + 1
    Hook.nextPoll, Hook.nextInstall = 0, 0
    radio = nil
    resetTiming()
end
local function captureFrame()
    local observerStarted = timingNow()
    installRadioObserver()
    finishPhase("observer_s", observerStarted)
    local now = call(DCS and DCS.getRealTime)
    if not now or now < Hook.nextPoll then return end
    Hook.nextPoll = now + 0.05
    local prepareStarted = timingNow()
    local own = call(Export and Export.LoGetSelfData)
    local id = call(DCS and DCS.getPlayerUnit)
    local modelTime = call(Export and Export.LoGetModelTime)
    finishPhase("prepare_s", prepareStarted)
    if not own or own.Name ~= "F-16C_50" or not tonumber(id) or not modelTime then
        if now >= Hook.nextDiagnostic then
            Hook.nextDiagnostic = now + 2
            if log and log.write then
                log.write("DCS AI Pilot Refueling Hook", log.INFO,
                    "DCS_AI_PILOT_REFUEL_DIAG|waiting for ownship, slot and model time: "
                    .. tostring(own and own.Name) .. "," .. tostring(id) .. "," .. tostring(modelTime))
            end
        end
        return
    end
    if radio and (radio.receiverId ~= tonumber(id) or modelTime < radio.readyTime) then radio = nil end
    if now >= Hook.nextInstall then
        local installStarted = timingNow()
        install()
        finishPhase("install_s", installStarted)
        Hook.nextInstall = now + 5
    end
    prepareStarted = timingNow()
    local telemetry = {
        source="DCSAIPilot", kind="telemetry", version=2, sequence=math.floor(modelTime*1000),
        model_time=modelTime, aircraft=own.Name, position_m=own.Position,
        attitude_rad={heading=own.Heading, pitch=own.Pitch, bank=own.Bank},
        velocity_mps=call(Export.LoGetVectorVelocity), angular_velocity_rps=call(Export.LoGetAngularVelocity),
        ias_mps=call(Export.LoGetIndicatedAirSpeed), tas_mps=call(Export.LoGetTrueAirSpeed),
        vertical_speed_mps=call(Export.LoGetVerticalVelocity), agl_m=call(Export.LoGetAltitudeAboveGroundLevel),
        gear={nose=call(Export.LoGetAircraftDrawArgumentValue, 0),
              right=call(Export.LoGetAircraftDrawArgumentValue, 3),
              left=call(Export.LoGetAircraftDrawArgumentValue, 5)},
    }
    -- Installed F-16 mainpanel/lamps.lua: 113 RDY, 114 AR/NWS, 115 DISC.
    -- AIR REFUEL switch is cockpit argument 555. These are observations only;
    -- a lit RDY lamp does NOT prove the Ready Precontact radio call occurred.
    local signals = '"door_open":' .. json(lit(555)) .. ',"contact":' .. json(lit(114))
        .. ',"ready_lamp":' .. json(lit(113)) .. ',"disconnect_lamp":' .. json(lit(115))
        .. ',"radio_observer_available":' .. json(radioCallbackObserved)
        .. ',"structured_radio_available":' .. json(radioObserverAvailable)
        .. ',"hook_version":6'
    local missionId = tostring(Hook.generation) .. ":" .. tostring(call(DCS.getMissionFilename) or "unknown")
    local code = string.format(
        "if DCSAIPilotRefuelCapture then local ok,err=pcall(DCSAIPilotRefuelCapture,"
        .. "%d,%q,%.9g,%q,%q,%d,%q,%q,%q,%s,%q,%s);if not ok and env then "
        .. "env.info('DCS_AI_PILOT_REFUEL_DIAG|'..tostring(err),false) end end",
        tonumber(id), missionId, modelTime, json(telemetry), signals,
        radio and radio.ready and radio.receiverId or -1, radio and radio.tankerName or "",
        radio and radio.clearance or "unknown", json(radio and radio.clearanceTime),
        tostring(radio and radio.native == true or false), radio and radio.receiverCallsign or "",
        tostring(radio and radio.addressed == true or false))
    finishPhase("prepare_s", prepareStarted)
    local captureStarted = timingNow()
    dispatch(code)
    finishPhase("capture_s", captureStarted)
end
function Hook.onSimulationFrame()
    -- Unknown mode, multiplayer and track playback fail closed, including
    -- diagnostics. Measure only this invocation, never elapsed paused time.
    if not offline() then return end
    local started = timingNow()
    timingCurrent = {}
    captureFrame()
    finishTiming(started)
end
if DCS and type(DCS.setUserCallbacks) == "function" then DCS.setUserCallbacks(Hook) end
