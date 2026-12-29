-- DCSAIPilotExport v5
-- Ownship telemetry (including engine/cockpit ground state) and guarded
-- localhost-only axis + allowlisted non-combat cockpit-action bridge, plus
-- opt-in closed-test 93rd IQT/MQT F-16C combat avionics bridge (DCSAI/5).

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
Bridge.maxCommandTTL_s = 0.25 -- Must match Python config.MAX_COMMAND_TTL_S.
Bridge.pitchCommandSign = 1.0 -- Change only if a module maps command 2001 in reverse.
Bridge.rollCommandSign = 1.0
Bridge.rudderCommandSign = 1.0
Bridge.gearToggleCommand = rawget(_G, "iCommandPlaneGear") or 68
Bridge.wheelBrakeOnCommand = rawget(_G, "iCommandPlaneWheelBrakeOn") or 74
Bridge.wheelBrakeOffCommand = rawget(_G, "iCommandPlaneWheelBrakeOff") or 75
Bridge.sequence = 0
Bridge.lastSend_t = -1000
Bridge.lastHeartbeat_t = -1000
Bridge.payloadPeriod_s = 1.0
Bridge.lastPayload_t = -1000
Bridge.avionicsPeriod_s = 0.25
Bridge.lastAvionics_t = -1000
Bridge.iqtCombatEnabled = false
Bridge.iqtCombatAuthority = false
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
Bridge.refuelingDisconnectApplied = false
Bridge.lastCockpitActionKey = nil
Bridge.cockpitActionApplied = false
-- Refueling (DCSAI/3) authority needs a different release than landing (V2):
-- a latched disarm must not leave the receiver attached to the boom or
-- holding closing thrust. Must match Python REFUELING_RELEASE_THROTTLE_*.
Bridge.refuelingAuthority = false
Bridge.refuelingThrottleApplied = nil
Bridge.refuelingRelease = nil
Bridge.refuelingReleaseThrottleStep = 0.20
Bridge.refuelingReleaseThrottleFloor = 0.15
Bridge.retiredSessions = {}
Bridge.lastModelTime = nil
Bridge.releasePending = false
Bridge.faultReason = nil
Bridge.faultSession = nil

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

local function finite(value)
    return type(value) == "number" and value == value
        and value ~= math.huge and value ~= -math.huge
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

-- Read-only timing evidence. Keep it out of the command/acknowledgement
-- protocol: these wall-clock measurements never grant or extend authority.
-- A gap between callbacks and a slow upstream callback require different fixes.
local Timing = {}
local timingKeys = {"previous_before_s", "pilot_before_s", "previous_after_s", "pilot_after_s"}
local function wallTime()
    local value = socketOk and socketModule and callValue(socketModule.gettime)
    return finite(value) and value or nil
end
local function resetTimingWindow(now)
    Timing.frames, Timing.frame_gap_s, Timing.frame_model_gap_s = 0, 0, 0
    Timing.frame_work_s, Timing.between_callbacks_s = 0, 0
    Timing.lastReport = now
    for _, key in ipairs(timingKeys) do Timing[key] = 0 end
end
local function beginTimingFrame()
    local now, model = wallTime(), callValue(LoGetModelTime)
    if not now or not finite(model) then return end
    if not Timing.lastReport or (Timing.lastBefore and now < Timing.lastBefore)
        or (Timing.lastModel and model < Timing.lastModel) then
        Timing = {}
        resetTimingWindow(now)
    end
    if Timing.lastBefore and now-Timing.lastBefore > Timing.frame_gap_s then
        Timing.frame_gap_s = now-Timing.lastBefore
        Timing.frame_model_gap_s = model-Timing.lastModel
    end
    Timing.lastBefore, Timing.lastModel = now, model
    Timing.currentCallbackTime = 0
    Timing.frames = Timing.frames+1
end
local function timedRun(label, callback, key)
    local started = wallTime()
    local ok, result = runProtected(label, callback)
    local ended = wallTime()
    if started and ended and ended >= started then
        Timing[key] = math.max(Timing[key] or 0, ended-started)
        Timing.currentCallbackTime = (Timing.currentCallbackTime or 0)+ended-started
    end
    return ok, result
end
local function reportTiming(force)
    local now, model = wallTime(), callValue(LoGetModelTime)
    if not now or not finite(model) or not Timing.lastReport or Timing.frames == 0 then return end
    local elapsed = now-Timing.lastReport
    if not force and Timing.lastBefore and now >= Timing.lastBefore then
        -- The simulation/render work between Before and After can stall even
        -- when both callbacks are fast. A fault-triggered pause may prevent a
        -- subsequent Before callback, so the inter-frame gap alone misses it.
        -- Stop only flushes completed measurements; time spent paused before
        -- mission exit is not work inside a still-running simulation frame.
        local work = now-Timing.lastBefore
        Timing.frame_work_s = math.max(Timing.frame_work_s, work)
        Timing.between_callbacks_s = math.max(Timing.between_callbacks_s,
            math.max(0, work-(Timing.currentCallbackTime or 0)))
    end
    local slow = Timing.frame_gap_s >= .1 or Timing.frame_work_s >= .1
    for _, key in ipairs(timingKeys) do slow = slow or (Timing[key] or 0) >= .05 end
    if not force and elapsed < 1 and not (slow and elapsed >= .1) then return end
    local record = string.format(
        '{"schema":"DCSAI_EXPORT_TIMING/1","clock":"socket.gettime",'
        .. '"wall_time_s":%.6f,"model_time_s":%.6f,"frames":%d,'
        .. '"frame_gap_s":%.6f,"frame_model_gap_s":%.6f,'
        .. '"frame_work_s":%.6f,"between_callbacks_s":%.6f,"control_active":%s',
        now, model, Timing.frames, Timing.frame_gap_s, Timing.frame_model_gap_s,
        Timing.frame_work_s, Timing.between_callbacks_s,
        tostring(Bridge.wasApplying == true))
    for _, key in ipairs(timingKeys) do
        record = record .. string.format(',"%s":%.6f', key, Timing[key] or 0)
    end
    writeLog(log and log.INFO, "DCS_AI_PILOT_EXPORT_TIMING|" .. record .. '}')
    resetTimingWindow(now)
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

local function fieldOf(value, key)
    return type(value) == "table" and value[key] or nil
end

-- Stores change rarely; list them once a second, not in every 20-Hz packet.
local function payloadJson(modelTime)
    if modelTime >= Bridge.lastPayload_t and modelTime - Bridge.lastPayload_t < Bridge.payloadPeriod_s then
        return nil
    end
    Bridge.lastPayload_t = modelTime
    local payload = callValue(LoGetPayloadInfo)
    local stations = fieldOf(payload, "Stations")
    if type(stations) ~= "table" then
        return "[]"
    end
    local items = {}
    for index, station in ipairs(stations) do
        local count = tonumber(fieldOf(station, "count")) or 0
        local weapon = fieldOf(station, "weapon")
        if count > 0 and type(weapon) == "table" then
            local name = callValue(function()
                return LoGetNameByType(weapon.level1, weapon.level2, weapon.level3, weapon.level4)
            end)
            items[#items + 1] = string.format(
                '{"station":%d,"name":%s,"count":%s}', index, jsonString(name), jsonNumber(count)
            )
        end
    end
    return "[" .. table.concat(items, ",") .. "]"
end

-- Compact 4 Hz F-16C avionics & MFD/DED/HUD indication summary, emitted ONLY
-- when the local closed-test IQT combat bridge is explicitly opted in.
local function compactIndication(index, maxLen, skipHudNoise)
    if type(list_indication) ~= "function" then
        return nil
    end
    local raw = callValue(function() return list_indication(index) end)
    if type(raw) ~= "string" or raw == "" then
        return ""
    end
    local pairsOut = {}
    local key = nil
    for line in string.gmatch(raw .. "\n", "([^\r\n]*)\r?\n") do
        if string.sub(line, 1, 5) == "-----" then
            key = nil
        elseif line == "" or line == "}" or string.sub(line, 1, 12) == "children are" then
            key = nil
        elseif key == nil then
            key = line
        else
            local skip = false
            if skipHudNoise then
                local prefix = string.sub(key, 1, 14)
                if prefix == "PL_pitch_line_"
                    or string.sub(key, 1, 16) == "HUD_VelScaleNume"
                    or string.sub(key, 1, 16) == "HUD_AltScaleNume"
                    or string.sub(key, 1, 16) == "HUD_HdgScaleNume"
                then
                    skip = true
                end
            end
            if not skip then
                local cleanVal = string.gsub(line, "|", "/")
                pairsOut[#pairsOut + 1] = string.gsub(key, "|", "/") .. "=" .. cleanVal
            end
            key = nil
        end
    end
    local joined = table.concat(pairsOut, "|")
    if #joined > maxLen then
        joined = string.sub(joined, 1, maxLen)
    end
    return joined
end

local function rwrSummary()
    if type(LoGetTWSInfo) ~= "function" then
        return nil
    end
    local tws = callValue(LoGetTWSInfo)
    if type(tws) ~= "table" or type(tws.Emitters) ~= "table" then
        return ""
    end
    local items = {}
    for _, em in pairs(tws.Emitters) do
        if type(em) == "table" then
            local name = "?"
            if type(em.Type) == "table" and type(LoGetNameByType) == "function" then
                name = callValue(function()
                    return LoGetNameByType(em.Type.level1, em.Type.level2, em.Type.level3, em.Type.level4)
                end) or "?"
            end
            local az = finite(em.Azimuth) and math.floor(math.deg(em.Azimuth) + 0.5) or 0
            local pwr = finite(em.Power) and string.format("%.2f", em.Power) or "0"
            items[#items + 1] = tostring(name) .. "@" .. tostring(az) .. ":" .. pwr
            if #items >= 8 then
                break
            end
        end
    end
    return table.concat(items, "|")
end

local function avionicsJson(modelTime, selfData, panelArg)
    if not Bridge.iqtCombatEnabled or selfData.Name ~= "F-16C_50" then
        return nil
    end
    if modelTime >= Bridge.lastAvionics_t
        and modelTime - Bridge.lastAvionics_t < Bridge.avionicsPeriod_s
    then
        return nil
    end
    Bridge.lastAvionics_t = modelTime
    local hud = compactIndication(1, 1200, true)
    local lmfd = compactIndication(4, 1500, false)
    local rmfd = compactIndication(5, 1500, false)
    local ded = compactIndication(6, 900, false)
    local rwr = rwrSummary()
    return table.concat({
        '{"master_arm":', jsonNumber(panelArg(105)),
        ',"laser_arm":', jsonNumber(panelArg(103)),
        ',"left_hdpt":', jsonNumber(panelArg(670)),
        ',"right_hdpt":', jsonNumber(panelArg(671)),
        ',"fcr_pwr":', jsonNumber(panelArg(672)),
        ',"rwr_pwr":', jsonNumber(panelArg(401)),
        ',"cmds_mode":', jsonNumber(panelArg(378)),
        ',"hmcs_int":', jsonNumber(panelArg(392)),
        ',"st_sta":', jsonNumber(panelArg(716)),
        ',"hud":', hud and jsonString(hud) or "null",
        ',"lmfd":', lmfd and jsonString(lmfd) or "null",
        ',"rmfd":', rmfd and jsonString(rmfd) or "null",
        ',"ded":', ded and jsonString(ded) or "null",
        ',"rwr":', rwr and jsonString(rwr) or "null", '}',
    })
end

local function controlAckJson()
    local release = ',"refueling_release":'
        .. (Bridge.refuelingRelease and jsonString(Bridge.refuelingRelease) or "null")
    if Bridge.faultReason then
        return table.concat({
            '{"active":false,"session":',
            Bridge.faultSession and jsonString(Bridge.faultSession) or "null",
            ',"sequence":', Bridge.lastCommandSequence >= 0
                and tostring(Bridge.lastCommandSequence) or "null",
            ',"fault":', jsonString(Bridge.faultReason), release, '}'
        })
    end
    local applied = Bridge.lastApplied
    if not applied then
        return '{"active":false,"session":null,"sequence":null' .. release .. '}'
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
        ',"wheel_brake":', applied.wheelBrake and "true" or "false",
        ',"refueling_disconnect_applied":', Bridge.refuelingDisconnectApplied and "true" or "false",
        ',"cockpit_action_applied":', Bridge.cockpitActionApplied and "true" or "false",
        release, '}'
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
    -- Load, air and configuration. Sideslip stays raw: AoA proved to be
    -- degrees despite the reference, so its unit is checked live first.
    local engine = callValue(LoGetEngineInfo)
    local wind = callValue(LoGetVectorWindVelocity)
    local pressure = callValue(LoGetBasicAtmospherePressure)
    local sideslip = callValue(LoGetAngleOfSideSlip)
    local mech = callValue(LoGetMechInfo)
    local payload = payloadJson(modelTime)
    local panel = (selfData.Name == "F-16C_50" and type(GetDevice) == "function")
        and callValue(function() return GetDevice(0) end) or nil
    local function panelArg(id)
        if not panel then return nil end
        local val = callValue(function() return panel:get_argument_value(id) end)
        return finite(val) and val or nil
    end
    local avionics = avionicsJson(modelTime, selfData, panelArg)
    local rpmTable = fieldOf(engine, "RPM")
    local tempTable = fieldOf(engine, "Temperature")
    local rpmPct = fieldOf(rpmTable, "left") or fieldOf(rpmTable, "right")
    local ftitC = fieldOf(tempTable, "left") or fieldOf(tempTable, "right")
    local oilArg = panelArg(93)
    local oilPct = oilArg ~= nil and (oilArg * 100.0) or nil
    local cockpitJson = "null"
    if panel then
        cockpitJson = table.concat({
            '{"main_pwr":', jsonNumber(panelArg(510)),
            ',"jfs_run":', jsonNumber(panelArg(446)),
            ',"canopy_pos":', jsonNumber(panelArg(7)),
            ',"canopy_warn":', jsonNumber(panelArg(134)),
            ',"canopy_lock":', jsonNumber(panelArg(607)),
            ',"nws_engaged":', jsonNumber(panelArg(114)),
            ',"parking_brake":', jsonNumber(panelArg(357)),
            ',"ins_mode":', jsonNumber(panelArg(719)),
            ',"ejection_armed":', jsonNumber(panelArg(785)),
            ',"engine_warn":', jsonNumber(panelArg(127)),
            ',"hyd_oil_warn":', jsonNumber(panelArg(129)),
            ',"flcs_fault":', jsonNumber(panelArg(630)),
            ',"throttle_pos":', jsonNumber(panelArg(755)),
            ',"air_refuel_door":', jsonNumber(panelArg(555)),
            ',"rdy_lamp":', jsonNumber(panelArg(113)), '}',
        })
    end

    sendPacket(table.concat({
        '{"source":"DCSAIPilot","kind":"telemetry","version":4',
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
        ',"fuel_kg":{"internal":', jsonNumber(fieldOf(engine, "fuel_internal")),
        ',"external":', jsonNumber(fieldOf(engine, "fuel_external")), '}',
        ',"engine":{"rpm_pct":', jsonNumber(rpmPct),
        ',"ftit_c":', jsonNumber(ftitC),
        ',"oil_pct":', jsonNumber(oilPct), '}',
        ',"cockpit":', cockpitJson,
        ',"wind_mps":', vectorJson(wind),
        ',"pressure_mmhg":', jsonNumber(pressure),
        ',"sideslip_raw":', jsonNumber(sideslip),
        ',"mech":{"gear":', jsonNumber(fieldOf(fieldOf(mech, "gear"), "value")),
        ',"flaps":', jsonNumber(fieldOf(fieldOf(mech, "flaps"), "value")),
        ',"speedbrakes":', jsonNumber(fieldOf(fieldOf(mech, "speedbrakes"), "value")),
        ',"wheelbrakes":', jsonNumber(fieldOf(fieldOf(mech, "wheelbrakes"), "value")), '}',
        payload and (',"payload":' .. payload) or '',
        avionics and (',"avionics":' .. avionics) or '',
        ',"refueling_disconnect_supported":',
            selfData.Name == "F-16C_50" and type(GetDevice) == "function" and "true" or "false",
        ',"control_ack":', controlAckJson(), '}',
    }))
end

-- Hardcoded non-combat F-16C cockpit-action allowlist for DCSAI/4.
-- Structurally excludes Master Arm, SMS, FCR, TGP, HARM, Maverick, HTS, ECM,
-- CMDS, and HOTAS trigger/weapon/CMS switches. Value is "ground" (requires
-- ground state: agl <= 15 m and gs <= 35 m/s) or "any" (NWS/lights/air-refuel).
local ALLOWED_COCKPIT_ACTIONS = {
    [2]  = { -- CONTROL_INTERFACE
        [3001]="ground", [3002]="ground", [3003]="ground", [3004]="ground",
        [3005]="ground", [3006]="ground", [3007]="ground", [3008]="ground",
        [3009]="ground", [3011]="ground", [3016]="ground", [3037]="ground",
    },
    [3]  = { [3001]="ground", [3003]="ground", [3006]="any" }, -- ELEC_INTERFACE
    [4]  = { -- FUEL_INTERFACE
        [3001]="ground", [3002]="ground", [3003]="any", [3004]="ground",
        [3005]="ground", [3007]="ground", [3008]="any",
    },
    [6]  = { -- ENGINE_INTERFACE
        [3001]="ground", [3002]="ground", [3003]="ground", [3004]="any",
        [3005]="ground", [3006]="ground", [3007]="ground", [3008]="ground",
        [3011]="ground",
    },
    [7]  = { -- GEAR_INTERFACE
        [3001]="any", [3003]="ground", [3004]="ground", [3005]="ground",
        [3006]="ground", [3008]="ground",
    },
    [8]  = { [3001]="ground", [3002]="ground", [3003]="ground" }, -- OXYGEN_INTERFACE
    [10] = { [3002]="ground", [3003]="ground", [3004]="ground", [3005]="ground", [3009]="ground" }, -- CPT_MECH
    [11] = { [3006]="any", [3008]="any" }, -- EXTLIGHTS_SYSTEM
    [13] = { [3001]="ground", [3002]="ground", [3003]="ground" }, -- ECS_INTERFACE
    [14] = { [3001]="ground" }, -- INS
    [15] = { [3001]="ground" }, -- RALT
    [16] = { [3001]="any", [3023]="ground", [3031]="any" }, -- HOTAS: NWS, Throttle Cutoff Release, Speedbrake ONLY
    [17] = { [3001]="ground", [3016]="ground", [3022]="ground", [3035]="ground" }, -- UFC startup/INS/HUD sym ONLY
    [19] = { [3001]="ground", [3014]="ground" }, -- MMC: MmcPwr & MFD ONLY (never MasterArm=3002/Jett=3003)
    [35] = { [3001]="ground", [3002]="ground" }, -- IFF_CONTROL_PANEL: CNI & MasterKnob ONLY
    [37] = { [3008]="ground" }, -- UHF_CONTROL_PANEL: FunctionKnob
    [39] = { [3002]="ground", [3004]="ground" }, -- INTERCOM: COM1/COM2 Mode
    [41] = { [3001]="ground" }, -- MIDS: PwrSw
    [47] = { [3002]="ground", [3003]="ground" }, -- SAI: cage & reference
    [59] = { [3001]="ground" }, -- GPS: PwrSw
    [60] = { [3001]="ground" }, -- IDM: PwrSw
}

-- Closed-test-only F-16C combat avionics allowlist for DCSAI/5 (93rd IQT/MQT
-- offline testing per AGENTS.md). Rejected unless Bridge.iqtCombatEnabled.
local ALLOWED_IQT_COMBAT_DEVICES = {
    [16] = { min = 3001, max = 3047 }, -- HOTAS (NWS/Step, DMS, TMS, CMS, FOV, Trigger, WpnRel, Uncage, Dogfight/MRM, AntElev, Cursor)
    [17] = { min = 3001, max = 3038 }, -- UFC / ICP (digits, T-ILS, STPT, AA, AG, ENTR, RCL, DED inc/dec, DCS)
    [19] = { min = 3001, max = 3014 }, -- MMC (MmcPwr, MasterArm, MFD)
    [22] = { min = 3001, max = 3004 }, -- SMS (StSta, LeftHDPT, RightHDPT, LaserSw)
    [24] = { min = 3001, max = 3028 }, -- MFD_LEFT (OSB 1..20 + rockers)
    [25] = { min = 3001, max = 3028 }, -- MFD_RIGHT (OSB 1..20 + rockers)
    [30] = { min = 3001, max = 3001 }, -- HMCS (IntKnob)
    [31] = { min = 3001, max = 3001 }, -- FCR (PwrSw)
    [32] = { min = 3001, max = 3011 }, -- CMDS (RwrSrc, JmrSrc, ChExp, FlExp, Prgm, Mode, DispBtn)
    [33] = { min = 3001, max = 3012 }, -- RWR (Power, Search, ActPwr, Handoff, Mode, TgtSep)
    [56] = { min = 3001, max = 3010 }, -- TACAN_CTRL_PANEL
}

local function iqtCombatActionAllowed(devId, cmdId)
    local devSpec = ALLOWED_IQT_COMBAT_DEVICES[devId]
    if devSpec and cmdId >= devSpec.min and cmdId <= devSpec.max then
        return true
    end
    local baseDev = ALLOWED_COCKPIT_ACTIONS[devId]
    return baseDev ~= nil and baseDev[cmdId] ~= nil
end

local function releaseIqtCombatControls()
    if type(GetDevice) ~= "function" then
        return
    end
    local hotas = callValue(function() return GetDevice(16) end)
    if hotas and type(hotas.performClickableAction) == "function" then
        for _, cmd in ipairs({3020, 3021, 3022, 3035, 3036, 3037, 3038}) do
            pcall(function() hotas:performClickableAction(cmd, 0.0) end)
        end
    end
    local mmc = callValue(function() return GetDevice(19) end)
    if mmc and type(mmc.performClickableAction) == "function" then
        pcall(function() mmc:performClickableAction(3002, 0.0) end) -- Master Arm OFF
    end
    local sms = callValue(function() return GetDevice(22) end)
    if sms and type(sms.performClickableAction) == "function" then
        pcall(function() sms:performClickableAction(3004, 0.0) end) -- Laser Arm OFF
    end
end

local numberPattern = "([%+%-]?[%d%.eE]+)"
local function parseCommand(packet)
    local refuelingDisconnect = false
    local isRefueling = string.sub(packet, 1, 8) == "DCSAI/3|"
    local isCockpit = string.sub(packet, 1, 8) == "DCSAI/4|"
    local isIqtCombat = string.sub(packet, 1, 8) == "DCSAI/5|"
    local cockpitDevice, cockpitCmd, cockpitVal = 0, 0, 0.0
    if isRefueling then
        local base, intent = string.match(packet, "^(DCSAI/3|.+)|([01])$")
        if not base then return nil end
        packet = "DCSAI/2|" .. string.sub(base, 9)
        refuelingDisconnect = intent == "1"
    elseif isCockpit or isIqtCombat then
        local prefix = isIqtCombat and "DCSAI/5" or "DCSAI/4"
        local base, dev, cmd, val = string.match(
            packet, "^(" .. prefix .. "|.+)|(%d+)|(%d+)|" .. numberPattern .. "$"
        )
        if not base then return nil end
        cockpitDevice, cockpitCmd, cockpitVal = tonumber(dev), tonumber(cmd), tonumber(val)
        if not finite(cockpitDevice) or not finite(cockpitCmd) or not finite(cockpitVal) then
            return nil
        end
        packet = "DCSAI/2|" .. string.sub(base, 9)
    end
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
        refuelingDisconnect = refuelingDisconnect,
        refueling = isRefueling,
        iqtCombat = isIqtCombat,
        cockpitDevice = cockpitDevice,
        cockpitCmd = cockpitCmd,
        cockpitVal = cockpitVal,
    }
    for _, key in ipairs({"sequence", "expires", "pitch", "roll", "rudder", "throttle", "gear"}) do
        local value = command[key]
        if not finite(value) then
            return nil
        end
    end
    if command.gear ~= -1 and command.gear ~= 0 and command.gear ~= 1 then
        return nil
    end
    if isRefueling and (command.gear ~= -1 or command.wheelBrake) then return nil end
    return command
end

local latchDisarm

local function receiveCommands(modelTime)
    if not ensureSockets() or not Bridge.commandUdp then
        return
    end
    for _ = 1, 16 do
        local packet = Bridge.commandUdp:receive()
        if not packet then
            break
        end
        local command = parseCommand(packet)
        if command and not Bridge.retiredSessions[command.session] then
            local newSession = command.session ~= Bridge.lastSession
            if newSession or command.sequence > Bridge.lastCommandSequence then
                if newSession and Bridge.lastSession then
                    Bridge.retiredSessions[Bridge.lastSession] = true
                end
                Bridge.lastSession = command.session
                Bridge.lastCommandSequence = command.sequence
                if not command.armed then
                    latchDisarm(nil)
                elseif command.expires <= modelTime
                    or command.expires - modelTime > Bridge.maxCommandTTL_s + 0.000001
                then
                    latchDisarm("command expiry outside the permitted lifetime")
                elseif command.iqtCombat and not Bridge.iqtCombatEnabled then
                    latchDisarm("IQT combat cockpit bridge is not enabled")
                elseif Bridge.releasePending then
                    latchDisarm("previous controls could not be released")
                else
                    Bridge.command = command
                    Bridge.faultReason = nil
                    Bridge.faultSession = nil
                    Bridge.refuelingRelease = nil
                    -- Sticky until the next latch: a session switch without a
                    -- disarm must not drop the refueling release obligations.
                    Bridge.refuelingAuthority = Bridge.refuelingAuthority or command.refueling
                    Bridge.iqtCombatAuthority = Bridge.iqtCombatAuthority or command.iqtCombat
                end
            end
        end
    end
end

local function releaseAxes()
    if type(LoSetCommand) ~= "function" then
        return false
    end
    local pitchOk = pcall(LoSetCommand, 2001, 0.0)
    local rollOk = pcall(LoSetCommand, 2002, 0.0)
    local rudderOk = pcall(LoSetCommand, 2003, 0.0)
    local brakeOk = true
    if Bridge.wheelBrakeApplied then
        brakeOk = pcall(LoSetCommand, Bridge.wheelBrakeOffCommand)
        Bridge.wheelBrakeApplied = not brakeOk
    end
    return pitchOk and rollOk and rudderOk and brakeOk
end

-- F-16 AIR REFUEL door (555) and receptacle contact lamp (114) on the cockpit
-- device. Returns nil when either indication is unavailable.
local function refuelingPanelState()
    if type(GetDevice) ~= "function" then return nil end
    local panel = callValue(function() return GetDevice(0) end)
    if not panel then return nil end
    local door = callValue(function() return panel:get_argument_value(555) end)
    local contact = callValue(function() return panel:get_argument_value(114) end)
    if not finite(door) or not finite(contact) then return nil end
    return door, contact
end

-- Dedicated F-16 fuel-panel action, not the dual-use HOTAS button.
-- Installed devices.lua: FUEL_INTERFACE=4; command_defs.lua: AirRefuelSw=3008.
local function closeAirRefuel()
    local fuel = callValue(function() return GetDevice(4) end)
    if not fuel then return false end
    return (pcall(function() fuel:performClickableAction(3008, 0.0) end))
end

-- Releasing refueling authority is a breakaway, not a neutral hand-off:
-- disconnect if the receptacle is engaged and ease back any thrust this
-- bridge applied. Neither action can move the aircraft toward the tanker.
-- Disconnecting has no flight-envelope gate: an unusual attitude is the case
-- where staying attached is most dangerous.
local function releaseRefueling(reason, throttleApplied)
    local disconnect = "unavailable"
    local own = callValue(LoGetSelfData)
    local door, contact = refuelingPanelState()
    if own and own.Name == "F-16C_50" and door then
        if contact <= 0.01 then
            disconnect = "not_in_contact"
        elseif door <= 0.01 then
            disconnect = "door_closed"
        else
            disconnect = closeAirRefuel() and "disconnected" or "failed"
        end
    end
    local throttleTo, throttleOk = nil, false
    if finite(throttleApplied) and type(LoSetCommand) == "function" then
        throttleTo = math.max(math.min(throttleApplied, Bridge.refuelingReleaseThrottleFloor),
            throttleApplied - Bridge.refuelingReleaseThrottleStep)
        throttleOk = pcall(LoSetCommand, 2004, 1.0 - 2.0 * clamp(throttleTo, 0, 1))
    end
    Bridge.refuelingRelease = disconnect
    writeLog(log and log.INFO, string.format(
        'DCS_AI_PILOT_REFUEL_RELEASE|{"schema":"DCSAI_REFUEL_RELEASE/1","model_time_s":%s,'
        .. '"reason":%s,"disconnect":%s,"throttle_from":%s,"throttle_to":%s,"throttle_ok":%s}',
        jsonNumber(callValue(LoGetModelTime)), jsonString(reason or "disarmed"),
        jsonString(disconnect), jsonNumber(throttleApplied), jsonNumber(throttleTo),
        tostring(throttleOk)))
end

latchDisarm = function(reason)
    local hadControl = Bridge.wasApplying or Bridge.releasePending
        or (Bridge.command and Bridge.command.armed) or Bridge.wheelBrakeApplied
    local refueling, throttleApplied = Bridge.refuelingAuthority, Bridge.refuelingThrottleApplied
    local iqtCombat = Bridge.iqtCombatAuthority
    if Bridge.lastSession then
        Bridge.retiredSessions[Bridge.lastSession] = true
    end
    Bridge.command = nil
    Bridge.wasApplying = false
    Bridge.lastGearDesired = nil
    Bridge.gearToggleIssued = false
    Bridge.refuelingDisconnectApplied = false
    Bridge.lastCockpitActionKey = nil
    Bridge.cockpitActionApplied = false
    Bridge.refuelingAuthority = false
    Bridge.refuelingThrottleApplied = nil
    Bridge.iqtCombatAuthority = false
    if reason then
        Bridge.faultReason = reason
        Bridge.faultSession = Bridge.lastSession
    end
    -- Shadow/status packets must never move the pilot's axes. Release only
    -- authority that this bridge had acquired (including partial application).
    if hadControl then
        Bridge.releasePending = not releaseAxes()
        if iqtCombat then
            runProtected("AI pilot IQT combat release", releaseIqtCombatControls)
        end
        if refueling then
            runProtected("AI pilot refueling release", function()
                releaseRefueling(reason, throttleApplied)
            end)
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
    -- An exception may occur after the underlying command took effect.
    -- Remember a possible brake application so the fault path releases it.
    if command.wheelBrake then
        Bridge.wheelBrakeApplied = true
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

local function refuelingEnvelopeOk()
    local own = callValue(LoGetSelfData)
    local agl = callValue(LoGetAltitudeAboveGroundLevel)
    local ias = callValue(LoGetIndicatedAirSpeed)
    return own and own.Name == "F-16C_50" and finite(agl) and agl >= 1000
        and finite(ias) and ias >= 180 / 1.9438444924406 and ias <= 400 / 1.9438444924406
        and finite(own.Bank) and math.abs(own.Bank) <= math.rad(35)
        and finite(own.Pitch) and math.abs(own.Pitch) <= math.rad(15)
        and gearPosition() == 0
end

local function applyRefuelingDisconnect(command)
    if not command.refuelingDisconnect then
        Bridge.refuelingDisconnectApplied = false
        return true
    end
    local own = callValue(LoGetSelfData)
    if not own or own.Name ~= "F-16C_50" then return false end
    local door, contact = refuelingPanelState()
    if not door then return false end
    -- A race with a natural disconnect needs no cockpit action. The Python
    -- state machine independently waits for the actual contact indication.
    if contact <= 0.01 or Bridge.refuelingDisconnectApplied then return true end
    if door <= 0.01 then return false end
    -- No envelope gate on the disconnect itself; applyCommand still ends
    -- authority after an out-of-envelope disconnect request.
    local ok = closeAirRefuel()
    if ok then Bridge.refuelingDisconnectApplied = true end
    return ok
end

local function applyCockpitAction(command)
    local devId = command.cockpitDevice or 0
    local cmdId = command.cockpitCmd or 0
    if devId == 0 and cmdId == 0 then
        Bridge.cockpitActionApplied = false
        return true, nil
    end
    local scope = nil
    if command.iqtCombat then
        if not Bridge.iqtCombatEnabled then
            return false, "IQT combat cockpit bridge is not enabled"
        end
        if not iqtCombatActionAllowed(devId, cmdId) then
            return false, "disallowed IQT combat cockpit action"
        end
        scope = "any"
    else
        local allowedDev = ALLOWED_COCKPIT_ACTIONS[devId]
        scope = allowedDev and allowedDev[cmdId] or nil
        if not scope then
            return false, "disallowed cockpit action"
        end
    end
    local own = callValue(LoGetSelfData)
    if not own or own.Name ~= "F-16C_50" or type(GetDevice) ~= "function" then
        return false, "F-16 cockpit action interface unavailable"
    end
    if scope == "ground" then
        local agl = callValue(LoGetAltitudeAboveGroundLevel)
        local vel = callValue(LoGetVectorVelocity)
        local gs = (type(vel) == "table" and finite(vel.x) and finite(vel.z))
            and math.sqrt(vel.x * vel.x + vel.z * vel.z) or nil
        if not finite(agl) or agl > 15.0 or not finite(gs) or gs > 35.0 then
            return false, "ground cockpit action requested outside ground envelope"
        end
    end
    local key = tostring(command.session) .. ":" .. tostring(command.sequence)
    if Bridge.lastCockpitActionKey == key then
        Bridge.cockpitActionApplied = true
        return true, nil
    end
    local dev = callValue(function() return GetDevice(devId) end)
    if not dev or type(dev.performClickableAction) ~= "function" then
        return false, "F-16 cockpit device unavailable"
    end
    local val = clamp(command.cockpitVal or 0.0, -1.0, 1.0)
    local ok = pcall(function() dev:performClickableAction(cmdId, val) end)
    if not ok then
        return false, "F-16 cockpit action failed"
    end
    Bridge.lastCockpitActionKey = key
    Bridge.cockpitActionApplied = true
    return true, nil
end

local function applyCommand()
    local modelTime = callValue(LoGetModelTime)
    if not finite(modelTime) then
        latchDisarm("DCS model time unavailable")
        return
    end
    if Bridge.lastModelTime and modelTime < Bridge.lastModelTime then
        latchDisarm("DCS model time reset")
    end
    Bridge.lastModelTime = modelTime
    if Bridge.releasePending then
        Bridge.releasePending = not releaseAxes()
    end
    receiveCommands(modelTime)
    local command = Bridge.command
    if not command then
        return
    end
    if command.expires <= modelTime then
        latchDisarm("command expired; a new arm session is required")
        return
    end
    if type(LoSetCommand) == "function" then
        if not applyRefuelingDisconnect(command) then
            latchDisarm("F-16 refueling disconnect action unavailable")
            return
        end
        if command.refuelingDisconnect and not refuelingEnvelopeOk() then
            latchDisarm("F-16 refueling disconnect requested outside envelope")
            return
        end
        local cockpitOk, cockpitErr = applyCockpitAction(command)
        if not cockpitOk then
            latchDisarm(cockpitErr or "F-16 cockpit action rejected")
            return
        end
        Bridge.releasePending = true
        local pitchOk = pcall(LoSetCommand, 2001, clamp(command.pitch, -1, 1) * Bridge.pitchCommandSign)
        local rollOk = pcall(LoSetCommand, 2002, clamp(command.roll, -1, 1) * Bridge.rollCommandSign)
        local rudderOk = pcall(LoSetCommand, 2003, clamp(command.rudder, -1, 1) * Bridge.rudderCommandSign)
        -- DCS's exported thrust axis is inverted: +1 idle, -1 full power.
        local throttleOk = pcall(LoSetCommand, 2004, 1.0 - 2.0 * clamp(command.throttle, 0, 1))
        local gearOk = applyGear(command)
        local brakeOk = applyWheelBrake(command)
        Bridge.wasApplying = pitchOk and rollOk and rudderOk and throttleOk and gearOk and brakeOk
        if command.refueling and throttleOk then
            Bridge.refuelingThrottleApplied = clamp(command.throttle, 0, 1)
        end
        if Bridge.wasApplying then
            Bridge.lastApplied = command
            Bridge.releasePending = false
        else
            latchDisarm("DCS actuator command failed; a new arm session is required")
        end
    else
        latchDisarm("DCS control interface unavailable")
    end
end

local function checkIqtOptIn()
    if Bridge.iqtCombatEnabled then
        return true
    end
    local lfsOk, lfsMod = pcall(require, "lfs")
    if lfsOk and lfsMod and type(lfsMod.writedir) == "function" then
        local okDir, writeDir = pcall(lfsMod.writedir)
        if okDir and type(writeDir) == "string" then
            local f = io.open(writeDir .. "Config\\dcs_ai_pilot_iqt_combat.enabled", "r")
            if f then
                f:close()
                Bridge.iqtCombatEnabled = true
                return true
            end
        end
    end
    return false
end

local function startBridge()
    Timing = {}
    Bridge.lastModelTime = nil
    Bridge.lastSend_t = -1000
    Bridge.lastHeartbeat_t = -1000
    Bridge.lastPayload_t = -1000
    Bridge.lastAvionics_t = -1000
    checkIqtOptIn()
    ensureSockets()
    writeLog(
        log and log.INFO,
        "bridge started: telemetry 127.0.0.1:34390, commands 127.0.0.1:34391"
            .. (Bridge.iqtCombatEnabled and " (IQT closed-test combat opt-in active)" or "")
    )
end

local function stopBridge()
    latchDisarm("DCS export stopped")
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
    beginTimingFrame()
    if type(previousLuaExportBeforeNextFrame) == "function" then
        timedRun("previous LuaExportBeforeNextFrame", previousLuaExportBeforeNextFrame,
            "previous_before_s")
    end
    local ok = timedRun("AI pilot command", applyCommand, "pilot_before_s")
    if not ok then
        latchDisarm("DCS bridge callback failed")
    end
end

local previousLuaExportAfterNextFrame = LuaExportAfterNextFrame
LuaExportAfterNextFrame = function()
    if type(previousLuaExportAfterNextFrame) == "function" then
        timedRun("previous LuaExportAfterNextFrame", previousLuaExportAfterNextFrame,
            "previous_after_s")
    end
    timedRun("AI pilot telemetry", collectAndSend, "pilot_after_s")
    reportTiming(false)
end

local previousLuaExportStop = LuaExportStop
LuaExportStop = function()
    runProtected("AI pilot stop", stopBridge)
    reportTiming(true)
    if type(previousLuaExportStop) == "function" then
        runProtected("previous LuaExportStop", previousLuaExportStop)
    end
end

writeLog(log and log.INFO, "DCSAIPilotExport.lua loaded; control is disarmed by default")
