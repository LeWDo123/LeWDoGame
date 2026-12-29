-- Attach to the relay's visible main body (not an organizational group).
--@ string relayID "Relay01"
--@ bool robotInteractable true
--@ string robotName "Ludo"
--@ string antennaName "Antenna"
--@ string scanPointName "Relay1_ScanPoint"
--@ string speaker "Relay #1"
-- lewdo: relay-message-list-v1
--@ string message "This is a relay transmittor"
--@ number messageCount 1
--@ string message2 ""
--@ string message3 ""
--@ string message4 ""
--@ string message5 ""
--@ string message6 ""
--@ string message7 ""
--@ string message8 ""
--@ string message9 ""
--@ string message10 ""
--@ string message11 ""
--@ string message12 ""
--@ string message13 ""
--@ string message14 ""
--@ string message15 ""
--@ string message16 ""
--@ string message17 ""
--@ string message18 ""
--@ string message19 ""
--@ string message20 ""
--@ string message21 ""
--@ string message22 ""
--@ string message23 ""
--@ string message24 ""
--@ string message25 ""
--@ string message26 ""
--@ string message27 ""
--@ string message28 ""
--@ string message29 ""
--@ string message30 ""
--@ string message31 ""
--@ string message32 ""
--@ number holdSeconds 1.55
--@ number antennaTravel -1
--@ string antennaAxis "+Y"
--@ number scanClearance 1.35
--@ number scanBackOffset 0.1
--@ number stepSeconds 0.35
--@ number stepPause 0.25
--@ number antennaOvershoot 0.12
--@ number antennaSettleFraction 0.30
--@ number charactersPerSecond 30
--@ number interactionDistance 4.0
--@ string sideLightObject ""
--@ string sideLightSlot "Glow"
--@ string topLightObject ""
--@ string topLightSlot "Glow.001"
--@ string openedLightMaterial "RelayOpenedRed.lewdmat"
--@ number rereadApproachSeconds 0.85
--@ number flightRadius 0.35
--@ number scanCloserBy 0.15
--@ number scanSway 0.16
--@ number scanBob 0.08
--@ number scanFlightSpeed 8.0
--@ number flightAcceleration 8.0
--@ bool antennaShakeEnabled true
--@ number motorShakeDegrees 0.06
--@ number lockShakeDegrees 0.12
--@ number finalLockShakeDegrees 0.18

-- Inertial flight controller. This block is identical in both scripts.
-- Every committed movement is swept; a blocked path never changes position directly.
local waypoint, routeAge, retry, directTime = nil, 0, 0, 0
local velocity = {0,0,0}
local flightWarned = false
local function vlen(x,y,z) return math.sqrt(x*x+y*y+z*z) end
local function sub(a,b) return {a[1]-b[1],a[2]-b[2],a[3]-b[3]} end
local function mag(a) return vlen(a[1],a[2],a[3]) end
local function dist(a,b) return mag(sub(a,b)) end
local function clear(a,b,r)
    if not Physics or not Physics.flight_clear then
        if not flightWarned then print("Ludo: flight engine patch required; holding position."); flightWarned=true end
        return false
    end
    return Physics.flight_clear(a[1],a[2],a[3],b[1],b[2],b[3],r)
end
local function resetFlight()
    waypoint,routeAge,retry,directTime=nil,0,0,0
    velocity={0,0,0}
end
local function approachVector(v,target,maxChange)
    local d=sub(target,v); local n=mag(d)
    if n<=maxChange then return target end
    local k=maxChange/n
    return {v[1]+d[1]*k,v[2]+d[2]*k,v[3]+d[3]*k}
end
local function chooseRoute(a,goal,r)
    local d=sub(goal,a); local h=vlen(d[1],0,d[3])
    local hx,hz=1,0
    if h>.001 then hx,hz=d[1]/h,d[3]/h end
    local best,cost=nil,math.huge
    -- Only accept a candidate with a clear continuation to the goal.
    -- If none exists, hold instead of bouncing between dead-end detours.
    for _,range in ipairs({math.max(1.0,r*3),math.max(2.2,r*6),math.max(4.0,r*9)}) do
        for _,angle in ipairs({45,-45,90,-90,135,-135,0}) do
            local q=math.rad(angle); local c,s=math.cos(q),math.sin(q)
            for _,lift in ipairs({0,.7}) do
                local ux,uz=hx*c-hz*s,hz*c+hx*s
                local n=vlen(ux,lift,uz)
                local p={a[1]+range*ux/n,a[2]+range*lift/n,a[3]+range*uz/n}
                if clear(a,p,r) and clear(p,goal,r) then
                    local score=range+dist(p,goal)+lift*.3
                    if score<cost then best,cost=p,score end
                end
            end
        end
        local p={a[1],a[2]+range,a[3]}
        if clear(a,p,r) and clear(p,goal,r) then
            local score=range+dist(p,goal)+.4
            if score<cost then best,cost=p,score end
        end
        if best then break end
    end
    return best
end
local function flightStep(a,goal,maxSpeed,radius,dt,accel,rate)
    dt=math.min(.05,math.max(0,dt))
    if dt==0 then return a end
    local r=math.max(.1,math.min(2,radius or .35))
    -- A little extra planning margin makes steering around corners less brittle.
    local planR=math.min(2,r+.08)
    if not clear(a,a,planR) then planR=r end
    accel=math.max(1,math.min(30,accel or 8))
    rate=math.max(.5,math.min(8,rate or 3))
    maxSpeed=math.max(.25,math.min(6,maxSpeed or 5))
    local direct=clear(a,goal,planR)
    directTime=direct and directTime+dt or 0
    retry=math.max(0,retry-dt)
    if waypoint then
        routeAge=routeAge+dt
        -- Commit to one side. Do not switch to a new shortcut on a single clear frame.
        if dist(a,waypoint)<.12 or not clear(a,waypoint,r) or (routeAge>.45 and directTime>.25) then
            waypoint,routeAge=nil,0
        end
    end
    if not waypoint and not direct and retry<=0 then
        retry=.45
        -- A target inside solid geometry cannot have a valid route.
        if clear(goal,goal,planR) then waypoint=chooseRoute(a,goal,planR); routeAge=0 end
    end
    local target=waypoint or (direct and goal or nil)
    local wanted={0,0,0}
    if target then
        local delta=sub(target,a); local d=mag(delta)
        if d>.008 then
            -- Ease into the target and brake in advance of arrival.
            local speed=math.min(maxSpeed,d*rate,math.sqrt(2*accel*d))
            if waypoint then speed=math.min(speed,2.4) end
            local k=speed/d
            wanted={delta[1]*k,delta[2]*k,delta[3]*k}
        end
    end
    local nextV=approachVector(velocity,wanted,accel*dt)
    local p={a[1]+nextV[1]*dt,a[2]+nextV[2]*dt,a[3]+nextV[3]*dt}
    -- Check the actual inertial step, never teleport to a waypoint. If blocked,
    -- try the largest safe fraction and stop rather than snapping sideways.
    if clear(a,p,r) then velocity=nextV; return p end
    local lo,hi=0,1
    for _=1,6 do
        local mid=(lo+hi)*.5
        local q={a[1]+nextV[1]*dt*mid,a[2]+nextV[2]*dt*mid,a[3]+nextV[3]*dt*mid}
        if clear(a,q,r) then lo=mid else hi=mid end
    end
    velocity={0,0,0}
    return {a[1]+nextV[1]*dt*lo,a[2]+nextV[2]*dt*lo,a[3]+nextV[3]*dt*lo}
end

local layout = "CompanionSubtitles.lewdui"
local ownerKey = "relay.active_robot"
local leaseKey = "relay.active_until"
local function busyRobot()
    local expiry = Game.get(leaseKey)
    return type(expiry) == "number" and expiry > Game.time() and Game.get(ownerKey) ~= nil
end
local phase, timer, held = "idle", 0, 0
local robot, antenna, marker
local ax, ay, az
local antennaDX, antennaDY, antennaDZ, antennaDistance = 0,1,0,0

-- SceneObject::GetModelMatrix uses T * Rz * Ry * Rx * S.
-- Convert the authored antenna axis into world space without moving its pivot.
local function extensionAxis(id)
    local axis=(params.antennaAxis or "+Y"):upper()
    local sign=axis:sub(1,1)=="-" and -1 or 1
    local letter=axis:sub(-1)
    local x,y,z=0,0,0
    if letter=="X" then x=sign elseif letter=="Z" then z=sign else y=sign end
    local pitch,yaw,roll=Object.get_rotation(id)
    local a,b,c=math.rad(pitch),math.rad(yaw),math.rad(roll)
    -- Apply Rx first, then Ry, then Rz, matching the engine.
    y,z=y*math.cos(a)-z*math.sin(a),y*math.sin(a)+z*math.cos(a)
    x,z=x*math.cos(b)+z*math.sin(b),-x*math.sin(b)+z*math.cos(b)
    x,y=x*math.cos(c)-y*math.sin(c),x*math.sin(c)+y*math.cos(c)
    return x,y,z,letter
end
-- Measure actual mesh extents along the authored extension direction.
-- Never rely on the world Y coordinate or on a guessed full stroke.
-- The antenna must retain axial overlap with the stationary main body.
local function resolveAntennaStroke(id, x, y, z)
    local dx,dy,dz,letter = extensionAxis(id)
    if not Object.mesh_span then
        return nil, "Install the matching mesh-span engine update first."
    end
    local amin,amax = Object.mesh_span(id,dx,dy,dz)
    local bmin,bmax = Object.mesh_span(self.id(),dx,dy,dz)
    if not amin or not bmin or amax<=amin or bmax<=bmin then
        print("Relay: could not measure antenna/main-body geometry; leaving antenna seated.")
        return dx,dy,dz,0
    end
    local overlap=math.max(0,math.min(amax,bmax)-math.max(amin,bmin))
    -- Preserve at least half of the existing insertion, or a fifth of the
    -- antenna's length when that much is already inside. Never force a
    -- minimum travel: short housings must be allowed a short stroke.
    local retain=math.min(overlap,math.max(overlap*.5,(amax-amin)*.20))
    local safe=overlap>1e-5 and math.max(0,bmax-amin-retain) or 0
    local requested=tonumber(params.antennaTravel) or -1
    if requested<0 then
        -- Former travel is only an upper limit, NOT a presumed safe distance.
        local sx,sy,sz=Object.get_scale(id)
        local scale=letter=="X" and sx or letter=="Z" and sz or sy
        requested=1.046*math.abs(scale or .4)/.4
    end
    local travel=math.min(requested,safe)
    print(string.format("Relay: antenna overlap %.3f m, retained %.3f m, travel %.3f m (requested %.3f m)",overlap,retain,travel,requested))
    return dx,dy,dz,travel
end
local function setAntennaProgress(progress)
    local d=antennaDistance*math.max(0,math.min(1,progress))
    return Object.set_position(antenna,ax+antennaDX*d,ay+antennaDY*d,az+antennaDZ*d)
end
local startX,startY,startZ,targetX,targetY,targetZ
local startPitch,startYaw,startRoll,targetYaw
local scanTime, scanCX, scanCZ, scanDX, scanDZ = 0,0,0,1,0
local total, moveTime, pauseTime
local function smooth(t)
    t=math.max(0,math.min(1,t))
    return t*t*(3-2*t)
end
local function lerp(a,b,t) return a+(b-a)*t end
local opened, ownsUI, ownsRobot, armed = false, false, false, false
local ownsLock = false
local manualRemote = false
local remoteLeaseKey = "relay.remote_until"
local lines, lineIndex, charEnds = {}, 1, {}
local instantRead = false
local rereadMoving, rereadElapsed, rereadDuration, rereadClosed = false, 0, 0, false
local function duration(v) return math.max(0.01, v) end
local function prompt(s) self.set_interaction_prompt(s) end
local function idlePrompt() prompt(opened and "E - Read relay" or "Hold E - Activate relay") end
local function closeDialogue()
    if ownsUI and UI.active() == layout then UI.hide() end
    ownsUI = false
    if ownsLock then Camera.set_controls_locked(false) end
    ownsLock = false
end
local function release()
    if manualRemote then Game.set(remoteLeaseKey,nil) end
    manualRemote = false
    resetFlight()
    closeDialogue()
    if ownsRobot and Game.get(ownerKey) == robot then
        if Object.exists(robot) then Object.cancel_tweens(robot) end
        Game.set(ownerKey, nil)
        Game.set(leaseKey, nil)
    end
    ownsRobot = false
    if not opened and antenna and Object.exists(antenna) then
        Object.cancel_tweens(antenna)
        if ax then Object.set_position(antenna, ax, ay, az) end
    end
    rereadMoving, rereadClosed = false, false
    phase, timer, held, armed = "idle", 0, 0, false
    idlePrompt()
end
local function abort(reason)
    print("Relay: " .. reason)
    Game.message("Relay: " .. reason, 5)
    release()
end
local function aimed()
    local hit = Player.look_at(math.max(0.1, math.min(4, params.interactionDistance)))
    return hit == self.id() or (antenna ~= nil and hit == antenna)
end
-- The existing Lua API has no emission-color setter. Swap the named material
-- slot instead; this preserves every other material on the imported mesh.
local function applyLight(objectName, slot, first, second, label)
    local function apply(id)
        if not id or not Object.exists(id) then return false end
        if slot == "" then
            -- Only opt in to whole-object assignment for a dedicated glow mesh.
            return Object.set_material(id, params.openedLightMaterial)
        end
        return Object.set_slot_material(id, slot, params.openedLightMaterial)
    end
    local ok
    if objectName ~= "" then
        ok = apply(Object.find_local(objectName))
    elseif slot ~= "" then
        ok = apply(first) or (second ~= first and apply(second))
    end
    if not ok then
        print("Relay: Could not change "..label.." light. Check its object/slot and "..params.openedLightMaterial)
    end
    return ok
end
local function markOpened()
    opened = true
    local side = applyLight(params.sideLightObject, params.sideLightSlot, self.id(), antenna, "side")
    local top = applyLight(params.topLightObject, params.topLightSlot, antenna, self.id(), "top")

    if top then
    Game.set("relay.active." .. params.relayID, true)
    end
    
    if not side or not top then
        Game.message("Relay: Check glow object/slot settings (Lua Output).", 4)
    end
end
local function collectLines()
    lines = {}
    local count = math.max(1,math.min(32,math.floor(tonumber(params.messageCount) or 1)))
    for i=1,count do
        local text = params[i==1 and "message" or ("message"..i)]
        if type(text)=="string" and text:find("%S") then lines[#lines+1]=text end
    end
    return #lines>0
end
local function speakerText(ready)
    local label = params.speaker
    if #lines>1 then label=label.." ("..lineIndex.."/"..#lines..")" end
    if ready then label=label.."  |  Press ENTER to "..(lineIndex<#lines and "continue" or "close") end
    return label
end
local function beginLine()
    timer=0
    -- Engine opens string/math/table but not utf8; record byte boundaries
    -- so a typewriter frame never splits an ordinary UTF-8 codepoint.
    charEnds={}
    local text=lines[lineIndex]
    for i=1,#text do
        local nextByte=text:byte(i+1)
        if not nextByte or nextByte<128 or nextByte>=192 then charEnds[#charEnds+1]=i end
    end
    if not UI.set_text("Speaker",speakerText(instantRead)) or not UI.set_text("Subtitle",instantRead and text or "") then
        abort("Missing Speaker or Subtitle UI element."); return false
    end
    phase=instantRead and "read" or "typing"
    return true
end
local function showMessage(immediate)
    if UI.active() ~= nil then abort("Another UI is active."); return end
    if Camera.controls_locked() then abort("Player controls are already locked."); return end
    if not collectLines() then abort("No relay messages configured."); return end
    if not UI.show(layout) then abort("Missing subtitle layout."); return end
    ownsUI = true
    UI.set_visible("Speaker", true)
    UI.set_visible("Subtitle", true)
    ownsLock=Camera.set_controls_locked(true)
    if not ownsLock then abort("Could not lock player controls."); return end
    instantRead, lineIndex=immediate,1
    beginLine()
end
-- Three mechanical pop-and-settle steps, retaining the original timeline.
-- Overshoot is a fraction of ONE step, not the full extension. The first
-- two stops overshoot upward and recoil; at the last stop we hit the hard
-- height limit, recoil slightly downward and settle back against the limit.
local function capProgress(t)
    if t >= total then return 1 end
    local segment = moveTime + pauseTime
    local index = math.min(2, math.floor(math.max(0,t) / segment))
    local u = math.max(0,math.min(1,(t-index*segment)/moveTime))
    local overshoot = math.max(0,math.min(.35,params.antennaOvershoot or .12))
    local settle = math.max(.15,math.min(.55,params.antennaSettleFraction or .30))
    if overshoot == 0 then return (index + smooth(u))/3 end
    local peak = 1-settle
    local value
    if index < 2 then
        if u < peak then
            value = (1+overshoot)*smooth(u/peak)
        else
            value = 1+overshoot*(1-smooth((u-peak)/settle))
        end
    else
        -- Do not exceed the maximum extension even for a single frame. A small compression
        -- recoil gives the final stop weight without breaching the cap.
        if u < peak then
            value = smooth(u/peak)
        else
            local q = (u-peak)/settle
            value = 1-.5*overshoot*math.sin(math.pi*q)^2
        end
    end
    return math.max(0,math.min(1,(index+value)/3))
end
-- Existing render-only camera shake API: strength is angular degrees.
-- Fire once per stage boundary, not every frame (the engine restarts its
-- oscillator on each call). If a frame crosses multiple boundaries, play
-- only the most recent cue rather than replaying a backlog of impulses.
local function antennaShake(previous, current)
    if params.antennaShakeEnabled == false or not Camera.shake or antennaDistance <= 0.001 then return end
    local segment=moveTime+pauseTime
    local eventTime, strength, seconds
    local function cue(at, degrees, length)
        if (previous < at or (at==0 and previous==0)) and current >= at then
            eventTime, strength, seconds=at,degrees,length
        end
    end
    for i=0,2 do
        local start=i*segment
        cue(start,params.motorShakeDegrees or .06,moveTime)
        cue(i==2 and total or start+moveTime,
            i==2 and (params.finalLockShakeDegrees or .18) or (params.lockShakeDegrees or .12),
            math.max(.02,math.min(1,params.lockShakeSeconds or .12)))
    end
    if not eventTime then return end
    -- Ignore expired cues on long frames. Fade spatially from the relay axis
    -- at the antenna's initial height; no physical player transform changes.
    local remaining=seconds-(current-eventTime)
    if remaining<=0 then return end
    local px,py,pz
    if manualRemote and Camera.position then px,py,pz=Camera.position() else px,py,pz=Player.position() end
    local distance=vlen(px-ax,py-ay,pz-az)
    local radius=math.max(.1,params.shakeFalloffDistance or 6)
    local falloff=1-smooth(distance/radius)
    local amplitude=math.max(0,math.min(1,strength))*falloff*math.min(1,remaining/seconds)
    if amplitude>0 then Camera.shake(amplitude,remaining) end
end
local function moveRobot(t,dt,scanning)
    local x,y,z=Object.get_position(robot)
    local a={x,y,z}
    local goal={targetX,targetY,targetZ}
    if scanning then
        -- Do not start the scanning sway until Ludo is near the marker.
        if dist(a,goal)<.45 then scanTime=scanTime+math.min(dt,.05) end
        local fade=smooth(scanTime/.55)
        local side=math.sin(scanTime*1.45)*math.max(0,params.scanSway)*fade
        local bob=math.sin(scanTime*2.1)*math.max(0,params.scanBob)*fade
        local radial=math.sin(scanTime*.91)*.035*fade
        goal={targetX-scanDZ*side+scanDX*radial,targetY+bob,targetZ+scanDX*side+scanDZ*radial}
    end
    -- Use the same inertial steering during approach and hover; no absolute
    -- timeline position targets that can jerk after a detour.
    local p=flightStep(a,goal,params.scanFlightSpeed,params.flightRadius,dt,params.flightAcceleration,3.5)
    if not Object.set_position(robot,p[1],p[2],p[3]) then abort("Robot movement failed."); return false end
    local pitch,yaw,roll=Object.get_rotation(robot)
    local face=math.deg(math.atan(p[1]-scanCX,p[3]-scanCZ))
    dt=math.min(dt,.05)
    local f=1-math.exp(-4*dt)
    local tilt=scanning and math.sin(scanTime*1.45)*3 or 0
    Object.set_rotation(robot,lerp(pitch,tilt*.4,f),yaw+math.max(-120*dt,math.min(120*dt,((face-yaw+180)%360-180)*f)),lerp(roll,tilt,f))
    return true
end
local function activate()
    if Player.controlling_robot and Player.controlling_robot() then
        if params.robotInteractable == false then return end
        -- Optical controller owns the robot transform; no autonomous flight.
        antenna=Object.find_local(params.antennaName)
        if not antenna or antenna==self.id() then abort("Antenna not found or invalid."); return end
        if UI.active()~=nil or Camera.controls_locked() or busyRobot() or (tonumber(Game.get(remoteLeaseKey)) or 0)>Game.time() then return end
        if not collectLines() then abort("No relay messages configured."); return end
        if not opened then
            ax,ay,az=Object.get_position(antenna)
            local dx,dy,dz,travel=resolveAntennaStroke(antenna,ax,ay,az)
            if not dx then abort(dy); return end
            antennaDX,antennaDY,antennaDZ,antennaDistance=dx,dy,dz,travel
        end
        if not Game.set(remoteLeaseKey,Game.time()+2) then abort("Cannot reserve optical link."); return end
        manualRemote=true
        Object.cancel_tweens(antenna)
        pauseTime=math.max(0,params.stepPause)
        moveTime=duration(params.stepSeconds)
        total=math.max(duration(params.holdSeconds),3*moveTime+2*pauseTime)
        moveTime=(total-2*pauseTime)/3
        if opened then prompt(""); showMessage(true)
        else phase,timer,held="holding",0,0;prompt("Hold E - 0%") end
        return
    end
    robot = Object.find(params.robotName)
    antenna = Object.find_local(params.antennaName)
    marker = Object.find_local(params.scanPointName)
    if not robot then abort("Robot not found: " .. params.robotName .. " (check exact unique name)."); return end
    if not antenna then abort("Antenna not found: " .. params.antennaName); return end
    if robot == antenna or antenna == self.id() or robot == self.id() then
        abort("Robot, antenna and relay body must be separate objects."); return
    end
    if UI.active() ~= nil then abort("Finish the current dialogue first."); return end
    if busyRobot() then abort("Companion is already translating."); return end
    if not collectLines() then abort("No relay messages configured."); return end
    if not Physics or not Physics.flight_clear then abort("Install the flight engine patch first."); return end
    if not opened then
        ax,ay,az=Object.get_position(antenna)
        local dx,dy,dz,travel = resolveAntennaStroke(antenna,ax,ay,az)
        if not dx then abort(dy); return end
        antennaDX,antennaDY,antennaDZ,antennaDistance=dx,dy,dz,travel
    end
    if not Game.set(ownerKey, robot) then abort("Cannot reserve companion."); return end
    ownsRobot = true
    if not Game.set(leaseKey, Game.time()+2) then abort("Cannot reserve companion."); return end
    Object.cancel_tweens(robot)
    Object.cancel_tweens(antenna)
    startX,startY,startZ=Object.get_position(robot)
    startPitch,startYaw,startRoll=Object.get_rotation(robot)
    local cx,_,cz=Object.get_position(antenna)
    local px,py,pz=Player.position()
    local x,y,z=px,py-0.15,pz
    if marker and marker ~= robot and marker ~= antenna and marker ~= self.id() then
        x,y,z=Object.get_position(marker)
    else
        marker=nil
    end
    local dx,dz=x-cx,z-cz
    local distance=math.sqrt(dx*dx+dz*dz)
    if distance<0.01 then
        dx,dz=px-cx,pz-cz
        local n=math.sqrt(dx*dx+dz*dz)
        if n<0.01 then dx,dz,n=1,0,1 end
        dx,dz=dx/n,dz/n
    else dx,dz=dx/distance,dz/distance end
    local clearance=math.max(.65,params.scanClearance or 1.35)
    local setback=math.max(0,params.scanBackOffset or .1)
    local radius=math.max(clearance, marker and distance+setback or clearance)-math.max(0,params.scanCloserBy or .15)
    -- Keep the marker as an anchor but allow a modest inward adjustment to legacy overrides.
    radius=math.max(.65,radius)
    scanCX,scanCZ,scanDX,scanDZ=cx,cz,dx,dz
    scanTime=0
    resetFlight()
    targetX,targetY,targetZ=cx+dx*radius,y,cz+dz*radius
    local yaw=math.deg(math.atan(targetX-cx,targetZ-cz))
    targetYaw=startYaw+(yaw-startYaw+180)%360-180
    pauseTime=math.max(0,params.stepPause)
    moveTime=duration(params.stepSeconds)
    total=math.max(duration(params.holdSeconds),3*moveTime+2*pauseTime)
    moveTime=(total-2*pauseTime)/3
    if opened then
        -- One press shows the entire message; approach runs concurrently.
        rereadMoving, rereadElapsed, rereadClosed = true, 0, false
        rereadDuration = duration(params.rereadApproachSeconds)
        prompt("")
        showMessage(true)
    else
        phase,timer,held="holding",0,0
        prompt("Hold E - 0%")
    end
end
function Start()
    antenna = Object.find_local(params.antennaName)
    idlePrompt()
end
-- Registered for the engine's built-in interaction prompt; holding is handled in Update.
function OnInteract() end
function Update(dt)
    if dt <= 0 then return end
    if phase == "idle" then
        if not Input.key_down("E") then armed = true end
        if armed and (opened and Input.key_pressed("E") or not opened and Input.key_down("E")) and aimed() and UI.active()==nil
            and not Camera.controls_locked() then
            armed=false
            activate()
        end
        return
    end
    if manualRemote then
        if not Player.controlling_robot() then release(); return end
        if not Game.set(remoteLeaseKey,Game.time()+2) then release(); return end
    end
    if (not manualRemote and not Object.exists(robot)) or not Object.exists(antenna) then abort("Object removed."); return end
    if ownsRobot then Game.set(leaseKey, Game.time()+2) end
    if phase == "holding" then
        -- Latch the initial aim: Ludo may occlude the relay as he flies in.
        if not Input.key_down("E") or UI.active() ~= nil or Camera.controls_locked() then
            release(); return
        end
        local previousHeld=held
        held=math.min(total,held+dt)
        local t=smooth(held/total)
        if not manualRemote and not moveRobot(t,dt,false) then return end
        if not opened and not setAntennaProgress(capProgress(held)) then
            abort("Antenna movement failed. Disable its collider and Rigidbody."); return
        end
        antennaShake(previousHeld,held)
        prompt(string.format("Hold E - %d%%", math.min(100,math.floor(100*held/total))))
        if held>=total then
            markOpened()
            prompt("")
            showMessage(false)
        end
        return
    end
    if rereadMoving then
        rereadElapsed = math.min(rereadDuration, rereadElapsed + dt)
        if not moveRobot(smooth(rereadElapsed/rereadDuration),dt,false) then return end
        if rereadElapsed >= rereadDuration then
            rereadMoving = false
            if rereadClosed then release(); return end
        end
    end
    if rereadClosed then return end
    if not manualRemote and not rereadMoving and (phase=="typing" or phase=="read") then
        if not moveRobot(1,dt,true) then return end
    end
    timer = timer + dt
    if phase == "typing" or phase == "read" then
        if UI.active() ~= layout then release(); return end
        local advance = Input.key_pressed("ENTER")
        if phase == "typing" then
            local text=lines[lineIndex]
            local n = advance and #charEnds or math.min(#charEnds,math.floor(timer*math.max(1,params.charactersPerSecond)))
            if not UI.set_text("Subtitle",text:sub(1,charEnds[n] or 0)) then release(); return end
            if n == #charEnds then
                if not UI.set_text("Speaker",speakerText(true)) then release(); return end
                phase="read"
            end
        elseif advance then
            if lineIndex<#lines then
                lineIndex=lineIndex+1
                if beginLine() then
                    Object.send(self.id(), "relay.reading_started", true)
                end
            elseif rereadMoving then
                closeDialogue()
                rereadClosed = true
            else release() end
        end
    end
end
function OnDestroy() release() end
