-- LeWDo Engine RC2 - attach to the floating robot object.
-- Disable its collider and Rigidbody. All distances are world units (meters).
--@ number side 1.15
--@ number forward 1.65
--@ number height -0.20
--@ number followSmoothness 4.0
--@ number turnSmoothness 5.0
--@ number maxSpeed 12.0
--@ number catchUpDistance 18.0
--@ number bobAmount 0.045
--@ number bobSpeed 0.65
--@ number idleTilt 2.0
--@ number faceOffset 0.0
--@ number flightRadius 0.35
--@ number flightAcceleration 8.0
--@ bool remoteEnabled true
--@ string remoteToggleKey "V"
--@ number remoteSensitivity 1.0
--@ number remoteCameraRight 0.0
--@ number remoteCameraUp 0.0
--@ number remoteCameraForward 0.0
--@ number remoteVisionStrength 1.0
--@ bool remoteHUD true
--@ number remoteSpeed 6.0
--@ number remoteBoost 10.0
--@ number remoteAcceleration 7.0
--@ number remoteBraking 5.0
--@ number remoteFov 84.0
--@ number remoteScanRange 25.0
--@ number remoteScanDuration 6.0
--@ number remoteInteractRange 4.0

local x, y, z, vx, vy, vz
local heading, yaw, pitch, roll
local lastPX, lastPY, lastPZ
local t = 0
local initialized = false
local relayPaused = false
local pi = math.pi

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

local function clamp(v, lo, hi)
    return math.max(lo, math.min(hi, v))
end

local function length(x, y, z)
    return math.sqrt(x*x + y*y + z*z)
end

-- For a model whose front is local -Z.
local function directionYaw(dx, dz)
    return math.deg(math.atan(-dx, -dz))
end

local function turn(current, target, rate, dt)
    local delta = (target - current + 180) % 360 - 180
    local change=math.max(-120*dt,math.min(120*dt,delta*(1-math.exp(-rate*dt))))
    return current + change
end

-- Exact critically damped spring for a stationary target over one frame.
local function spring(p, v, target, rate, dt)
    local d = p - target
    local j = v + rate*d
    local e = math.exp(-rate*dt)
    return target + (d + j*dt)*e, (v - rate*j*dt)*e
end

function Start()
    self.set_collision(false)
    x, y, z = self.get_position()
    pitch, yaw, roll = self.get_rotation()
    vx, vy, vz = 0, 0, 0
    local fx, _, fz = Player.forward()
    heading = (fx*fx + fz*fz > 0.0025) and directionYaw(fx, fz) or 0
    lastPX, lastPY, lastPZ = Player.position()
    t = 0
    initialized = true
end

function Update(dt)
    if not initialized or dt <= 0 then return end
    -- Native controller owns Ludo while the player is in optical-link mode.
    if Player.controlling_robot and Player.controlling_robot() then
        relayPaused = true
        resetFlight()
        return
    end
    -- Relay owns movement while translating. Resync the spring when released.
    local expiry = Game.get("relay.active_until")
    if Game.get("relay.active_robot") == self.id() and type(expiry)=="number" and expiry > Game.time() then
        relayPaused = true
        resetFlight()
        return
    end
    if relayPaused then
        x, y, z = self.get_position()
        pitch, yaw, roll = self.get_rotation()
        vx, vy, vz = 0, 0, 0
        lastPX, lastPY, lastPZ = Player.position()
        relayPaused = false
    end
    dt = math.min(dt, 0.05)
    t = t + dt

    local px, py, pz = Player.position()
    local fx, _, fz = Player.forward()
    -- Ignore vertical look angle; retain last heading when looking straight up/down.
    if fx*fx + fz*fz > 0.0025 then
        heading = turn(heading, directionYaw(fx, fz), 3.5, dt)
    end
    local h = math.rad(heading)
    fx, fz = -math.sin(h), -math.cos(h)
    local rx, rz = -fz, fx

    local tx = px + fx*params.forward + rx*params.side
    local ty = py + params.height
    local tz = pz + fz*params.forward + rz*params.side

    -- Small anticipation when walking; avoid large offsets during a sprint.
    local pvx, _, pvz = Player.velocity()
    local leadX, leadZ = pvx*0.10, pvz*0.10
    local lead = length(leadX, 0, leadZ)
    if lead > 0.6 then leadX, leadZ = leadX*0.6/lead, leadZ*0.6/lead end
    tx, tz = tx + leadX, tz + leadZ

    local playerJump = length(px-lastPX, py-lastPY, pz-lastPZ)
    lastPX, lastPY, lastPZ = px, py, pz
    -- Spring motion toward the follow target, with swept collision on every actual move.
    local bx,by,bz=self.get_position()
    local phase = t*2*pi*math.max(0, params.bobSpeed)
    local amplitude = math.max(0, params.bobAmount)
    local goal={tx+rx*math.sin(phase*.63)*amplitude*.45,ty+math.sin(phase)*amplitude,tz+rz*math.sin(phase*.63)*amplitude*.45}
    local rate=clamp(params.followSmoothness,.5,8)
    local nextPos=flightStep({bx,by,bz},goal,params.maxSpeed,params.flightRadius,dt,params.flightAcceleration,rate)
    if self.set_position(nextPos[1],nextPos[2],nextPos[3]) then
        x,y,z=nextPos[1],nextPos[2],nextPos[3]
    else velocity={0,0,0}; x,y,z=bx,by,bz end
    bx,by,bz=x,y,z

    -- Look at the player with a gentle turn, not an instant rotation.
    local dx, dz = px-bx, pz-bz
    if dx*dx + dz*dz > 0.01 then
        yaw = turn(yaw, directionYaw(dx, dz) + params.faceOffset,
                   math.max(0.1, params.turnSmoothness), dt)
    end
    local tilt = math.max(0, params.idleTilt)
    self.set_rotation(pitch + math.sin(phase*0.72)*tilt*0.45,
                      yaw, roll + math.sin(phase*0.53)*tilt)
end
