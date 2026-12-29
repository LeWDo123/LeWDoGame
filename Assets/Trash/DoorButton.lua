--@ string doorName "Door"
--@ number openHeight 2.5
--@ number speed 2

local door, x, y, z
local opened = false
local offset = 0

function Start()
    door = Object.find(params.doorName)
    if door then
        x, y, z = Object.get_position(door)
    else
        print("Door not found (name must be unique):", params.doorName)
    end
end

function OnInteract()
    if not door then return end
    opened = not opened
    Game.message(opened and "Door opening" or "Door closing", 1)
end

function Update(dt)
    if not door then return end
    local goal = opened and math.max(0, params.openHeight) or 0
    local step = math.max(0, params.speed) * dt
    if offset < goal then
        offset = math.min(goal, offset + step)
    else
        offset = math.max(goal, offset - step)
    end
    Object.set_position(door, x, y + offset, z)
end
