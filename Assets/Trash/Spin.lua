--@ number speed 90

function Start()
    if not self.set_collision(true) then
        print("Missing collider component!")
    end
end

function Update(dt)
    local x, y, z = self.get_rotation()

    self.set_rotation(x, (y + params.speed * dt) % 360, z)
end