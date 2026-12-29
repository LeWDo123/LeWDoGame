-- Attach to the object with the Particle System component.
-- Face is the outward normal in LeWDo world coordinates (Y-up).
--@ string face "+Y"

local normals = {
    ["+X"] = {1, 0, 0}, ["-X"] = {-1, 0, 0},
    ["+Y"] = {0, 1, 0}, ["-Y"] = {0, -1, 0},
    ["+Z"] = {0, 0, 1}, ["-Z"] = {0, 0, -1}
}
local normal

local function refresh()
    local x, y, z = Player.up()
    local enabled = normal ~= nil and
        x * normal[1] + y * normal[2] + z * normal[3] > 0.9
    return self.set_particles_enabled(enabled)
end

function Start()
    normal = normals[string.upper(params.face or "+Y")]
    if not normal then
        print("FaceWeather: invalid face. Use +X, -X, +Y, -Y, +Z or -Z.")
    end
    if not refresh() then
        print("FaceWeather: attach this script to a Particle System object.")
    end
end

function Update(dt)
    refresh()
end
