--@ string relayID "Relay01"

--@ number inactiveRed 1.0
--@ number inactiveGreen 0.35
--@ number inactiveBlue 0.0

--@ number activeRed 0.0
--@ number activeGreen 1.0
--@ number activeBlue 0.0

local lastState = nil

local function SyncLight()
    local active = Game.get(
        "relay.active." .. params.relayID
    ) == true

    if active == lastState then return end

    if active then
        self.set_light_color(
            params.activeRed,
            params.activeGreen,
            params.activeBlue
        )
    else
        self.set_light_color(
            params.inactiveRed,
            params.inactiveGreen,
            params.inactiveBlue
        )
    end

    lastState = active
end

function Start()
    SyncLight()
end

function Update(dt)
    SyncLight()
end