--@ number holdX 0.35
--@ number holdY -0.25
--@ number holdZ 1.5

function Start()
    self.set_interaction_prompt("E - Pick up")
end

function OnInteract()
    if self.pick_up(
        params.holdX,
        params.holdY,
        params.holdZ
    ) then
        Game.message("Q - Drop", 2)
    else
        Game.message("Cannot pick up here", 2)
    end
end