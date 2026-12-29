-- Attach alongside CompanionFollow.lua on the robot in the starting world.
-- This script owns the subtitle layout and the opening control lock only.
--@ string ringSlot "Ring"
--@ string idleMaterial "CompanionEyeIdle.lewdmat"
--@ string talkingMaterial "CompanionEyeTalking.lewdmat"
--@ string speaker "Ludo"
--@ number charactersPerSecond 30
--@ number openingDelay 0.8
--@ bool playIntro true
--@ bool replayOnStart false

-- Keep lines short (roughly 65 ASCII characters) to fit the subtitle panel.
local lines = {
    "You're awake. Good.",
    "I am Ludo. I will be accompanying you.",
    "I understand you don't remember. I am here to help you.",
    "I am an Artifical Intelligence that was created by your kind many years ago.",
    "I haven't been able to solve the issue yet. I need your help. ",
    "I'll explain what I can along the way.",
    "Come, your first message sits ahead."
}
local key = "story.companion.intro.complete"
local layout = "CompanionSubtitles.lewdui"
local phase = "off"
local index, timer, shown = 1, 0, -1
local ownLock = false
local ownsUI = false
local canGlow = false
local talking = false

local function eye(speaking)
    if not canGlow or talking == speaking then return end
    if self.set_slot_material(params.ringSlot, speaking and params.talkingMaterial or params.idleMaterial) then
        talking = speaking
    else
        print("Companion: eye material missing. Check the slot and filenames.")
        canGlow = false
    end
end

local function release(completed)
    eye(false)
    if ownsUI and UI.active() == layout then UI.hide() end
    ownsUI = false
    if ownLock then Camera.set_controls_locked(false) end
    ownLock = false
    phase = "off"
    if completed then
        Game.set(key, true)
        Game.emit("companion.intro_finished", true)
    end
end

local function speakerName()
    -- Existing inspector overrides may still contain the old name.
    if params.speaker == "R1" or params.speaker == "" then return "Ludo" end
    return params.speaker or "Ludo"
end

local function beginLine()
    timer, shown = 0, 0
    if not UI.set_text("Speaker", speakerName()) or not UI.set_text("Subtitle", "") then
        release(false); return
    end
    phase = "typing"
    eye(true)
end

local function fail(reason)
    print("Companion intro: "..reason)
    Game.message("Intro: "..reason, 5)
    release(false)
end

local function tryBegin()
    -- Wait for another UI/cinematic/relay to finish rather than skipping forever.
    local lease=Game.get("relay.active_until")
    if UI.active() ~= nil or Camera.controls_locked() or
        (type(lease)=="number" and lease>Game.time()) then return end
    if not UI.show(layout) then fail("Missing CompanionSubtitles.lewdui."); return end
    ownsUI=true
    UI.set_visible("Speaker",true)
    UI.set_visible("Subtitle",true)
    if not UI.set_text("Speaker", speakerName()) or not UI.set_text("Subtitle", "") then
        fail("Missing Speaker or Subtitle element."); return
    end
    ownLock=Camera.set_controls_locked(true)
    if not ownLock then fail("Could not lock controls."); return end
    phase, index, timer, shown = "delay", 1, 0, -1
end

function Start()
    phase = "off"
    ownLock, ownsUI, talking = false, false, false
    if not params.playIntro then print("Companion intro: playIntro disabled."); return end
    -- Glow is optional; missing material/API should not prevent dialogue.
    canGlow = type(self.set_slot_material)=="function" and self.set_slot_material(params.ringSlot, params.idleMaterial)
    if not canGlow then print("Companion: check ringSlot and idleMaterial; dialogue will still work.") end
    if Game.get(key) == true and not params.replayOnStart then
        print("Companion intro: already completed. Enable replayOnStart to test again.")
        return
    end
    if Save and type(Save.is_restoring)=="function" and Save.is_restoring() and not params.replayOnStart then return end
    phase="pending"
    -- Start after the scene's other scripts initialize.
end

function Update(dt)
    if phase == "off" or dt <= 0 then return end
    if phase == "pending" then tryBegin(); return end
    if UI.active() ~= layout then release(false); return end
    local advance = Input.key_pressed("ENTER")
    timer = timer + dt
    if phase == "delay" then
        if timer >= math.max(0, params.openingDelay) then beginLine() end
    elseif phase == "typing" then
        local line = lines[index]
        local rate = math.max(5, math.min(120, params.charactersPerSecond))
        local count = advance and #line or math.min(#line, math.floor(timer * rate))
        if count ~= shown then
            if not UI.set_text("Subtitle", string.sub(line, 1, count)) then release(false); return end
            shown = count
        end
        if count == #line then
            eye(false)
            if not UI.set_text("Speaker", speakerName() .. "  |  Press ENTER to continue") then
                release(false); return
            end
            phase, timer = "wait", 0
        end
    elseif phase == "wait" then
        if advance then
            index = index + 1
            if index > #lines then release(true) else beginLine() end
        end
    end
end
