
-- DiscoveryMusic.lua
-- LeWDo Engine

--@ bool enabled true
--@ number volume 0.45
--@ number pitch 1.0
--@ bool playOnce true
--@ string discoveryID ""
--@ bool debugMode false

local function GetSaveKey()
    local id = params.discoveryID

    if id == nil or id == "" then
        id = Scene.current() .. ":" .. tostring(self.id())
    end

    return "discovery.music." .. id
end

local function PlayDiscoveryMusic()
    if not params.enabled then
        return
    end

    local key = GetSaveKey()

    -- Do not replay previously discovered messages.
    if params.playOnce and Game.get(key) == true then
        return
    end

    local volume = math.max(0, math.min(1, params.volume))
    local pitch = math.max(0.25, math.min(4, params.pitch))

    self.set_audio_volume(volume)
    self.set_audio_pitch(pitch)

    -- Play the assigned Audio Source clip.
    if not self.play_audio() then
        print("DiscoveryMusic: Unable to play audio.")
        return
    end

    -- Remember that this discovery has been heard.
    if not Game.set(key, true) then
        print("DiscoveryMusic: Could not store discovery state.")
    end

    if params.debugMode then
        print("Discovery music played: " .. key)
    end
end

function OnEvent(name, value, sender)
    if name == "relay.reading_started"
        and sender == self.id() then
        PlayDiscoveryMusic()
    end
end
