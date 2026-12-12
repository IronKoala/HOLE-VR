#pragma once
// Which way this run of the game is played (core/play_mode.h), as a pure
// function of what the mod can read at start-up. Unit tested natively in
// tests/test_play_mode.cpp.
#include <cctype>
#include <string>

namespace holevr::play_mode {

enum class Mode { kFlat, kVrKeyboard, kVrMotion };

struct Inputs {
    std::string launch;         // -holevr=<value> on the command line, "" when absent
    std::string play_mode;      // play_mode in hole-vr.ini, "" when absent
    bool vr_enabled = true;     // vr_enabled in hole-vr.ini (older switch; 0 = flat)
    std::string control_style;  // vr_control_style in hole-vr.ini: motion or keyboard
    bool steamvr_running = false;
};

struct Decision {
    Mode mode = Mode::kFlat;
    std::string why;
};

inline std::string Lower(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back()))) s.pop_back();
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front()))) s.erase(s.begin());
    return s;
}

// One word to a mode. Returns false for "auto", "" and words it doesn't know.
inline bool ParseMode(const std::string& word, Mode* out) {
    const std::string w = Lower(word);
    if (w == "flat" || w == "off" || w == "2d") {
        *out = Mode::kFlat;
        return true;
    }
    if (w == "keyboard" || w == "vr_keyboard" || w == "mouse" || w == "kbm" || w == "vr_mouse") {
        *out = Mode::kVrKeyboard;
        return true;
    }
    if (w == "motion" || w == "vr_motion" || w == "vr" || w == "controllers") {
        *out = Mode::kVrMotion;
        return true;
    }
    return false;
}

// The VR control style the VR tab's Controls row saved (motion unless it
// says keyboard).
inline Mode VrStyle(const std::string& control_style) {
    Mode m = Mode::kVrMotion;
    if (ParseMode(control_style, &m) && m != Mode::kFlat) return m;
    return Mode::kVrMotion;
}

// First match wins: the launch option, play_mode in the ini, the older
// vr_enabled=0, then auto (VR when SteamVR is already running, else flat).
inline Decision Decide(const Inputs& in) {
    Mode m = Mode::kFlat;
    if (!in.launch.empty() && ParseMode(in.launch, &m))
        return {m, "the -holevr=" + Lower(in.launch) + " launch option"};
    if (!in.play_mode.empty() && ParseMode(in.play_mode, &m))
        return {m, "play_mode=" + Lower(in.play_mode) + " in hole-vr.ini"};
    if (!in.vr_enabled) return {Mode::kFlat, "vr_enabled=0 in hole-vr.ini"};
    if (!in.steamvr_running) return {Mode::kFlat, "SteamVR was not running when the game started"};
    return {VrStyle(in.control_style), "SteamVR was running when the game started"};
}

inline const char* Name(Mode m) {
    switch (m) {
        case Mode::kFlat: return "flat (the mod is off)";
        case Mode::kVrKeyboard: return "VR with mouse and keyboard";
        case Mode::kVrMotion: return "VR with motion controls";
    }
    return "?";
}

}  // namespace holevr::play_mode
