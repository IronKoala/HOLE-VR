#pragma once
// How this run of the game is played. Decided once when the mod loads,
// before the engine reads its command line, and fixed for the whole run:
//
//  - Flat: the mod does nothing at all. No hooks, no threads, no settings
//    applied: the game runs exactly as it does without the mod.
//  - VR with mouse and keyboard: the headset view and head tracking. The
//    game reads its own mouse, keyboard and gamepad and plays as it does
//    flat; the hands, VR body, holsters, hand workbench, drinks and watch
//    stay off.
//  - VR with motion controls: everything the mod does.
//
// Chosen by, first match: the -holevr=flat|keyboard|motion launch option;
// play_mode in hole-vr.ini (auto, flat, vr_keyboard, vr_motion); the older
// vr_enabled=0 (flat); auto: VR when SteamVR is already running as the game
// starts, else flat. In auto, vr_control_style (the VR tab's Controls row)
// picks motion or keyboard.
#include "core/play_mode_rules.h"

namespace holevr::play_mode {

// DllMain, after config::Load: reads the command line, the settings and
// whether SteamVR is running, logs the choice and why. Once.
Mode Init();
Mode Current();
inline bool Vr() { return Current() != Mode::kFlat; }
inline bool MotionControls() { return Current() == Mode::kVrMotion; }
inline bool Keyboard() { return Current() == Mode::kVrKeyboard; }

}  // namespace holevr::play_mode
