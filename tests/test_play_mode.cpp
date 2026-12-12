// Native unit tests for how a run's way of playing is chosen
// (core/play_mode_rules.h): flat, VR with mouse and keyboard, or VR with
// motion controls.
//   g++ -std=c++20 -Isrc tests/test_play_mode.cpp -o /tmp/test_play_mode && /tmp/test_play_mode
#include <cstdio>

#include "core/play_mode_rules.h"

using namespace holevr::play_mode;

static int failures = 0;
#define EXPECT(c)                                                     \
    do {                                                              \
        if (!(c)) {                                                   \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);  \
            ++failures;                                               \
        }                                                             \
    } while (0)

static Mode M(const Inputs& in) { return Decide(in).mode; }

int main() {
    Inputs in;
    // A fresh install: auto. Flat without SteamVR, motion controls with it.
    in.play_mode = "auto";
    in.steamvr_running = false;
    EXPECT(M(in) == Mode::kFlat);
    in.steamvr_running = true;
    EXPECT(M(in) == Mode::kVrMotion);
    // The VR tab's Controls row picks the VR style in auto.
    in.control_style = "keyboard";
    EXPECT(M(in) == Mode::kVrKeyboard);
    in.control_style = "motion";
    EXPECT(M(in) == Mode::kVrMotion);
    in.control_style = "nonsense";
    EXPECT(M(in) == Mode::kVrMotion);
    in.control_style = "flat";  // not a VR style: motion
    EXPECT(M(in) == Mode::kVrMotion);
    // ...but never without SteamVR in auto.
    in.control_style = "keyboard";
    in.steamvr_running = false;
    EXPECT(M(in) == Mode::kFlat);

    // play_mode names a mode outright, SteamVR or not.
    in.play_mode = "vr_keyboard";
    EXPECT(M(in) == Mode::kVrKeyboard);
    in.play_mode = " VR_Motion ";
    EXPECT(M(in) == Mode::kVrMotion);
    in.steamvr_running = true;
    in.play_mode = "flat";
    EXPECT(M(in) == Mode::kFlat);
    in.play_mode = "";
    EXPECT(M(in) == Mode::kVrKeyboard);  // empty is auto

    // The older vr_enabled=0 is flat, unless play_mode or the launch option says otherwise.
    in.play_mode = "auto";
    in.vr_enabled = false;
    EXPECT(M(in) == Mode::kFlat);
    in.play_mode = "vr_motion";
    EXPECT(M(in) == Mode::kVrMotion);
    in.play_mode = "auto";

    // The launch option wins over everything for one run.
    in.launch = "motion";
    EXPECT(M(in) == Mode::kVrMotion);
    in.launch = "keyboard";
    EXPECT(M(in) == Mode::kVrKeyboard);
    in.vr_enabled = true;
    in.play_mode = "vr_motion";
    in.launch = "flat";
    EXPECT(M(in) == Mode::kFlat);
    // An unknown launch word falls through to the ini.
    in.launch = "sideways";
    EXPECT(M(in) == Mode::kVrMotion);

    // The log line says why.
    in = Inputs{};
    in.steamvr_running = false;
    EXPECT(Decide(in).why.find("SteamVR was not running") != std::string::npos);
    in.launch = "Keyboard";
    EXPECT(Decide(in).why == "the -holevr=keyboard launch option");

    if (failures) std::printf("%d failure(s)\n", failures);
    else std::printf("play mode: all checks passed\n");
    return failures ? 1 : 0;
}
