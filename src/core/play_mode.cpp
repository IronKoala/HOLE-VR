#include "core/play_mode.h"

#include <windows.h>
#include <tlhelp32.h>

#include <atomic>
#include <cwchar>
#include <string>

#include "core/config.h"
#include "core/log.h"

namespace holevr::play_mode {
namespace {

std::atomic<Mode> g_mode{Mode::kFlat};

// The value after -holevr= on the game's real command line ("" if absent).
std::string LaunchOption() {
    const wchar_t* cmd = GetCommandLineW();
    if (!cmd) return {};
    const wchar_t* key = L"-holevr=";
    const wchar_t* at = std::wcsstr(cmd, key);
    if (!at) return {};
    at += std::wcslen(key);
    std::string value;
    while (*at && *at != L' ' && *at != L'\t' && *at != L'"' && value.size() < 32)
        value.push_back(static_cast<char>(*at++ & 0x7f));
    return value;
}

// SteamVR's server, monitor or compositor in the process list. Only looks:
// asking OpenXR instead would start SteamVR when it isn't running.
bool SteamVrRunning(std::string* which) {
    HANDLE snap = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
    if (snap == INVALID_HANDLE_VALUE) return false;
    PROCESSENTRY32W e{};
    e.dwSize = sizeof(e);
    bool found = false;
    for (BOOL ok = Process32FirstW(snap, &e); ok && !found; ok = Process32NextW(snap, &e)) {
        for (const wchar_t* name : {L"vrserver.exe", L"vrmonitor.exe", L"vrcompositor.exe"}) {
            if (_wcsicmp(e.szExeFile, name) == 0) {
                found = true;
                for (const wchar_t* c = name; *c; ++c) which->push_back(static_cast<char>(*c));
                break;
            }
        }
    }
    CloseHandle(snap);
    return found;
}

}  // namespace

Mode Init() {
    Inputs in;
    in.launch = LaunchOption();
    in.play_mode = config::GetString("play_mode", "auto");
    in.vr_enabled = config::GetBool("vr_enabled", true);
    in.control_style = config::GetString("vr_control_style", "motion");
    std::string which;
    in.steamvr_running = SteamVrRunning(&which);
    const Decision d = Decide(in);
    g_mode = d.mode;
    log::Info("play mode: %s, because %s%s%s", Name(d.mode), d.why.c_str(),
              in.steamvr_running ? " (found " : "", in.steamvr_running ? (which + ")").c_str() : "");
    return d.mode;
}

Mode Current() { return g_mode.load(std::memory_order_relaxed); }

}  // namespace holevr::play_mode
