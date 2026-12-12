# Play modes: flat, VR with mouse and keyboard, VR with motion controls

Owner ask (2026-12-12): with the mod installed, play the game three ways:

1. **Flat**: no VR at all. The game must be exactly as without the mod.
2. **VR with mouse and keyboard**: the flat game, played with its own mouse,
   keyboard and gamepad controls, but seen in the headset with head tracking.
3. **VR with motion controls**: everything the mod does (hands, VR body,
   holsters, workbench by hand, drinks, watch, forearm menus).

## How a run picks its mode (`src/core/play_mode*`)

Decided once in `DllMain`, before the engine reads its command line, and fixed
for the whole run. First match wins:

| Source | Values |
|---|---|
| Launch option | `-holevr=flat`, `-holevr=keyboard`, `-holevr=motion` |
| `play_mode` in hole-vr.ini | `auto` (default), `flat`, `vr_keyboard`, `vr_motion` |
| `vr_enabled=0` (older switch) | flat |
| auto | VR when SteamVR (`vrserver.exe`, `vrmonitor.exe` or `vrcompositor.exe`) is already running as the game starts, else flat |

In auto, `vr_control_style` (`motion` or `keyboard`) picks the VR mode. The VR
tab's **Controls** row sets it; it takes effect the next time the game starts.
SteamVR is detected from the process list only: asking OpenXR would start
SteamVR when it isn't running.

The log's first lines say which mode ran and why, e.g.
`play mode: VR with mouse and keyboard, because SteamVR was running when the game started (found vrserver.exe)`.

## Flat

`DllMain` loads the system dxgi.dll (the proxy still forwards every call),
writes the log line and returns. No hooks, no threads, no settings applied, no
built-in files written. Before this, `vr_enabled=0` only skipped OpenXR: the
controls still dropped the game's mouse look and WASD, the menus and HUD were
still taken off the screen into 3D panels, and the title skip, render fixes
and anti-aliasing change still ran.

## VR with mouse and keyboard

Same as motion controls except:

| Part | Mouse and keyboard |
|---|---|
| Game input | The game's own mouse, keyboard and gamepad axes pass through (controls off) |
| Hands, VR body, holsters, workbench by hand, drinks, touch interact, watch, wrist HUD, hole buzz | Off: the game animates its own character and gun |
| View | Yaw and pitch follow the mouse like the flat game, the headset turns on top (`keyboard_view_pitch=level` keeps the horizon level, the mouse then only moves the aim) |
| Aiming eye | At recentre your dominant eye (`dominant_eye_right`, right unless 0) is put where the game camera is, so the crosshair and sights line up for that eye (`keyboard_eye_on_camera=0` turns it off) |
| Effects, anti-aliasing, scopes, captures, Lumen | Left exactly as the game's own settings have them (owner: "players should turn them off themselves"). The white-squares fix (no transient GPU memory sharing or async compute) stays: it is about the VR picture, not an effect |
| Menus | Float in front with no box (owner's choice on 2026-12-12). The mouse moves a cursor dot on them: where the game's cursor is in its window is where the dot is on the menu's buttons area. Left button clicks, wheel scrolls (read from the game window's messages), Escape closes the pause menu |
| HUD | The game's own HUD floats in view, centred on where the game aims, with every part including the crosshair dot (the waypoint marker stays hidden: it is placed for the flat screen's field of view). It is attached to the game camera manager so it moves with the camera on the same frame. `keyboard_hud_distance_m` (1.5), `keyboard_hud_width_deg` (64), `keyboard_hud_on_top` (1) |
| VR tab | Only Controls, Mouse tilts view, Wall fade, Height, World size, Monitor shows |

## What to check in the first run of each mode

Flat (start the game without SteamVR):
- Log: `play mode: flat (the mod is off)` then `flat game: HOLE VR stays off`, and nothing else.
- Title screen shows (not skipped), menus and HUD on the monitor, mouse and WASD work.

VR with mouse and keyboard (VR tab, Controls: Mouse and keyboard, restart with SteamVR running):
- Log: `play mode: VR with mouse and keyboard`, `stereo: your right eye is on the game camera`,
  `controls: the game's own ... input ... passed to the game`,
  `render fixes: mouse-and-keyboard VR, every effect left to the game's own settings`,
  `world menu: the in-level HUD ... is now floating in view`, `world menu: HUD rides on the game camera`,
  `HUD's camera vs the eyes' camera: X cm, Y deg apart` (should be a few cm and well under a degree).
- Mouse turns and tilts the view; the game's own keys move, fire, aim down sights and reload as on the flat screen.
- Crosshair dot sits on what the gun hits, for the right eye.
- Pause menu (Escape) floats in front; the dot follows the mouse; clicks and the wheel work; Escape closes it.
- HUD (ammo, health) in view, not drawn through by walls, not trailing the view when turning fast.

Motion controls: unchanged; the log says `play mode: VR with motion controls`.

## Known limits

- The crosshair dot is drawn at the HUD's distance (1.5 m). Looking at something
  far away, the left eye sees it doubled; with the aiming eye on the camera the
  right eye sees it on target. Drawing it at the distance of what it points at
  is a possible next step.
- Whether the game itself closes the pause menu on Escape from a panel is not
  known; the mod closes it 0.15 s after Escape if it is still open.
