# TC1SP vMix Bridge
 
Use a **NewTek TriCaster TC1SP control surface** (TriCaster 1 Small Panel) with **vMix**, including tally lights on the buttons.
 
With love by Tillikum and the NFC video team.
 
The panel talks to its host over a simple serial protocol. This project documents that protocol and provides a bridge that turns button presses, the T-bar and the knobs into vMix TCP API commands, and lights the Program and Preview buttons from vMix's tally.
 
> Not affiliated with NewTek, Vizrt or StudioCoast. TriCaster is a trademark of Vizrt; vMix is a trademark of StudioCoast. The protocol was worked out by observing the panel and the original TriCaster software, nothing was decompiled.
 
## Features
 
- **Buttons → vMix functions.** Program and Preview rows cut or preview inputs, TAKE / AUTO / FTB / record / stream / media player keys are pre-assigned, everything is configurable in one JSON file.
- **Tally LEDs.** Program and Preview buttons follow vMix live. PGM shows vMix's main program input only, so an input that is on air as an overlay doesn't light up in the PROGRAM row. An input that is on program and preview at the same time lights both buttons.
- **Overlays (DSK row).** A DSK button turns that input on or off as overlay 1, with overlay 1's transition effect, exactly like the overlay 1 button of an input in vMix. The DSK button of the input on overlay 1 is lit. The KEY row shows overlay 2 the same way. A blinking button means the overlay is only in preview.
- **Status LEDs.** REC, STRM and FTB light while vMix is recording, streaming or faded to black (`SUBSCRIBE ACTS`).
- **T-bar** with full 0-255 resolution via `SetFader`. It flips direction after every full pull like a hardware switcher, ignores the bar while it settles at the end, and the LEDs at both ends show where the bar rests.
- **Transition knobs.** SELECT steps to the previous / next effect on vMix's transition button 1 (Fade → Zoom → Wipe …), starting from whatever is selected there right now, so an effect picked on screen is never skipped. RATE sets the duration. AUTO runs that transition. Push SELECT to go back to Fade, push RATE to go back to 500 ms.
- **FADE / TRANS.** FADE switches the transition to Fade and remembers the effect that was active. TRANS switches back to the last effect that wasn't Fade (Zoom if there was none). Exactly one of the two is lit, showing whether Fade or another effect is active, even when it was changed with the mouse in vMix.
- **Joystick modes.** PTZ and SHTL switch the joystick, the active mode is lit.
  - **PTZ:** pans and tilts the camera on preview with variable speed (8 directions), the twist zooms.
  - **SHTL:** the twist shuttles the video on preview backwards and forwards, faster the further it's twisted. The joystick button plays / pauses it.
- **Keyboard.** Knob A sends Up / Down, pushing it sends Enter, for example to pick an item in a list. SHIFT, CTRL and ALT work like on a keyboard while held (SHIFT + knob A = Shift+Down). Keys go to the active window on the vMix PC.
- **Other knobs** (B, C) can trigger any vMix function per click, left and right separately.
- **Knobs and the first click.** The knobs report a counter, not a direction. The first click after starting the bridge only tells the bridge where the counter stands and is ignored, so a knob can never jump or turn the wrong way.
- **Other buttons** light while held, so you can see the panel is alive.
- **Reconnects** to vMix automatically. Tally LEDs go dark while vMix is unreachable.
- Runs on **Linux and Windows**, on the vMix PC or anywhere on the network.
 
## Files
 
| File | Purpose |
|---|---|
| `vmix_bridge.py` | The bridge. Panel ↔ vMix TCP API with tally. |
| `mapping.json` | Every control's message codes. Button codes double as LED positions. |
| `vmix_config.json` | What each button does in vMix. Created with defaults on first run. |
| `panel_test.py` | Test tool for buttons and LEDs, no vMix needed. |
| `surface_learn.py` | Capture tool used to build `mapping.json` (monitor, guided learning, export). |
| `led_probe.py` | Low-level tool to send raw messages to the panel and log the result. |
 
## Requirements
 
- Python 3.8 or newer
- [pyserial](https://pypi.org/project/pyserial/)
- vMix with the TCP API reachable on port 8099
 
```bash
# Arch / CachyOS
sudo pacman -S python-pyserial
 
# Debian / Ubuntu
sudo apt install python3-serial
 
# Windows (or any system with pip)
pip install pyserial
```
 
**Serial port permissions on Linux:** add yourself to the group that owns the port, then log out and back in.
 
```bash
sudo usermod -aG uucp $USER      # Arch / CachyOS
sudo usermod -aG dialout $USER   # Debian / Ubuntu
```
 
The panel shows up as a USB serial port (`/dev/ttyUSB0` on Linux, `COMx` on Windows). Unplug and replug it and run `ls /dev/ttyUSB*` to find out which one it is.
 
## Quick start
 
1. **Test the panel** (optional, but quick):
   ```bash
   python3 panel_test.py --port /dev/ttyUSB0
   ```
   Option `1` lights every LED, option `4` echoes button presses, option `6` shows raw messages (useful for the joystick).
 
2. **Run the bridge:**
   ```bash
   python3 vmix_bridge.py --port /dev/ttyUSB0 --vmix 192.168.1.50
   ```
   Leave out `--vmix` when vMix runs on the same PC. Add `-v` to see every message in both directions.
 
3. **Adjust `vmix_config.json`** to taste and restart the bridge.
 
## Configuration
 
`vmix_config.json` is written with defaults on the first run.
 
```jsonc
{
  // which vMix input each button position stands for
  "inputs": { "1": 1, "2": 2, ..., "8": 8, "DDR1": 9, "DDR2": 10, "M/E1": 11, "M/E2": 12, "BFR1": 13 },
 
  // functions for whole rows, {input} is replaced with the number from "inputs"
  "row_functions": {
    "PGM": "CutDirect Input={input}",
    "PVW": "PreviewInput Input={input}",
    "DSK": "OverlayInput1 Input={input}",          // on / off as overlay 1, with its transition
    "KEY": "PreviewOverlayInput2 Input={input}"
  },
 
  // which overlay's input each row shows on its LEDs
  "overlay_rows": { "DSK": 1, "KEY": 2 },
  "overlay_preview_blink": true,     // blink while an overlay is only in preview
 
  // single buttons, by the name used in mapping.json
  "buttons": {
    "TAKE": "Cut",
    "AUTO": "Transition1",           // runs vMix transition button 1 (SELECT / RATE)
    "FTB": "FadeToBlack",
    "REC": "StartStopRecording"
  },
 
  // knobs B, C: one vMix function per click
  "knobs": {
    "ENC B": { "left": "", "right": "" }
  },
 
  // keystrokes, sent with vMix's SendKeys to the active window on the vMix PC.
  // Windows SendKeys codes: {UP} {DOWN} {LEFT} {RIGHT} {ENTER} {TAB} {ESC} {F1}... or plain letters.
  // SHIFT / CTRL / ALT held on the panel are added automatically.
  "keys": {
    "ENC A": { "left": "{UP}", "right": "{DOWN}" },
    "KNOB A PUSH": "{ENTER}"
  },
 
  // SELECT / RATE knobs: effect and duration of vMix transition button 1
  "transition": {
    "enabled": true,
    "default_effect": "Fade",     // SELECT push goes back to this
    "default_duration": 500,      // RATE push goes back to this (ms)
    "duration_step": 100,         // ms per click
    "min_duration": 100, "max_duration": 10000,
    // the order SELECT steps through, same as vMix's effect list
    "effects": ["Fade", "Zoom", "Wipe", "Slide", "Fly", "CrossZoom", "FlyRotate", "Cube",
                "CubeZoom", "VerticalWipe", "VerticalSlide", "Merge", "WipeReverse",
                "SlideReverse", "VerticalWipeReverse", "VerticalSlideReverse", "BarnDoor",
                "RollerDoor", "AlphaFade", "Stinger1", "Stinger2", "Stinger3", "Stinger4",
                "Stinger5", "Stinger6", "Stinger7", "Stinger8"]
  },
 
  // joystick twist in SHTL mode
  "shuttle": {
    "max_speed": 8.0,             // x realtime at full twist
    "curve": 1.5,                 // above 1 = finer control near the centre
    "invert": false,
    "update_ms": 100              // how often the play position is updated
  },
 
  // set to false to ignore the T-bar
  "tbar": true,
 
  // PTZ joystick
  "ptz": {
    "enabled": true,
    "target": "preview",   // "preview" = the input on preview, or a fixed input number like 3
    "deadzone": 24,        // how far (0-127) the stick must move before the camera moves
    "curve": 1.5,          // above 1 = finer control near the centre
    "max_speed": 1.0,
    "zoom": true,          // twist to zoom
    "invert_x": false, "invert_y": false, "invert_zoom": false
  }
}
```
 
Settings added by a newer version of the bridge are written into your existing `vmix_config.json` automatically on start; your own changes are kept.
 
**About shuttle:** vMix can't play normal videos backwards. In SHTL mode the bridge pauses the video on preview and moves its play position with `SetPosition` several times a second, in both directions. That looks like scrubbing rather than smooth playback, especially at high speeds.
 
**About the transition:** SELECT and RATE change vMix's transition button 1, so the current effect and duration are always visible on that button in vMix. Before every click the bridge reads what vMix has selected, so you can mix knob and mouse freely. Remove effects you never use from the list to skip them.
 
**About keys:** keystrokes go to whatever window is active on the vMix PC, just like a real keyboard. If vMix isn't in front, they land somewhere else.
 
**About vMix state:** vMix announces program, preview, recording, streaming and fade to black as events. The transition effect, the main program input and whether an overlay is on preview or on air are not announced in enough detail, so the bridge also reads vMix's XML state once a second, and immediately after overlay and tally changes.
 
Functions use the [vMix shortcut function names](https://img.vmix.com/help/ShortcutFunctionReference.html). Parameters follow the HTTP API query string syntax, joined with `&`, for example `CutDirect Input=3` or `SetVolume Input=2&Value=50`.
 
Button names come from `mapping.json`. Run `python3 surface_learn.py export` to get a readable list as `controls.csv`.
 
## Protocol
 
Everything below was observed on a TC1SP panel connected to a TriCaster TC1.
 
### Connection
 
- USB with an FTDI FT232 USB-serial chip inside (VID `0403`, PID `6001`), so the standard FTDI / `ftdi_sio` driver works.
- **9600 baud, 8N1**, no flow control. The TriCaster software raises DTR and RTS when it connects and drops them when it disconnects.
 
### Message format
 
Every message is **4 ASCII hex characters followed by a carriage return** (`\r`), in both directions. The only exception is the PTZ joystick (8 characters, see below).
 
```
gg vv \r
│  └─ value
└──── group
```
 
### Handshake
 
| Host sends | Panel answers |
|---|---|
| `I` | `~009` |
| `V` | `~00C` |
| `T` | |
| `1701` | |
| `1600` | |
| `ggFF` for every LED group | |
 
On shutdown the host sends `ggFF` for every group, then `1700` and `16FF`. Groups `16` and `17` made no visible difference in testing; the bridge sends them exactly like the TriCaster does.
 
The panel sends button presses even without the handshake.
 
### Buttons (panel → host)
 
Each group holds up to 8 buttons, one bit each. **A cleared bit means pressed.** The panel always sends the whole group, so several buttons held at once arrive as one message (for example `13FC` = B/D 1 and B/D 2).
 
Most groups rest at `FF`. Two exceptions: group `32` rests at `F9` and group `40` rests at `90`, because some of their bits are unused and read as 0.
 
| Group | Buttons |
|---|---|
| `10` | Preview 1-8 |
| `11` | Program 1-8 |
| `12` | DSK row 1-8 |
| `13` | B/D row 1-8 |
| `14` | A/C row 1-8 |
| `15` | KEY row 1-8 |
| `30`-`35` | Remaining bus buttons (DDR, M/E, BFR, BLACK), M/E delegate, SHIFT / CTRL / ALT, M/E LAYERS (A B / C D), MACRO, COMP, PTZ SEL / STORE / CALL |
| `32` | Knob A/B/C push, DSK Black, joystick button, PREVIZ |
| `40` | Knob SELECT / RATE push |
| `41` | TRANS, DSK 1/2 TAKE and AUTO, TAKE, AUTO, FTB |
| `42` | Media player transport, transition delegates, FADE |
| `43` | Media player delegates, LOOP, SINGLE, AUTO PLAY |
| `44` | LIVESET, positioner delegates, PTZ, SHTL, NEXT PRESET |
| `45` | POS/SCALE, ROT, CROP, RESET, REC, STRM, GRAB, PREV PRESET |
 
The exact bit of every button is in `mapping.json`.
 
### LEDs (host → panel)
 
LEDs use **the same groups and bits as the buttons**, with the same logic: **a cleared bit means the LED is on**. Each message sets all 8 LEDs of a group at once.
 
```
10FB   Preview row: only PVW 3 lit
11FF   Program row: all off
1000   Preview row: all lit
```
 
The TriCaster only sends a group when its LEDs change.
 
Group `40`, bits 0 and 1 are the two LEDs at the ends of the T-bar (bit 1 = bar at the `00` end, bit 0 = bar at the `FF` end). Knob pushes and the joystick button have no LEDs.
 
### Analog controls (panel → host)
 
| Group | Control | Value |
|---|---|---|
| `80` | T-bar | `00`-`FF` absolute position |
| `38` | Knob A | 8-bit counter |
| `36` | Knob B | 8-bit counter |
| `37` | Knob C | 8-bit counter |
| `46` | Knob SELECT | 8-bit counter |
| `47` | Knob RATE | 8-bit counter |
 
The knobs are endless encoders. Their counter goes up when turned clockwise and wraps from `FF` to `00`, so compare each value with the previous one to get the direction.
 
After the handshake the panel reports the current T-bar position.
 
### PTZ joystick (panel → host)
 
The joystick is the only control that sends **8 characters**: `90` followed by three axis values, each centred around `80`:
 
```
90 YY XX ZZ \r
   │  │  └─ twist   00 / FF at the two ends
   │  └──── left/right   00 = left, FF = right
   └─────── up/down      FF = up, 00 = down
```
 
The values are proportional (half way left is about `46`). At rest each axis drifts between roughly `7E` and `8C`, so a dead zone is needed. The panel only sends while the stick moves.
 
The button on top of the joystick is a normal button: group `32`, bit 5 (`32D9` pressed, `32F9` released). It has no LED.
 
### Heartbeat
 
After the handshake the panel sends a bare `\r` about every 0.5 seconds. The TriCaster software sends nothing regularly in return.
 
### Not understood yet
 
- While an AUTO transition runs, the TriCaster sends `8000` to the panel about every 40 ms. Not needed for the bridge.
- Groups `16` and `17` (see handshake).
 
## Mapping your own panel
 
`mapping.json` matches the TC1SP. Other NewTek panels such as the XD460 look almost identical but have some different labels, and may use the same protocol (not tested). If yours differs, or you want to map another panel that uses the same protocol:
 
```bash
python3 surface_learn.py monitor --port /dev/ttyUSB0   # raw view of everything the panel sends
python3 surface_learn.py guided  --port /dev/ttyUSB0   # asks for each control by name
python3 surface_learn.py export                        # writes controls.csv
```
 
To find LED positions, use `panel_test.py` (option `3`, LED walk). To experiment with raw messages, use `led_probe.py`.
 
## Roadmap
 
- DSK 1 / DSK 2 TAKE and AUTO: proper overlay functions
- T-bar end LEDs off while an AUTO transition runs
- Default actions for the remaining buttons (positioner, PTZ presets, LiveSet, M/E delegates)
 
## Credits
 
With love by Tillikum and the NFC video team - https://github.com/Tillihusky/tricaster-surface-to-vmix
 
## License
 
[MIT](LICENSE)
 
