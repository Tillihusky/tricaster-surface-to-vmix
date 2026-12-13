#!/usr/bin/env python3
"""
vmix_bridge.py - TriCaster TC1SP control surface -> vMix (TCP API), with tally LEDs.

With love by Tillikum and the NFC video team - https://github.com/Tillihusky/tricaster-surface-to-vmix

What it does:
  * Opens the panel at 9600 8N1 and does the same handshake as the TriCaster
    software (I, V, T, 1701, 1600, then all LED groups off).
  * Button presses -> vMix functions (FUNCTION ... over TCP port 8099).
  * T-bar -> SetFader 0-255, flipped after each full pull like a real switcher.
  * Knobs -> optional vMix functions per click left/right.
  * vMix tally (SUBSCRIBE TALLY) -> PGM/PVW button LEDs.
  * Other buttons light while they are held.
  * The two LEDs at the ends of the T-bar light when the bar is fully at that end.
  * PTZ joystick -> PTZMove... with variable speed, twist -> PTZZoomIn/Out,
    for the camera on preview (or a fixed input, see "ptz" in vmix_config.json).
  * PTZ / SHTL buttons switch the joystick: in SHTL mode the twist shuttles the
    video on preview backwards and forwards, faster the further it's twisted,
    and the joystick button plays / pauses it.
  * SELECT knob = previous / next effect on vMix's transition button 1, starting from
    whatever is selected there right now (push: back to Fade),
    RATE knob = its duration (push: back to 500 ms). AUTO runs that transition.
  * FADE switches the transition to Fade, TRANS back to the last other effect
    (Zoom if there was none). Their LEDs show which of the two is active.
  * DSK row: turns that input on / off as overlay 1, with overlay 1's transition
    (same as the overlay 1 button of an input in vMix). The DSK LED shows which
    input is on overlay 1, KEY row LEDs overlay 2 (blinking = only in preview).
  * PGM LEDs show vMix's main program input only, not inputs that are on air as overlays.
  * Knob A = keyboard Up / Down (push = Enter), sent to the active window on the
    vMix PC. SHIFT, CTRL and ALT work like on a keyboard while held.

Files (same folder):
  mapping.json        made by surface_learn.py (button codes = LED bits)
  vmix_config.json    what each button does; written with defaults on first run, edit freely

Install:  pip install pyserial
Run:      python vmix_bridge.py --port /dev/ttyUSB0 --vmix 192.168.1.50
          python vmix_bridge.py --port COM3                 (vMix on the same PC)
          add -v to see every message
"""
import argparse
import json
import os
import socket
import threading
import time
import urllib.parse
import xml.etree.ElementTree as ET

import serial

CONFIG_FILE = "vmix_config.json"
SLOTS = ["1", "2", "3", "4", "5", "6", "7", "8", "DDR1", "DDR2", "M/E1", "M/E2", "BFR1"]

DEFAULT_CONFIG = {
    "_help": "buttons: panel button -> vMix function (TCP API syntax, & between parameters). "
             "inputs: which vMix input number each row slot stands for (used for PGM/PVW "
             "functions and tally LEDs). knobs: function sent once per click.",
    "inputs": {slot: i + 1 for i, slot in enumerate(SLOTS)},
    "buttons": {
        "TAKE": "Cut",
        "AUTO": "Transition1",
        "FTB": "FadeToBlack",
        "DSK1 TAKE": "OverlayInput1",
        "DSK1 AUTO": "OverlayInput1",
        "DSK2 TAKE": "OverlayInput2",
        "DSK2 AUTO": "OverlayInput2",
        "REC": "StartStopRecording",
        "STRM": "StartStopStreaming",
        "GRAB": "Snapshot",
        "MP PLAY": "Play Input=0",
        "MP STOP": "Pause Input=0",
        "MP PREV": "Restart Input=0",
    },
    "row_functions": {
        "PGM": "CutDirect Input={input}",
        "PVW": "PreviewInput Input={input}",
        "DSK": "OverlayInput1 Input={input}",
        "KEY": "PreviewOverlayInput2 Input={input}"
    },
    "knobs": {},
    "transition": {
        "enabled": True,
        "default_effect": "Fade",
        "default_duration": 500,
        "duration_step": 100,
        "min_duration": 100,
        "max_duration": 10000,
        "effects": ["Fade", "Zoom", "Wipe", "Slide", "Fly", "CrossZoom", "FlyRotate",
                    "Cube", "CubeZoom", "VerticalWipe", "VerticalSlide", "Merge",
                    "WipeReverse", "SlideReverse", "VerticalWipeReverse",
                    "VerticalSlideReverse", "BarnDoor", "RollerDoor", "AlphaFade",
                    "Stinger1", "Stinger2", "Stinger3", "Stinger4",
                    "Stinger5", "Stinger6", "Stinger7", "Stinger8"]
    },
    "overlay_rows": {"DSK": 1, "KEY": 2},
    "overlay_preview_blink": True,
    "keys": {
        "ENC A": {"left": "{UP}", "right": "{DOWN}"},
        "KNOB A PUSH": "{ENTER}"
    },
    "shuttle": {
        "max_speed": 8.0,
        "curve": 1.5,
        "invert": False,
        "update_ms": 100
    },
    "tbar": True,
    "ptz": {
        "enabled": True,
        "target": "preview",
        "deadzone": 24,
        "curve": 1.5,
        "max_speed": 1.0,
        "zoom": True,
        "invert_x": False,
        "invert_y": False,
        "invert_zoom": False
    }
}
PTZ_HELP = ("ptz.target: 'preview' = the input on preview, or an input number. deadzone: how far "
            "(0-127) the stick must move before the camera does. curve: >1 = finer control near "
            "the centre. invert_*: flip an axis.")


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


# ---------------------------------------------------------------- panel
class Panel:
    def __init__(self, port, verbose=False):
        self.ser = serial.Serial(port, 9600, bytesize=8, parity="N", stopbits=1, timeout=0.1)
        self.lines(True)               # the TriCaster software raises DTR and RTS too
        self.lock = threading.Lock()
        self.verbose = verbose
        self.leds = {}                 # group -> byte currently shown (0 bit = LED on)
        self.rxbuf = b""

    def send(self, text):
        with self.lock:
            self.ser.write(text.encode() + b"\r")
        if self.verbose:
            log(f"   panel <- {text}")

    def readline(self):
        """Returns one message without the trailing CR, '' on timeout or heartbeat."""
        while b"\r" not in self.rxbuf:
            data = self.ser.read(64)
            if not data:
                return ""
            self.rxbuf += data
        line, self.rxbuf = self.rxbuf.split(b"\r", 1)
        return line.decode("latin1", "replace").strip()

    def handshake(self, groups):
        self.ser.reset_input_buffer()
        for cmd in ("I", "V"):
            self.send(cmd)
            reply, end = "", time.time() + 1
            while not reply.startswith("~") and time.time() < end:
                reply = self.readline()
            log(f"panel {cmd} -> {reply!r}" if reply else f"panel {cmd} -> no answer (continuing anyway)")
        self.send("T")
        self.send("1701")
        self.send("1600")
        for g in groups:
            self.set_group(g, 0xFF, force=True)

    def set_group(self, group, value, force=False):
        if force or self.leds.get(group) != value:
            self.leds[group] = value
            self.send(f"{group:02X}{value:02X}")

    def shutdown(self, groups):
        for g in groups:
            self.set_group(g, 0xFF, force=True)
        self.send("1700")
        self.send("16FF")
        self.lines(False)

    def lines(self, on):
        try:
            self.ser.dtr = on
            self.ser.rts = on
        except OSError:
            pass                       # virtual/test ports have no modem lines


# ---------------------------------------------------------------- vMix
class VMix:
    def __init__(self, host, on_tally, verbose=False, port=8099, on_act=None):
        self.host = host
        self.on_act = on_act or (lambda name, args: None)
        self.xml_event = threading.Event()
        self.xml_lock = threading.Lock()
        self.xml_root = None
        self.port = port
        self.on_tally = on_tally
        self.verbose = verbose
        self.sock = None
        self.lock = threading.Lock()
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while True:
            try:
                s = socket.create_connection((self.host, self.port), timeout=3)
                s.settimeout(None)
                with self.lock:
                    self.sock = s
                log(f"connected to vMix at {self.host}:{self.port}")
                s.sendall(b"SUBSCRIBE TALLY\r\n")
                s.sendall(b"SUBSCRIBE ACTS\r\n")
                s.sendall(b"TALLY\r\n")
                for act in ("InputPreview", "Recording", "Streaming", "FadeToBlack"):
                    s.sendall(f"ACTS {act}\r\n".encode())     # current state at connect
                buf = b""
                while True:
                    data = s.recv(4096)
                    if not data:
                        if buf:
                            log(f"   vMix sent before closing: {buf!r}")
                        raise ConnectionError("vMix closed the connection right after connecting - "
                                              "check Settings > Web Controller (see README)")
                    buf += data
                    while b"\r\n" in buf:
                        line, buf = buf.split(b"\r\n", 1)
                        text = line.decode("utf-8", "replace")
                        parts = text.split(" ")
                        if len(parts) == 2 and parts[0] == "XML" and parts[1].isdigit():
                            n = int(parts[1])              # "XML <length>" then the XML itself
                            while len(buf) < n:
                                more = s.recv(65536)
                                if not more:
                                    break
                                buf += more
                            self.got_xml(buf[:n])
                            buf = buf[n:]
                        else:
                            self.handle(text)
            except OSError as e:
                with self.lock:
                    self.sock = None
                log(f"vMix not reachable ({e}), retrying in 2 s")
                self.on_tally("")          # all tally LEDs off while disconnected
                self.on_act("Disconnected", [])
                time.sleep(2)

    def handle(self, line):
        ok = line.startswith(("TALLY OK", "SUBSCRIBE OK", "FUNCTION OK", "ACTS OK", "ACTS ER"))
        if self.verbose or not ok:
            log(f"   vMix -> {line}")     # always show errors and anything unexpected
        parts = line.split(" ")
        if len(parts) >= 3 and parts[0] == "TALLY" and parts[1] == "OK":
            self.on_tally(parts[2])
        elif len(parts) >= 3 and parts[0] == "ACTS" and parts[1] == "OK":
            self.on_act(parts[2], parts[3:])
        elif len(parts) >= 3 and parts[0] == "ACTS" and parts[1] == "ER":
            pass                        # e.g. "ER No Input": nothing on preview

    def got_xml(self, data):
        try:
            self.xml_root = ET.fromstring(data.decode("utf-8", "replace"))
        except ET.ParseError:
            self.xml_root = None
        self.xml_event.set()

    def query_xml(self, timeout=1.0):
        """vMix's full state as XML (inputs with position/duration, transitions...).
        Don't call this from the vMix thread itself."""
        with self.xml_lock:                 # one question at a time
            self.xml_event.clear()
            self.send_raw("XML")
            if self.xml_event.wait(timeout):
                return self.xml_root
            return None

    def send_raw(self, text):
        with self.lock:
            if self.sock:
                try:
                    self.sock.sendall(text.encode() + b"\r\n")
                except OSError:
                    pass

    def function(self, text):
        name, _, query = text.partition(" ")
        cmd = f"FUNCTION {name} {query}".strip() + "\r\n"
        with self.lock:
            if not self.sock:
                log(f"(vMix offline, dropped: {text})")
                return
            try:
                self.sock.sendall(cmd.encode())
            except OSError:
                pass
        if self.verbose:
            log(f"   vMix <- {cmd.strip()}")


# ---------------------------------------------------------------- PTZ joystick
class PTZ:
    """Turns joystick messages (90 YY XX ZZ) into vMix PTZ functions.

    vMix keeps a camera moving until PTZMoveStop, so we only send when the direction
    or speed changes, and limit speed updates to one per 80 ms.
    """
    DIRS = {(0, 1): "Up", (0, -1): "Down", (-1, 0): "Left", (1, 0): "Right",
            (-1, 1): "UpLeft", (1, 1): "UpRight", (-1, -1): "DownLeft", (1, -1): "DownRight"}

    def __init__(self, cfg, vmix, target_of):
        self.cfg = {**DEFAULT_CONFIG["ptz"], **cfg}
        self.vmix = vmix
        self.target_of = target_of          # function returning the input number to control
        self.move = None                    # (direction, speed) currently sent
        self.zoom = None
        self.input = None
        self.last_send = 0.0

    def norm(self, raw, invert):
        v = raw - 128
        if invert:
            v = -v
        dz = self.cfg["deadzone"]
        if abs(v) < dz:
            return 0.0
        n = min(1.0, (abs(v) - dz) / (127 - dz))
        return n if v > 0 else -n

    def speed(self, n):
        s = (abs(n) ** self.cfg["curve"]) * self.cfg["max_speed"]
        return max(0.05, round(s * 20) / 20)          # steps of 0.05

    def stop_all(self):
        if self.input is not None:
            if self.move:
                self.vmix.function(f"PTZMoveStop Input={self.input}")
            if self.zoom:
                self.vmix.function(f"PTZZoomStop Input={self.input}")
        self.move = self.zoom = None

    def update(self, a, b, c):
        if not self.cfg["enabled"]:
            return
        target = self.target_of()
        if target != self.input:
            self.stop_all()                 # never leave the old camera moving
            self.input = target
        if target is None:
            return
        x = self.norm(b, self.cfg["invert_x"])
        y = self.norm(a, self.cfg["invert_y"])
        z = self.norm(c, self.cfg["invert_zoom"]) if self.cfg["zoom"] else 0.0
        now = time.time()

        # pan / tilt: 8 directions, diagonal when both axes are similar (22.5 degree sectors)
        if x == 0 and y == 0:
            want = None
        else:
            ax, ay = abs(x), abs(y)
            dx = 0 if ax * 2.414 < ay else (1 if x > 0 else -1)
            dy = 0 if ay * 2.414 < ax else (1 if y > 0 else -1)
            want = (self.DIRS[(dx, dy)], self.speed(max(ax, ay)))
        if want != self.move:
            if want is None:
                self.vmix.function(f"PTZMoveStop Input={target}")
                self.move = None
            elif self.move is None or want[0] != self.move[0] or now - self.last_send >= 0.08:
                self.vmix.function(f"PTZMove{want[0]} Value={want[1]}&Input={target}")
                self.move = want
                self.last_send = now

        # zoom on the twist
        zwant = None if z == 0 else ("In" if z > 0 else "Out", self.speed(z))
        if zwant != self.zoom:
            if zwant is None:
                self.vmix.function(f"PTZZoomStop Input={target}")
                self.zoom = None
            elif self.zoom is None or zwant[0] != self.zoom[0] or now - self.last_send >= 0.08:
                self.vmix.function(f"PTZZoom{zwant[0]} Value={zwant[1]}&Input={target}")
                self.zoom = zwant
                self.last_send = now


# ---------------------------------------------------------------- shuttle (joystick twist in SHTL mode)
class Shuttle:
    """Shuttles the video on preview with the joystick twist.

    vMix can't play normal videos backwards, so the bridge pauses the video and moves
    the play position itself with SetPosition, several times a second, in both directions.
    """

    def __init__(self, cfg, vmix, target_of):
        self.cfg = {**DEFAULT_CONFIG["shuttle"], **cfg}
        self.vmix = vmix
        self.target_of = target_of
        self.speed = 0.0                    # requested speed, x realtime, negative = backwards
        self.input = None                   # input being shuttled
        self.pos = 0.0
        self.duration = 0.0
        self.failed = False                 # preview isn't a video, don't retry until released
        self.lock = threading.Lock()
        threading.Thread(target=self.run, daemon=True).start()

    def set_twist(self, n):
        """n = twist from -1 (full left) to 1 (full right), 0 = centre."""
        if self.cfg["invert"]:
            n = -n
        if n == 0:
            speed = 0.0
        else:
            mag = max(0.1, abs(n) ** self.cfg["curve"]) * self.cfg["max_speed"]
            speed = mag if n > 0 else -mag
        with self.lock:
            self.speed = speed
            if speed == 0:
                self.failed = False

    def stop(self):
        with self.lock:
            self.speed = 0.0
            self.input = None

    def start(self, target):
        root = self.vmix.query_xml()
        node = None
        if root is not None:
            for inp in root.iter("input"):
                if inp.get("number") == str(target):
                    node = inp
        try:
            duration = float(node.get("duration", "0") or 0) if node is not None else 0
        except ValueError:
            duration = 0
        if duration <= 0:
            log(f"shuttle: input {target} on preview is not a video, nothing to shuttle")
            return False
        self.input = target
        self.pos = float(node.get("position", "0") or 0)
        self.duration = duration
        self.vmix.function(f"Pause Input={target}")
        log(f"shuttle: input {target} \"{node.get('title', '')}\" at {self.pos / 1000:.1f} s")
        return True

    def run(self):
        last = time.time()
        while True:
            time.sleep(self.cfg["update_ms"] / 1000)
            now = time.time()
            dt, last = now - last, now
            with self.lock:
                speed, failed = self.speed, self.failed
            target = self.target_of()
            if target != self.input:
                self.input = None               # preview changed: read the new position first
            if speed == 0 or failed or target is None:
                continue
            if self.input is None and not self.start(target):
                with self.lock:
                    self.failed = True
                continue
            new = min(max(self.pos + speed * dt * 1000, 0), self.duration)
            if int(new) != int(self.pos):
                self.pos = new
                self.vmix.function(f"SetPosition Value={int(self.pos)}&Input={self.input}")


# ---------------------------------------------------------------- transition (SELECT / RATE knobs)
class Transition:
    """SELECT knob = previous / next effect on vMix's transition button 1,
    RATE knob = its duration.

    Every turn starts from what vMix has selected right now, so an effect picked
    on screen with the mouse is the starting point for the next click.
    """

    def __init__(self, cfg, vmix, on_change=lambda: None):
        self.cfg = {**DEFAULT_CONFIG["transition"], **cfg}
        self.vmix = vmix
        self.on_change = on_change          # called when the effect changes (FADE/TRANS LEDs)
        self.effect = None                  # None = not known yet (vMix not connected)
        self.duration = self.cfg["default_duration"]
        self.saved = None                   # last effect that wasn't Fade, for TRANS

    def is_fade(self, name=None):
        name = self.effect if name is None else name
        return name is not None and self.same(name, "Fade")

    def remember(self):
        if self.effect is not None and not self.is_fade():
            self.saved = self.effect

    @staticmethod
    def same(a, b):
        return a.replace(" ", "").lower() == b.replace(" ", "").lower()  # "Stinger 1" = "Stinger1"

    def sync(self):
        root = self.vmix.query_xml()
        if root is not None:                # no answer: continue from our own state
            self.update(root)

    def update(self, root):
        """Take effect and duration of transition button 1 from vMix's XML.
        Returns True if the effect changed."""
        before = self.effect
        for t in root.iter("transition"):
            if t.get("number") == "1":
                self.effect = t.get("effect", self.effect)
                try:
                    self.duration = int(t.get("duration", self.duration))
                except ValueError:
                    pass
        self.remember()
        return self.effect != before

    def show(self):
        log(f"transition: {self.effect}, {self.duration} ms")

    def set_duration(self, ms):
        self.duration = ms
        self.vmix.function(f"SetTransitionDuration1 Value={ms}")
        self.show()

    def set_effect(self, name):
        self.effect = name
        self.remember()
        self.vmix.function(f"SetTransitionEffect1 Value={name}")
        self.show()
        self.on_change()

    def fade(self):
        """FADE button: remember the current effect, switch to Fade."""
        self.sync()
        if self.is_fade():
            return
        self.remember()
        self.set_effect("Fade")

    def trans(self):
        """TRANS button: back to the remembered effect, Zoom if there is none."""
        self.sync()
        target = self.saved or "Zoom"
        if self.effect is not None and self.same(self.effect, target):
            return
        self.set_effect(target)

    def turn_rate(self, delta):
        self.sync()
        c = self.cfg
        self.set_duration(min(max(self.duration + delta * c["duration_step"], c["min_duration"]),
                              c["max_duration"]))

    def reset_rate(self):
        self.set_duration(self.cfg["default_duration"])

    def turn_select(self, delta):
        self.sync()
        effects = self.cfg["effects"]
        i = next((k for k, e in enumerate(effects) if self.effect and self.same(e, self.effect)), None)
        if i is None:
            log(f"transition: '{self.effect}' is not in the effects list, starting from the top")
            i = -1 if delta > 0 else 0
        self.set_effect(effects[(i + delta) % len(effects)])

    def reset_select(self):
        self.set_effect(self.cfg["default_effect"])


# ---------------------------------------------------------------- bridge
def load_config():
    if not os.path.exists(CONFIG_FILE):
        with open(CONFIG_FILE, "w") as f:
            json.dump(DEFAULT_CONFIG, f, indent=2)
        log(f"wrote default {CONFIG_FILE} - edit it to change what the buttons do")
    with open(CONFIG_FILE) as f:
        cfg = json.load(f)
    # add sections that newer versions of the bridge introduced, keep everything else
    changed = False
    for key in ("transition", "shuttle", "ptz", "keys", "overlay_rows", "overlay_preview_blink"):
        if key not in cfg:
            cfg[key] = DEFAULT_CONFIG[key]
            changed = True
    if cfg.get("buttons", {}).get("AUTO") in ("Fade", "Transition{transition}"):
        cfg["buttons"]["AUTO"] = "Transition1"         # AUTO runs transition button 1
        changed = True
    rf = cfg.get("row_functions", {})
    if rf.get("DSK") == "PreviewOverlayInput1 Input={input}":
        rf["DSK"] = "OverlayInput1 Input={input}"        # DSK row puts overlays on air directly
        changed = True
    t = cfg.get("transition", {})
    if "default_transition" in t:                        # version with 4 transition slots
        t.pop("default_transition")
        changed = True
    if len(t.get("effects", [])) < len(DEFAULT_CONFIG["transition"]["effects"]):
        t["effects"] = DEFAULT_CONFIG["transition"]["effects"]   # full vMix list
        changed = True
    if "default_effect" not in t:
        t["default_effect"] = "Fade"
        changed = True
    for k in ("ENC RATE", "ENC SELECT"):
        if cfg.get("knobs", {}).get(k) == {"left": "", "right": ""}:
            del cfg["knobs"][k]
            changed = True
    if changed:
        with open(CONFIG_FILE, "w") as f:
            json.dump(cfg, f, indent=2)
        log(f"updated {CONFIG_FILE} with new settings (your own changes are kept)")
    return cfg


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="panel serial port, /dev/ttyUSB0 or COM3")
    ap.add_argument("--vmix", default="127.0.0.1", help="vMix PC address (default: this PC)")
    ap.add_argument("--vmix-port", type=int, default=8099,
                    help="vMix TCP API port (8099; 8088 is the HTTP API, which this bridge doesn't use)")
    ap.add_argument("--mapping", default="mapping.json")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()

    cfg = load_config()
    with open(args.mapping) as f:
        controls = json.load(f)["controls"]

    # button decoding and LED positions both come from mapping.json
    by_group = {}        # group -> {bit: name}
    idle = {}            # group -> resting value
    led_of = {}          # name -> (group, bit)
    knobs, tbar_id = {}, None
    for c in controls:
        if c["type"] == "button":
            p, r = int(c["press"], 16), int(c["release"], 16)
            g, bit = p >> 8, ((p ^ r) & 0xFF).bit_length() - 1
            by_group.setdefault(g, {})[bit] = c["name"]
            idle[g] = r
            if c.get("led", True):         # knob pushes and the joystick button have no LED
                led_of[c["name"]] = (g, bit)
        elif c["type"] == "encoder":
            knobs[int(c["id_byte"], 16)] = c["name"]
        elif c["type"] == "fader":
            tbar_id = int(c["id_byte"], 16)
    # T-bar end LEDs (group 40, found in the TriCaster capture): bit 1 = bar at the 00 end,
    # bit 0 = bar at the FF end, both off while the bar is in between.
    led_of["TBAR END 00"] = (0x40, 1)
    led_of["TBAR END FF"] = (0x40, 0)
    by_group.setdefault(0x40, {})
    led_groups = sorted(by_group)

    # which button means which vMix input
    input_of = {}        # "PGM 3" -> 3
    for row in ("PGM", "PVW", "DSK", "KEY", "A/C", "B/D"):
        for slot, num in cfg["inputs"].items():
            input_of[f"{row} {slot}"] = num

    panel = Panel(args.port, args.verbose)
    panel.handshake(led_groups)
    log("panel ready")

    held = set()                 # buttons currently held (lit while held)
    tbar_end = set()             # which T-bar end LED is lit
    tally = {"pgm": set(), "pvw": set()}
    status = {"Recording": False, "Streaming": False, "FadeToBlack": False}
    STATUS_LED = {"Recording": "REC", "Streaming": "STRM", "FadeToBlack": "FTB"}
    joy = {"mode": "PTZ"}        # joystick mode, switched with the PTZ / SHTL buttons
    trans_state = {"obj": None, "wake": None}   # Transition object, poller wake-up
    overlays = {}                # overlay number -> (input, in_preview)
    main_pgm = {"input": None}   # vMix's main program input (<active>), without overlays
    blink = {"on": True}
    led_lock = threading.Lock()

    def refresh_leds():
        with led_lock:
            want = {g: 0xFF for g in led_groups}
            lit = set(held) | tbar_end
            lit |= {STATUS_LED[k] for k, on in status.items() if on}
            lit.add(joy["mode"])                     # PTZ or SHTL button shows the joystick mode
            if trans_state["obj"] is not None and trans_state["obj"].effect is not None:
                lit.add("FADE" if trans_state["obj"].is_fade() else "TRANS")
            for row, num in cfg.get("overlay_rows", {}).items():
                ov = overlays.get(int(num))
                if ov and (not ov[1] or blink["on"] or not cfg.get("overlay_preview_blink", True)):
                    lit |= {f"{row} {s}" for s, n in cfg["inputs"].items() if n == ov[0]}
            # the tally counts overlays on air as "program" too, so the PGM row uses the
            # main program input from vMix's XML once it's known
            pgm = {main_pgm["input"]} if main_pgm["input"] is not None else tally["pgm"]
            lit |= {f"PGM {s}" for s, n in cfg["inputs"].items() if n in pgm}
            lit |= {f"PVW {s}" for s, n in cfg["inputs"].items() if n in tally["pvw"]}
            for name in lit:
                if name in led_of:
                    g, bit = led_of[name]
                    want[g] &= ~(1 << bit) & 0xFF
            for g, v in want.items():
                panel.set_group(g, v)

    vmix = None

    def on_tally(s):
        # Program comes from the tally. Preview only when the tally shows it: if the
        # preview input is also on program, the tally just says "program", so the
        # InputPreview activator (on_act) keeps track of preview instead.
        tally["pgm"] = {i + 1 for i, ch in enumerate(s) if ch == "1"}
        pvw = {i + 1 for i, ch in enumerate(s) if ch == "2"}
        if pvw or not s:
            tally["pvw"] = pvw
        refresh_leds()
        if s and vmix is not None:
            vmix.send_raw("ACTS InputPreview")     # resync, activator events can be missed
        if trans_state["wake"] is not None:
            trans_state["wake"].set()              # main program input / overlays from the XML

    def on_act(name, a):
        if name == "Disconnected":
            for k in status:
                status[k] = False
            tally["pvw"] = set()
        elif name == "InputPreview" and a and a[0].isdigit():
            n = int(a[0])
            on = a[1] != "0" if len(a) > 1 else True      # "ACTS InputPreview" answers without a state
            if on:
                tally["pvw"] = {n}
            else:
                tally["pvw"].discard(n)
        elif name in status and a:
            status[name] = a[-1] == "1"
        elif name.startswith("Overlay"):
            if trans_state["wake"] is not None:
                trans_state["wake"].set()   # the poller reads the details from vMix
            return
        else:
            return
        refresh_leds()

    vmix = VMix(args.vmix, on_tally, args.verbose, args.vmix_port, on_act)

    def ptz_target():
        t = cfg.get("ptz", {}).get("target", "preview")
        if isinstance(t, int) or str(t).isdigit():
            return int(t)
        return min(tally["pvw"]) if tally["pvw"] else None

    ptz = PTZ(cfg.get("ptz", {}), vmix, ptz_target)
    shuttle = Shuttle(cfg.get("shuttle", {}), vmix,
                      lambda: min(tally["pvw"]) if tally["pvw"] else None)
    trans = Transition(cfg.get("transition", {}), vmix, lambda: refresh_leds())
    trans_on = trans.cfg.get("enabled", True)
    trans_state["obj"] = trans if trans_on else None
    wake = threading.Event()         # set to check vMix right away instead of waiting
    trans_state["wake"] = wake

    def read_overlays(root):
        found = {}
        for ov in root.iter("overlay"):
            try:
                n, text = int(ov.get("number", "0")), (ov.text or "").strip()
            except ValueError:
                continue
            if text.isdigit():
                found[n] = (int(text), ov.get("preview", "False").lower() == "true")
        return found

    def poller():
        """vMix doesn't announce transition effects or whether an overlay is on preview,
        so read its state once a second (and right away after overlay events)."""
        while True:
            wake.wait(1.0)
            wake.clear()
            if vmix.sock is None:
                changed = bool(overlays) or (trans_on and trans.effect is not None)
                overlays.clear()
                main_pgm["input"] = None
                if trans_on:
                    trans.effect = None             # vMix gone: FADE/TRANS LEDs off
                if changed:
                    refresh_leds()
                continue
            root = vmix.query_xml()
            if root is None:
                continue
            changed = trans.update(root) if trans_on else False
            active = root.find("active")
            act = int(active.text) if active is not None and (active.text or "").strip().isdigit() else None
            if act != main_pgm["input"]:
                main_pgm["input"] = act
                changed = True
            found = read_overlays(root)
            if found != overlays:
                overlays.clear()
                overlays.update(found)
                changed = True
            if changed:
                refresh_leds()

    def blinker():
        while True:
            time.sleep(0.4)
            blink["on"] = not blink["on"]
            if any(prev for _, prev in overlays.values()):
                refresh_leds()

    threading.Thread(target=poller, daemon=True).start()
    threading.Thread(target=blinker, daemon=True).start()

    MODIFIERS = (("SHIFT", "+"), ("CTRL", "^"), ("ALT", "%"))

    def send_key(key):
        """Keystroke to the active window on the vMix PC, with SHIFT/CTRL/ALT if held."""
        mods = "".join(sym for btn, sym in MODIFIERS if btn in held)
        keys = mods + key
        vmix.function("SendKeys Value=" + urllib.parse.quote(keys, safe=""))
        if args.verbose:
            log(f"key: {keys}")

    def press(name):
        if name in ("PTZ", "SHTL"):                       # joystick mode
            if joy["mode"] != name:
                ptz.stop_all()
                shuttle.stop()
                joy["mode"] = name
                log(f"joystick: {'PTZ camera control' if name == 'PTZ' else 'shuttle video on preview'}")
                refresh_leds()
            return
        if name == "JOYSTICK BUTTON" and joy["mode"] == "SHTL":
            target = min(tally["pvw"]) if tally["pvw"] else None
            if target is not None:
                shuttle.stop()              # position changes while playing: re-read next time
                vmix.function(f"PlayPause Input={target}")
            return
        if name in cfg.get("keys", {}) and isinstance(cfg["keys"][name], str):
            send_key(cfg["keys"][name])
            held.add(name)
            refresh_leds()
            return
        if trans_on and name == "FADE":
            trans.fade()
            return
        if trans_on and name == "TRANS":
            trans.trans()
            return
        if trans_on and name == "KNOB RATE PUSH":
            trans.reset_rate()
            return
        if trans_on and name == "KNOB SELECT PUSH":
            trans.reset_select()
            return
        row = name.split(" ")[0]
        if name in cfg["buttons"]:
            vmix.function(cfg["buttons"][name])
        elif row in cfg["row_functions"] and name in input_of:
            vmix.function(cfg["row_functions"][row].format(input=input_of[name]))
        elif args.verbose:
            log(f"{name}: nothing assigned")
        if not name.startswith(("PGM ", "PVW ")):
            held.add(name)
            refresh_leds()

    def release(name):
        if name in held:
            held.discard(name)
            refresh_leds()

    refresh_leds()                       # show the joystick mode (PTZ) right away
    state = dict(idle)
    enc_last = {}
    tbar_flipped, tbar_last = None, None
    tbar_locked = False          # after a completed pull: ignore the bar until it leaves the end

    try:
        while True:
            msg = panel.readline()
            if len(msg) == 8 and msg.startswith("90"):        # PTZ joystick: 90 YY XX ZZ
                try:
                    a, b, c = int(msg[2:4], 16), int(msg[4:6], 16), int(msg[6:8], 16)
                except ValueError:
                    continue
                if joy["mode"] == "PTZ":
                    ptz.update(a, b, c)
                else:
                    shuttle.set_twist(ptz.norm(c, False))     # only the twist counts in SHTL
                continue
            if len(msg) != 4:
                continue                     # heartbeat CR or noise
            try:
                ident, val = int(msg[:2], 16), int(msg[2:], 16)
            except ValueError:
                continue
            if args.verbose:
                log(f"panel -> {msg}")

            if ident in by_group:
                changed = state.get(ident, 0xFF) ^ val
                state[ident] = val
                for bit, name in by_group[ident].items():
                    if changed & (1 << bit):
                        (press if not val & (1 << bit) else release)(name)

            elif ident in knobs:
                name = knobs[ident]
                last = enc_last.get(ident)
                enc_last[ident] = val
                if last is None:
                    continue
                delta = ((val - last + 128) % 256) - 128
                if delta == 0:
                    continue
                key = cfg.get("keys", {}).get(name)
                if isinstance(key, dict) and key.get("right" if delta > 0 else "left"):
                    for _ in range(min(abs(delta), 10)):
                        send_key(key["right" if delta > 0 else "left"])
                    continue
                if trans_on and name == "ENC RATE":
                    trans.turn_rate(delta)
                    continue
                if trans_on and name == "ENC SELECT":
                    trans.turn_select(delta)
                    continue
                fn = cfg["knobs"].get(name, {}).get("right" if delta > 0 else "left", "")
                if fn:
                    for _ in range(min(abs(delta), 10)):
                        vmix.function(fn)

            elif ident == tbar_id:
                end = {"TBAR END 00"} if val <= 2 else {"TBAR END FF"} if val >= 253 else set()
                if end != tbar_end:
                    tbar_end.clear()
                    tbar_end.update(end)
                    refresh_leds()
                if not cfg.get("tbar", True):
                    continue
                v = val
                if tbar_flipped is None:
                    tbar_flipped = v > 127
                    tbar_locked = v <= 10 or v >= 245   # parked at an end: wait until it moves
                if tbar_flipped:
                    v = 255 - v
                if tbar_locked:
                    # the bar is still settling at the end it just reached; values here would
                    # drag vMix's fader back. Wait until it has clearly started the next pull.
                    if v < 12:
                        continue
                    tbar_locked = False
                if v >= 250:                 # end of travel: finish the transition, flip
                    v = 255
                if v != tbar_last:
                    tbar_last = v
                    vmix.function(f"SetFader Value={v}")
                if v == 255:
                    tbar_flipped = not tbar_flipped
                    tbar_last = None
                    tbar_locked = True
    except KeyboardInterrupt:
        log("stopping")
    finally:
        ptz.stop_all()
        shuttle.stop()
        panel.shutdown(led_groups)


if __name__ == "__main__":
    main()
