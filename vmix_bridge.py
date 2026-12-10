#!/usr/bin/env python3
"""
vmix_bridge.py - TriCaster XD460 control surface -> vMix (TCP API), with tally LEDs.

What it does:
  * Opens the panel at 9600 8N1 and does the same handshake as the TriCaster
    software (I, V, T, 1701, 1600, then all LED groups off).
  * Button presses -> vMix functions (FUNCTION ... over TCP port 8099).
  * T-bar -> SetFader 0-255, flipped after each full pull like a real switcher.
  * Knobs -> optional vMix functions per click left/right.
  * vMix tally (SUBSCRIBE TALLY) -> PGM/PVW button LEDs.
  * Other buttons light while they are held.
  * The two LEDs at the ends of the T-bar light when the bar is fully at that end.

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
        "AUTO": "Fade",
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
        "DSK": "PreviewOverlayInput1 Input={input}",
        "KEY": "PreviewOverlayInput2 Input={input}"
    },
    "knobs": {
        "ENC RATE": {"left": "", "right": ""},
        "ENC SELECT": {"left": "", "right": ""}
    },
    "tbar": True
}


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
                        self.handle(line.decode("utf-8", "replace"))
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


# ---------------------------------------------------------------- bridge
def load_config():
    if not os.path.exists(CONFIG_FILE):
        with open(CONFIG_FILE, "w") as f:
            json.dump(DEFAULT_CONFIG, f, indent=2)
        log(f"wrote default {CONFIG_FILE} - edit it to change what the buttons do")
    with open(CONFIG_FILE) as f:
        return json.load(f)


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
    status = {"Recording": False, "Streaming": False, "FadeToBlack": False}
    STATUS_LED = {"Recording": "REC", "Streaming": "STRM", "FadeToBlack": "FTB"}
    led_lock = threading.Lock()

    def refresh_leds():
        with led_lock:
            want = {g: 0xFF for g in led_groups}
            lit = set(held) | tbar_end
            lit |= {STATUS_LED[k] for k, on in status.items() if on}
            lit |= {STATUS_LED[k] for k, on in status.items() if on}
            lit |= {f"PGM {s}" for s, n in cfg["inputs"].items() if n in tally["pgm"]}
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
        else:
            return
        refresh_leds()

    vmix = VMix(args.vmix, on_tally, args.verbose, args.vmix_port, on_act)

    def press(name):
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

    state = dict(idle)
    enc_last = {}
    tbar_flipped, tbar_last = None, None
    tbar_locked = False          # after a completed pull: ignore the bar until it leaves the end

    try:
        while True:
            msg = panel.readline()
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
        panel.shutdown(led_groups)


if __name__ == "__main__":
    main()
