#!/usr/bin/env python3
"""
surface_learn.py - capture and label serial messages from a video control surface.

Modes:
  monitor   Raw dump of everything the surface sends (use this first to sanity-check).
  learn     Guided session: name a control, press/move it, it gets recorded.
  export    Write the learned mapping as a readable CSV list.

The mapping is saved to mapping.json, which vmix_bridge.py reads.

Install:  pip install pyserial
Examples:
  python surface_learn.py monitor --port COM3 --baud 9600
  python surface_learn.py learn   --port /dev/ttyUSB0 --baud 38400
  python surface_learn.py export
"""
import argparse
import json
import os
import queue
import sys
import threading
import time
from collections import Counter, defaultdict

try:
    import serial
except ImportError:
    serial = None

MAPPING_FILE = "mapping.json"


# ---------------------------------------------------------------- serial reading
class FrameReader(threading.Thread):
    """Reads bytes, splits them into fixed-size frames, puts (time, bytes) in a queue.

    Bursts are separated by a short silence gap. If a burst is not a clean multiple
    of the frame size, the leftover bytes are reported so you notice framing issues.
    """

    HEXCHARS = set(b"0123456789ABCDEFabcdef")
    TEXTCHARS = HEXCHARS | set(b"\r\n \t")

    def __init__(self, port, baud, size, gap_ms, fmt="auto"):
        super().__init__(daemon=True)
        self.ser = serial.Serial(port, baud, timeout=gap_ms / 1000.0)
        self.size = size          # message size in BYTES (4 hex digits = 2 bytes)
        self.fmt = fmt            # "auto", "text" (hex as ASCII characters) or "binary"
        self.q = queue.Queue()
        self.running = True

    def _detect(self, data):
        if all(c in self.TEXTCHARS for c in data):
            self.fmt = "text"
        else:
            self.fmt = "binary"
        print(f"   (auto-detected format: {self.fmt} - force it with --format if that's wrong)")

    def run(self):
        buf = b""
        digits = self.size * 2
        while self.running:
            data = self.ser.read(256)
            if data and self.fmt == "auto":
                self._detect(data)
            if data and self.fmt == "text":
                for c in data:
                    if c in self.HEXCHARS:
                        buf += bytes([c])
                        if len(buf) == digits:
                            self.q.put((time.time(), bytes.fromhex(buf.decode())))
                            buf = b""
                    elif buf:
                        # separator in the middle of a message: framing is off, resync
                        self.q.put((time.time(), ("LEFTOVER", buf)))
                        buf = b""
            elif data:
                buf += data
                while len(buf) >= self.size:
                    self.q.put((time.time(), buf[: self.size]))
                    buf = buf[self.size :]
            elif buf:
                # silence with leftover bytes: framing is off, report and resync
                self.q.put((time.time(), ("LEFTOVER", buf)))
                buf = b""

    def drain(self):
        out = []
        while True:
            try:
                out.append(self.q.get_nowait())
            except queue.Empty:
                return out

    def get(self, timeout):
        try:
            return self.q.get(timeout=timeout)
        except queue.Empty:
            return None


def hx(b):
    return b.hex().upper()


def asc(b):
    return "".join(chr(c) if 32 <= c < 127 else "." for c in b)


# ---------------------------------------------------------------- mapping file
def load_mapping():
    if os.path.exists(MAPPING_FILE):
        with open(MAPPING_FILE) as f:
            return json.load(f)
    return {"frame_size": None, "controls": []}


def save_mapping(m):
    with open(MAPPING_FILE, "w") as f:
        json.dump(m, f, indent=2)


def build_lookup(m):
    """frame hex -> description, for showing known messages in monitor mode."""
    lut = {}
    for c in m["controls"]:
        if c["type"] == "button":
            lut[c["press"]] = f'{c["name"]} PRESS'
            if c.get("release"):
                lut[c["release"]] = f'{c["name"]} RELEASE'
    return lut


def analog_match(m, frame):
    for c in m["controls"]:
        if c["type"] in ("fader", "encoder") and frame[0] == int(c["id_byte"], 16):
            return f'{c["name"]} = {frame[1]}'
    return None


# ---------------------------------------------------------------- modes
def cmd_monitor(args):
    m = load_mapping()
    lut = build_lookup(m)
    r = FrameReader(args.port, args.baud, args.size, args.gap, args.format)
    r.start()
    print(f"Listening on {args.port} @ {args.baud}, frame size {args.size} bytes. Ctrl+C to stop.\n")
    last = time.time()
    try:
        while True:
            item = r.get(0.5)
            if not item:
                continue
            t, frame = item
            dt = (t - last) * 1000
            last = t
            if isinstance(frame, tuple):
                print(f"  !! leftover bytes (framing off?): {hx(frame[1])}  '{asc(frame[1])}'")
                continue
            known = lut.get(hx(frame)) or analog_match(m, frame) or ""
            print(f"+{dt:7.1f} ms   {hx(frame):<12} '{asc(frame)}'   {known}")
    except KeyboardInterrupt:
        print("\nbye")


def learn_button(r):
    r.drain()
    print("   -> press and release the button now (10 s timeout)")
    frames = []
    deadline = time.time() + 10
    while time.time() < deadline and len(frames) < 2:
        item = r.get(0.2)
        if item and not isinstance(item[1], tuple):
            frames.append(item[1])
            print(f"      got {hx(item[1])}")
    time.sleep(0.3)
    extra = [f for _, f in r.drain() if not isinstance(f, tuple)]
    if extra:
        print(f"      (also got {len(extra)} extra frames: {', '.join(hx(f) for f in extra)} - ignored)")
    if not frames:
        print("      nothing received :(")
        return None
    return {
        "type": "button",
        "press": hx(frames[0]),
        "release": hx(frames[1]) if len(frames) > 1 else None,
    }


def learn_analog(r, kind):
    r.drain()
    if kind == "fader":
        print("   -> move it slowly through the FULL range, end to end. Press Enter when done.")
    else:
        print("   -> turn it a few clicks left, then a few clicks right. Press Enter when done.")
    input()
    frames = [f for _, f in r.drain() if not isinstance(f, tuple)]
    if not frames:
        print("      nothing received :(")
        return None
    # The control id should be the byte that stays constant. Assume byte 0, but check.
    ids = Counter(f[0] for f in frames)
    id_byte, hits = ids.most_common(1)[0]
    if hits < len(frames) * 0.8:
        print(f"      warning: first byte not constant ({dict(ids)}). Layout may differ, check monitor mode.")
    vals = [f[1] for f in frames if f[0] == id_byte and len(f) > 1]
    entry = {
        "type": kind,
        "id_byte": f"{id_byte:02X}",
        "samples": len(vals),
        "min": min(vals) if vals else None,
        "max": max(vals) if vals else None,
    }
    if kind == "encoder":
        entry["values_seen"] = sorted({f"{v:02X}" for v in vals})
    print(f"      id {entry['id_byte']}, {len(vals)} samples, range {entry['min']}..{entry['max']}")
    return entry


def cmd_learn(args):
    m = load_mapping()
    m["frame_size"] = args.size
    r = FrameReader(args.port, args.baud, args.size, args.gap, args.format)
    r.start()
    print(f"Learn mode on {args.port}. {len(m['controls'])} controls already in {MAPPING_FILE}.")
    print("For each control: type a name, then pick b=button  f=fader/t-bar  e=encoder.")
    print("Empty name = quit.  'undo' = remove last entry.\n")
    while True:
        name = input("Control name: ").strip()
        if not name:
            break
        if name == "undo":
            if m["controls"]:
                print(f"   removed {m['controls'].pop()['name']}")
                save_mapping(m)
            continue
        kind = input("   type [b/f/e] (default b): ").strip().lower() or "b"
        if kind.startswith("b"):
            entry = learn_button(r)
        elif kind.startswith("f"):
            entry = learn_analog(r, "fader")
        elif kind.startswith("e"):
            entry = learn_analog(r, "encoder")
        else:
            print("   unknown type")
            continue
        if not entry:
            continue
        # duplicate check, catches "I pressed the wrong button" moments
        for c in m["controls"]:
            if entry["type"] == "button" and c.get("press") == entry["press"]:
                print(f"   !! same message as '{c['name']}' - not saved")
                break
        else:
            entry = {"name": name, **entry}
            m["controls"].append(entry)
            save_mapping(m)
            print(f"   saved ({len(m['controls'])} total)\n")
    print(f"Done. Mapping in {MAPPING_FILE}.")


def cmd_export(args):
    m = load_mapping()
    out = args.out
    with open(out, "w") as f:
        f.write("name;type;press;release;id_byte;min;max;left_values;right_values;where\n")
        for c in m["controls"]:
            f.write(";".join(str(x) if x is not None else "" for x in [
                c["name"], c["type"], c.get("press"), c.get("release"),
                c.get("id_byte"), c.get("min"), c.get("max"),
                " ".join(c.get("left_values", c.get("values_seen", []))),
                " ".join(c.get("right_values", [])), c.get("where"),
            ]) + "\n")
    print(f"Wrote {len(m['controls'])} controls to {out}")


# ---------------------------------------------------------------- guided mode
# Your naming, with the label printed on the panel in brackets so you find the right key.
ROW11 = [("1", "1"), ("2", "2"), ("3", "3"), ("4", "4"), ("5", "NET 1"), ("6", "NET 2"),
         ("7", "DDR 1"), ("8", "DDR 2"), ("DDR1", "GFX"), ("DDR2", "BFR"), ("M/E1", "FX")]
ROW14 = ROW11[:10] + [("M/E1", "FX / M/E 1"), ("M/E2", "AUX OUT / M/E 2"),
                      ("BFR1", "DSK 1 / M/E 3"), ("Black", "DSK 2 / M/E 4")]

EXTRA = [
    # (name, where on the panel)
    ("SHIFT", "top middle, printed 'SHIFT'"),
    ("CTRL", "top middle, printed 'CTRL'"),
    ("MACRO", "top middle, printed 'MACRO'"),
    ("KEY TAKE", "right of KEY row, printed 'KEY TAKE'"),
    ("KEY AUTO", "right of KEY row, printed 'KEY AUTO'"),
    ("REC", "RECORD section, printed 'REC'"),
    ("STRM", "RECORD section, printed 'STRM'"),
    ("GRAB", "RECORD section, printed 'GRAB'"),
    ("ANIM ZOOM", "LIVESET section, printed 'ANIM ZOOM'"),
    ("LIVESET 5/1", "LIVESET section, printed '5/1'"),
    ("LIVESET 6/2", "LIVESET section, printed '6/2'"),
    ("LIVESET 7/3", "LIVESET section, printed '7/3'"),
    ("LIVESET 8/4", "LIVESET section, printed '8/4'"),
    ("ME DLG M/E1", "M/E DELEGATE section, printed 'M/E 1'"),
    ("ME DLG M/E2", "M/E DELEGATE section, printed 'M/E 2'"),
    ("ME DLG M/E3", "M/E DELEGATE section, printed 'M/E 3'"),
    ("ME DLG M/E4", "M/E DELEGATE section, printed 'M/E 4'"),
    ("FOLLOW PVW", "M/E DELEGATE section, printed 'FOLLOW PVW'"),
    ("MP DLG DDR1", "MEDIA PLAYERS delegate, printed 'DDR 1'"),
    ("MP DLG DDR2", "MEDIA PLAYERS delegate, printed 'DDR 2'"),
    ("MP DLG GFX", "MEDIA PLAYERS delegate, printed 'GFX'"),
    ("MP DLG SOUND", "MEDIA PLAYERS delegate, printed 'SOUND'"),
    ("MP PREV", "MEDIA PLAYERS, skip back |<"),
    ("MP STOP", "MEDIA PLAYERS, stop square"),
    ("MP PLAY", "MEDIA PLAYERS, play triangle"),
    ("MP NEXT", "MEDIA PLAYERS, skip forward >|"),
    ("PREV PRESET", "MEDIA PLAYERS, printed 'PREV PRESET'"),
    ("NEXT PRESET", "MEDIA PLAYERS, printed 'NEXT PRESET'"),
    ("LOOP", "MEDIA PLAYERS, printed 'LOOP'"),
    ("SINGLE", "MEDIA PLAYERS, printed 'SINGLE'"),
    ("AUTO PLAY", "MEDIA PLAYERS, printed 'AUTO PLAY'"),
    ("POS/SCALE", "POSITIONER, printed 'POS/SCALE'"),
    ("ROT", "POSITIONER, printed 'ROT'"),
    ("CROP", "POSITIONER, printed 'CROP'"),
    ("RESET", "POSITIONER, printed 'RESET'"),
    ("POS DLG M/E A", "POSITIONER delegate, printed 'M/E A'"),
    ("POS DLG M/E B", "POSITIONER delegate, printed 'M/E B'"),
    ("POS DLG M/E KEY", "POSITIONER delegate, printed 'M/E KEY'"),
    ("POS DLG DSK1", "POSITIONER delegate, printed 'DSK 1'"),
    ("POS DLG DSK2", "POSITIONER delegate, printed 'DSK 2'"),
    ("VIRTUAL ZOOM", "POSITIONER, printed 'VIRTUAL ZOOM'"),
    ("SHTL", "POSITIONER, printed 'SHTL'"),
    ("TR DLG BKGD", "TRANSITION delegate, printed 'BKGD'"),
    ("TR DLG DSK1", "TRANSITION delegate, printed 'DSK 1'"),
    ("TR DLG DSK2", "TRANSITION delegate, printed 'DSK 2'"),
    ("FADE", "TRANSITION, printed 'FADE'"),
    ("TRANS", "TRANSITION, printed 'TRANS'"),
    ("DSK2 TAKE", "next to T-bar, top left, printed 'DSK 2 TAKE'"),
    ("DSK2 AUTO", "next to T-bar, top right, printed 'DSK 2 AUTO'"),
    ("DSK1 TAKE", "next to T-bar, second row left (behind the T-bar), 'DSK 1 TAKE'"),
    ("DSK1 AUTO", "next to T-bar, second row right, printed 'DSK 1 AUTO'"),
    ("TAKE", "TRANSITION, big 'TAKE'"),
    ("AUTO", "TRANSITION, big 'AUTO'"),
    ("FTB", "bottom right, printed 'FTB M/E'"),
]

# Knob pushes you already told me, pre-filled so you don't have to press them again.
PRESEEDED = [
    {"name": "KNOB A PUSH", "type": "button", "press": "32E9", "release": "32F9", "section": "EXTRA"},
    {"name": "KNOB B PUSH", "type": "button", "press": "32F1", "release": "32F9", "section": "EXTRA"},
    {"name": "KNOB C PUSH", "type": "button", "press": "32B9", "release": "32F9", "section": "EXTRA"},
    {"name": "KNOB SELECT PUSH", "type": "button", "press": "4010", "release": "4090", "section": "EXTRA"},
    {"name": "KNOB RATE PUSH", "type": "button", "press": "4080", "release": "4090", "section": "EXTRA"},
]

# (name, kind, where, section)
LAYOUT = (
    [("TBAR", "fader", "the silver T-bar", "TBAR")]
    + [(n, "encoder", lbl, "ENC") for n, lbl in [
        ("ENC A", "TRANS SELECT knob (middle, left)"),
        ("ENC B", "TRANS RATE knob (middle, right)"),
        ("ENC C", "ZOOM RATE knob (LiveSet)"),
        ("ENC SELECT", "SELECT knob (Transition, bottom right)"),
        ("ENC RATE", "RATE knob (Transition, bottom right)")]]
    + [(f"KEY {n}", "button", f"top row KEY, printed '{p}'", "KEY") for n, p in ROW11]
    + [(f"A/C {n}", "button", f"row A, printed '{p}'", "A/C") for n, p in ROW11]
    + [(f"B/D {n}", "button", f"row B, printed '{p}'", "B/D") for n, p in ROW11]
    + [(f"DSK {n}", "button", f"row UTILITY, printed '{p}'", "DSK") for n, p in ROW14]
    + [(f"PGM {n}", "button", f"row PROGRAM, printed '{p}'", "PGM") for n, p in ROW14]
    + [(f"PVW {n}", "button", f"row PREVIEW, printed '{p}'", "PVW") for n, p in ROW14]
    + [(n, "button", w, "EXTRA") for n, w in EXTRA]
)


class StdinReader(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self.q = queue.Queue()

    def run(self):
        for line in sys.stdin:
            self.q.put(line.strip().lower())

    def poll(self):
        try:
            return self.q.get_nowait()
        except queue.Empty:
            return None


def cmd_guided(args):
    m = load_mapping()
    m["frame_size"] = args.size
    r = FrameReader(args.port, args.baud, args.size, args.gap, args.format)
    r.start()
    kb = StdinReader()
    kb.start()

    def analog_ids():
        return {int(c["id_byte"], 16) for c in m["controls"] if c["type"] in ("fader", "encoder")}

    def owner_of(frame_hex):
        for c in m["controls"]:
            if frame_hex == c.get("press"):
                return c["name"]
        return None

    for p in PRESEEDED:
        if not any(c["name"] == p["name"] for c in m["controls"]):
            m["controls"].append(dict(p))
    save_mapping(m)

    def wait_enter():
        while True:
            cmd = kb.poll()
            if cmd is not None:
                return cmd
            time.sleep(0.05)

    def capture_analog(prompt):
        r.drain()
        print(f"      {prompt}  ...then press Enter")
        cmd = wait_enter()
        frames = [f for _, f in r.drain() if not isinstance(f, tuple)]
        return cmd, frames

    print(f"Guided capture on {args.port} @ {args.baud}. Already done: {len(m['controls'])}.")
    print("Buttons: just press and release, it moves on by itself.")
    print("Type  s+Enter = skip   b+Enter = redo previous   q+Enter = quit (progress is saved)\n")

    i = 0
    while i < len(LAYOUT):
        name, kind, where, section = LAYOUT[i]
        if any(c["name"] == name for c in m["controls"]):
            i += 1
            continue
        print(f"[{i + 1}/{len(LAYOUT)}]  {name}   ->  {where}")

        entry = None
        if kind == "fader":
            cmd, frames = capture_analog("Move it slowly end to end, a couple of times.")
            if cmd in ("s", "q", "b"):
                pass
            elif frames:
                ids = Counter(f[0] for f in frames)
                idb = ids.most_common(1)[0][0]
                vals = [f[1] for f in frames if f[0] == idb]
                entry = {"type": "fader", "id_byte": f"{idb:02X}", "min": min(vals), "max": max(vals)}
                print(f"      id {idb:02X}, range {min(vals)}..{max(vals)} from {len(vals)} samples")
        elif kind == "encoder":
            cmd, left = capture_analog("Turn it LEFT (counter-clockwise) a few clicks.")
            if cmd not in ("s", "q", "b"):
                cmd, right = capture_analog("Now turn it RIGHT (clockwise) a few clicks.")
                if cmd not in ("s", "q", "b") and (left or right):
                    ids = Counter(f[0] for f in left + right)
                    idb = ids.most_common(1)[0][0]
                    lv = sorted({f"{f[1]:02X}" for f in left if f[0] == idb})
                    rv = sorted({f"{f[1]:02X}" for f in right if f[0] == idb})
                    entry = {"type": "encoder", "id_byte": f"{idb:02X}",
                             "left_values": lv, "right_values": rv}
                    print(f"      id {idb:02X}, left -> {' '.join(lv)} | right -> {' '.join(rv)}")
        else:
            r.drain()
            press = release = None
            cmd = None
            t_press = None
            while True:
                cmd = kb.poll()
                if cmd in ("s", "q", "b"):
                    break
                item = r.get(0.05)
                if press and not release and time.time() - t_press > 3:
                    print("      (no release message within 3 s, saving press only)")
                    break
                if not item or isinstance(item[1], tuple):
                    continue
                f = item[1]
                if f[0] in analog_ids():
                    continue  # T-bar / knob noise, ignore
                fh = hx(f)
                if not press and any(fh == c.get("release") for c in m["controls"]):
                    continue  # a late release from the previous button
                other = owner_of(fh)
                if other and not press:
                    print(f"      that's {other}, not {name}. Try again.")
                    continue
                if not press:
                    press, t_press = fh, time.time()
                    print(f"      press   {fh}")
                elif fh != press:
                    release = fh
                    print(f"      release {fh}")
                    break
            if press and cmd not in ("s", "q", "b"):
                entry = {"type": "button", "press": press, "release": release}

        if cmd == "q":
            break
        if cmd == "b":
            if i > 0:
                prev = LAYOUT[i - 1][0]
                m["controls"] = [c for c in m["controls"] if c["name"] != prev]
                save_mapping(m)
                print(f"      removed {prev}, redoing it\n")
                i -= 1
            continue
        if cmd == "s" or entry is None:
            print("      skipped\n")
            i += 1
            continue
        m["controls"].append({"name": name, "where": where, "section": section, **entry})
        save_mapping(m)
        print()
        i += 1

    done = {c["name"] for c in m["controls"]}
    missing = [n for n, _, _, _ in LAYOUT if n not in done]
    print(f"Saved {len(m['controls'])} controls to {MAPPING_FILE}.")
    if missing:
        print(f"Not captured ({len(missing)}): {', '.join(missing)}")
        print("Run guided again to fill the gaps, it skips what's already done.")
    os._exit(0)


# ---------------------------------------------------------------- main
def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="mode", required=True)
    for name in ("monitor", "learn", "guided"):
        s = sub.add_parser(name)
        s.add_argument("--port", required=True, help="COM3, /dev/ttyUSB0, ...")
        s.add_argument("--baud", type=int, default=9600)
        s.add_argument("--size", type=int, default=2, help="bytes per message (4 hex digits = 2 bytes)")
        s.add_argument("--gap", type=float, default=30, help="silence in ms that ends a burst")
        s.add_argument("--format", choices=["auto", "text", "binary"], default="auto",
                       help="text = hex sent as ASCII characters like '15F7', binary = raw bytes")
    e = sub.add_parser("export")
    e.add_argument("--out", default="controls.csv")
    args = p.parse_args()

    if args.mode != "export" and serial is None:
        sys.exit("pyserial missing: pip install pyserial")
    {"monitor": cmd_monitor, "learn": cmd_learn, "guided": cmd_guided,
     "export": cmd_export}[args.mode](args)


if __name__ == "__main__":
    main()
