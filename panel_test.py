#!/usr/bin/env python3
"""
panel_test.py - test every button and LED on the TriCaster XD460 panel.

Uses the same handshake as vmix_bridge.py. No vMix needed.

Menu:
  1  All LEDs on       (spot dead LEDs at a glance)
  2  All LEDs off
  3  LED walk          lights one LED at a time, you say what lit. Covers all
                       8 bits of every group, including the ones we don't know yet.
  4  Button test       press any button: its LED toggles and its name is printed.
                       Unknown codes are printed too (find the 14 missing buttons).
  5  Group 16/17 test  try the two mystery control groups from the handshake (Will be removed soon, mismatch ion panel types)
  6  Raw view          shows every message exactly as it arrives (for the joystick)
  q  Quit

Everything you report is saved to panel_test_results.csv.

Run:  python panel_test.py --port /dev/ttyUSB0      (or COM3 on Windows)
"""
import argparse
import csv
import json
import os
import time

from vmix_bridge import Panel

GROUPS = [0x10, 0x11, 0x12, 0x13, 0x14, 0x15,
          0x30, 0x31, 0x32, 0x33, 0x34, 0x35,
          0x40, 0x41, 0x42, 0x43, 0x44, 0x45]
RESULTS = "panel_test_results.csv"

# LEDs we found in the TriCaster capture that aren't buttons in mapping.json yet
EXTRA_NAMES = {(0x40, 1): "T-bar end LED (00 end)", (0x40, 0): "T-bar end LED (FF end)"}


def load_names(path):
    names, idle = {}, {}
    with open(path) as f:
        for c in json.load(f)["controls"]:
            if c["type"] != "button":
                continue
            p, r = int(c["press"], 16), int(c["release"], 16)
            g, bit = p >> 8, ((p ^ r) & 0xFF).bit_length() - 1
            names[(g, bit)] = c["name"] + ("" if c.get("led", True) else " (no LED)")
            idle[g] = r
    names.update({k: v for k, v in EXTRA_NAMES.items() if k not in names})
    return names, idle


def save(rows):
    new = not os.path.exists(RESULTS)
    with open(RESULTS, "a", newline="") as f:
        w = csv.writer(f, delimiter=";")
        if new:
            w.writerow(["time", "test", "code", "group", "bit", "expected", "result"])
        for r in rows:
            w.writerow([time.strftime("%H:%M:%S")] + r)


def all_leds(panel, on):
    for g in GROUPS:
        panel.set_group(g, 0x00 if on else 0xFF, force=True)


def led_walk(panel, names):
    steps = [(g, b) for g in GROUPS for b in range(8)]
    unknown = [st for st in steps if st not in names]
    pick = input(f"a = all {len(steps)} LEDs, u = only the {len(unknown)} unknown ones [a]: ").strip().lower()
    if pick == "u":
        steps = unknown
    print("\nOne LED at a time. After each:")
    print("  Enter      = the expected LED lit (or, for unknown ones: nothing to add)")
    print("  n          = nothing lit")
    print("  any text   = what actually lit, e.g. 'KEY TAKE' or 'PGM 3 instead'")
    print("  b = back one step, q = stop\n")
    rows, i = [], 0
    while i < len(steps):
        g, b = steps[i]
        for other in GROUPS:
            panel.set_group(other, 0xFF)      # only sends groups that actually change
        value = 0xFF & ~(1 << b)
        panel.set_group(g, value, force=True)
        known = names.get((g, b))
        label = known if known else "UNKNOWN - please tell me what lit"
        ans = input(f"[{i + 1:3}/{len(steps)}] {g:02X}{value:02X}  group {g:02X} bit {b}  ->  {label} : ").strip()
        if ans.lower() == "q":
            break
        if ans.lower() == "b":
            i = max(0, i - 1)
            if rows:
                rows.pop()
            continue
        if ans == "":
            result = "ok" if known else "nothing reported"
        elif ans.lower() == "n":
            result = "NOTHING LIT"
        else:
            result = ans
        rows.append(["led walk", f"{g:02X}{value:02X}", f"{g:02X}", b, known or "", result])
        i += 1
    all_leds(panel, False)
    save(rows)
    dead = [r for r in rows if r[-1] == "NOTHING LIT" and r[4]]
    found = [r for r in rows if not r[4] and r[-1] not in ("nothing reported", "NOTHING LIT")]
    print(f"\nSaved {len(rows)} results. Dead LEDs: {len(dead)}. Newly identified: {len(found)}.")
    for r in dead:
        print(f"   dead: {r[4]}  ({r[1]})")
    for r in found:
        print(f"   new:  group {r[2]} bit {r[3]} = {r[5]}")


def button_test(panel, names, idle):
    print("\nPress buttons. Each press toggles its LED and prints its name.")
    print("Unknown codes are printed with group and bit. Ctrl+C to go back to the menu.\n")
    state = dict(idle)
    lit = {g: 0xFF for g in GROUPS}
    seen, rows = set(), []
    all_leds(panel, False)
    try:
        while True:
            msg = panel.readline()
            if len(msg) != 4:
                continue
            try:
                g, val = int(msg[:2], 16), int(msg[2:], 16)
            except ValueError:
                continue
            if g in (0x80, 0x36, 0x37, 0x38, 0x46, 0x47):
                continue                    # T-bar and knob turns, not buttons
            prev = state.get(g, 0xFF)
            state[g] = val
            pressed = prev & ~val & 0xFF    # bits that went 1 -> 0
            for b in range(8):
                if not pressed & (1 << b):
                    continue
                name = names.get((g, b))
                if g in lit:
                    lit[g] ^= (1 << b)
                    panel.set_group(g, lit[g], force=True)
                led = "LED on" if g in lit and not lit[g] & (1 << b) else "LED off"
                if name:
                    print(f"   {msg}  {name:<18} {led}")
                else:
                    print(f"   {msg}  NEW BUTTON: group {g:02X} bit {b}   {led}")
                if (g, b) not in seen:
                    seen.add((g, b))
                    rows.append(["button", msg, f"{g:02X}", b, name or "", "pressed" if name else "NEW"])
    except KeyboardInterrupt:
        pass
    all_leds(panel, False)
    save(rows)
    new = [r for r in rows if r[-1] == "NEW"]
    print(f"\n{len(seen)} different buttons pressed, {len(new)} new ones. Saved to {RESULTS}.")


def mystery_groups(panel):
    print("\nThe handshake sends 1701 and 1600, shutdown sends 1700 and 16FF.")
    print("This tries other values with all LEDs on, so you can see what changes")
    print("(brightness? everything off? blinking?). Describe it, or Enter = no change.\n")
    all_leds(panel, True)
    rows = []
    tests = ["1700", "1701", "1600", "1640", "1680", "16C0", "16FF", "1600", "1702", "1703", "1701"]
    for code in tests:
        panel.send(code)
        ans = input(f"   sent {code} : ").strip()
        if ans.lower() == "q":
            break
        rows.append(["group 16/17", code, code[:2], "", "", ans or "no change"])
    panel.send("1701")
    panel.send("1600")
    all_leds(panel, False)
    save(rows)


def raw_view(panel):
    print("\nRaw view: every message exactly as received, with its length.")
    print("Move the joystick slowly: centre, then full left, right, up, down,")
    print("then twist it (if it twists) and press the top button. Ctrl+C to stop.\n")
    rows, last = [], None
    with open("joystick_raw.txt", "a") as log:
        log.write(f"=== {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
        try:
            while True:
                while b"\r" not in panel.rxbuf:
                    data = panel.ser.read(64)
                    if data:
                        panel.rxbuf += data
                line, panel.rxbuf = panel.rxbuf.split(b"\r", 1)
                if not line:
                    continue                      # heartbeat
                text = line.decode("latin1", "replace")
                if text == last:
                    continue                      # don't flood with repeats
                last = text
                stamp = time.strftime("%H:%M:%S")
                print(f"   {stamp}  {text!r:<24} len {len(text)}   hex bytes: {line.hex(' ').upper()}")
                log.write(f"{stamp}\t{text!r}\t{len(text)}\t{line.hex(' ').upper()}\n")
        except KeyboardInterrupt:
            pass
    print("\nSaved to joystick_raw.txt - send me that file.")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--mapping", default="mapping.json")
    args = ap.parse_args()

    names, idle = load_names(args.mapping)
    panel = Panel(args.port)
    panel.handshake(GROUPS)
    print("Panel ready.")
    try:
        while True:
            print("\n1 all on   2 all off   3 LED walk   4 button test   5 group 16/17   6 raw view   q quit")
            choice = input("> ").strip().lower()
            if choice == "1":
                all_leds(panel, True)
            elif choice == "2":
                all_leds(panel, False)
            elif choice == "3":
                led_walk(panel, names)
            elif choice == "4":
                button_test(panel, names, idle)
            elif choice == "5":
                mystery_groups(panel)
            elif choice == "6":
                raw_view(panel)
            elif choice in ("q", "quit"):
                break
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        panel.shutdown(GROUPS)
        print(f"Bye. Results are in {RESULTS}.")


if __name__ == "__main__":
    main()
