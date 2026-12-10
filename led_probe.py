#!/usr/bin/env python3
"""
led_probe.py - find out how to switch the LEDs on the TriCaster control surface.

Opens the serial port, prints everything the panel sends, and lets you send test
messages and write down what lit up. Every send and every note is logged to
led_log.txt, so nothing you discover gets lost.

Commands at the  >  prompt:
  11FE             send this message (as text-hex by default, like the panel speaks)
  walk 11          try all 16 single-bit patterns for group 11, one by one.
                   After each one, type what you see (e.g. "PGM 1 lit") or just Enter.
  sweep 00 FF      auto-send every group from 00 to FF with value 00, then FF,
                   one every 0.5 s. Press Enter the moment something lights up,
                   q + Enter to stop.
  term none|cr|lf|crlf    line ending after each message (default none)
  fmt text|binary         send '11FE' as 4 ASCII chars (text) or as 2 bytes (binary)
  delay 0.5               sweep speed in seconds
  note <text>             write a note to the log
  quit

Run:  python led_probe.py --port /dev/ttyUSB0 --baud 9600
"""
import argparse
import queue
import sys
import threading
import time

import serial

LOG = "led_log.txt"
TERMS = {"none": b"", "cr": b"\r", "lf": b"\n", "crlf": b"\r\n"}


class Probe:
    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.fmt = "text"
        self.term = "none"
        self.delay = 0.5
        self.log = open(LOG, "a", buffering=1)
        self.write_log(f"=== session {time.strftime('%Y-%m-%d %H:%M:%S')} on {port} @ {baud}")
        threading.Thread(target=self.reader, daemon=True).start()

    def write_log(self, line):
        self.log.write(line + "\n")

    def reader(self):
        """Print whatever the panel sends back (button presses, maybe acknowledgements)."""
        buf, last = b"", time.time()
        while True:
            data = self.ser.read(256)
            if data:
                buf += data
                last = time.time()
            elif buf and time.time() - last > 0.05:
                shown = "".join(chr(c) if 32 <= c < 127 else "." for c in buf)
                print(f"\n   <- panel: {buf.hex(' ').upper()}   '{shown}'")
                self.write_log(f"RX {buf.hex(' ').upper()} '{shown}'")
                buf = b""

    def send(self, hexstr, quiet=False):
        hexstr = hexstr.strip().upper()
        try:
            raw = bytes.fromhex(hexstr)
        except ValueError:
            print("   not valid hex")
            return False
        payload = (hexstr.encode() if self.fmt == "text" else raw) + TERMS[self.term]
        self.ser.write(payload)
        self.write_log(f"TX {hexstr} ({self.fmt}, term={self.term})")
        if not quiet:
            print(f"   -> sent {hexstr}  [{self.fmt}, end={self.term}]")
        return True

    def walk(self, group):
        patterns = [1 << b for b in range(8)] + [0xFF ^ (1 << b) for b in range(8)] + [0x00, 0xFF]
        print(f"   walking group {group}: type what lit up, Enter = nothing, q = stop")
        for v in patterns:
            code = f"{group}{v:02X}"
            self.send(code, quiet=True)
            answer = input(f"   {code}  -> ").strip()
            if answer.lower() == "q":
                break
            if answer:
                self.write_log(f"RESULT {code}: {answer}")

    def sweep(self, start, end):
        stop = threading.Event()
        sent = []

        def run():
            for value in ("00", "FF"):
                for g in range(start, end + 1):
                    if stop.is_set():
                        return
                    code = f"{g:02X}{value}"
                    self.send(code, quiet=True)
                    sent.append(code)
                    print(f"\r   sweeping: {code}   ", end="", flush=True)
                    time.sleep(self.delay)
            print("\n   sweep finished, press Enter")
            stop.set()

        print("   Enter = something changed, q + Enter = stop")
        t = threading.Thread(target=run, daemon=True)
        t.start()
        while not stop.is_set():
            k = input()
            if k.strip().lower() == "q":
                stop.set()
                break
            if stop.is_set():
                break
            recent = sent[-4:]
            print(f"\n   marked! last codes sent: {' '.join(recent)}  (one of these did it)")
            self.write_log(f"MARK during sweep, last sent: {' '.join(recent)}")
        t.join(timeout=1)

    def repl(self):
        print(__doc__.split("Run:")[0])
        while True:
            try:
                line = input(" > ").strip()
            except (EOFError, KeyboardInterrupt):
                break
            if not line:
                continue
            cmd, *rest = line.split()
            cmd = cmd.lower()
            if cmd in ("quit", "exit", "q"):
                break
            elif cmd == "walk" and rest:
                self.walk(rest[0].upper())
            elif cmd == "sweep":
                a = int(rest[0], 16) if rest else 0
                b = int(rest[1], 16) if len(rest) > 1 else 0xFF
                self.sweep(a, b)
            elif cmd == "term" and rest and rest[0] in TERMS:
                self.term = rest[0]
                print(f"   line ending: {self.term}")
            elif cmd == "fmt" and rest and rest[0] in ("text", "binary"):
                self.fmt = rest[0]
                print(f"   format: {self.fmt}")
            elif cmd == "delay" and rest:
                self.delay = float(rest[0])
            elif cmd == "note":
                self.write_log("NOTE " + " ".join(rest))
            else:
                self.send(line.replace(" ", ""))
        print(f"Log saved in {LOG}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=9600)
    a = ap.parse_args()
    Probe(a.port, a.baud).repl()
