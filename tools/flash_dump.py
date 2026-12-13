#!/usr/bin/env python3
"""
flash_dump.py - pull the flight log off the flight computer over USB.

Sends the firmware's U command and saves the CSV it streams back (the log
in flash if there is one, otherwise the RAM buffer) to a file that
flight_plot.m reads like an SD-card log.

  python tools/flash_dump.py --port COM7                  -> FLASH_DUMP_<date>.CSV
  python tools/flash_dump.py --port COM7 -o FLIGHT_2.CSV
  python tools/flash_dump.py --list-ports

Use this when a flight never reached the SD card (no card, or the
computer never detected touchdown). The other way to get the same data:
power the board up with an SD card in - a log not yet on a card is copied
to the next FLIGHT_XXX.CSV at boot.

Run it on the ground with the rocket safe: the flight loop is blocked
while the log streams. Opening the port can reboot some boards' firmware;
the Teensy's doesn't. A full 14 MB log is ~115,000 rows and takes a
minute or so.
"""

import argparse
import calendar
import datetime
import sys
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    sys.exit("pyserial is needed:  pip install pyserial")

BEGIN = "-----BEGIN FLIGHT CSV-----"
END = "-----END FLIGHT CSV-----"


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog=__doc__.split("\n\n", 1)[1])
    ap.add_argument("--port", help="serial port, e.g. COM7 or /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("-o", "--out", help="output CSV (default FLASH_DUMP_<date>.CSV)")
    ap.add_argument("--timeout", type=float, default=600.0,
                    help="give up after this many seconds (default 600)")
    ap.add_argument("--list-ports", action="store_true")
    args = ap.parse_args()

    if args.list_ports:
        for p in serial.tools.list_ports.comports():
            print(f"{p.device:12s} {p.description}")
        return
    if not args.port:
        ap.error("--port is required (see --list-ports)")

    out = args.out or datetime.datetime.now().strftime("FLASH_DUMP_%Y%m%d_%H%M%S.CSV")

    with serial.Serial(args.port, args.baud, timeout=1.0) as ser:
        time.sleep(0.5)
        ser.reset_input_buffer()
        ser.write(f"C{calendar.timegm(time.localtime())}\n".encode("ascii"))   # set the clock while here
        ser.write(b"U")
        ser.flush()
        print(f"Sent U on {args.port}; waiting for the log...")

        t0 = time.time()
        rows = 0
        inside = False
        with open(out, "w", newline="") as f:
            while True:
                if time.time() - t0 > args.timeout:
                    sys.exit(f"Timed out after {args.timeout:.0f} s"
                             + (f" ({rows} rows saved to {out}, incomplete)." if inside else
                                " - no log started. Is the flight firmware running on that port?"))
                raw = ser.readline()
                if not raw:
                    continue
                line = raw.decode("ascii", errors="replace").rstrip("\r\n")
                if not inside:
                    if line == BEGIN:
                        inside = True
                    elif line.startswith("[LOGGER]") or line.startswith("[CLOCK]"):
                        print(line)          # which source it's streaming, warnings
                    continue
                if line == END:
                    break
                if line.startswith("$TLM") or line.startswith("["):
                    continue                 # telemetry or console lines mixed in
                f.write(line + "\n")
                if not line.startswith("timestamp_ms"):
                    rows += 1
                    if rows % 5000 == 0:
                        print(f"  {rows} rows...")

    print(f"Saved {rows} rows to {out}")
    if rows == 0:
        print("The log was empty.")


if __name__ == "__main__":
    main()
