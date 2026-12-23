#!/usr/bin/env python3
"""
set_clock.py - set the flight computer's clock from this PC over USB.

The clock dates the files written to the SD card (FLIGHT_XXX.CSV / .LOG)
and the lines in the .LOG. Sends C<local time as Unix-style seconds>.

  python tools/set_clock.py --port COM7

Do it before heading out, or at the pad with the laptop. The clock keeps
time while the board is powered; it survives power-off only with a coin
cell on the Teensy's VBAT pad. A log in flash keeps the time it started,
so a copy made at a later boot still gets the flight's date.

flash_dump.py and flight_live.py set the clock too when they connect.
"""

import argparse
import calendar
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial is needed:  pip install pyserial")


def clock_command():
    """The C command for this PC's local time (the SD card's dates are local)."""
    return f"C{calendar.timegm(time.localtime())}\n".encode("ascii")


def set_clock(ser, wait_s=1.0):
    """Send the clock and return the firmware's [CLOCK] reply, or None."""
    ser.write(clock_command())
    ser.flush()
    t0 = time.time()
    while time.time() - t0 < wait_s:
        line = ser.readline().decode("ascii", errors="replace").strip()
        if line.startswith("[CLOCK]"):
            return line
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--port", required=True, help="serial port, e.g. COM7 or /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    args = ap.parse_args()

    with serial.Serial(args.port, args.baud, timeout=0.2) as ser:
        time.sleep(0.5)
        ser.reset_input_buffer()
        reply = set_clock(ser)
    print(reply or "No reply - is the flight firmware running on that port?")


if __name__ == "__main__":
    main()
