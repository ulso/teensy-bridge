#!/usr/bin/env python3
"""Drop the board into HalfKay over the log UART, so flashing needs no button.

The firmware's serial command task accepts 'b'. It only starts shortly into
each boot, and this board is often in a reboot loop when it needs reflashing,
so the byte is sent repeatedly until HalfKay appears.

Run this BEFORE the loader, never alongside it. A sender still running when
the freshly programmed firmware boots will send it straight back into the
bootloader, which looks exactly like a board that failed to start.

Usage: enter_bootloader.py [port] [seconds]
"""
import sys, time, subprocess, serial

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/cu.usbserial-A600eEGJ"
seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 20.0

def in_halfkay():
    """Whether the bootloader has taken over the USB port."""
    out = subprocess.run(["ioreg", "-p", "IOUSB", "-w0", "-l"],
                         capture_output=True, text=True).stdout
    return "HalfKay" in out


with serial.Serial(port, 1000000, timeout=0.1) as s:
    deadline = time.time() + seconds
    while time.time() < deadline:
        if in_halfkay():
            print("HalfKay is up; stopping so the next boot is left alone")
            break
        s.write(b"b")
        s.flush()
        time.sleep(0.25)
    else:
        print("gave up after %.0fs without seeing HalfKay" % seconds)
