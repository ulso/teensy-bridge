#!/usr/bin/env python3
"""Decode a USB device-side enumeration with a Beagle 480.

Prints bus events (connect, reset, chirp, speed detection, suspend) and
control transfers on one timeline. That combination is what tells you where an
enumeration goes wrong: the events show whether the device even reached high
speed, and the transfers show what the host then asked for and how the device
answered.

Repeated events are collapsed. A real USB reset holds SE0 for tens of
milliseconds and the analyzer reports that condition many times over; printing
each one buries everything else, and clearing decoder state on each one means
no transfer ever survives to be decoded.

Usage: capture_enum.py [seconds] [outfile]
"""
import sys, os, time

sys.path.insert(0, os.path.expanduser("~/Downloads/beagle-api-macos-arm64-v6.00/python"))
from beagle_py import *  # noqa: F403
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from capture_control import decode_setup, HANDSHAKE, PID_SETUP, PID_DATA0, PID_DATA1

EVENTS = [
    (BG_EVENT_USB_HOST_DISCONNECT, "HOST_DISCONNECT"),
    (BG_EVENT_USB_TARGET_DISCONNECT, "TARGET_DISCONNECT"),
    (BG_EVENT_USB_HOST_CONNECT, "HOST_CONNECT"),
    (BG_EVENT_USB_TARGET_CONNECT, "TARGET_CONNECT"),
    (BG_EVENT_USB_RESET, "RESET"),
    (BG_EVENT_USB_CHIRP_J, "CHIRP_J"),
    (BG_EVENT_USB_CHIRP_K, "CHIRP_K"),
    (BG_EVENT_USB_SPEED_UNKNOWN, "SPEED_UNKNOWN"),
    (BG_EVENT_USB_LOW_SPEED, "LOW_SPEED"),
    (BG_EVENT_USB_FULL_SPEED, "FULL_SPEED"),
    (BG_EVENT_USB_HIGH_SPEED, "HIGH_SPEED"),
    (BG_EVENT_USB_SUSPEND, "SUSPEND"),
    (BG_EVENT_USB_RESUME, "RESUME"),
]

# Events repeating within this window are counted, not reprinted.
COLLAPSE_MS = 40.0


def event_names(events):
    return [name for bit, name in EVENTS if events & bit]


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
    outfile = sys.argv[2] if len(sys.argv) > 2 else None

    bg = bg_open(0)
    if bg <= 0:
        sys.exit("could not open Beagle: %s" % bg_status_string(bg))

    samplerate_khz = bg_samplerate(bg, 0)
    bg_latency(bg, 100)
    bg_timeout(bg, 500)
    bg_usb2_capture_config(bg, BG_USB2_CAPTURE_REALTIME)
    bg_usb2_target_config(bg, BG_USB2_AUTO_SPEED_DETECT)
    bg_usb_configure(bg, BG_USB_CAPTURE_USB2, BG_USB_TRIGGER_MODE_IMMEDIATE)
    bg_usb2_hw_filter_config(bg, BG_USB2_HW_FILTER_PID_SOF)

    if bg_enable(bg, BG_PROTOCOL_USB) != BG_OK:
        sys.exit("could not enable USB capture")

    out = open(outfile, "w") if outfile else sys.stdout

    def emit(s):
        out.write(s + "\n")
        out.flush()

    emit("# Unplug and replug the target cable now (%.0fs window)." % seconds)
    emit("# time_ms   event / request                                  result")

    data = array_u08(1024)
    deadline = time.time() + seconds
    pending = None
    t0 = None
    last_event = (None, -1e9)   # (names tuple, time) for collapsing
    repeat = 0
    counts = {"pkt": 0, "setup": 0, "stall": 0, "nak": 0, "reset": 0}

    def flush_repeat():
        nonlocal repeat
        if repeat:
            emit("%10s  ... x%d more" % ("", repeat))
            repeat = 0

    try:
        while time.time() < deadline:
            (length, status, events, t_sop, t_dur, t_off, pkt) = bg_usb2_read(bg, data)
            if length < 0:
                continue
            if status & BG_READ_USB_END_OF_CAPTURE:
                break

            t_ns = (t_sop * 1000) // (samplerate_khz // 1000)
            if t0 is None:
                t0 = t_ns
            t_ms = (t_ns - t0) / 1e6

            names = event_names(events)
            if names:
                if events & BG_EVENT_USB_RESET:
                    counts["reset"] += 1
                key = tuple(names)
                if key == last_event[0] and (t_ms - last_event[1]) < COLLAPSE_MS:
                    repeat += 1
                    last_event = (key, t_ms)
                else:
                    flush_repeat()
                    emit("%10.3f  [%s]" % (t_ms, " ".join(names)))
                    last_event = (key, t_ms)
                # Deliberately does NOT reset `pending`: a long reset reports
                # repeatedly and would otherwise discard a transfer mid-decode.

            if length == 0:
                continue
            counts["pkt"] += 1
            pid = pkt[0]

            if pid == PID_SETUP:
                counts["setup"] += 1
                pending = ("token", t_ms)
            elif pid in (PID_DATA0, PID_DATA1) and pending and pending[0] == "token":
                body = list(pkt[1:max(1, length - 2)])
                pending = ("handshake", pending[1], decode_setup(body))
            elif pid in HANDSHAKE and pending and pending[0] == "handshake":
                flush_repeat()
                emit("%10.3f  %s  -> %s" % (pending[1], pending[2], HANDSHAKE[pid]))
                pending = None
            if pid == 0x1e:
                counts["stall"] += 1
            elif pid == 0x5a:
                counts["nak"] += 1
    finally:
        flush_repeat()
        bg_disable(bg)
        bg_close(bg)
        emit("# %d packets, %d SETUPs, %d reset events, %d STALLs, %d NAKs"
             % (counts["pkt"], counts["setup"], counts["reset"],
                counts["stall"], counts["nak"]))
        if outfile:
            out.close()


if __name__ == "__main__":
    main()
