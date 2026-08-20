#!/usr/bin/env python3
"""Capture the CDC-NCM interrupt endpoint alongside SET_INTERFACE.

The failure is the host activating the data interface and then reverting it to
alt setting 0. What decides that is what the device says on the notification
endpoint in between, so this keeps SETUP transfers and IN traffic on the
interrupt endpoint on one timeline and drops the bulk NAK storm.
"""
import sys, os, time

sys.path.insert(0, os.path.expanduser("~/Downloads/beagle-api-macos-arm64-v6.00/python"))
from beagle_py import *  # noqa: F403

PID_SETUP, PID_IN, PID_DATA0, PID_DATA1 = 0x2d, 0x69, 0xc3, 0x4b
HANDSHAKE = {0xd2: "ACK", 0x5a: "NAK", 0x1e: "STALL", 0x96: "NYET"}
NOTIFY = {0x00: "NETWORK_CONNECTION", 0x2a: "CONNECTION_SPEED_CHANGE"}


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 45.0
    out = open(sys.argv[2], "w") if len(sys.argv) > 2 else sys.stdout

    bg = bg_open(0)
    if bg <= 0:
        sys.exit("could not open Beagle: %s" % bg_status_string(bg))
    khz = bg_samplerate(bg, 0)
    bg_latency(bg, 100)
    bg_timeout(bg, 500)
    bg_usb2_capture_config(bg, BG_USB2_CAPTURE_REALTIME)
    bg_usb2_target_config(bg, BG_USB2_AUTO_SPEED_DETECT)
    bg_enable(bg, BG_PROTOCOL_USB)

    t0 = None
    last_reset = [-1e9]
    pending_ep = None       # endpoint addressed by the IN token just seen
    pending_setup = None
    data = array_u08(1024)
    deadline = time.time() + seconds
    print("# time_ms   what", file=out)
    try:
        while time.time() < deadline:
            (length, status, events, t_sop, t_dur, t_off, pkt) = bg_usb2_read(bg, data)
            if length < 0:
                continue
            if status & BG_READ_USB_END_OF_CAPTURE:
                break
            t_ns = (t_sop * 1000) // (khz // 1000)
            if t0 is None:
                t0 = t_ns
            ms = (t_ns - t0) / 1e6

            if events & BG_EVENT_USB_TARGET_DISCONNECT:
                print("%10.3f  [TARGET_DISCONNECT]" % ms, file=out)
            # Resets delimit one attach from the next, but a single reset is
            # reported many times over as SE0 is held, so only the first of a
            # burst is printed.
            if events & BG_EVENT_USB_RESET:
                if ms - last_reset[0] > 200.0:
                    print("%10.3f  ===== RESET (new attach) =====" % ms, file=out)
                last_reset[0] = ms

            if length == 0:
                continue
            pid = pkt[0]

            if pid == PID_SETUP:
                pending_setup = "token"
                pending_ep = None
            elif pid == PID_IN and length >= 3:
                # token bytes: addr = pkt[1] & 0x7f, ep = (pkt[2] & 0x07) << 1 | pkt[1] >> 7
                pending_ep = ((pkt[2] & 0x07) << 1) | (pkt[1] >> 7)
            elif pid in (PID_DATA0, PID_DATA1):
                body = list(pkt[1:max(1, length - 2)])
                if pending_setup == "token" and len(body) >= 8:
                    if body[1] == 0x0b:
                        print("%10.3f  SET_INTERFACE iface=%d alt=%d"
                              % (ms, body[4] | (body[5] << 8), body[2] | (body[3] << 8)), file=out)
                    elif body[1] == 0x09:
                        print("%10.3f  SET_CONFIGURATION %d" % (ms, body[2]), file=out)
                    pending_setup = None
                elif pending_ep == 1 and body:
                    name = NOTIFY.get(body[1], "0x%02x" % body[1]) if len(body) > 1 else "?"
                    print("%10.3f  NOTIFY %s %s" % (ms, name, body), file=out)
            elif pid in HANDSHAKE and pending_ep == 1:
                # Every poll, NAKs included: the interval between them is the
                # host's interpretation of bInterval, which is the thing under
                # investigation.
                print("%10.3f    ep1 IN -> %s" % (ms, HANDSHAKE[pid]), file=out)
                pending_ep = None
    finally:
        bg_disable(bg)
        bg_close(bg)
        if out is not sys.stdout:
            out.close()


if __name__ == "__main__":
    main()
