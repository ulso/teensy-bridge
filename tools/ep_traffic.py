#!/usr/bin/env python3
"""Summarise per-endpoint traffic on the target bus.

Answers a question the control-transfer decoder cannot: after enumeration,
does the device ever return DATA on an endpoint, or does it only NAK? For
CDC-NCM the interrupt endpoint carries the NETWORK_CONNECTION notification
that declares the link up, and a stream of pure NAKs there means the device
never sent it.
"""
import sys, os, time, collections

sys.path.insert(0, os.path.expanduser("~/Downloads/beagle-api-macos-arm64-v6.00/python"))
from beagle_py import *  # noqa: F403

TOKEN = {0x69: "IN", 0xe1: "OUT", 0x2d: "SETUP"}
DATA = {0xc3: "DATA0", 0x4b: "DATA1"}
HS = {0xd2: "ACK", 0x5a: "NAK", 0x1e: "STALL", 0x96: "NYET"}


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0

    bg = bg_open(0)
    bg_latency(bg, 100)
    bg_timeout(bg, 500)
    bg_usb2_capture_config(bg, BG_USB2_CAPTURE_REALTIME)
    bg_usb2_target_config(bg, BG_USB2_AUTO_SPEED_DETECT)
    bg_usb_configure(bg, BG_USB_CAPTURE_USB2, BG_USB_TRIGGER_MODE_IMMEDIATE)
    bg_usb2_hw_filter_config(bg, BG_USB2_HW_FILTER_PID_SOF)
    assert bg_enable(bg, BG_PROTOCOL_USB) == BG_OK

    data = array_u08(1024)
    stats = collections.defaultdict(collections.Counter)
    payloads = collections.defaultdict(list)
    cur = None
    end = time.time() + seconds

    while time.time() < end:
        (ln, st, ev, tsop, tdur, toff, pkt) = bg_usb2_read(bg, data)
        if st & BG_READ_USB_END_OF_CAPTURE:
            break
        if ln <= 0:
            continue
        pid = pkt[0]

        if pid in TOKEN and ln >= 3:
            addr = pkt[1] & 0x7f
            endp = ((pkt[1] >> 7) | (pkt[2] << 1)) & 0xf
            cur = (addr, endp, TOKEN[pid])
            stats[cur][TOKEN[pid]] += 1
        elif pid in DATA and cur:
            stats[cur]["DATA"] += 1
            body = list(pkt[1:max(1, ln - 2)])
            # Keep a couple of samples per endpoint; the payload is what tells
            # a notification apart from ordinary data.
            if len(payloads[cur]) < 3 and body:
                payloads[cur].append(body[:12])
        elif pid in HS and cur:
            stats[cur][HS[pid]] += 1

    bg_disable(bg)
    bg_close(bg)

    print("per-endpoint traffic over %.0fs:" % seconds)
    for key in sorted(stats, key=lambda k: -sum(stats[k].values())):
        addr, endp, tok = key
        c = stats[key]
        print("  addr=%-3d ep=%-2d %-5s  %s" % (
            addr, endp, tok,
            "  ".join("%s=%d" % (k, v) for k, v in sorted(c.items()))))
        for p in payloads.get(key, []):
            print("        payload: %s" % " ".join("%02x" % b for b in p))


if __name__ == "__main__":
    main()
