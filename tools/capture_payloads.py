#!/usr/bin/env python3
"""Record the *bytes* returned by control IN transfers, per attach.

The request sequence is identical whether the link comes up or not, and every
transfer is ACKed, so the handshake view has nothing left to show. What it
does not show is the data: a response carrying stale or truncated content is
acknowledged exactly like a correct one.

Groups payloads by attach and reports, per request, whether every attach
returned the same bytes -- so an intermittently wrong answer stands out
without knowing in advance which request to distrust.

Usage: capture_payloads.py [seconds] [outfile]
"""
import sys, os, time
from collections import defaultdict

sys.path.insert(0, os.path.expanduser("~/Downloads/beagle-api-macos-arm64-v6.00/python"))
from beagle_py import *  # noqa: F403

PID_SETUP, PID_IN, PID_OUT, PID_DATA0, PID_DATA1 = 0x2d, 0x69, 0xe1, 0xc3, 0x4b
HANDSHAKE = {0xd2: "ACK", 0x5a: "NAK", 0x1e: "STALL", 0x96: "NYET"}

REQ = {
    (0x80, 6): "GET_DESCRIPTOR", (0x00, 5): "SET_ADDRESS",
    (0x00, 9): "SET_CONFIGURATION", (0x01, 11): "SET_INTERFACE",
    (0xa1, 0x80): "GET_NTB_PARAMETERS",
}


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 300.0
    out = open(sys.argv[2], "w") if len(sys.argv) > 2 else sys.stdout

    bg = bg_open(0)
    if bg <= 0:
        sys.exit("could not open Beagle: %s" % bg_status_string(bg))
    khz = bg_samplerate(bg, 0)
    bg_latency(bg, 200)
    bg_timeout(bg, 500)
    bg_usb2_capture_config(bg, BG_USB2_CAPTURE_REALTIME)
    bg_usb2_target_config(bg, BG_USB2_AUTO_SPEED_DETECT)
    bg_enable(bg, BG_PROTOCOL_USB)

    data = array_u08(1024)
    t0 = None
    attach = -1
    last_reset = -1e9
    setup = None          # (label, is_in)
    payload = bytearray()
    # attach index -> {label: bytes}
    seen = defaultdict(dict)
    order = []
    reverted = set()
    deadline = time.time() + seconds

    def finish():
        if setup and setup[1] and payload:
            seen[attach].setdefault(setup[0], bytes(payload))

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

            if events & BG_EVENT_USB_RESET:
                if ms - last_reset > 300:
                    finish()
                    attach += 1
                    order.append(attach)
                    setup, payload = None, bytearray()
                last_reset = ms
            if length == 0:
                continue
            pid = pkt[0]

            if pid == PID_SETUP:
                finish()
                setup, payload = ("pending", None), bytearray()
            elif pid in (PID_DATA0, PID_DATA1):
                body = bytes(pkt[1:max(1, length - 2)])
                if setup and setup[0] == "pending" and len(body) >= 8:
                    bm, br = body[0], body[1]
                    name = REQ.get((bm, br), "req%02x_%02x" % (bm, br))
                    val = body[2] | (body[3] << 8)
                    # The requested length belongs in the key. The host reads
                    # the configuration descriptor twice -- nine bytes to learn
                    # its length, then all 94 -- and keying on the request
                    # alone kept only the first, which quietly excluded the
                    # largest and most interesting response from the
                    # comparison.
                    wlen = body[6] | (body[7] << 8)
                    label = "%s(v=%04x,len=%d)" % (name, val, wlen)
                    if name == "SET_INTERFACE":
                        if val == 0 and attach >= 0:
                            reverted.add(attach)
                        setup = (label, False)
                    else:
                        setup = (label, bool(bm & 0x80))
                elif setup and setup[1]:
                    payload += body
            elif pid in HANDSHAKE:
                pass
    finally:
        finish()
        bg_disable(bg)
        bg_close(bg)

    ok = [a for a in order if a not in reverted and seen.get(a)]
    bad = [a for a in order if a in reverted and seen.get(a)]
    print("attaches with payloads: %d  (succeeded %d, reverted %d)\n"
          % (len(ok) + len(bad), len(ok), len(bad)), file=out)

    labels = sorted({l for a in seen for l in seen[a]})
    for label in labels:
        variants = defaultdict(list)
        for a in ok + bad:
            if label in seen[a]:
                variants[seen[a][label]].append("R" if a in reverted else "ok")
        if not variants:
            continue
        if len(variants) == 1:
            (body, who), = variants.items()
            print("%-34s identical across %d attaches (%d bytes)"
                  % (label, len(who), len(body)), file=out)
        else:
            print("%-34s *** %d DIFFERENT payloads ***" % (label, len(variants)), file=out)
            for body, who in variants.items():
                print("      %-3d attaches (%s) : %s"
                      % (len(who), "".join(sorted(set(who))), body.hex()[:120]), file=out)
    if out is not sys.stdout:
        out.close()


if __name__ == "__main__":
    main()
