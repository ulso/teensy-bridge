#!/usr/bin/env python3
"""Captures a USB bring-up with a Beagle USB 480 and prints the control flow.

Built to answer one question: what does a CDC-NCM device that macOS accepts
every time actually do, and how does ours differ? A Pluto+ presents an NCM
gadget from Linux, so it is a reference implementation sitting on the bench.

Prints SETUP transactions decoded, plus whether each was answered or stalled,
and the data on interrupt IN endpoints -- which is where NCM's notifications
live. That is enough to diff two devices against each other.
"""

import sys, os, time, argparse

sys.path.insert(0, os.path.expanduser("~/Downloads/beagle-api-macos-arm64-v6.00/python"))
from beagle_py import *  # noqa: F403,F401

PID = {0x2D: "SETUP", 0x69: "IN", 0xE1: "OUT", 0xC3: "DATA0", 0x4B: "DATA1",
       0x87: "DATA2", 0x0F: "MDATA", 0xD2: "ACK", 0x5A: "NAK", 0x1E: "STALL",
       0x96: "NYET", 0xA5: "SOF", 0x3C: "PRE", 0x78: "SPLIT", 0xB4: "PING"}

REQ_STD = {0: "GET_STATUS", 1: "CLEAR_FEATURE", 3: "SET_FEATURE", 5: "SET_ADDRESS",
           6: "GET_DESCRIPTOR", 7: "SET_DESCRIPTOR", 8: "GET_CONFIGURATION",
           9: "SET_CONFIGURATION", 10: "GET_INTERFACE", 11: "SET_INTERFACE"}
REQ_NCM = {0x00: "SEND_ENCAPSULATED", 0x40: "SET_ETH_MULTICAST",
           0x43: "SET_ETH_PACKET_FILTER", 0x44: "GET_ETH_STATISTIC",
           0x80: "GET_NTB_PARAMETERS", 0x81: "GET_NET_ADDRESS",
           0x83: "GET_NTB_FORMAT", 0x84: "SET_NTB_FORMAT",
           0x85: "GET_NTB_INPUT_SIZE", 0x86: "SET_NTB_INPUT_SIZE",
           0x87: "GET_MAX_DATAGRAM_SIZE", 0x88: "SET_MAX_DATAGRAM_SIZE"}
DESC = {1: "DEVICE", 2: "CONFIG", 3: "STRING", 6: "DEV_QUALIFIER", 15: "BOS"}


def decode_setup(b):
    bm, req = b[0], b[1]
    val = b[2] | (b[3] << 8)
    idx = b[4] | (b[5] << 8)
    ln = b[6] | (b[7] << 8)
    kind = (bm >> 5) & 3
    if kind == 0:
        name = REQ_STD.get(req, f"std 0x{req:02x}")
        if req == 6:
            name += f" {DESC.get(val >> 8, val >> 8)}"
        if req == 11:
            name += f" alt={val}"
    elif kind == 1:
        name = REQ_NCM.get(req, f"class 0x{req:02x}")
    else:
        name = f"type{kind} 0x{req:02x}"
    return f"{name:28} bm=0x{bm:02x} wValue=0x{val:04x} wIndex=0x{idx:04x} wLength={ln}"


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--seconds", type=float, default=25.0)
    p.add_argument("--port", type=int, default=0)
    p.add_argument("--show-in", action="store_true",
                   help="also print data returned on interrupt IN endpoints")
    args = p.parse_args()

    bg = bg_open(args.port)
    if bg <= 0:
        raise SystemExit(f"could not open Beagle on port {args.port}: {bg_status_string(bg)}")
    try:
        rate = bg_samplerate(bg, 0)
        bg_latency(bg, 200)
        bg_timeout(bg, 500)
        bg_usb2_capture_config(bg, BG_USB2_CAPTURE_REALTIME)
        bg_usb2_target_config(bg, BG_USB2_AUTO_SPEED_DETECT)
        bg_usb_configure(bg, BG_USB_CAPTURE_USB2, BG_USB_TRIGGER_MODE_IMMEDIATE)
        # No hardware filter. `BG_USB2_HW_FILTER_SELF` sounds like it removes
        # only the analyser's own traffic; on this setup it removed every
        # device packet and left nothing but frame starts -- 62,413 SOF and
        # zero of anything else, against 6.5 million packets with it off. Two
        # captures were written off as miswired because of it.
        bg_usb2_hw_filter_config(bg, 0)
        if bg_enable(bg, BG_PROTOCOL_USB) != BG_OK:
            raise SystemExit("could not enable capture")

        print(f"capturing {args.seconds:.0f}s at {rate} kHz -- plug the device in now")
        buf = array_u08(1024)
        t0 = None
        addr = ep = None
        pending_setup = False
        deadline = time.time() + args.seconds
        while time.time() < deadline:
            # The data comes back in the returned tuple, not in the buffer
            # handed in -- reading the buffer instead sees almost nothing.
            (length, status, events, time_sop, time_duration, time_dp,
             raw) = bg_usb2_read(bg, buf)
            if length <= 0:
                continue
            data = bytes(bytearray(raw)[:length])
            if t0 is None:
                t0 = time_sop
            ms = (time_sop - t0) / (rate * 1000.0) * 1000.0
            pid = data[0]
            name = PID.get(pid, f"0x{pid:02x}")
            if name in ("SOF",):
                continue
            if name in ("SETUP", "IN", "OUT") and length >= 3:
                addr = data[1] & 0x7F
                ep = ((data[1] >> 7) | ((data[2] & 0x07) << 1)) & 0x0F
                pending_setup = (name == "SETUP")
                if name == "IN" and args.show_in:
                    pass
                continue
            if name in ("DATA0", "DATA1") and pending_setup and length >= 9:
                print(f"  {ms:9.3f} ms  addr {addr:3} ep{ep}  SETUP  {decode_setup(data[1:9])}")
                pending_setup = False
                continue
            if name == "STALL":
                print(f"  {ms:9.3f} ms  addr {addr} ep{ep}  <-- STALL")
            elif name in ("DATA0", "DATA1") and args.show_in and ep not in (0,) and length > 3:
                payload = data[1:length-2]
                if payload:
                    print(f"  {ms:9.3f} ms  addr {addr} ep{ep}  data {payload[:16].hex()}")
    finally:
        bg_disable(bg)
        bg_close(bg)


if __name__ == "__main__":
    main()
