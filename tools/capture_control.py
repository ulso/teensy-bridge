#!/usr/bin/env python3
"""Capture USB control transfers on the Teensy's device port with a Beagle 480.

Prints one line per SETUP packet, decoded, plus the handshake that followed.
That is the level the CDC-NCM link failure lives at: the question is which
requests the host issues and how the device answers, not the raw packet
stream, which is far too noisy to compare across boots by eye.

Usage: capture_control.py [seconds] [outfile]
"""
import sys, os, time

SDK = os.path.expanduser("~/Downloads/beagle-api-macos-arm64-v6.00/python")
sys.path.insert(0, SDK)
from beagle_py import *  # noqa: F403

# --- USB constants -------------------------------------------------------
PID_SETUP, PID_IN, PID_OUT = 0x2d, 0x69, 0xe1
PID_ACK, PID_NAK, PID_STALL = 0xd2, 0x5a, 0x1e
PID_DATA0, PID_DATA1 = 0xc3, 0x4b

HANDSHAKE = {PID_ACK: "ACK", PID_NAK: "NAK", PID_STALL: "STALL"}

STD_REQ = {
    0: "GET_STATUS", 1: "CLEAR_FEATURE", 3: "SET_FEATURE", 5: "SET_ADDRESS",
    6: "GET_DESCRIPTOR", 7: "SET_DESCRIPTOR", 8: "GET_CONFIGURATION",
    9: "SET_CONFIGURATION", 10: "GET_INTERFACE", 11: "SET_INTERFACE",
}
DESC = {1: "DEVICE", 2: "CONFIG", 3: "STRING", 4: "INTERFACE", 5: "ENDPOINT",
        6: "DEV_QUAL", 7: "OTHER_SPEED", 15: "BOS"}
# CDC / NCM class requests that matter for the link coming up.
CLASS_REQ = {
    0x00: "SEND_ENCAPSULATED", 0x01: "GET_ENCAPSULATED",
    0x20: "SET_LINE_CODING", 0x21: "GET_LINE_CODING",
    0x22: "SET_CONTROL_LINE_STATE",
    0x40: "SET_ETHERNET_MULTICAST_FILTERS",
    0x43: "SET_ETHERNET_PACKET_FILTER",
    0x80: "GET_NTB_PARAMETERS", 0x81: "GET_NET_ADDRESS",
    0x83: "GET_NTB_FORMAT", 0x84: "SET_NTB_FORMAT",
    0x85: "GET_NTB_INPUT_SIZE", 0x86: "SET_NTB_INPUT_SIZE",
}


def decode_setup(d):
    """Renders an 8-byte SETUP packet."""
    if len(d) < 8:
        return "SETUP(short:%d)" % len(d)
    bmr, breq = d[0], d[1]
    wval = d[2] | (d[3] << 8)
    widx = d[4] | (d[5] << 8)
    wlen = d[6] | (d[7] << 8)

    kind = (bmr >> 5) & 3
    direction = "IN " if bmr & 0x80 else "OUT"

    if kind == 0:
        name = STD_REQ.get(breq, "req=0x%02x" % breq)
        if breq == 6:
            name += "(%s idx=%d)" % (DESC.get(wval >> 8, "0x%02x" % (wval >> 8)), wval & 0xff)
        elif breq == 11:
            # The one we care most about: alt setting selection.
            name += "(iface=%d alt=%d)" % (widx, wval)
        elif breq == 9:
            name += "(config=%d)" % wval
        elif breq == 5:
            name += "(addr=%d)" % wval
    elif kind == 1:
        name = "CLASS:" + CLASS_REQ.get(breq, "0x%02x" % breq)
        name += "(iface=%d val=0x%04x)" % (widx, wval)
    else:
        name = "VENDOR:0x%02x" % breq

    return "%s %-42s wLen=%d" % (direction, name, wlen)


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
    outfile = sys.argv[2] if len(sys.argv) > 2 else None

    bg = bg_open(0)
    if bg <= 0:
        sys.exit("could not open Beagle (port 0): %s" % bg_status_string(bg))

    samplerate_khz = bg_samplerate(bg, 0)
    bg_latency(bg, 200)
    bg_timeout(bg, 500)

    bg_usb2_capture_config(bg, BG_USB2_CAPTURE_REALTIME)
    bg_usb2_target_config(bg, BG_USB2_AUTO_SPEED_DETECT)
    bg_usb_configure(bg, BG_USB_CAPTURE_USB2, BG_USB_TRIGGER_MODE_IMMEDIATE)
    # Filter the flood in hardware. SOF, IN, PING and SPLIT are ~99% of the
    # packets on a busy dock and none of them are needed to reconstruct a
    # control transfer; leaving them in swamps the realtime stream and the
    # SETUPs get dropped, which looks exactly like a device that never
    # enumerates. SELF drops the analyzer's own traffic when it shares a
    # controller with the bus under test.
    bg_usb2_hw_filter_config(
        bg,
        BG_USB2_HW_FILTER_PID_SOF
        | BG_USB2_HW_FILTER_PID_IN
        | BG_USB2_HW_FILTER_PID_PING
        | BG_USB2_HW_FILTER_PID_SPLIT
        | BG_USB2_HW_FILTER_SELF,
    )

    if bg_enable(bg, BG_PROTOCOL_USB) != BG_OK:
        sys.exit("could not enable USB capture")

    out = open(outfile, "w") if outfile else sys.stdout

    def emit(s):
        out.write(s + "\n")
        out.flush()

    emit("# Beagle 480 control-transfer capture, %.0fs" % seconds)
    emit("# time_ms  request                                          result")

    data = array_u08(1024)
    deadline = time.time() + seconds
    pending = None          # SETUP awaiting its handshake
    t0 = None
    resets = 0
    total = 0               # every packet seen
    setups = 0              # SETUP tokens seen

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

            # A bus reset is the boundary between enumeration attempts.
            if events & BG_EVENT_USB_RESET:
                resets += 1
                emit("%9.3f  --- BUS RESET (#%d) ---" % (t_ms, resets))
                pending = None
                continue

            if length == 0:
                continue
            total += 1
            pid = pkt[0]

            if pid == PID_SETUP:
                setups += 1
                pending = ("setup_token", t_ms)
            elif pid in (PID_DATA0, PID_DATA1) and pending and pending[0] == "setup_token":
                # DATA0 following a SETUP token carries the 8-byte request.
                body = list(pkt[1:length - 2])   # strip PID and CRC16
                pending = ("await_handshake", pending[1], decode_setup(body))
            elif pid in HANDSHAKE and pending and pending[0] == "await_handshake":
                emit("%9.3f  %s  -> %s" % (pending[1], pending[2], HANDSHAKE[pid]))
                pending = None
    finally:
        bg_disable(bg)
        bg_close(bg)
        # Report totals: an empty transfer list means something very
        # different if no packets were seen at all than if the bus was busy
        # and simply idle at the control level.
        emit("# capture ended: %d packets, %d SETUP tokens, %d bus resets"
             % (total, setups, resets))
        if outfile:
            out.close()


if __name__ == "__main__":
    main()
