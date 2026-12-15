#!/usr/bin/env python3
"""Capture until the CDC-NCM link dies, then dump what preceded it.

The link comes up correctly and fails later, so the interesting moment is the
last exchange before it stops -- not the enumeration. This keeps a rolling
window of recent traffic and dumps it when the host loses the link, which is
the only way to see a failure that happens minutes in.

IN tokens are filtered in hardware: the host polls bulk IN at ~400k/s and NAKs
dominate everything else by three orders of magnitude.
"""
import sys, os, time, subprocess, collections

sys.path.insert(0, os.path.expanduser("~/Downloads/beagle-api-macos-arm64-v6.00/python"))
from beagle_py import *  # noqa: F403

WINDOW = 4000           # packets of history to keep
IFACE = "en25"
BOARD_IP = "192.168.10.1"

TOKEN = {0x69: "IN", 0xe1: "OUT", 0x2d: "SETUP"}
DATA = {0xc3: "DATA0", 0x4b: "DATA1"}
HS = {0xd2: "ACK", 0x5a: "NAK", 0x1e: "STALL", 0x96: "NYET"}
EVENTS = [(BG_EVENT_USB_RESET, "RESET"),
          (BG_EVENT_USB_SUSPEND, "SUSPEND"),
          (BG_EVENT_USB_RESUME, "RESUME"),
          (BG_EVENT_USB_TARGET_DISCONNECT, "TARGET_DISCONNECT"),
          (BG_EVENT_USB_HOST_DISCONNECT, "HOST_DISCONNECT")]


def link_is_up():
    """Pings the board.

    Deliberately not `ifconfig`: when the device stops responding, macOS keeps
    the interface marked "status: active" with its address intact, so an
    interface check reports a healthy link long after traffic has stopped.
    Only actual round-trip traffic distinguishes the two.
    """
    try:
        r = subprocess.run(["ping", "-c", "1", "-t", "1", BOARD_IP],
                           capture_output=True, timeout=3)
        return r.returncode == 0
    except Exception:
        return False


def main():
    max_seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 600.0
    outfile = sys.argv[2] if len(sys.argv) > 2 else "/tmp/link_drop.txt"

    bg = bg_open(0)
    samplerate_khz = bg_samplerate(bg, 0)
    bg_latency(bg, 100)
    bg_timeout(bg, 200)
    bg_usb2_capture_config(bg, BG_USB2_CAPTURE_REALTIME)
    bg_usb2_target_config(bg, BG_USB2_AUTO_SPEED_DETECT)
    bg_usb_configure(bg, BG_USB_CAPTURE_USB2, BG_USB_TRIGGER_MODE_IMMEDIATE)
    bg_usb2_hw_filter_config(bg, BG_USB2_HW_FILTER_PID_SOF | BG_USB2_HW_FILTER_PID_IN)
    assert bg_enable(bg, BG_PROTOCOL_USB) == BG_OK

    print("waiting for link to drop (up to %.0fs)... link is %s"
          % (max_seconds, "UP" if link_is_up() else "DOWN"))
    sys.stdout.flush()

    data = array_u08(1024)
    history = collections.deque(maxlen=WINDOW)
    cur = None
    t0 = None
    deadline = time.time() + max_seconds
    next_check = time.time() + 2.0
    dropped = False

    while time.time() < deadline:
        (ln, st, ev, tsop, tdur, toff, pkt) = bg_usb2_read(bg, data)
        if st & BG_READ_USB_END_OF_CAPTURE:
            break

        if ln > 0 or ev:
            t_ns = (tsop * 1000) // (samplerate_khz // 1000)
            if t0 is None:
                t0 = t_ns
            t_ms = (t_ns - t0) / 1e6

            names = [n for bit, n in EVENTS if ev & bit]
            if names:
                history.append((t_ms, "EVENT " + " ".join(names)))

            if ln > 0:
                pid = pkt[0]
                if pid in TOKEN and ln >= 3:
                    addr = pkt[1] & 0x7f
                    endp = ((pkt[1] >> 7) | (pkt[2] << 1)) & 0xf
                    cur = (addr, endp)
                    history.append((t_ms, "%s addr=%d ep=%d" % (TOKEN[pid], addr, endp)))
                elif pid in DATA:
                    body = list(pkt[1:max(1, ln - 2)])[:16]
                    history.append((t_ms, "  %s len=%d %s" % (
                        DATA[pid], max(0, ln - 3),
                        " ".join("%02x" % b for b in body))))
                elif pid in HS:
                    history.append((t_ms, "  %s" % HS[pid]))

        # Check the link periodically rather than per packet.
        if time.time() >= next_check:
            next_check = time.time() + 2.0
            if not link_is_up():
                dropped = True
                print("LINK DROPPED -- dumping last %d records" % len(history))
                break

    bg_disable(bg)
    bg_close(bg)

    with open(outfile, "w") as f:
        f.write("# link %s\n" % ("DROPPED" if dropped else "still up at timeout"))
        for t_ms, line in history:
            f.write("%10.3f  %s\n" % (t_ms, line))
    print("wrote %s (%d records)" % (outfile, len(history)))


if __name__ == "__main__":
    main()
