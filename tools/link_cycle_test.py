#!/usr/bin/env python3
"""Reboot the board repeatedly and measure how long the host takes to get a
working link each time.

The CDC-NCM link failure was a link-*up* bug, so uptime says nothing about it;
only repeated enumeration does. This forces a full detach and re-enumeration
per cycle and times the result from the host's side, which is the end-to-end
question -- did the host end up with a usable address -- rather than the
board's own opinion of its link.

A board that fails to link reboots itself after a 12 s deadline and tries
again, so a retry shows up as a cycle roughly 12 s longer than the rest. The
distribution separates the two without needing to read the board's log, which
cannot be done anyway while something else holds the serial port.

Usage: link_cycle_test.py [cycles] [interface] [serial port]
"""
import subprocess, sys, time, serial

CYCLES = int(sys.argv[1]) if len(sys.argv) > 1 else 30
IFACE = sys.argv[2] if len(sys.argv) > 2 else "en25"
PORT = sys.argv[3] if len(sys.argv) > 3 else "/dev/cu.usbserial-A600eEGJ"
GIVE_UP = 60.0


def has_address():
    out = subprocess.run(["ifconfig", IFACE], capture_output=True, text=True).stdout
    return "inet 192.168.10." in out


def wait_for(state, timeout):
    """Waits for has_address() to equal `state`. Returns seconds, or None."""
    start = time.time()
    while time.time() - start < timeout:
        if has_address() == state:
            return time.time() - start
        time.sleep(0.25)
    return None


results = []
for n in range(1, CYCLES + 1):
    if not has_address():
        wait_for(True, 30)

    try:
        s = serial.Serial(PORT, 1000000, timeout=0.1)
        s.write(b"r")
        s.flush()
        s.close()
    except Exception as e:
        print("cycle %d: could not send reset: %s" % (n, e), flush=True)
        continue

    t0 = time.time()
    # The address disappearing is confirmation the reset actually took.
    if wait_for(False, 15) is None:
        print("cycle %2d: link never dropped -- reset did not take" % n, flush=True)
        continue

    back = wait_for(True, GIVE_UP)
    if back is None:
        results.append(None)
        print("cycle %2d: FAILED to come back within %.0fs" % (n, GIVE_UP), flush=True)
    else:
        total = time.time() - t0
        results.append(total)
        print("cycle %2d: back in %5.1fs" % (n, total), flush=True)
    time.sleep(2)

ok = [r for r in results if r is not None]
print("\n--- %d cycles" % len(results))
print("recovered:      %d" % len(ok))
print("never returned: %d" % results.count(None))
if ok:
    ok_sorted = sorted(ok)
    print("fastest %.1fs  median %.1fs  slowest %.1fs" %
          (ok_sorted[0], ok_sorted[len(ok_sorted) // 2], ok_sorted[-1]))
    retries = [r for r in ok if r > ok_sorted[len(ok_sorted) // 2] + 10]
    print("cycles ~12s+ above median (a self-reboot retry): %d" % len(retries))
