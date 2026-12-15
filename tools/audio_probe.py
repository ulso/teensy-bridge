#!/usr/bin/env python3
"""Listen to the board's audio the way the web page does, and count the gaps.

Opens /spectrum to tune and /audio to receive, then records when each block
arrives. The page plays blocks back to back and, if it has fallen behind,
restarts 60 ms ahead (see startAudio in spectrum.html); every such restart is
an audible break. This replays that scheduling against the real arrival times,
so "it stutters" becomes a count, and also reports whether the board produced
audio at its stated rate at all -- which separates a board that cannot keep up
from a stream that arrives in clumps.

Usage: audio_probe.py [host] [freq_hz] [mode] [stereo 0/1] [seconds]

Also prints the audio RMS: in sideband on an empty channel, that is where the
receiver's own oscillator leakage shows, as a tone at a fixed pitch.
"""
import base64, os, socket, struct, sys, time

HOST = sys.argv[1] if len(sys.argv) > 1 else "192.168.10.1"
FREQ = int(sys.argv[2]) if len(sys.argv) > 2 else 103_300_000
MODE = sys.argv[3] if len(sys.argv) > 3 else "wfm"
STEREO = sys.argv[4] if len(sys.argv) > 4 else "1"
SECONDS = float(sys.argv[5]) if len(sys.argv) > 5 else 30.0


def ws_open(path):
    key = base64.b64encode(os.urandom(16)).decode()
    s = socket.create_connection((HOST, 80), timeout=10)
    s.sendall((f"GET {path} HTTP/1.1\r\nHost: {HOST}\r\n"
               "Upgrade: websocket\r\nConnection: Upgrade\r\n"
               f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n").encode())
    buf = b""
    while b"\r\n\r\n" not in buf:
        chunk = s.recv(4096)
        if not chunk:
            sys.exit(f"{path}: closed during handshake")
        buf += chunk
    if b"101" not in buf.split(b"\r\n")[0]:
        sys.exit(f"{path}: upgrade refused")
    return s, buf.split(b"\r\n\r\n", 1)[1]


def ws_send(s, text):
    data = text.encode()
    mask = os.urandom(4)
    s.sendall(b"\x81" + bytes([0x80 | len(data)]) + mask
              + bytes(b ^ mask[i % 4] for i, b in enumerate(data)))


class Reader:
    def __init__(self, sock, leftover):
        self.s, self.buf = sock, leftover

    def need(self, n):
        while len(self.buf) < n:
            chunk = self.s.recv(65536)
            if not chunk:
                raise EOFError
            self.buf += chunk
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def frame(self):
        b0, b1 = self.need(2)
        n = b1 & 0x7F
        if n == 126:
            n = struct.unpack(">H", self.need(2))[0]
        elif n == 127:
            n = struct.unpack(">Q", self.need(8))[0]
        return b0 & 0x0F, self.need(n)


spec, _ = ws_open("/spectrum")
ws_send(spec, f"f{FREQ}")
audio, left = ws_open("/audio")
ws_send(audio, "m" + MODE)
ws_send(audio, "s" + STEREO)
rd = Reader(audio, left)

arrivals = []      # (time, samples per channel, rate, locked)
sq_sum, sq_n = 0, 0  # left channel, after the first second
start = time.monotonic()
try:
    while time.monotonic() - start < SECONDS:
        op, payload = rd.frame()
        if op != 2 or len(payload) < 8:
            continue
        rate = struct.unpack_from("<I", payload, 0)[0]
        arrivals.append((time.monotonic(), (len(payload) - 8) // 4, rate, payload[4]))
        if time.monotonic() - start >= 1.0:
            left = struct.unpack_from("<%dh" % ((len(payload) - 8) // 2), payload, 8)[0::2]
            sq_sum += sum(v * v for v in left)
            sq_n += len(left)
except EOFError:
    print("audio socket closed by the board")
audio.close()
spec.close()

if len(arrivals) < 10:
    sys.exit(f"only {len(arrivals)} blocks")

# Skip the first second: the page also rebuilds its context on the first block.
t0 = arrivals[0][0]
steady = [a for a in arrivals if a[0] - t0 >= 1.0]
rate = steady[-1][2]
span = steady[-1][0] - steady[0][0]
samples = sum(a[1] for a in steady[1:])
gaps = [b[0] - a[0] for a, b in zip(steady, steady[1:])]
gaps_sorted = sorted(gaps)

# The page's scheduler, against real arrival times.
play_at, restarts = 0.0, 0
for t, n, r, _ in steady:
    now = t - t0
    if play_at < now + 0.02:
        if play_at:
            restarts += 1
        play_at = now + 0.06
    play_at += n / r

print(f"{MODE} {FREQ} Hz stereo={STEREO}: {len(steady)} blocks over {span:.1f} s, "
      f"stereo pilot locked in {sum(1 for a in steady if a[3])} of them")
print(f"delivered {samples / span:.0f} samples/s against a stated {rate} "
      f"({100 * samples / span / rate:.1f}%)")
print(f"block interval: median {1000 * gaps_sorted[len(gaps) // 2]:.1f} ms, "
      f"p99 {1000 * gaps_sorted[int(len(gaps) * 0.99)]:.1f} ms, max {1000 * gaps_sorted[-1]:.1f} ms")
print(f"gaps over 40 ms: {sum(g > 0.04 for g in gaps)}, over 100 ms: {sum(g > 0.1 for g in gaps)}")
print(f"page scheduler restarts (audible breaks): {restarts}, "
      f"{restarts / span * 60:.1f} per minute")
print(f"audio RMS (left, 16-bit units): {(sq_sum / max(sq_n, 1)) ** 0.5:.1f}")
