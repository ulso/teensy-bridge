#!/usr/bin/env python3
"""Talk to the board's TCI server the way WSJT-X and its relatives do.

    tci_probe.py [HOST] [--dial HZ] [--mode digu] [--seconds 10] [--wav out.wav]

Prints what the server says, sets the dial and mode if asked, then takes audio
and checks it: every frame's header, the sample rate against the clock, and
the level. With --wav the audio is kept, as 16-bit mono at 48 kHz.
"""
import argparse, array, base64, math, os, socket, struct, sys, time, wave

ap = argparse.ArgumentParser()
ap.add_argument("host", nargs="?", default="192.168.10.1")
ap.add_argument("--port", type=int, default=40001)
ap.add_argument("--dial", type=int)
ap.add_argument("--mode")
ap.add_argument("--seconds", type=float, default=10)
ap.add_argument("--wav")
ap.add_argument("--also", action="append", default=[], help="another command to send first")
a = ap.parse_args()

s = socket.create_connection((a.host, a.port), timeout=5)
s.sendall((f"GET / HTTP/1.1\r\nHost: {a.host}:{a.port}\r\nUpgrade: websocket\r\n"
           "Connection: Upgrade\r\nSec-WebSocket-Version: 13\r\n"
           f"Sec-WebSocket-Key: {base64.b64encode(os.urandom(16)).decode()}\r\n\r\n").encode())
pending = b""


def need(n):
    global pending
    while len(pending) < n:
        got = s.recv(65536)
        if not got:
            sys.exit("the server closed the connection")
        pending += got
    out, pending = pending[:n], pending[n:]
    return out


def frame():
    op, n = need(2)
    if n == 126:
        n, = struct.unpack(">H", need(2))
    return op & 15, need(n)


def send(text):
    mask, body = os.urandom(4), text.encode()
    s.sendall(bytes([0x81, 0x80 | len(body)]) + mask
              + bytes(b ^ mask[i % 4] for i, b in enumerate(body)))
    print("->", text)


head = b""
while not head.endswith(b"\r\n\r\n"):
    head += need(1)
print(head.split(b"\r\n")[0].decode())
if b" 101 " not in head:
    sys.exit(1)

while True:
    op, body = frame()
    print("  ", body.decode())
    if body == b"ready;":
        break


def ask(text):
    """Sends a command and waits for its echo, as JTDX does."""
    send(text)
    began = time.time()
    while time.time() - began < 1:
        op, body = frame()
        if op == 1:
            said = body.decode()
            print("  ", said, f"({(time.time() - began) * 1000:.0f} ms)",
                  "" if said == text else "NOT WHAT WAS ASKED")
            if said.split(":")[0] == text.split(":")[0]:
                return
    print("   no answer")


for text in a.also:
    ask(text)
if a.dial:
    ask(f"vfo:0,0,{a.dial};")
if a.mode:
    ask(f"modulation:0,{a.mode};")
ask("audio_start:0;")

audio, first, last, frames, bad = array.array("f"), None, None, 0, 0
end = time.time() + a.seconds
while time.time() < end:
    op, body = frame()
    if op == 1:
        print("  ", body.decode())
        continue
    if op != 2:
        continue
    rx, rate, fmt, _, _, length, kind, channels = struct.unpack("<8I", body[:32])
    if (rx, rate, fmt, kind, channels) != (0, 48000, 3, 1, 2) or len(body) != 64 + 4 * length:
        bad += 1
        continue
    last = time.time()
    if first is None:
        first = last
    else:
        frames += 1
    audio.extend(array.array("f", body[64:])[::2])
send("audio_stop:0;")
if not audio:
    sys.exit("no audio")

print(f"{len(audio)} samples, {bad} bad frames, "
      f"{frames * 480 / (last - first):.0f} samples a second")
peak = max(abs(x) for x in audio)
rms = math.sqrt(sum(x * x for x in audio) / len(audio))
db = lambda v: 20 * math.log10(v or 1e-9)
print(f"peak {db(peak):.1f} dBFS, rms {db(rms):.1f} dBFS")
if a.wav:
    with wave.open(a.wav, "wb") as w:
        w.setnchannels(1), w.setsampwidth(2), w.setframerate(48000)
        w.writeframes(array.array("h", (int(max(-1, min(1, x)) * 32767) for x in audio)).tobytes())
    print("wrote", a.wav)
