#!/usr/bin/env python3
"""Send control commands over the board's spectrum WebSocket.

Exists so the mode and rate switches can be exercised from a script rather
than by hand in a browser -- switching sample rate tears down and restarts the
USB stream, which is where the hard cases live.

Usage: ws_command.py <host> <command> [<command> ...]
Commands are the same short strings the page sends: a1, a0, f100000000, mwfm.
"""
import base64, os, socket, struct, sys, time

host = sys.argv[1]
commands = sys.argv[2:]

key = base64.b64encode(os.urandom(16)).decode()
s = socket.create_connection((host, 80), timeout=10)
s.sendall((
    "GET /spectrum HTTP/1.1\r\n"
    f"Host: {host}\r\n"
    "Upgrade: websocket\r\nConnection: Upgrade\r\n"
    f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n"
).encode())

buf = b""
while b"\r\n\r\n" not in buf:
    chunk = s.recv(4096)
    if not chunk:
        sys.exit("connection closed during handshake")
    buf += chunk
if b"101" not in buf.split(b"\r\n")[0]:
    sys.exit("upgrade refused: %s" % buf.split(b"\r\n")[0])
print("connected")


def send_text(payload):
    data = payload.encode()
    mask = os.urandom(4)
    masked = bytes(b ^ mask[i % 4] for i, b in enumerate(data))
    header = b"\x81" + bytes([0x80 | len(data)])
    s.sendall(header + mask + masked)


for c in commands:
    send_text(c)
    print("sent %s" % c)
    # Long enough for a rate change to tear the stream down and rebuild it.
    time.sleep(4)

s.close()
