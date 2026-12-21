#!/usr/bin/env python3
"""Transmits FT8 or FT4 from a PlutoSDR, for testing the board's receiver.

# Why this exists

The receiver had decoded recordings and its own synthesised audio, but no
radio signal: two metres was quiet when it was first switched on. This puts
a real FT8 signal into the air on demand, through the whole chain -- antenna,
tuner, the 256 kHz stream, the sideband filter, slot timing, the decoder.

# Where and how loud

By default in the 433 MHz ISM band (433.05 to 434.79 MHz), at 433.500 MHz,
not on an amateur allocation: that band needs no licence for a low-power
short-range device, so a test needs no callsign. The message is free text,
`TEENSY TEST` unless told otherwise, so it cannot be mistaken for a station.

The transmit gain is capped at -40 dB, which puts a Pluto at roughly
-33 dBm -- about half a microwatt, far below the milliwatts the band allows --
and it is read back from the hardware before anything is sent. One
transmission per minute by default, 12.6 s each.

# The encoder

Packing, CRC-14, the LDPC(174,91) parity bits, Gray coding and the Costas
arrays, as WSJT-X does them. The generator matrix is read from the Rust
crate's `tables.rs`, so this and the receiver cannot disagree about the
code. `--check` confirms that a standard message gives exactly the tones the
crate's own encoder gives, and `--wav` writes a slot of audio that the crate's
recordings test decodes.

# FT4

`--ft4` sends FT4 instead: the same message packing, CRC and code, but the
77 bits XORed with WSJT-X's sequence first, 4-FSK at 20.833 Hz spacing, 48 ms
symbols, four 4-symbol sync groups, GFSK of BT 1.0, and 7.5-second slots.
The tones are framed by a ramp symbol at each end, as ft8_lib sends them.
`--check` compares them with ft8_lib's `ft4_encode` too.

# Timing

FT8 slots start on the UTC quarter minute, and a message starts half a
second in. This streams to the Pluto rather than loading one buffer, so the
sample that goes out at a given moment is fixed when the stream starts: the
first push starts the converter, and from then on sample `i` leaves about
`i / rate` seconds later. The receiver reports how far off that is as DT.
"""
import argparse
import base64
import json
import math
import os
import re
import socket
import sys
import time
import urllib.request
import wave
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
TABLES = HERE.parent / "crates" / "ft8" / "src" / "tables.rs"

COSTAS = [3, 1, 4, 0, 6, 5, 2]
GRAY = [0, 1, 3, 2, 5, 6, 4, 7]
SYMBOL_S = 0.160
TONE_HZ = 6.25
NSYM = 79

NTOKENS = 2_063_592
MAX22 = 4_194_304
FULL = " 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ+-./?"
ALNUM_SPACE = " 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ"
ALNUM = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ"
ALNUM_SPACE_SLASH = " 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ/"
LETTERS_SPACE = " ABCDEFGHIJKLMNOPQRSTUVWXYZ"

#: The tones the Rust crate's encoder gives for `CQ SM0ABC JO89`.
CHECK_MESSAGE = ("CQ", "SM0ABC", "JO89")
CHECK_TONES = "3140652000000001157031415410604333563140652463063534062426021264474717333140652"

#: FT4: the sync groups, its Gray code and the sequence XORed into the bits.
FT4_COSTAS = [[0, 1, 3, 2], [1, 0, 2, 3], [2, 3, 1, 0], [3, 2, 0, 1]]
FT4_GRAY = [0, 1, 3, 2]
FT4_XOR = [0x4A, 0x5E, 0x89, 0xB4, 0xB0, 0x8A, 0x79, 0x55, 0xBE, 0x28]
#: ft8_lib's `ft4_encode` for `CQ SM0ABC JO89`, ramps included.
FT4_CHECK_TONES = ("001321033112330313103200000101033110230102230131213032303210313333"
                   "223100223030333122133200022033012032010")


class Mode:
    """What differs between the two on air."""

    def __init__(self, ft4):
        self.ft4 = ft4
        self.name = "FT4" if ft4 else "FT8"
        self.symbol_s = 0.048 if ft4 else SYMBOL_S
        self.tone_hz = 1 / self.symbol_s
        self.bt = 1.0 if ft4 else 2.0
        self.slot_s = 7.5 if ft4 else 15.0
        # FT4's decode is over about 7 s into the slot, FT8's 16.
        self.decoded_after_s = 8.5 if ft4 else 16.5


#: ISM band edges, and where in it to transmit by default.
ISM_HZ = (433_050_000, 434_790_000)
DEFAULT_DIAL_HZ = 433_500_000
#: Audio frequency of the lowest tone, above the dial.
DEFAULT_AUDIO_HZ = 1_500.0

#: Same reasoning as in ais_tx.py: a direct-conversion transmitter leaks its
#: oscillator, so the oscillator sits 200 kHz below the signal and the signal
#: is mixed up digitally. The receiver's 256 kHz window, centred 20 kHz below
#: the dial, then has the leakage outside it.
LO_OFFSET_HZ = 200_000
SAMPLE_RATE = 960_000
CHUNK = 96_000  # 100 ms

MAX_GAIN_DB = -40.0
MIN_GAIN_DB = -89.75


# ── Encoding ─────────────────────────────────────────────────────────────────

def generator():
    """The 83 x 91 parity generator, as rows of 91 bits."""
    text = TABLES.read_text()
    # From the initialiser, not the declaration: the type, `[[u8; 12]; 83]`,
    # contains a `];` of its own.
    block = text[text.index("= [", text.index("pub const GENERATOR")):]
    block = block[: block.index("\n];")]
    rows = re.findall(r"\[((?:0x[0-9a-fA-F]{2},?\s*){12})\]", block)
    if len(rows) != 83:
        raise SystemExit(f"read {len(rows)} generator rows from {TABLES}, expected 83")
    out = []
    for row in rows:
        bytes_ = [int(x, 16) for x in re.findall(r"0x([0-9a-fA-F]{2})", row)]
        bits = [(b >> (7 - i)) & 1 for b in bytes_ for i in range(8)][:91]
        out.append(bits)
    return out


def bits_of(value, width):
    return [(value >> (width - 1 - i)) & 1 for i in range(width)]


def crc14(bits):
    """CRC-14, polynomial 0x2757, over a bit list MSB first."""
    rem = 0
    for b in bits:
        rem = ((rem << 1) | b)
        if rem & (1 << 14):
            rem ^= 0x2757 | (1 << 14)
    # Flush: the receiver's form appends no zeros beyond the 82 bits, and
    # this bitwise form needs fourteen to give the same remainder.
    for _ in range(14):
        rem <<= 1
        if rem & (1 << 14):
            rem ^= 0x2757 | (1 << 14)
    return rem & 0x3FFF


def call28(call):
    c = call.upper()
    digit = max(i for i, ch in enumerate(c) if ch.isdigit())
    if digit > 2:
        raise SystemExit(f"{call}: not a standard callsign")
    c = (" " * (2 - digit) + c).ljust(6)
    n = ALNUM_SPACE.index(c[0])
    n = n * 36 + ALNUM.index(c[1])
    n = n * 10 + int(c[2])
    n = n * 27 + LETTERS_SPACE.index(c[3])
    n = n * 27 + LETTERS_SPACE.index(c[4])
    n = n * 27 + LETTERS_SPACE.index(c[5])
    return NTOKENS + MAX22 + n


def grid4(g):
    g = g.upper()
    return ((ord(g[0]) - 65) * 18 + (ord(g[1]) - 65)) * 100 + int(g[2]) * 10 + int(g[3])


def cq28(text):
    """`CQ`, `CQ nnn` or `CQ abcd` as a 28-bit token."""
    words = text.split()
    if words == ["CQ"]:
        return 2
    arg = words[1]
    if arg.isdigit() and len(arg) == 3:
        return 3 + int(arg)
    if arg.isalpha() and len(arg) <= 4:
        m = 0
        for ch in arg.rjust(4):
            m = m * 27 + LETTERS_SPACE.index(ch)
        return 1003 + m
    raise SystemExit(f"{text!r}: not a CQ token")


def hash22(call):
    """WSJT-X's 22-bit callsign hash; the 12-bit hash is its top twelve bits."""
    n58 = 0
    for ch in call.upper().ljust(11):
        n58 = 38 * n58 + ALNUM_SPACE_SLASH.index(ch)
    return ((47_055_833_459 * n58) % 2**64) >> 42


def pack_standard(first28, call, grid):
    """Type 1: two 28-bit fields and a four-character locator."""
    return (bits_of(first28 << 1, 29) + bits_of(call28(call) << 1, 29)
            + [0] + bits_of(grid4(grid), 15) + bits_of(1, 3))


def grid6(g):
    g = g.upper()
    n = 0
    for ch, radix in zip(g, (18, 18, 10, 10, 24, 24)):
        n = n * radix + (int(ch) if radix == 10 else ord(ch) - 65)
    return n


def pack_eu_vhf(call1, call2, r, report, serial, grid):
    """Type 5, the EU VHF contest exchange: both calls hashed."""
    if not 52 <= report <= 59 or not 0 <= serial <= 2047:
        raise SystemExit("EU VHF: report 52 to 59, serial 0 to 2047")
    return (bits_of(hash22(call1) >> 10, 12) + bits_of(hash22(call2), 22) + [int(r)]
            + bits_of(report - 52, 3) + bits_of(serial, 11) + bits_of(grid6(grid), 25)
            + bits_of(5, 3))


def pack_message(text):
    """Whichever type the text reads as: CQ or two calls and a locator
    (type 1), two calls and a contest exchange (type 5), or free text."""
    w = text.upper().split()
    if len(w) >= 3 and w[0] == "CQ" and re.fullmatch(r"[A-R]{2}\d\d", w[-1]):
        return pack_standard(cq28(" ".join(w[:-2])), w[-2], w[-1]), "standard"
    if len(w) == 3 and re.fullmatch(r"[A-R]{2}\d\d", w[2]):
        return pack_standard(call28(w[0]) , w[1], w[2]), "standard"
    if len(w) in (4, 5) and re.fullmatch(r"\d{6}", w[-2]) and re.fullmatch(r"[A-R]{2}\d\d[A-X]{2}", w[-1]):
        r = len(w) == 5
        if r and w[2] != "R":
            raise SystemExit(f"{text!r}: expected R before the exchange")
        return pack_eu_vhf(w[0], w[1], r, int(w[-2][:2]), int(w[-2][2:]), w[-1]), "EU VHF"
    return pack_free_text(text), "free text"


def pack_free_text(text):
    """Up to 13 characters of free text, message type 0.0."""
    text = text.upper().strip()
    if len(text) > 13 or any(ch not in FULL for ch in text):
        raise SystemExit(f"{text!r}: free text is at most 13 of {FULL!r}")
    n = 0
    for ch in text.rjust(13):
        n = n * 42 + FULL.index(ch)
    return bits_of(n, 71) + [0, 0, 0] + [0, 0, 0]


def ft4_tones_for(payload77, gen):
    """FT4: scrambled, coded, two bits a symbol, framed by ramp symbols."""
    xor = [b for byte in FT4_XOR for b in bits_of(byte, 8)][:77]
    scrambled = [a ^ b for a, b in zip(payload77, xor)]
    a91 = scrambled + bits_of(crc14(scrambled + [0] * 5), 14)
    parity = [sum(g & m for g, m in zip(row, a91)) & 1 for row in gen]
    code = a91 + parity
    data = [FT4_GRAY[code[2 * k] << 1 | code[2 * k + 1]] for k in range(87)]
    return ([0] + FT4_COSTAS[0] + data[:29] + FT4_COSTAS[1] + data[29:58]
            + FT4_COSTAS[2] + data[58:] + FT4_COSTAS[3] + [0])


def tones_for(payload77, gen):
    a91 = payload77 + bits_of(crc14(payload77 + [0] * 5), 14)
    parity = [sum(g & m for g, m in zip(row, a91)) & 1 for row in gen]
    code = a91 + parity
    data = [GRAY[code[3 * k] << 2 | code[3 * k + 1] << 1 | code[3 * k + 2]] for k in range(58)]
    return COSTAS + data[:29] + COSTAS + data[29:] + COSTAS


# ── Waveform ────────────────────────────────────────────────────────────────

def gfsk_frequency(tones, rate, audio_hz, mode=None):
    """Instantaneous frequency and envelope at `rate`, as WSJT-X shapes them:
    a Gaussian pulse three symbols long, of BT 2.0 for FT8 and 1.0 for FT4,
    and a raised-cosine ramp of an eighth of a symbol at each end so
    switching on does not splatter."""
    mode = mode or Mode(False)
    NSYM = len(tones)
    TONE_HZ = mode.tone_hz
    nsps = int(round(mode.symbol_s * rate))
    c = math.pi * math.sqrt(2 / math.log(2))
    t = (np.arange(3 * nsps) - 1.5 * nsps) / nsps
    from math import erf
    pulse = np.array([0.5 * (erf(c * mode.bt * (x + 0.5)) - erf(c * mode.bt * (x - 0.5))) for x in t])

    dev = np.zeros((NSYM + 2) * nsps)
    for j, tone in enumerate(tones):
        dev[j * nsps:(j + 3) * nsps] += pulse * tone
    # Dummy symbols either side continue the first and last tones.
    dev[0:2 * nsps] += pulse[nsps:] * tones[0]
    dev[NSYM * nsps:(NSYM + 2) * nsps] += pulse[: 2 * nsps] * tones[-1]
    freq = audio_hz + TONE_HZ * dev[nsps:(NSYM + 1) * nsps]

    env = np.ones(NSYM * nsps)
    ramp = nsps // 8
    rise = 0.5 * (1 - np.cos(np.pi * np.arange(ramp) / ramp))
    env[:ramp] = rise
    env[-ramp:] = rise[::-1]
    return freq, env


def write_wav(path, tones, audio_hz, start_s=0.5, rate=12_000):
    """A slot of audio with the message at `start_s`, in a little noise."""
    freq, env = gfsk_frequency(tones, rate, audio_hz)
    phase = np.cumsum(2 * np.pi * freq / rate)
    slot = np.random.default_rng(1).normal(0, 0.01, 15 * rate)
    at = int(start_s * rate)
    slot[at:at + len(freq)] += 0.3 * env * np.sin(phase)
    pcm = np.clip(slot * 32767, -32767, 32767).astype("<i2")
    with wave.open(str(path), "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(pcm.tobytes())


class Stream:
    """The transmission as complex baseband, produced a chunk at a time."""

    def __init__(self, tones, audio_hz, lo_offset, lead_samples, mode=None):
        # Shaped at 12 kHz, where it is cheap, and interpolated up: the
        # frequency curve is smooth on a scale of tens of milliseconds.
        self.low_rate = 12_000
        self.freq, self.env = gfsk_frequency(tones, self.low_rate, audio_hz, mode)
        self.lo_offset = lo_offset
        self.lead = lead_samples
        self.length = lead_samples + int(len(self.freq) / self.low_rate * SAMPLE_RATE)
        self.phase = 0.0

    def chunk(self, start):
        n = np.arange(start, start + CHUNK)
        t = (n - self.lead) / SAMPLE_RATE  # seconds into the message
        inside = (t >= 0) & (t < len(self.freq) / self.low_rate)
        x = t * self.low_rate
        f = np.interp(x, np.arange(len(self.freq)), self.freq) + self.lo_offset
        e = np.where(inside, np.interp(x, np.arange(len(self.env)), self.env), 0.0)
        ph = self.phase + np.cumsum(2 * np.pi * f / SAMPLE_RATE)
        self.phase = float(ph[-1] % (2 * np.pi))
        # Near full scale: attenuation lowers the transmitter's own noise
        # along with the signal, so the converter's range is worth using.
        return (e * np.exp(1j * ph) * (2**14 - 1)).astype(np.complex64)


# ── The receiver ────────────────────────────────────────────────────────────

def ws_send(host, *commands):
    """Sends the page's short commands over the board's spectrum socket."""
    key = base64.b64encode(os.urandom(16)).decode()
    s = socket.create_connection((host, 80), timeout=10)
    s.sendall((f"GET /spectrum HTTP/1.1\r\nHost: {host}\r\nUpgrade: websocket\r\n"
               f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n"
               "Sec-WebSocket-Version: 13\r\n\r\n").encode())
    buf = b""
    while b"\r\n\r\n" not in buf:
        buf += s.recv(4096)
    for c in commands:
        data = c.encode()
        mask = os.urandom(4)
        s.sendall(b"\x81" + bytes([0x80 | len(data)]) + mask
                  + bytes(b ^ mask[i % 4] for i, b in enumerate(data)))
        time.sleep(1.0)
    s.close()


def board_ft8(host):
    """Reads the receiver's state, giving it this machine's clock as it does."""
    url = f"http://{host}/api/ft8?now={int(time.time() * 1000)}"
    with urllib.request.urlopen(url, timeout=5) as r:
        return json.load(r)


# ── Main ────────────────────────────────────────────────────────────────────

def tx_lo_power(sdr, on):
    """The transmit oscillator defaults to powered down; see ais_tx.py."""
    lo = next(c for c in sdr._ctx.find_device("ad9361-phy").channels
              if c.output and c.id == "altvoltage1")
    lo.attrs["powerdown"].value = "0" if on else "1"


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--uri", default="ip:pluto.local")
    p.add_argument("--dial", type=int, default=DEFAULT_DIAL_HZ, help="dial frequency, Hz")
    p.add_argument("--audio", type=float, default=DEFAULT_AUDIO_HZ,
                   help="audio frequency of the lowest tone above the dial, Hz")
    p.add_argument("--text", action="append",
                   help="message to send; repeat for a sequence, sent in turn. Free text "
                        "(13 characters), `CQ [TEST] CALL GRID`, `CALL CALL GRID`, or an EU VHF "
                        "exchange `CALL CALL [R] 570012 JO89KK`. Default: TEENSY TEST")
    p.add_argument("--gain", type=float, default=-60.0, help=f"TX gain in dB, at most {MAX_GAIN_DB}")
    p.add_argument("--count", type=int, default=3, help="transmissions")
    p.add_argument("--every", type=int, help="slots between transmissions (default once a minute)")
    p.add_argument("--teensy", help="also tune this board's FT8 receiver to the dial, e.g. 192.168.10.1")
    p.add_argument("--check", action="store_true", help="compare the encoder with the Rust crate's, then stop")
    p.add_argument("--ft4", action="store_true", help="send FT4 rather than FT8")
    p.add_argument("--wav", help="write a slot of audio for the Rust decoder, then stop")
    args = p.parse_args()

    gen = generator()
    got = "".join(map(str, tones_for(pack_message(" ".join(CHECK_MESSAGE))[0], gen)))
    if got != CHECK_TONES:
        raise SystemExit(f"encoder disagrees with the Rust crate:\n  {got}\n  {CHECK_TONES}")
    got4 = "".join(map(str, ft4_tones_for(pack_message(" ".join(CHECK_MESSAGE))[0], gen)))
    if got4 != FT4_CHECK_TONES:
        raise SystemExit(f"FT4 encoder disagrees with ft8_lib:\n  {got4}\n  {FT4_CHECK_TONES}")
    if args.check:
        print("encoder agrees with the Rust crate (FT8) and ft8_lib (FT4) on", " ".join(CHECK_MESSAGE))
        return
    mode = Mode(args.ft4)
    every = args.every or (8 if args.ft4 else 4)
    encode = ft4_tones_for if args.ft4 else tones_for

    texts = args.text or ["TEENSY TEST"]
    sequence = []
    for text in texts:
        payload, kind = pack_message(text)
        sequence.append((text.upper(), encode(payload, gen)))
        print(f"message   {text.upper()!r} ({kind}): {''.join(map(str, sequence[-1][1]))}")
    if args.wav:
        if args.ft4:
            raise SystemExit("--wav is FT8 only")
        write_wav(args.wav, sequence[0][1], args.audio)
        print(f"wrote     {args.wav}")
        return

    if not ISM_HZ[0] + 5_000 <= args.dial <= ISM_HZ[1] - 5_000:
        raise SystemExit(f"refusing {args.dial} Hz: outside the 433 MHz ISM band")
    if args.gain > MAX_GAIN_DB:
        raise SystemExit(f"refusing {args.gain} dB: the cap is {MAX_GAIN_DB} dB")

    if args.teensy:
        if args.ft4:
            ws_send(args.teensy, f"4{args.dial}", f"f{args.dial - 20_000}")
            state = board_ft8(args.teensy)["ft4"]["state"]
        else:
            ws_send(args.teensy, f"8{args.dial}", f"f{args.dial - 20_000}")
            state = board_ft8(args.teensy)["state"]
        print(f"receiver  {args.teensy}: {mode.name} dial {args.dial/1e6:.3f} MHz, {state}")

    import adi
    sdr = adi.Pluto(uri=args.uri)
    sdr.tx_destroy_buffer()
    tx_lo_power(sdr, False)
    sdr.tx_hardwaregain_chan0 = args.gain
    readback = float(sdr.tx_hardwaregain_chan0)
    if abs(readback - args.gain) > 0.5:
        raise SystemExit(f"gain readback {readback} dB does not match {args.gain} dB -- not transmitting")
    sdr.sample_rate = SAMPLE_RATE
    sdr.tx_rf_bandwidth = 1_000_000
    sdr.tx_lo = args.dial - LO_OFFSET_HZ
    sdr.tx_cyclic_buffer = False
    print(f"pluto     gain {readback} dB (read back), lo {sdr.tx_lo/1e6:.3f} MHz, "
          f"signal {(args.dial + args.audio)/1e6:.6f} MHz")

    try:
        for k in range(args.count):
            # The next slot that is a multiple of `every`, at least 1.5 s away.
            now = time.time()
            slot = math.ceil((now + 1.5) / mode.slot_s)
            while slot % every:
                slot += 1
            slot_t = slot * mode.slot_s
            start_at = slot_t - 1.0  # stream one second of silence first
            time.sleep(max(0.0, start_at - time.time()))
            began = time.time()
            text, tones = sequence[k % len(sequence)]
            stream = Stream(tones, args.audio, LO_OFFSET_HZ,
                            lead_samples=int((slot_t + 0.5 - began) * SAMPLE_RATE), mode=mode)
            tx_lo_power(sdr, True)
            pos = 0
            while pos < stream.length + CHUNK:
                sdr.tx(stream.chunk(pos))
                pos += CHUNK
            late = time.time() - (began + pos / SAMPLE_RATE)
            sdr.tx_destroy_buffer()
            tx_lo_power(sdr, False)
            print(f"sent      {k + 1}/{args.count} {mode.name} {text!r} in the slot at "
                  f"{time.strftime('%H:%M:%S', time.gmtime(slot_t))}{'.5' if slot_t % 1 else ''} UTC"
                  f" (pushing ended {late:+.2f} s against real time)")
            if args.teensy:
                # The decode lands about a second after the slot ends.
                time.sleep(max(0.0, slot_t + mode.decoded_after_s - time.time()))
                d = board_ft8(args.teensy)
                mine = [m for m in d["messages"]
                        if m["slot"] == int(slot_t) and m.get("mode", "FT8") == mode.name]
                if args.ft4:
                    d = dict(d["ft4"], messages=d["messages"])
                for m in mine:
                    print(f"decoded   {m['text']!r} {m['snr']} dB, DT {m['dt']/10:+.1f} s, {m['freq']} Hz")
                if not mine:
                    print(f"decoded   nothing in that slot (state {d['state']}, "
                          f"{d['candidates']} candidates, level {(d['level'] - 240) / 2:.0f} dB)")
    finally:
        sdr.tx_destroy_buffer()
        tx_lo_power(sdr, False)


if __name__ == "__main__":
    main()
