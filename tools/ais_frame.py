"""Builds an AIS burst per ITU-R M.1371, as bits ready for GMSK.

Conventions match the receiver in `crates/ais`, which is the point: this exists
to put a real signal through the whole radio -- antenna port, mixer, decimator,
discriminator, bit clock, framer -- not to re-argue the framing. The framing is
already covered by the crate's own round-trip test.

The CRC is anchored to something outside this project, though. It is
CRC-16/X-25, whose published check value over "123456789" is 0x906E, and that
is asserted below. A frame that decodes with a wrong CRC would otherwise prove
only that transmitter and receiver misunderstand the standard identically.
"""


def fcs(data: bytes) -> int:
    """CRC-16/X-25: reflected 0x1021, initial 0xFFFF, final complement."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return (~crc) & 0xFFFF


assert fcs(b"123456789") == 0x906E, "CRC does not match the published X-25 check value"


def bits_of(data: bytes):
    """Most significant bit first, which is how the receiver packs them."""
    for byte in data:
        for i in range(7, -1, -1):
            yield (byte >> i) & 1


def stuff(bits):
    """A zero after any five consecutive ones, so no data can imitate a flag."""
    out, ones = [], 0
    for b in bits:
        out.append(b)
        ones = ones + 1 if b else 0
        if ones == 5:
            out.append(0)
            ones = 0
    return out


FLAG = [0, 1, 1, 1, 1, 1, 1, 0]


def burst(payload: bytes):
    """Payload -> NRZI levels, ready to be shaped and modulated."""
    crc = fcs(payload).to_bytes(2, "little")
    body = stuff(list(bits_of(payload + crc)))

    bits = [1 if i % 2 == 0 else 0 for i in range(24)]  # training
    bits += FLAG + body + FLAG

    # NRZI: a zero flips the level, a one holds it.
    level, levels = 0, [0]
    for b in bits:
        if not b:
            level ^= 1
        levels.append(level)
    return levels


def pack_fields(fields) -> bytes:
    """(value, width) pairs, most significant bit first, into whole bytes."""
    bits = []
    for value, width in fields:
        v = value & ((1 << width) - 1)
        bits += [(v >> i) & 1 for i in range(width - 1, -1, -1)]
    assert len(bits) % 8 == 0, f"{len(bits)} bits is not a whole number of bytes"
    return bytes(
        sum(b << (7 - i) for i, b in enumerate(bits[k : k + 8]))
        for k in range(0, len(bits), 8)
    )


def position_report(mmsi: int, lat: float, lon: float, sog_kn=0.0, cog_deg=0.0,
                    second=0) -> bytes:
    """Message 1, Position Report Class A: 168 bits, so 21 bytes exactly."""
    payload = pack_fields([
        (1, 6),                              # message 1
        (0, 2),                              # repeat indicator
        (mmsi, 30),
        (0, 4),                              # under way using engine
        (0x80, 8),                           # rate of turn: not available
        (int(round(sog_kn * 10)), 10),
        (0, 1),                              # position accuracy: low
        (int(round(lon * 600000)), 28),      # 1/10000 minute, signed
        (int(round(lat * 600000)), 27),
        (int(round(cog_deg * 10)), 12),
        (511, 9),                            # true heading: not available
        (second, 6),
        (0, 2), (0, 3), (0, 1), (0, 19),     # manoeuvre, spare, RAIM, radio
    ])
    assert len(payload) == 21, f"a position report is 21 bytes, got {len(payload)}"
    return payload
