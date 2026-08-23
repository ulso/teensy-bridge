"""Builds Mode S extended squitter (DF17) frames, for testing a receiver.

The ADS-B decoder has only ever been tested against real aircraft -- messages
whose contents nobody knew in advance, so "it decoded something plausible" was
the whole verdict. A transmitted frame carries a known aircraft at a known
position, which turns that into a check.

The CRC is anchored outside this project. Mode S uses a 24-bit CRC with
polynomial 0xFFF409 and no final inversion, and a correctly received frame has
a syndrome of zero over all 112 bits. The assertion below runs that over a
published example -- 8D4840D6202CC371C32CE0576098, a DF17 identification
message from ICAO 4840D6 -- so a frame cannot pass by transmitter and receiver
sharing a misunderstanding.
"""

POLY = 0xFFF409


def crc24(data: bytes) -> int:
    """Mode S CRC, most significant bit first, no final inversion."""
    reg = 0
    for byte in data:
        reg ^= byte << 16
        for _ in range(8):
            reg = ((reg << 1) ^ POLY) & 0xFFFFFF if reg & 0x800000 else (reg << 1) & 0xFFFFFF
    return reg


_EXAMPLE = bytes.fromhex("8D4840D6202CC371C32CE0576098")
assert crc24(_EXAMPLE) == 0, f"syndrome of a known-good frame is {crc24(_EXAMPLE):#08x}, not 0"
assert crc24(_EXAMPLE[:11]) == int.from_bytes(_EXAMPLE[11:], "big"), "parity does not match"


def _bits(value: int, width: int):
    return [(value >> i) & 1 for i in range(width - 1, -1, -1)]


def _pack(bits) -> bytes:
    assert len(bits) % 8 == 0, f"{len(bits)} bits is not whole bytes"
    return bytes(sum(b << (7 - i) for i, b in enumerate(bits[k:k + 8]))
                 for k in range(0, len(bits), 8))


def cpr_encode(lat: float, lon: float, even: bool):
    """Compact Position Reporting, the airborne encoding.

    Positions are sent as a fraction of a zone rather than absolutely, in two
    formats that alternate; a receiver needs one of each to place an aircraft.
    That is why this always sends a pair.
    """
    import math

    i = 0 if even else 1
    nz = 15
    dlat = 360.0 / (4 * nz - i)
    j = math.floor(lat / dlat) + math.floor(0.5 + ((lat % dlat) / dlat))
    rlat = dlat * (j + lat / dlat - math.floor(lat / dlat) - (lat / dlat - math.floor(lat / dlat)))
    rlat = dlat * (math.floor(lat / dlat) + ((lat % dlat) / dlat))

    def nl(rl):
        if abs(rl) >= 87.0:
            return 1
        return int(math.floor(2 * math.pi / math.acos(
            1 - (1 - math.cos(math.pi / (2 * nz))) / (math.cos(math.pi / 180.0 * abs(rl)) ** 2))))

    yz = int(math.floor(2**17 * ((lat % dlat) / dlat) + 0.5)) % 2**17
    n = max(nl(lat) - i, 1)
    dlon = 360.0 / n
    xz = int(math.floor(2**17 * ((lon % dlon) / dlon) + 0.5)) % 2**17
    return yz, xz


def airborne_position(icao: int, lat: float, lon: float, altitude_ft: int, even: bool) -> bytes:
    """DF17 type code 11: airborne position with barometric altitude."""
    # Altitude in 25 ft steps with the Q bit set, and a gap where the Q bit sits.
    enc = int((altitude_ft + 1000) / 25)
    alt = ((enc & 0x7F0) << 1) | 0x10 | (enc & 0x0F)

    yz, xz = cpr_encode(lat, lon, even)
    me = (_bits(11, 5)          # type code: airborne position
          + _bits(0, 2)         # surveillance status
          + _bits(0, 1)         # single antenna flag
          + _bits(alt, 12)
          + _bits(0, 1)         # time
          + _bits(0 if even else 1, 1)
          + _bits(yz, 17)
          + _bits(xz, 17))
    assert len(me) == 56, len(me)

    body = _pack(_bits(17, 5) + _bits(5, 3) + _bits(icao, 24) + me)
    return body + crc24(body).to_bytes(3, "big")


def identification(icao: int, callsign: str) -> bytes:
    """DF17 type code 4: aircraft identification, so the callsign is checkable."""
    charset = "#ABCDEFGHIJKLMNOPQRSTUVWXYZ#####_###############0123456789######"
    text = (callsign.upper() + "        ")[:8]
    me = _bits(4, 5) + _bits(0, 3)
    for ch in text:
        me += _bits(charset.index(ch) if ch in charset else 32, 6)
    assert len(me) == 56, len(me)
    body = _pack(_bits(17, 5) + _bits(5, 3) + _bits(icao, 24) + me)
    return body + crc24(body).to_bytes(3, "big")
