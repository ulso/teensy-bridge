#!/usr/bin/env python3
"""Transmits ADS-B extended squitters from a PlutoSDR, for testing a receiver.

# On transmitting

1090 MHz is aviation safety spectrum and these frames describe an aircraft
that does not exist. Nothing here should reach an antenna: cable only, into a
receiver you own, at a level that cannot carry. The gain is capped well below
anything that could, and defaults to the hardware minimum.

# The signal

Pulse position modulation at 1 Mbit/s. Each bit occupies a microsecond and is
a half-microsecond pulse in either the first half (a one) or the second (a
zero), preceded by a 8 us preamble whose four pulses at 0, 1, 3.5 and 4.5 us
are what a receiver correlates against. A frame is 120 us all told.

Positions go out as even/odd pairs, because Compact Position Reporting sends a
fraction of a zone rather than a latitude, and a receiver needs one of each
format before it can place the aircraft at all.
"""

import argparse, sys, time
import numpy as np

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from adsb_frame import airborne_position, identification  # noqa: E402
from ais_tx import tx_lo_power  # noqa: E402

FS = 8_000_000
FREQ_HZ = 1_090_000_000
#: Moved aside so the transmitter's own oscillator leakage is not sitting on
#: the channel; see the note in ais_tx.
LO_OFFSET_HZ = 2_000_000

MAX_GAIN_DB = -40.0
MIN_GAIN_DB = -89.75


def modulate(frame: bytes) -> np.ndarray:
    """One frame to a complex envelope: preamble, then PPM data."""
    sps = FS // 1_000_000          # samples per microsecond
    half = sps // 2
    env = np.zeros(120 * sps)
    for us in (0.0, 1.0, 3.5, 4.5):
        start = int(us * sps)
        env[start:start + half] = 1.0
    for i, byte in enumerate(frame):
        for b in range(8):
            bit = (byte >> (7 - b)) & 1
            at = (8 + i * 8 + b) * sps
            env[at:at + half] = 1.0 if bit else 0.0
            env[at + half:at + sps] = 0.0 if bit else 1.0
    return env.astype(complex)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--uri", default="ip:pluto.local")
    p.add_argument("--gain", type=float, default=MIN_GAIN_DB)
    p.add_argument("--seconds", type=float, default=30.0)
    p.add_argument("--icao", type=lambda v: int(v, 16), default=0x4CA1FA)
    p.add_argument("--callsign", default="SASTEST")
    p.add_argument("--lat", type=float, default=59.3251)
    p.add_argument("--lon", type=float, default=18.0711)
    p.add_argument("--altitude", type=int, default=30000)
    p.add_argument("--rate", type=float, default=50.0, help="frames per second")
    p.add_argument("--dry-run", action="store_true")
    args = p.parse_args()

    if args.gain > MAX_GAIN_DB:
        raise SystemExit(f"refusing {args.gain} dB: the cap is {MAX_GAIN_DB} dB")

    frames = [
        identification(args.icao, args.callsign),
        airborne_position(args.icao, args.lat, args.lon, args.altitude, True),
        airborne_position(args.icao, args.lat, args.lon, args.altitude, False),
    ]
    slot = int(FS / args.rate)
    buf = np.zeros(slot * len(frames), dtype=complex)
    for i, f in enumerate(frames):
        m = modulate(f)
        buf[i * slot:i * slot + len(m)] = m

    n = np.arange(len(buf))
    buf = buf * np.exp(2j * np.pi * LO_OFFSET_HZ * n / FS) * (2**14 - 1)

    print(f"aircraft  ICAO {args.icao:06X} '{args.callsign}' at {args.lat:.4f}, "
          f"{args.lon:.4f}, {args.altitude} ft")
    print(f"frames    {[f.hex().upper() for f in frames]}")
    print(f"signal    {FREQ_HZ/1e6:.3f} MHz, {FS/1e6:.0f} Msps, {args.rate:.0f} frames/s")
    if args.dry_run:
        print(f"dry run   {len(buf)} samples, peak {np.abs(buf).max():.0f}, nothing transmitted")
        return

    import adi
    sdr = adi.Pluto(uri=args.uri)
    try:
        sdr.tx_destroy_buffer()
        sdr.tx_hardwaregain_chan0 = args.gain
        rb = float(sdr.tx_hardwaregain_chan0)
        if abs(rb - args.gain) > 0.5:
            raise SystemExit(f"gain readback {rb} dB does not match {args.gain} -- not transmitting")
        print(f"gain      {rb} dB, confirmed by readback")
        sdr.sample_rate = int(FS)
        sdr.tx_lo = int(FREQ_HZ - LO_OFFSET_HZ)
        sdr.tx_rf_bandwidth = int(10e6)
        sdr.tx_cyclic_buffer = True
        sdr.tx(buf)
        tx_lo_power(sdr, True)
        time.sleep(0.2)
        print(f"transmitting for {args.seconds:.0f} s")
        time.sleep(args.seconds)
    finally:
        try:
            tx_lo_power(sdr, False)
            sdr.tx_destroy_buffer()
            sdr.tx_hardwaregain_chan0 = MIN_GAIN_DB
            print(f"stopped, gain returned to {MIN_GAIN_DB} dB")
        except Exception as e:
            print(f"could not clean up: {e}")


if __name__ == "__main__":
    main()
