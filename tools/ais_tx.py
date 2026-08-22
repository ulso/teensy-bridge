#!/usr/bin/env python3
"""Transmits AIS position reports from a PlutoSDR, for testing a receiver.

# Why this exists

The AIS decoder had never seen a real signal. There is no marine traffic
within reach here, so it was only ever tested against its own encoder, which
proves the framing is self-consistent and nothing about the radio in front of
it -- the mixer, the decimator, the discriminator, the bit clock.

# On transmitting

AIS is a live marine safety service. Nothing here should reach an antenna: run
it into a cable, into a receiver you own. The defaults are built for that and
the gain is capped well below anything that could carry.

The gain is also the only thing protecting the receiver's front end, since a
Pluto reaches roughly +7 dBm flat out and a FUNcube Dongle's absolute maximum
is about +10 dBm. So it is set first, read back from the hardware, and the
transmitter refuses to start if the readback disagrees.
"""

import argparse
import sys
import time

import numpy as np

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from ais_frame import burst, position_report  # noqa: E402

BAUD = 9600
#: Modulation index 0.5, which is what makes this MSK rather than plain FSK.
DEVIATION_HZ = BAUD / 4
#: ITU-R M.1371 specifies BT = 0.4.
BT = 0.4
#: AIS 1 and AIS 2, as offsets from the 162.000 MHz the receiver centres on.
CHANNELS = {"a": 161_975_000, "b": 162_025_000}

#: How far the local oscillator is moved away from the wanted channel.
#:
#: A direct-conversion transmitter leaks its own oscillator, and that leakage
#: is a continuous carrier at whatever the oscillator is tuned to. Put the
#: oscillator on the channel and the leakage sits on top of the signal: sending
#: digital silence measured 151 in the channel against a floor of 143, which is
#: a jammer, not a transmitter. So the oscillator is moved aside and the signal
#: is mixed back up to the channel digitally, which puts the leakage 200 kHz
#: away -- outside the receiver's own window entirely.
LO_OFFSET_HZ = 200_000

#: The transmitter will not ask for more than this, whatever it is told.
#:
#: A Pluto reaches roughly +7 dBm flat out, so -40 dB of attenuation puts it
#: near -33 dBm. That is far below the +10 dBm a FUNcube front end is rated to
#: survive, and below the -20 dBm where it stops being linear -- but it is a
#: very strong signal for a receiver on the end of a cable with no path loss.
MAX_GAIN_DB = -40.0
#: Hardware minimum, and the default. It is not a useful transmit level: it
#: was chosen as a safe starting point and turned out to be some seventy
#: decibels below what a receiver on the far end of a cable can hear, which is
#: worth knowing before concluding that a decoder is broken.
MIN_GAIN_DB = -89.75



def tx_lo_power(sdr, on: bool):
    """Powers the transmit oscillator up or down.

    It defaults to down, and pushing a buffer does not raise it -- which is a
    quiet way to appear to transmit while emitting nothing at all. Every
    measurement then reads as a weak or missing signal: the receiver's noise
    floor still lifts a little from the board's own broadband hash, the
    spectrum shows something, and only the absence of any change with transmit
    gain gives it away.

    Found the hard way. With the oscillator down a tone measured 8 dB above the
    noise floor through a direct wire; with it up, 97 dB.
    """
    lo = next(c for c in sdr._ctx.find_device("ad9361-phy").channels
              if c.output and c.id == "altvoltage1")
    lo.attrs["powerdown"].value = "0" if on else "1"

def gaussian_taps(sps, span=4):
    """Gaussian pulse, normalised so the modulation index is preserved."""
    sigma = np.sqrt(np.log(2)) / (2 * np.pi * BT)
    t = np.arange(-span * sps / 2, span * sps / 2 + 1) / sps
    h = np.exp(-(t**2) / (2 * sigma**2))
    return h / h.sum()


def modulate(levels, fs):
    """NRZI levels -> complex baseband GMSK."""
    sps = int(round(fs / BAUD))
    nrz = np.repeat(np.array(levels, dtype=np.float64) * 2 - 1, sps)
    shaped = np.convolve(nrz, gaussian_taps(sps), mode="same")
    # Frequency to phase. The integral is what turns a frequency shift into a
    # continuous phase, which is why GMSK has no discontinuities to splatter.
    phase = np.cumsum(2 * np.pi * shaped * DEVIATION_HZ / fs)
    return np.exp(1j * phase)


def build(args, fs, lo_offset):
    payload = position_report(
        args.mmsi, args.lat, args.lon,
        sog_kn=args.sog, cog_deg=args.cog, second=int(time.time()) % 60,
    )
    iq = modulate(burst(payload), fs)
    # Mix up to sit at the channel once the offset oscillator brings it back.
    n = np.arange(len(iq))
    iq = iq * np.exp(2j * np.pi * lo_offset * n / fs)
    period = int(fs * args.period)
    if len(iq) > period:
        raise SystemExit(f"burst is {len(iq)} samples, longer than the {period} it repeats in")
    frame = np.zeros(period, dtype=complex)
    frame[: len(iq)] = iq
    # Near full scale. The floor the receiver sees is the transmitter's own
    # broadband noise, which attenuation lowers along with the signal -- so the
    # only way to sit further above it is to use the converter's full range.
    return payload, frame * (2**14 - 1)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--uri", default="ip:pluto.local")
    p.add_argument("--channel", choices=sorted(CHANNELS), default="a")
    p.add_argument("--gain", type=float, default=MIN_GAIN_DB,
                   help=f"TX gain in dB, at most {MAX_GAIN_DB}")
    p.add_argument("--seconds", type=float, default=30.0)
    p.add_argument("--period", type=float, default=0.1, help="seconds between bursts")
    p.add_argument("--mmsi", type=int, default=265999999)
    p.add_argument("--lat", type=float, default=59.32)
    p.add_argument("--lon", type=float, default=18.07)
    p.add_argument("--sog", type=float, default=7.2)
    p.add_argument("--cog", type=float, default=143.0)
    p.add_argument("--lo-offset", type=float, default=LO_OFFSET_HZ,
                   help="hertz to move the oscillator aside; 0 puts it on the channel")
    p.add_argument("--dry-run", action="store_true", help="build and describe, transmit nothing")
    args = p.parse_args()

    if args.gain > MAX_GAIN_DB:
        raise SystemExit(f"refusing {args.gain} dB: the cap is {MAX_GAIN_DB} dB")

    fs = BAUD * 100
    payload, frame = build(args, fs, args.lo_offset)
    print(f"payload   {payload.hex()}")
    print(f"vessel    MMSI {args.mmsi} at {args.lat:.4f}, {args.lon:.4f}, "
          f"{args.sog} kn, {args.cog} deg")
    print(f"signal    {CHANNELS[args.channel]/1e6:.3f} MHz, {fs/1e3:.0f} kSps, "
          f"burst every {args.period*1000:.0f} ms")
    if args.dry_run:
        peak = np.abs(frame).max()
        print(f"dry run   {len(frame)} samples, peak {peak:.0f} of 16384, nothing transmitted")
        return

    import adi
    sdr = adi.Pluto(uri=args.uri)
    try:
        sdr.tx_destroy_buffer()
        # Gain before anything else, and verified: it is the only thing
        # between a Pluto at full output and the receiver's front end.
        sdr.tx_hardwaregain_chan0 = args.gain
        readback = float(sdr.tx_hardwaregain_chan0)
        if abs(readback - args.gain) > 0.5:
            raise SystemExit(f"gain readback {readback} dB does not match {args.gain} dB -- not transmitting")
        print(f"gain      {readback} dB, confirmed by readback")

        sdr.tx_lo = int(CHANNELS[args.channel] - args.lo_offset)
        sdr.sample_rate = int(fs)
        # Wide enough to pass the signal at its digital offset.
        sdr.tx_rf_bandwidth = int(1e6)
        print(f"lo        {sdr.tx_lo/1e6:.3f} MHz, signal mixed up {args.lo_offset/1e3:.0f} kHz "
              f"to {CHANNELS[args.channel]/1e6:.3f} MHz")
        sdr.tx_cyclic_buffer = True
        sdr.tx(frame)
        tx_lo_power(sdr, True)
        time.sleep(0.2)
        print(f"transmitting for {args.seconds:.0f} s -- ctrl-C to stop")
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
