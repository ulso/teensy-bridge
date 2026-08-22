#!/usr/bin/env python3
"""Checks a PlutoSDR's transmit path, and says which half is at fault.

Run it with a cable from TX to RX. It sends a tone twice: once through the
AD9361's internal digital loopback, which never leaves the chip, and once for
real. The first result covers everything up to the converter -- buffers,
sample rate, gain, the tone itself. The second adds the output stage, the
connectors and the cable.

Both good: the radio works.
Digital good, cable bad: the fault is outside the chip -- cable, adapters, or
    the wrong port. This is what a dead cable looks like, and it is worth
    ruling out before suspecting anything subtler; a loose cable still couples
    enough across a bench to lift a nearby receiver's noise floor, which reads
    convincingly like a working link that will not decode.
Both bad: the device or its configuration.
"""

import time

import numpy as np

FS = 960_000
TONE_HZ = 100_000
#: Well below the receiver's damage threshold with a direct cable.
TX_GAIN_DB = -20


def measure(sdr, tone):
    sdr.rx()
    x = sdr.rx()
    sp = np.abs(np.fft.fftshift(np.fft.fft(x * np.hanning(len(x)))))
    f = np.fft.fftshift(np.fft.fftfreq(len(x), 1 / FS))
    k = int(np.argmin(np.abs(f - tone)))
    peak = sp[max(0, k - 30) : k + 30].max()
    return 20 * np.log10(peak / np.median(sp)), np.abs(x).max()


def main(uri="ip:pluto.local", lo=161_975_000):
    import adi

    sdr = adi.Pluto(uri=uri)
    phy = sdr._ctx.find_device("ad9361-phy")
    try:
        sdr.tx_destroy_buffer()
        sdr.sample_rate = FS
        sdr.tx_lo = sdr.rx_lo = int(lo)
        sdr.tx_rf_bandwidth = sdr.rx_rf_bandwidth = int(1e6)
        sdr.gain_control_mode_chan0 = "manual"
        sdr.rx_hardwaregain_chan0 = 20
        sdr.rx_buffer_size = 32768
        sdr.tx_hardwaregain_chan0 = TX_GAIN_DB

        n = np.arange(32768)
        cw = np.exp(2j * np.pi * TONE_HZ * n / FS) * (2**14 - 1)

        results = {}
        for mode, label in (("1", "digital loopback"), ("0", "through the cable")):
            phy.debug_attrs["loopback"].value = mode
            sdr.tx_destroy_buffer()
            sdr.tx_cyclic_buffer = True
            sdr.tx(cw)
            time.sleep(0.5)
            snr, peak = measure(sdr, TONE_HZ)
            results[label] = snr
            print(f"  {label:20} {snr:6.1f} dB above floor   peak {peak:8.1f}")

        digital = results["digital loopback"] > 40
        rf = results["through the cable"] > 40
        print()
        if digital and rf:
            print("  Both paths good.")
        elif digital:
            print("  Digital path good, RF path dead: cable, adapters or the wrong port.")
        else:
            print("  Digital path dead: the device or its configuration, not the cable.")
    finally:
        try:
            phy.debug_attrs["loopback"].value = "0"
        except Exception:
            pass
        sdr.tx_destroy_buffer()
        sdr.tx_hardwaregain_chan0 = -89.75


if __name__ == "__main__":
    main()
