# Status and next steps

Snapshot of where the project stands, so nothing depends on a chat session
being open.

## Working, verified on hardware

- **embassy-time driver** on GPT2, zero drift measured over minutes.
- **embassy-usb device driver** for the i.MXRT ChipIdea controller. Enumerates
  at high speed as CDC-NCM.
- **Networking**: embassy-net at 192.168.7.1, DHCP server, mDNS/DNS-SD as
  `teensy-bridge.local`.
- **EHCI host driver**: clocks, PHY, VBUS, port reset, hot-plug, control
  transfers, enumeration, configuration parsing, bulk in/out.
- **CDC-ACM bridge** on TCP 7000. Verified with a BleuIO: 276 bytes of AT
  traffic in one session, no transfer errors, link stable.
- Services advertised: `_rtl_tcp._tcp` (1234) and `_usbserial._tcp` (7000,
  only while a device is attached).

## Known issues

1. **Second TCP session on 7000 receives nothing.** The bridge leaves a bulk
   IN read posted when a client disconnects, so the next session waits on a
   stale descriptor. Cannot be fixed by cancelling: rewriting a queue head
   that is still linked into the running async schedule is what caused an
   earlier TransferFailed cascade. Either implement the proper EHCI
   unlink / async-advance-doorbell / relink sequence, or drain any completed
   transfer at session start (simpler, probably sufficient).

2. **`_rtl_tcp._tcp` is advertised with nothing listening.** Either implement
   the server or stop advertising it.

3. **`AUTO_RESET_ON_LINK_FAILURE` in `main.rs` is a debugging harness**, not a
   feature. It reboots if the link does not come up within 12s. It was built
   for a misdiagnosis (the link comes up fine and used to die later) and
   should be removed or reconsidered.

## Next feature: RTL-SDR

Needs real work in the transfer layer, not reuse:

- Bulk completion is **polled at 1ms with a single 512-byte bounce buffer**.
  An RTL-SDR at 2.048 Msps needs ~4 MB/s sustained, which requires
  interrupt-driven completion and a multi-descriptor ring.
- Then the RTL2832U + R828D driver itself, including the V4's quirks: low-IF
  rather than zero-IF, page1 reg 0xb1 = 0x1a, page0 reg 0x08 = 0x4d, and the
  HF upconverter below 28.8 MHz with an inverted spectrum.
- Then the `rtl_tcp` protocol server.

## Bugs worth remembering

Three bulk-transfer bugs, all the same mistake: assuming ownership of state
that belongs to something else.

- The **queue head** owns the DATA0/DATA1 toggle when DTC is clear. `queue()`
  zeroed the overlay token, which reset it every transfer: one exchange
  worked, the next desynchronised, the queue head halted, and the whole
  network link died. A test asserted `token == 0`, so it encoded the bug and
  passed.
- The **controller** owns an in-flight descriptor. Cancelling in place
  corrupted the endpoint; reads are now left posted instead.
- `wait_read_ready` reports **data**, not connection state, so a peer closing
  without data was never noticed and the bridge served one client forever.

## Tooling

`tools/` holds Beagle 480 capture scripts. Two hard-won lessons are baked in:
the tap must be on the target's own link (the first captures were recording
the analyzer's own uplink), and a USB reset is reported repeatedly, so
decoder state must not be cleared on each report.

Logging is defmt over LPUART6 to an FTDI at 1 Mbaud; see README.
