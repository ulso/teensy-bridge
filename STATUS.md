# Status and next steps

Snapshot of where the project stands, so nothing depends on a chat session
being open.

## Working, verified on hardware

- **embassy-time driver** on GPT2, zero drift measured over minutes.
- **embassy-usb device driver** for the i.MXRT ChipIdea controller. Enumerates
  at high speed as CDC-NCM.
- **Networking**: embassy-net at 192.168.10.1 and `fe80::8842:76ff:fe01:1`,
  DHCP server, mDNS/DNS-SD as `teensy-bridge.local`.
- **EHCI host driver**: clocks, PHY, VBUS, port reset, hot-plug, control
  transfers, enumeration, configuration parsing, bulk in/out.
- **CDC-ACM bridge** on TCP 7000. Verified with a BleuIO: 276 bytes of AT
  traffic in one session, no transfer errors, link stable.
- **RTL-SDR (RTL2832U + R828D)**: tuner PLL locks from the 40 m band to
  1090 MHz, gain control, streaming ring with zero overruns at every rate.
- **`rtl_tcp` server** on 1234. 65 MB with zero overruns, driven by SDR++ on
  macOS and CoronaSDR on iPad and iPhone.
- **Browser spectrum analyser**: FFT waterfall, click-to-tune, drag panning,
  hover readout, passband overlay. Served from the board itself.
- **Demodulation**: WFM, NFM, AM, USB, LSB, CW, with 50 us de-emphasis.
  **FM stereo** confirmed by ear on a real broadcast.
- **ADS-B**: DF17 decoded with CRC and CPR position, aircraft plotted with
  callsigns. Verified against real traffic over Stockholm.
- Services advertised: `_rtl_tcp._tcp` (1234) and `_usbserial._tcp` (7000,
  only while a device is attached).

Headroom: `.text` 215 KiB of the 224 KiB ITCM region, stack high water 38% of
48 KiB, and ~23% of a core with the spectrum running.

### Verified across four host platforms

macOS, iOS, Windows 11 Pro and Linux (Raspberry Pi 5), each bringing the link
up in about half a second, with the spectrum page, WFM stereo, retuning and
ADS-B all exercised. Three of those are independent CDC-NCM implementations,
which is the real significance: the link failure this project carried for
months was blamed on macOS for most of its life, and the same descriptor now
works everywhere. A protocol bug, not a host quirk.

They do not drive the interface the same way, and the differences are worth
knowing when reading a capture:

- One host activates the data interface, deactivates it, and reactivates it
  again about 20 ms later. That is legal, and it is the sequence
  `Ep::wait_complete` had no way back from -- caught here in the wild, and
  recovered from in 551 ms.
- Linux binds `cdc_ncm` and activates once, with no such churn; link up in
  614 ms.
- Windows sends no control traffic at all after enumerating -- `setups` sat
  unchanged for minutes -- where macOS keeps nudging.
- The host-side MAC is locally administered, so `systemd` will not name the
  interface from it. On Linux expect `usb0`, not `enx8a4276010002`.
- Linux takes the interface's carrier state straight from the
  NETWORK_CONNECTION notification, so `LOWER_UP` there is a direct check on
  the `bInterval` fix. `NO-CARRIER` with an address configured would be the
  old bug's fingerprint.

## Known issues

1. **A second client on port 7000 within ~100 ms of the first disconnecting
   can be refused.** The socket is closed and re-accepted with a short settle
   delay; a reconnect inside that window meets a socket still tearing down.
   Retrying connects. Not diagnosed further.

2. **`opt-level = "s"` took a bus fault: solved, December 2026.** With `"s"`
   the board faulted in the USB host interrupt soon after the radio started
   streaming, and `"z"` was used instead from August on. The December fault
   record settled it: `far=0x1fffebb0`, five kilobytes below the bottom of
   DTCM, written from inside the fault logger -- the stack had overflowed.
   August's "ruled out" measured the high water under `"z"`; `"s"` inlines the
   large constructors and their temporaries pile up in one frame.

   What used the stack: each `Nco` built a four-kilobyte sine table on the
   stack on its way into place, and there were five of them (audio chain,
   stereo pilot, sideband shifter, two AIS channels), inside constructors
   that were already large -- `Chain::new` had a 17.5 KB frame,
   `ais_rx::Receiver::new` 11.5 KB, the USB host task's poll 13.9 KB. One
   shared table, computed at compile time and placed in DTCM, cut those to
   5.3, 3.3 and 5.7 KB, the high water under `"z"` from 76% to 27%, and freed
   20 KB of DTCM. `"s"` then peaks at 35% and runs: rtl_tcp at 4096 kB/s with
   no overruns, ADS-B, AIS and every audio mode.

   And `"z"` was not free. It left every per-sample helper a function call,
   and the audio chain cost three times what it did in August: wide FM in
   stereo at 90% of a core, which is what made it stutter, and sideband far
   past 100%. Under `"s"` stereo is 46% and every mode delivers 100% of its
   audio.

3. **`AUTO_RESET_ON_LINK_FAILURE` in `main.rs` is load-bearing.** It now
   covers the whole life of the link, not just the first bring-up. That gap
   was real: the host can drop the interface after it has come up, and once
   `wait_link_up` had returned there was nothing left to recover it -- the
   board sat alive, streaming and unreachable, observed at 100 s of uptime
   reading `link sample DOWN`. With the down-watch, 20 of 20 forced
   re-enumerations recovered, against 2, 3 and 13 permanent failures in the
   runs before it. It reboots
   if the link does not come up within 12s. It began as a debugging harness
   and this file previously called it redundant; measurement says otherwise.
   About a third of re-enumerations still fail to link, and this is what
   turns each one into a 12-second retry instead of a dead link. Do not remove
   it until the failure below is actually understood.

4. **Bulk transfers are polled with a single 512-byte bounce buffer.** Fine
   for a serial console, nowhere near enough for the SDR. See below.

## Corrected diagnosis: the "second session" bug

An earlier note here claimed a second TCP session on port 7000 received
nothing because a stale bulk IN read was left posted across sessions. That was
wrong, and the measurement that disproved it is worth keeping: the number of
bytes returned tracked **how long the client held stdin open**, not which
session it was.

    sleep 2, nc -w 5  ->  126 bytes (complete)
    sleep 1, nc -w 3  ->    7 bytes (truncated)
    no sleep          ->    0 bytes

The main cause was the bridge ending the session on `!may_recv()`.
`may_recv` reports the peer's *sending* half, not its liveness. A client doing
`printf 'AT' | nc host 7000` half-closes the instant the command is written
and then waits for the reply -- the ordinary shape of a request/response
client. The bridge now continues draining device to client after a half-close,
bounded so a peer that never fully closes cannot hold the single session open.
That fix took an immediate-half-close client from 0 bytes to a full response.

A smaller, separate issue remains and is **not** a descriptor bug either: with
one socket there is a brief window between a client disconnecting and `accept`
being reached again, and a SYN arriving in it is dropped. Measured behaviour is
racy rather than a clean threshold -- 0s failed, 0.05s worked, 0.1s failed,
0.25s and beyond always worked. Teardown now skips the abort when the peer
closed first, which shrinks the window. Closing it entirely needs alternating
sockets or an accept backlog; not worth it for a serial console, but it would
matter for a service expected to take rapid reconnections.

## Next feature: RTL-SDR

Needs real work in the transfer layer, not reuse:

- Bulk completion is **polled at 1ms with a single 512-byte bounce buffer**.
  An RTL-SDR at 2.048 Msps needs ~4 MB/s sustained, which requires
  interrupt-driven completion and a multi-descriptor ring.
- Then the RTL2832U + R828D driver itself, including the V4's quirks: low-IF
  rather than zero-IF, page1 reg 0xb1 = 0x1a, page0 reg 0x08 = 0x4d, and the
  HF upconverter below 28.8 MHz (not inverted, despite what this said
  until 21 Dec 2026 -- see "Spectrum inversion").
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

## Streaming transfer layer (done)

`crates/imxrt-usbh/src/interrupt.rs`, `ring.rs`, `stream.rs`.

Completion is interrupt-driven with a 2 ms backstop timer. EHCI has no
per-endpoint completion register -- unlike the device side's `ENDPTCOMPLETE`,
`USBSTS.UI` means only "some IOC descriptor finished" -- so the handler bumps a
generation counter and wakes all waiters, each re-checking its own descriptors.
Waiters sample the generation *before* inspecting descriptors, so a completion
landing in that gap is not lost.

`StreamPipe` keeps `RING_SLOTS` (4) transfers in flight over a circular qTD
chain, each slot one 4 KiB page. Bulk IN for the serial bridge already runs
through it, so it is exercised by ordinary use.

Verified on hardware: margin 10/10, zero overruns, five consecutive identical
127-byte `ATI` responses.

### Not yet measured

**Throughput has not been benchmarked.** The only device attached is a
full-speed (12 Mbit/s) CDC-ACM adapter, which cannot demonstrate the ~4 MB/s
that 2.048 Msps needs. A real number requires a device that can source it, so
the benchmark belongs at the first RTL-SDR milestone -- the RTL2832U will
stream from its bulk endpoint before the R828D is tuned correctly, which makes
"garbage samples at full rate" a usable throughput test that does not depend on
the tuner driver being right.

### Debugging note

Boot now reaches a configured link in about 0.6 s. This note used to say ~26 s
and blamed the CDC-NCM link; both halves were wrong. The 22 seconds were the
`diag::stage` blink codes busy-waiting (now off), and the link took 4 s because
of the `bInterval` bug, not because links are slow.

The reason it took so long to see that is worth keeping: **`defmt-print` output
through a pipe arrives in bursts**, so timestamps taken on the host measure
when the pipe flushed, not when the board logged. Every log line now carries
board time -- trust that, and nothing else, for anything finer than seconds.
The FTDI also holds a surprising amount of backlog, so the first screenful
after connecting is usually stale: reset the board with `r` and read forward,
rather than drawing conclusions from the tail of a buffer.

`b` on the log UART enters the HalfKay bootloader via `bkpt #251`, so
reflashing no longer needs the program button.

## RTL2832U (staged bring-up, awaiting hardware)

`crates/rtl2832/` holds the register encodings with 14 tests; `firmware/src/rtlsdr.rs`
drives them. The dispatch in `usb_host.rs` routes VID 0x0bda / PID 0x2832 or
0x2838 to the SDR path and everything else to the serial bridge.

**Deliberately staged without the tuner.** The chip streams from its bulk
endpoint whether or not the R828D is configured -- noise instead of signal, but
at the full rate. Bringing up the demodulator alone therefore measures the
transfer layer by itself, before any tuner code exists to be blamed for a
shortfall or to hide one. The benchmark reports kB/s against the 4096 kB/s that
2.048 Msps of 8-bit I/Q needs.

Two encoding errors the tests caught, both of which would have failed quietly:

- The sample rate range is a **gap**, not an interval. Around 450 kHz the
  resampler ratio is exactly 0x1000_0000, which masks to zero and cannot be
  encoded. 300--900 kHz is forbidden for that reason.
- The demodulator write flush reads **page 0x0a, register 0x01** -- not page
  0x01, register 0x0a. The swapped version addresses a register that exists, so
  it would have looked like it worked.

### Throughput: measured, not the bottleneck

| Rate | Delivered | Needed | Overruns | Ring margin |
|---|---|---|---|---|
| 2.048 Msps | 4096 kB/s | 4096 | 0 | 10/10 |
| 2.4 Msps | 4801 kB/s | 4800 | 0 | 10/10 |
| 3.2 Msps | 6386 kB/s | 6400 | 0 | 10/10 |

Zero overruns and a full ring at every rate: the transfer layer is not the
limiting factor anywhere in the dongle's range. 6386 kB/s sustained is ~56%
above what 2.048 Msps needs, which is the headroom `rtl_tcp` will spend.

The 0.2% shortfall at 3.2 Msps is the dongle, not the host -- the ring never
ran dry, so nothing was dropped on our side. 3.2 Msps is outside the RTL2832U's
reliable range and is known to drop samples at the source; 2.4 Msps is the
practical maximum.

**A mismeasurement worth recording.** The first sweep reported 4 kB/s at
2.4 Msps and read as a hard ceiling. It was not: changing the sample rate
soft-resets the demodulator and flushes the endpoint FIFO, which also resets
the device's data toggle, and a ring still holding the old toggle receives
nothing at all. 4 kB/s with 100 empty polls is a stall, not a shortfall -- the
empty-poll count is what distinguishes them, which is why the benchmark reports
it.

### Next

1. The R828D tuner the R828D tuner: I2C 0x74 via the repeater, low IF (`V4_LOW_IF`), and
   below 28.8 MHz the V4 upconverts by the crystal frequency (spectrum
   upright; see "Spectrum inversion").
3. Then the `rtl_tcp` server on port 1234, which is already advertised.

## R828D tuner (done -- PLL locks across the range)

`crates/rtl2832/src/r82xx.rs` holds the register tables and PLL arithmetic with
host tests; `firmware/src/rtlsdr.rs` drives them.

Verified on hardware, PLL lock reported by the tuner itself:

| Wanted | LO | mix_div | nint | sdm | PLL |
|---|---|---|---|---|---|
| 7.1 MHz (upconverted to 35.9) | 39.47 MHz | 64 | 43 | 56070 | LOCKED |
| 100 MHz | 103.57 MHz | 32 | 57 | 35317 | LOCKED |
| 433.92 MHz | 437.49 MHz | 8 | 60 | 49971 | LOCKED |
| 868 MHz | 871.57 MHz | 4 | 60 | 34452 | LOCKED |
| 1090 MHz | 1093.57 MHz | 2 | 37 | 63647 | LOCKED |

The register values the hardware locked on match the host test vectors exactly.
Lock is the tuner's own answer, so this tests the divider arithmetic rather
than checking it looks reasonable.

### Provenance and licensing

Written against `rs-rtl` (MIT, Copyright 2025 Xavier Olive), a pure-Rust
RTL-SDR driver whose own comments state it matches librtlsdr's algorithms.
librtlsdr itself is GPL-2.0. The workspace stays `MIT OR Apache-2.0`, matching
rs-rtl's terms, and both are credited in the module. Most of the content is
dictated by the silicon, which is why independent implementations converge --
but the provenance is one hop from GPL, not clean-room, and that is recorded
here rather than glossed over.

### Three things the reference corrected

- **Crystal.** The Blog V4's R828D runs from the RTL2832U's 28.8 MHz crystal,
  not the 16 MHz librtlsdr assigns to every R828D. Using 16 would have put
  every frequency out by a factor of 1.8 while still locking.
- **`0xb1 = 0x1a` / `0x08 = 0x4d` are not V4 quirks.** They apply to any R820T
  or R828D and mean "disable zero-IF" and "in-phase ADC only". My earlier note
  had the values right and the reason wrong.
- **I2C messages cap at 8 bytes**, address byte included. The initial register
  load has to be chunked; the repeater rejects a longer transfer outright
  rather than splitting it.

### Gain (done)

Automatic and manual, verified on hardware: a request of 300 tenths dB lands on
328 (LNA index 9, mixer index 8). The achieved figure is reported, not the
request -- the steps are uneven and reporting the request would misstate the
receiver's sensitivity.

The stepping has a genuine quirk: the **last mixer step is negative**, so an
unclamped request past the maximum takes it and ends at 488 -- less gain than
asking for 496. Requests are clamped to 496, which makes the result monotonic
across the whole supported range. A test sweeps every tenth of a dB rather than
sampling, because the reversal is one step wide and a coarse sweep steps over
it -- as my first version of that test did.

### Spectrum inversion (corrected 21 Dec 2026)

**Correction:** the upconverter does *not* flip the spectrum -- it adds the
crystal frequency, and a sum keeps the order. The first test on the air
(40 m, 21 Dec 2026) showed strong stations on the wrong side of the centre
and no FT8 decode in nine slots; with the flip removed, FT8 decoded in the
first slot. `r82xx::V4_UPCONVERTER_INVERTS` is now `false`. The same day the
driver started selecting the V4's HF input (cable 2, air input off) below
28.8 MHz; before that HF had never been tried. The text below is the
original design, kept for the conjugation details.

Below 28.8 MHz the V4 reaches the tuner through an upconverter that flips the
spectrum. `negate_q` conjugates the stream, and every consumer reads through
`rtlsdr::read_samples`, which applies it when the current frequency needs it.
Negation is `256 - q` in offset binary with the one unrepresentable value
clamped, rather than the usual `!q`, which is a half-LSB off and leaves a DC
offset on Q.

Throughput is unchanged with the correction in the path: 4096 kB/s, zero
overruns.

## rtl_tcp (done -- the original brief is complete)

`crates/rtl2832/src/rtl_tcp.rs` holds the wire protocol with 9 tests;
`firmware/src/rtl_tcp.rs` is the server. Port 1234, advertised over DNS-SD
since day one, finally has something behind it.

Measured with a real client over TCP, over CDC-NCM, over USB:

```
rtl_tcp: 4096 kB/s now, 61210624 bytes total, 0 ring overruns, margin 10/10
rtl_tcp: session ended, 65363968 bytes in 16019 ms (4080 kB/s), 0 overruns
```

**Zero overruns across 65 MB at the full 2.048 Msps.** The transfer layer, the
network stack and TCP together carry the radio without dropping a sample. The
small client-side deficit is connection setup inside the measurement window,
not lost data -- the board's own overrun count is the authoritative answer and
it is zero.

Greeting verified: magic `RTL0`, tuner type 6 (R828D), 29 gains. Frequency,
gain mode, gain and gain-by-index commands are acted on; the rest are accepted
and ignored, because dropping a connection over an unimplemented opcode is
worse than carrying on at the current setting.

### Two bugs this found

**The FIFO must be reset per session, not per boot.** The first client worked
and the second received a few seconds of samples and then silence. While no
client is connected the dongle keeps sampling with nobody reading; its FIFO
overflows and it stops sending. The host ring stayed full and reported no
overruns throughout, correctly -- the fault was upstream of it. librtlsdr
resets the FIFO before every capture and now so does this.

**A rate averaged since the session start hides a stall.** The throughput line
read 2551 then 1275 then 850 kB/s while the byte count sat frozen: a dead
stream presented as a gently declining rate. It now measures over the reporting
window, so a stall reads as zero.
- **The intermittent CDC-NCM link failure at boot. Partly explained, NOT
  fixed.** An earlier version of this section said "Solved". That was wrong,
  and measuring it is what showed so.

  `tools/link_cycle_test.py` reboots the board repeatedly and times how long
  the host takes to get a working address. Over 60 cycles: **38 linked on the
  first attempt, 22 did not** -- roughly a one-in-three failure rate, which is
  about where this started. Failures are quantised at ~12.5 s intervals,
  one `LINK_DEADLINE` apart, because the board reboots and retries; five
  cycles needed two or more retries and five never came back within 60 s.
  Routing the reset through the USB detach made no significant difference
  (21/30 vs 17/30, about one standard error apart at n=30).

  So `AUTO_RESET_ON_LINK_FAILURE` is **not** redundant, contrary to what this
  file said after the bInterval fix. It is load-bearing: it is why a failure
  shows up as plugging in taking 16 seconds instead of 4, rather than as a
  dead board, and it is why this looked fixed in ordinary use.

  What the bInterval fix did achieve is real and separate: it removed a
  *deterministic* four-second delay from every successful link-up, taking it
  to 7 ms. It was a genuine protocol bug. It simply was not the only one, and
  fixing it uncovered rather than resolved this.

  **The failure on the wire.** Captured with the Beagle while cycling the
  link. Every failing attach has the same shape, and successes simply lack the
  middle line:

      4971.714  SET_INTERFACE iface=1 alt=1
      4986.578  SET_INTERFACE iface=1 alt=0     <- host reverts, 15 ms later
      5059.217  NOTIFY NETWORK_CONNECTION       <- too late to matter
      16472.587 RESET                           <- 11.9 s later, our deadline

  Reverts have been measured as fast as 6 ms after the activation.

  The host activates the data interface, deactivates it 15 to 35 ms later, and
  never comes back.

  **Refuted: that we lose a race against the notification.** The notification
  can only leave at an interrupt-poll boundary, and `bInterval` had it at
  128 ms, so the obvious reading was that it arrives after the host has given
  up. Capping the poll at 1 ms -- 128 times faster -- was measured over 30
  reboots and changed the first-attempt rate not at all: 17/30, against 17/30
  and 21/30 at the slow setting. The cap is reverted, with the measurement in
  the code so it is not tried again. Whatever makes the host deactivate, it is
  not our timing.

  It did make failures *permanent* rather than self-healing, which is how the
  gap below was found.

  **Refuted: that the missing CONNECTION_SPEED_CHANGE is the cause.**
  `embassy-usb` sends only NETWORK_CONNECTION, where CDC-NCM 1.0 section 7.1
  has the device send the connection speed first. That is a real
  specification deviation and worth reporting upstream, but it is not this
  bug. Tested by vendoring the crate and patching `wait_connection`, verified
  on the wire -- notification 0x2A carrying 480 Mbit/s in each direction, as
  two packets because the endpoint's max packet size is 8. First-attempt
  success was 11/20, indistinguishable from every other configuration. The
  fork was reverted: a silent fork of a core dependency is not worth carrying
  for a change that fixes nothing.

  **What that run did establish, which is worth more than its hypothesis.**
  The extra notification spans three poll periods, so NETWORK_CONNECTION
  arrived 349 ms and 384 ms after the interface was activated -- and those
  attaches *succeeded*. The failures reverted after 72, 17, 10, 7 and **6 ms**.

  Nothing the device sends can arrive in 6 ms. The host's decision is made
  early and is independent of the notification endpoint entirely -- content
  and timing, in both directions. That closes off the whole "we answered too
  slowly" family, which had by then absorbed three separate attempts.

  **The control plane is identical.** 78 attaches captured with every control
  transfer decoded, then diffed by `tools/diff_attaches.py`: successes and
  failures make exactly the same requests, in the same order, with the same
  lengths, every one ACKed. The only difference in a failing attach is the
  extra `SET_INTERFACE alt=0` at the end.

  **The control payloads are identical too.** `tools/capture_payloads.py`
  records the bytes returned by each control IN transfer and groups them by
  attach. Across 23 attaches -- 16 good, 7 reverted -- every response was
  byte-for-byte the same, including the full 94-byte configuration descriptor
  and the 28-byte GET_NTB_PARAMETERS. So it is not stale buffers, not a
  truncated descriptor, not wrong NTB limits. (The first version of that tool
  keyed on the request alone and so compared only the 9-byte configuration
  descriptor read, silently excluding the 94-byte one. The key now includes
  the requested length.)

  **What does differ is the host's own timing.** Between SET_CONFIGURATION and
  SET_INTERFACE alt=1:

      success: 241 243 246 247 248 249 250 253 254 254 254 255 256 261 261
               262 263 263 264 269 270 270 271 279 293 301 315 322 323
      failure: 254 275 278 281 283 293 298 304 309 312 314 315 316 323 323
               325 328 328 328 331 345 362 437

  A line at about 272 ms puts 23 of 29 successes below it and 1 of 23 failures.
  Enumeration up to SET_CONFIGURATION takes the same 75 ms either way, so the
  divergence is entirely in the window after it -- a window in which every one
  of our answers was identical and immediate.

  That points at the host: the same stimulus produces two different outcomes,
  and the predictor is how long macOS itself takes to get around to activating
  the interface.

  **macOS logs its own NCM driver, and it is withdrawing the link itself.**
  `log show --predicate 'process == "kernel"'` carries `AppleUSBNCM`
  messages. A healthy attach reads:

      AppleUSBNCMControl::allocateResources: returning 1, INT EP 0x81
      AppleUSBNCMData::start: result 1
      AppleUSBNCMData::setupDataTransfers: result: 1, IN EP 0x82, OUT EP 0x1
      AppleUSBNCMData::updateLinkStatus: linkStatus 1

  A failing one is identical -- every step succeeds, `result 1` throughout,
  `linkStatus 1` reached -- and is then followed by `linkStatus 0` between 4
  and 43 ms later. Nothing reports an error. Over 24 attaches, 5 were
  withdrawn this way; the held-up times are cleanly bimodal, milliseconds
  against the several seconds of a healthy one.

  So the driver accepts the device, sets up both endpoints, declares the link
  up, and then takes it down again, with no error logged and no stimulus from
  the device -- our control transfers are byte-identical either way.

  **A false positive worth recording, because it was convincing.** Two early
  failures coincided with another application probing the device
  (`AppleUSBHostUserClient::openGated: failed to open ... already opened for
  exclusive access`), giving a perfect 2/2 against 0/9 split. It did not
  survive a controlled test: with that application quit there were zero probes
  and still 5 withdrawals in 24 attaches, and the first-attempt rate was
  unchanged at 50%. The correlation was found and tested on the same eleven
  samples, which is worth about one chance in fifty even before the
  post-hoc search is accounted for. A fresh sample was needed before acting,
  and was not taken.

  **Where this leaves it.** The failure is inside macOS's NCM driver: same
  input, two outcomes, no error, no external actor. Nothing measured on the
  device side predicts it, and nothing changed on the device side has moved
  the rate out of 45-70% -- five configurations tried. It may not be fixable
  from here. The recovery harness is what makes it a non-issue in use, and
  that is now solid: 20 of 20 forced re-enumerations recovered.

  **Everything measured so far**, first-attempt success over forced
  re-enumerations:

      128 ms notify                 21/30 (70%)    2 never returned
      128 ms + detach on reset      17/30 (56%)    3 never
      1 ms notify                   17/30 (56%)   13 never
      + link-down recovery           9/20 (45%)    0 never
      + CONNECTION_SPEED_CHANGE     11/20 (55%)    0 never

  The first-attempt rate has never left 45-70% under any change. The only
  thing that has ever improved is recovery, never prevention.

  Reproduce with `tools/link_cycle_test.py`.

  Below is what *was* found and fixed, which stands on its own.

  The guess recorded here previously -- that the NETWORK_CONNECTION
  notification was involved -- was the right neighbourhood and the wrong
  mechanism, and blaming macOS was wrong.

  **Fault one: an illegal `bInterval` at high speed.** `embassy-usb`'s CDC-NCM
  class asks for `bInterval = 255` and the field is written into the descriptor
  unchanged. At full speed that means 255 ms and is legal. At high speed the
  field is an *exponent*: the period is `2^(bInterval - 1)` microframes, legal
  range 1..=16. The host clamps 255 to 16, giving 2^15 microframes. Measured on
  the wire, the host polled the notification endpoint every **4096.405 ms**,
  and the device's NETWORK_CONNECTION arrived 4.06 s after the host activated
  the data interface -- by which time macOS had given up and put the interface
  back to alternate setting 0.

  Fixed in `embassy-usb-imxrt`, not by patching `embassy-usb`: the descriptor
  takes `bInterval` from the `EndpointInfo` the *driver* returns, and the
  driver is the only component that knows the bus speed. See
  `polling_interval`, and the tests that hold it to never encoding a period
  slower than was asked for. Link-up went from ~4 s to 7 ms.

  **Fault two: no way back once the host deactivated us.** Hosts routinely take
  an interface's endpoints away by selecting alternate setting 0, including
  between enumerating a device and deciding to use it. `Ep::wait_complete`
  resolved only on a transfer completion, so a read parked across that waited
  for a completion a disabled endpoint can never produce, and never returned.
  `embassy-usb`'s NCM runner is built to recover -- an error out of
  `read_packet` drops the link, re-enters `wait_connection`, and re-announces
  when the endpoint comes back -- but that path needs an error, and the driver
  produced none. The entry check for a disabled endpoint was there; it was
  useless once already awaiting.

  Symptom: the board reports its link up while the host holds an interface that
  enumerated and then went silent forever. Fixed by resolving the wait on
  disable as well as completion. Note that endpoint zero is exempt --
  `Bus::endpoint_set_enabled` ignores it, so its enabled bit is never set and
  checking it blindly fails every control transfer.

  The RP2040/Zephyr correlation that made this look host-side remains
  unexplained, and is now suspect: the RP2040 is full-speed only, where
  `bInterval = 255` is legal and means 255 ms. If that board shows the same
  symptom it is a different cause wearing the same face.

## Gain slider killed the stream (fixed)

Real use found this before any test did: FM broadcast received in SDR++ at
103.3 MHz, then moving the gain slider back and forth stopped everything.

Reproduced by sending gain commands the way a slider drag does. A gentle drag
(40 changes, 50 ms apart) survived; 200 back-to-back did not, dropping the
stream to 140 kB/s and then to zero.

The board's own report was the diagnostic: **0 kB/s, 0 ring overruns, margin
10/10.** A healthy, fully armed ring with nothing arriving means the fault is
upstream of the host -- the dongle had stopped. Each command costs about nine
control transfers, and hundreds of them starve the sample reader until the
chip's FIFO overflows and it halts.

Two fixes:

- **Commands are coalesced.** Every command waiting is collapsed to the last
  value of each setting before any of it reaches the tuner, so a slider drag
  becomes one gain write instead of hundreds. The intermediate values are stale
  by the time they are read anyway.
- **A stalled dongle is restarted.** No samples for 250 ms means the chip has
  stopped, not that the band is quiet -- the radio has no idea whether anyone
  is listening. The FIFO is flushed and the ring re-armed, turning a permanent
  session death into a glitch. Stalls are counted and reported.

A third bug fell out of the same work: switching to manual gain mode called
`set_gain_manual(0)`, jamming the gain to minimum. A client that toggles the
mode before sending a gain value would go silent -- which may well be what was
seen. Mode changes now hold the current gain and wait for the value.

Verified: 200 rapid gain commands 4051 kB/s, 20 mode toggles 3897 kB/s, 100
rapid retunes 4016 kB/s, all with zero overruns and zero stalls, where the
first two previously gave 140 and 0.

## Confirmed working end to end

SDR++ on macOS, connected to `teensy-bridge.local:1234` over the bridge,
receiving and demodulating FM broadcast at 103.3 MHz with RDS. mDNS resolution,
DNS-SD advertisement, DHCP, CDC-NCM, the EHCI host driver, the streaming ring,
the R828D tuner and the rtl_tcp server all in one path.

### TCP throughput at every supported rate

| Rate | Delivered | Needed | |
|---|---|---|---|
| 2.048 Msps | 4096 kB/s | 4096 | 100% |
| 2.400 Msps | 4800 kB/s | 4800 | 100% |
| 3.200 Msps | 6361 kB/s | 6400 | 99.4% |

The shortfall at 3.2 Msps matches what was measured over raw USB before the TCP
server existed, so it is the dongle dropping at the source rather than the
bridge -- that rate is outside the RTL2832U's reliable range. Whatever rate a
client selects is carried.

## Verified across three hosts

| Host | Client | Rate | Result |
|---|---|---|---|
| macOS | SDR++ | 2.4 Msps | FM with RDS, clean |
| iPad Pro (older) | CoronaSDR | 2.048 Msps | worked; 4 dongle stalls before the fix |
| iPhone 16 Pro | CoronaSDR | 1.024 Msps | 0 stalls, 0 overruns, 603 MB clean |

The older iPad earned its keep. Being slower, it exposed a coupling between the
network and the radio that every test on macOS hid completely: a client that
pauses blocked the TCP write, which stopped the sample reader, which let the
dongle's FIFO overflow and halt. Four quarter-second gaps over one session.
Nothing on the Mac side ever showed it.

After the fix the iPhone reports `0 ring overruns, 0 stalls, margin 10/10` with
a dropped-buffer count that stops rising once the client settles. CoronaSDR's
"Audio Buffer Low" indicator continues to show on both iOS devices while the
board is delivering a steady, unbroken stream, so that warning is the app's own
audio pipeline rather than the bridge.

### Diagnostic note

The log UART is independent of whichever machine is the USB host, so the board
can be watched from the Mac while an iPhone or iPad drives it. That is what
made these measurements possible and is worth keeping wired.

Also: `b` puts the board into HalfKay, which enumerates on whichever host the
*device* port is plugged into. Sending it while the board is attached to an
iPad means the bootloader appears there and the Mac cannot flash it -- and the
running session dies for nothing.

## Dropouts are a rate limit, not an application difference

The obvious reading of the three-host results was that CoronaSDR behaved better
than SDR++. It was a confound: the hosts were also running at different sample
rates, and the dropout ranking tracked the rate exactly.

Settled by changing one variable -- same application, same machine, only the
rate:

| Rate | Dropped buffers |
|---|---|
| 2.4 Msps | 939 -> 981, climbing ~10 per 5 s |
| 1.024 Msps | 3, frozen across 25 s and 266 MB |

**The board is never the limit.** Zero ring overruns, zero dongle stalls and a
full ring margin at every rate on every host: everything the dongle produces
reaches the socket. Drops happen when the client cannot drain TCP fast enough
and the 32 KB transmit buffer fills -- about 7 ms of slack at 2.4 Msps, which a
client doing FFT and waterfall rendering can exceed.

### The fix

More transmit buffering, placed in OCRAM via `.uninit`.

**Correction to an earlier claim in this file: DTCM is not nearly full.** The
region is 0x50000 (320 KB) per `t4link.x`, and with `__ebss` at 0x2001f28c
there is roughly 195 KB free. An earlier note here said 2.9 KB and called it a
hazard; that came from assuming a 128 KB region without reading the linker
script, and it was wrong. There is no headroom problem.

OCRAM remains the right home for a 256 KB buffer -- it would not fit in the
DTCM headroom anyway, and that region holds the stack, `.data` and all of
`.bss`. `.uninit` is NOLOAD, so it must be zeroed in place rather than through
`MaybeUninit::write`, which would materialise the whole array on the stack
first.

Unmeasured: how long a demanding client actually pauses. Worth instrumenting
the gap between successful writes before sizing a new buffer, since that
decides whether doubling is enough or whether it needs ten times as much.

## Resolved: the transmit buffer was 3.5x too small

SDR++ at 2.4 Msps, measured with the 256 KB buffer in OCRAM:

```
4800 kB/s, 0 overruns, 0 stalls, 0 dropped, peak queue 111768/262144
```

Zero drops at the rate that was previously losing about ten buffers every five
seconds, confirmed by ear as well.

The peak queue is the number that explains everything. SDR++ falls up to
**111 KB behind** while it renders its waterfall -- roughly 23 ms of backlog at
this rate. The old buffer held 32 KB, or 6.8 ms. It was about 3.5 times too
small for how this client reads, which is why a fast Mac at a high rate
glitched while a slower iPhone at a lower rate did not: the variable that
mattered was burst depth against buffer size, not host speed.

Peak occupancy is now 43%, so there is 2.3x headroom rather than a marginal
pass.

### Instrumentation note

`worst client pause` reads 0 ms here because it only starts timing when a drop
occurs, so a session that never drops never records one. Peak queue occupancy
is the metric that carries the information in the healthy case, and the two
together distinguish "comfortable" from "just barely coping".

## Browser-based spectrum analyser (done)

`http://teensy-bridge.local/` serves a live spectrum trace and waterfall,
advertised as `_http._tcp` alongside the existing services. Verified in a
browser: an FM station at 99.3 MHz visible in both displays at 24-29 fps, all
computed on the Teensy.

Design inherited from pico-io-bridge: plain HTTP/1.1 with `Connection: close`,
pages compiled in with `include_str!`, an `/api/status` capabilities document,
and a WebSocket for live data.

### Two deliberate departures from the sibling board

**The FFT runs on the board, not in the browser.** pico-io-bridge sends raw PCM
over its `/audio` WebSocket and lets JavaScript transform it -- entirely
reasonable at 48 kHz mono, which is 96 kB/s. An RTL-SDR at 2.4 Msps produces
4.8 MB/s, which no browser will receive over this link. A 1024-point complex
FFT on the Cortex-M7 turns that into ~1 kB per frame, so the wire carries about
30 kB/s instead of 4.8 MB/s.

**A mutex, not a lock-free triple slot.** The sibling board's audio handoff is
lock-free because its producer runs in a time-critical USB context that can
preempt the consumer. Here both ends are cooperative async tasks on a
single-threaded executor, so nothing can preempt anything mid-frame and the
lock-free machinery would be complexity without a matching hazard.

### A side benefit

The idle pump that feeds the display when no `rtl_tcp` client is connected also
keeps the dongle drained. Previously nothing read the stream between sessions,
so the chip overflowed its FIFO and stopped -- the fault that needed a
per-session buffer reset. The display and the fix are the same code.

### Signal-processing notes

- Hann window before the transform. Without it a tone falling between bins
  smears across the whole span and buries the noise floor.
- The output halves are swapped so DC sits in the middle. Drawn without that,
  the display appears split with the tuned frequency at both edges.
- Samples are centred on 127.5, not 128. Offset binary has no exact zero, so a
  constant input legitimately shows a small DC spike -- the one every SDR
  display has. Centring on 128 instead would leave a permanent spike no input
  could cancel, which a test pins down.

Not done: averaging. Each frame is a single transform, so the noise floor is
visibly grainy. A few frames of exponential averaging would settle it at the
cost of some responsiveness.

## Tuning from the browser (done)

The spectrum page can now retune: click anywhere on the trace or waterfall to
tune there, type a frequency, step by 0.1/1 MHz, or use a preset. Verified on
hardware -- 103.3, 433.92, 99.3 and 1090 MHz all land exactly with the PLL
locking each time, and the clicked preset retunes the live display.

### How a request reaches the tuner

The tuner belongs to the sample loop, which owns the control pipe and is the
only thing permitted to talk to the dongle. The web task therefore does not
tune; it leaves a request in a `Signal` and the sample loop picks it up
*between buffers*, so tuner registers only change when no transfer is in
flight.

Only the newest request survives, which is what dragging across a waterfall
should do: follow the pointer rather than replay every position it passed
through.

### Protocol note

Client-to-server WebSocket frames are always masked -- the protocol requires
it, so a hostile page cannot steer an intermediary into misreading the stream
as HTTP. Skipping the unmask makes every command arrive as noise. Pings are
answered, or browsers eventually decide the connection is dead.

Commands are a minimal text format (`f103300000`) rather than JSON: the only
thing a browser needs to send is a frequency, and a JSON parser would be more
code than the feature.

## How much processor is left

Measured with the Cortex-M7 cycle counter, under full load -- `rtl_tcp`
streaming 2.4 Msps while the spectrum display runs.

| Frame period | fps | FFT CPU | rtl_tcp | overruns/drops | drift |
|---|---|---|---|---|---|
| 40 ms (normal) | 24 | 1.9% | 4800 kB/s | 0 | 0 ms |
| 10 ms | 72 | 5.6% | 4799 | 0 | 0 ms |
| 4 ms | 156 | 12.2% | 4799 | 0 | 0 ms |
| 2 ms | 247 | 19.3% | 4800 | 0 | 0 ms |
| 1 ms | ~390 | 30.5% | 4800 | 0 | 0 ms |

The display can be driven sixteen times harder than it normally runs with no
measurable effect on the radio path. At 1 ms the frame rate stops climbing
because the transform itself becomes the limit, not because anything else
suffers.

### One FFT costs 783 microseconds

Not "tens of microseconds", which is what was claimed before this was measured.
That is about 470,000 cycles for a 1024-point complex transform plus windowing
and dB conversion. The likely dominant cost is `libm::log10f` called once per
bin -- 1024 software logarithms per frame. A cheaper approximation would
probably win back most of it and make the display nearly free, but at 1.9% it
has not been worth doing.

### There is no single "percent free" figure here

An attempt to measure total occupancy by spinning on `yield_now` and timing the
wait was invalid: a task that is always ready stops the executor sleeping, so
it mostly measures the executor overhead it is itself causing. It read 72% busy
on an otherwise idle board. Getting a true figure needs a hook in the
executor's idle path that embassy does not expose.

The empirical answer above is the useful one, and the system reports its own
limit through the overrun, stall and dropped-buffer counters already in place.

## Audio demodulation and display polish (done)

NFM, WFM and AM, demodulated on the board and played in the browser through
Web Audio. Verified on hardware: real-time sample production at the declared
rate, audible broadcast FM.

`crates/demod` holds the signal processing with twelve host tests: an NCO for
shifting a signal off centre down to zero, two-stage decimation, a fast
arctangent, and AM and FM detectors.

### Wide FM needs its own intermediate rate

The first version demodulated everything at the audio rate. That is correct for
narrow FM, whose 5 kHz deviation fits, and wrong for broadcast FM, whose 75 kHz
deviation is clipped by the channel filter *before* the discriminator sees it --
which distorts rather than merely band-limiting. Wide FM now runs the
discriminator at 240 kHz and decimates the audio afterwards.

### Two interface problems that presented as radio faults

**Wrong mode sounds like distortion.** Listening to a broadcast station with
NFM selected produces heavy distortion and gives no clue that the mode, rather
than the radio, is at fault. The demodulator passband is now drawn over the
spectrum, so a filter narrower than the signal is visible; tuning also suggests
the mode the band normally uses. This was an interface failure, not a user
error -- the board knew both the filter width and the signal width and showed
neither.

**A hover readout for frequency.** Drawn as an HTML overlay rather than into
the canvas: the waterfall scrolls by copying its own image, so anything drawn
into it smears down through the history instead of following the pointer.
Touch-dragging works too, for the iPad and phone.

### Cost

Audio is the most expensive thing on the board: 23% of one core, 232 us per
buffer, and unlike the spectrum it cannot be rate-limited -- every sample must
be processed or there is an audible gap. It therefore runs only while a client
is listening.

### A networking mistake worth recording

Audio first arrived at 43% of real time, and the obvious reading was that the
processor could not keep up. It could: the board was producing every sample.
Each block was being written as three small segments, which met the peer's
delayed acknowledgement and throttled the stream, so most blocks were dropped
for want of queue space. Assembling each block and writing it once fixed it.
The board's own counters -- buffers processed, microseconds each -- are what
showed the DSP was innocent.

## Panning froze the display (fixed)

Dragging the spectrum quickly stopped the update entirely, and it never came
back. The board's counters showed the cause plainly: zero FFT frames and 499
sample buffers per ten seconds where there should be ten thousand -- 499 being
exactly one per 20 ms read timeout, so the dongle was sending nothing at all.

Sustained retuning starves the sample reader. Each retune is about thirty
control transfers on the bus carrying the samples, and the ring only covers a
few milliseconds, so the chip's FIFO overflows and it halts.

**The stall was recoverable and simply was not being recovered.** That logic
existed only in the `rtl_tcp` serving loop. With just a browser attached the
idle pump runs instead, and it had none -- so the display froze and stayed
frozen. Both loops now share one recovery routine.

A burst of retunes does *not* reproduce this: the request is carried by a
`Signal`, so eighty instant sends collapse into a handful of actual retunes.
It takes a *throttled* stream, where every request lands, which is precisely
what the panning gesture produces. The first reproduction attempt used a burst,
saw everything working, and would have closed the issue wrongly.

Verified: a 45-step throttled pan stalls the dongle three times and recovers
from all three, ending at full frame rate.

## SSB and CW (done)

USB, LSB and CW, on the decimation chain the AM/FM work already built.

### One detector serves all three

At complex baseband the upper sideband occupies positive frequencies and the
lower occupies negative ones, so **conjugating the input turns LSB into USB**
and the same detector handles both. CW is narrow SSB with a pitch offset: a
carrier tuned exactly right is silent in SSB, so it is shifted to a 700 Hz beat
note.

A plain low-pass cannot select a sideband -- it keeps both halves of a complex
spectrum and folds them together, so every signal would be heard twice,
mirrored. The wanted sideband is shifted to straddle zero *before* the channel
filter, where a symmetric low-pass of half the bandwidth keeps it and rejects
the other, then shifted back.

21 host tests, including that the wrong sideband is rejected and that a carrier
is silent in SSB but audible in CW.

### The bug that made all three arrive as narrow FM

The mode travels between the web task and the sample loop as an integer. The
enum gained three variants and the integer-to-enum mapping did not, so codes
3, 4 and 5 fell into a `_ => Nfm` default. The command was received and the
chain reconfigured -- with the wrong mode. It presented as a demodulator that
ignored the selector entirely.

`Mode` now lives in `crates/demod` with an explicit `code`/`from_code` pair and
a round-trip test over every variant. It moved there because the first fix put
its test in the firmware binary, which cannot be host-tested -- a test that
never runs is worse than no test at all.

### Still to verify by ear

The measurements confirm the sideband selection does something real -- USB on
the correct side reads about five times stronger than the wrong one -- but a
proper check needs an actual SSB or CW signal. That means HF, where the V4's
upconverter works but the fitted AIS whip is the wrong antenna.

## ADS-B (running; no signal received yet)

`crates/adsb` holds demodulation, message decoding and aircraft tracking with
22 host tests. `firmware/src/adsb_rx.rs` runs it on the sample stream and
serves `/api/aircraft`. Enable with the `a1` websocket command after tuning to
1090 MHz.

**The chain runs on hardware; no aircraft has been decoded.** The preamble
detector fires about 190 times a second and every candidate fails parity.

A control experiment settles what that means: the candidate rate is the same at
1090 MHz as at 1000 MHz where nothing transmits (175/s against 197/s), so those
candidates are noise rather than signal decoded wrongly. The spectrum at
1090 MHz is also indistinguishable from noise -- 21 dB peak-to-floor, which is
what a 1024-point transform of noise gives unaided. Nothing is arriving.

ADS-B also now requests 2.4 Msps when enabled. At 2.048 there is barely one
sample per half-chip and half a sample of timing error flips bits; 2.4 gives
1.2, which is what established decoders ask for. It measurably helps the
detector -- false candidates fell from 175/s to 99/s -- but produced no frames,
which is consistent with there being nothing to decode.

That makes it an antenna or location question rather than a software one. Maximum gain is
now applied automatically when ADS-B is switched on, which is what dedicated
receivers do: the mode is a short burst from a distant aircraft with only a
parity check, so sensitivity matters more than avoiding overload, and automatic
gain backs off for the strongest thing in a two-megahertz window -- rarely the
aeroplane. A quarter wave at 1090 MHz is about 6.5 cm.

Checked against published Mode S examples rather than against itself: callsign
KLM1023, position 52.25720/3.91937, 38000 ft, 159.2 kt at 182.88 degrees. The
demodulator is tested by transmitting -- a frame is rendered into the power
waveform a transmitter would produce, then demodulated and decoded back.

Three tests exist for the characteristic failure of a receiver like this,
inventing aircraft that are not there: noise must produce nothing, a steady
carrier must not read as a preamble, and a damaged frame must be rejected.

### A precision fault worth remembering

The CPR maths originally used f64. This part has no double-precision unit, so
that pulled in kilobytes of software emulation. Converting to f32 broke it:
the closed-form expression for the number of longitude zones needs an arc
cosine near 1, and single precision returned **60 zones at the equator instead
of 59** -- exactly the off-by-one-zone error that displaces an aircraft to a
plausible-looking wrong place.

The fix is a boundary table rather than more precision. The zone count is a
step function, so 58 latitude thresholds give an exact answer with no
transcendental functions, and less code than either float version.

## The stack overflowed, silently

The first ADS-B build rebooted in a loop. The board completed enumeration, the
tuner sweep and the whole benchmark, printed `rtl_tcp: listening on port 1234`,
and reset -- with no panic and no hard fault logged, then `LINK FAILED` on the
next cycle as the auto-reset harness amplified it.

The cause was the ADS-B receiver: a 9.4 KB power window built as a local plus
an 8 KB scratch buffer inside the scan, on a 32 KB stack already carrying
nested async futures. **It presented as a silent reset rather than the hard
fault this firmware normally prints, because the overflow destroyed the fault
handler's own working space.** That is worth remembering: an overflow large
enough to matter is an overflow large enough to hide itself.

Both buffers now live in OCRAM, the powers are computed straight into place
rather than through a copy, and the stack is 48 KB for margin rather than as a
workaround.

## The preamble search was several times too slow

At 1107 microseconds per buffer against buffers arriving every 1000, only 198
of every 1000 were processed and the dongle overran. `preamble_at` recomputed
each probe offset with a floating-point multiply and conversion -- a dozen per
candidate, at two million candidates a second.

The offsets depend only on the sample rate, so they are now computed once.
479 microseconds per buffer, every buffer processed. Still 47% of a core, which
is the price of scanning every sample at full rate.

## Instruction memory is nearly full

`.text` was 195068 bytes against an ITCM region of 196608 -- 1540 bytes spare,
and the next feature would not have fit.

**Both parts of this are now resolved.**

- The FlexRAM split was the real fix and it works. `firmware/build.rs` supplies
  the linker script through `RuntimeBuilder`, moving one 32 KiB bank from data
  to instruction memory: seven banks of ITCM (224 KiB) and nine of DTCM
  (288 KiB). The blocker was never `cortex-m-rt` itself -- it was that
  `imxrt-rt` needs its `device` feature, without which `device.x` is missing
  and every interrupt vector is an undefined symbol. `teensy4-bsp`'s `rt`
  feature turns out to do nothing but pull in `imxrt-rt`, so dropping it costs
  nothing.
- Data pressure was relieved separately by moving the six HTTP listeners'
  socket buffers (9 KiB each) out of DTCM into an OCRAM `.uninit` pool, the
  same pattern `rtl_tcp` uses. Socket scratch is touched at network rates, not
  DSP rates, and has no business in tightly-coupled memory. That freed ~55 KiB
  of DTCM as headroom for further demodulators rather than as a one-time patch.
- `opt-level` was `"z"` here, not for size but to mask a bus fault. Known
  issue 2 has the end of that story: it was the stack, and `"s"` is back.

## Resuming

The board is verified on hardware: link up in ~0.6 s from reset, DHCP, mDNS,
dongle enumerated, streaming, FM stereo confirmed by ear on a real broadcast,
and 23% of a core with the spectrum running.

Diagnostics added while solving the link failure, all worth keeping:

- **Board-side timestamps on every log line** (`defmt::timestamp!`). Host-side
  timestamps cannot measure anything finer than seconds -- the log crosses a
  UART, an FTDI latency timer and a pipe, so lines arrive in bursts. Two wrong
  conclusions in one session came from reading those gaps as board time.
- **Reset cause** from `SRC.SRSR` at boot, which distinguishes a watchdog from
  a software reset or lockup. A silent restart is otherwise indistinguishable
  from a hang.
- **A fault record in `.uninit` that survives the reset**, with a breadcrumb for
  faults that have no usable PC, plus separate Bus/Usage/MemManage handlers so
  a fault no longer escalates to `HardFault` at priority -1 and lock the core
  up reporting nothing.
- **Stack high-water measurement** by painting the unused stack at boot.
- **`SEI` unmasked on the host controller.** It was masked, so a controller
  being refused its own memory accesses reported nothing at all.
- **`tools/enter_bootloader.py`**, which sends the firmware's `b` command so
  flashing needs no button press. Run it *before* the loader, never alongside:
  a sender still running when the new firmware boots knocks it straight back
  into the bootloader, which looks exactly like a board that failed to start.

The boot blink codes in `diag::stage` are now off by default
(`BOOT_BLINK_CODES`). They are busy-waits totalling **22 seconds** across the
eight checkpoints in `main`, which also delayed the USB device appearing to the
host by the same 22 seconds. They earned that while the board was dying partway
through bring-up; they are left in place, numbering unchanged, for next time.

## Switching WFM to ADS-B froze the board (fixed)

Changing mode stopped the stream, then dropped the link, then nothing: no
ping, no HTTP, no serial, no response to the `r` reboot command, no reset, and
the LED dark. The board had to be recovered with the program button.

The LED is what identified it. Both fault handlers blink distinctive patterns
and neither was running, and a genuine core lockup resets this chip through
`LOCKUP_SYSRESETREQ` -- which had not happened either. So no fault had
occurred: the CPU was simply somewhere it would never leave.

**Five unbounded hardware waits in `embassy-usb-imxrt`**, of the form

    while usb.ENDPTPRIME.read() & bit != 0 {}

The controller clears `ENDPTPRIME` once it has read the queue head. If it is
not running, or a bus reset or suspend arrives mid-prime, the bit never
clears. No timeout, no yield -- and the executor is cooperative, so one task
spinning there stops every other task on the board. That is why the stream
stopped first and the link followed: nothing was being serviced, so the host
saw a device that had gone silent.

Switching to ADS-B changes the sample rate, which tears the stream down and
rebuilds it while retuning, so the controller is busy exactly when something
re-primes.

Worth noting for contrast: every equivalent wait in `imxrt-usbh` was already
bounded, yielding with `Timer::after` and returning a real error. The two
crates had different standards for the same hazard, and only one of them was
written after being bitten by it.

All five now spin a bounded number of times and give up with a warning. A
timed-out prime leaves one endpoint stalled, which the class layer recovers
from -- see the `wait_complete` change above. `regs::spin_until` carries the
policy so it can be tested without hardware, including a test whose condition
never holds: if the bound is ever removed, that test hangs instead of the
board.

Verified by driving the switch six times over `tools/ws_command.py`: no
warnings, no faults, 200 s of unbroken uptime, and ADS-B decoding real traffic
(SAS084 at 7525 ft) either side of the change.

**A general rule this earned:** in cooperative firmware, a spin on hardware is
a spin on the whole system. Every one needs a bound, and the bound needs a
test, because the failure mode is a board that cannot even tell you it died.

## The five-second `.local` lookup (fixed by serving IPv6)

Safari took several seconds to load the spectrum page by hostname on macOS,
and Chromium did the same on Linux while Firefox did not. Measured:

    curl by IP                    0.03 s
    curl -4 by name (A only)      0.03 s
    curl by name (A and AAAA)     5.04 s

Three runs each, identical to the millisecond -- a timeout, not variance. Not
a browser problem: `curl` behaved the same, so everything using the hostname
was affected. The Firefox exception is explained, not luck: it resolves
through nsswitch and `mdns4_minimal`, which only ever asks for A, while
Chromium uses its own resolver and asks for both.

The board answered A and stayed silent on AAAA, which is the one thing an
mDNS responder must not do -- a querier cannot tell "no address" from "no
answer yet".

**The specification's remedy did not work.** RFC 6762 section 6.1 says to
answer negatively with an NSEC record. That was implemented, and verified on
the wire by parsing the raw response: correctly formed, `A NSEC` bitmap, and
carrying the cache-flush bit that marks a record as authoritative
(section 10.2). The delay was unchanged at 5.01 s, and `getaddrinfo` with
`AF_INET6` returned a synthesised `::ffff:192.168.7.1`. macOS wants a
positive AAAA and applies a fixed timeout before mapping the IPv4 address.

So the board now has an IPv6 link-local address and serves it. `proto-ipv6`
in embassy-net, a static `fe80::` derived from `BOARD_MAC` by the EUI-64 rule,
and the same constant fed to the mDNS responder so the advertised address
cannot drift from the configured one.

    resolution        5.02 s  ->  0.01 s
    curl by name      5.04 s  ->  0.03 s

Identical to connecting by raw IP. `ping6` and HTTP over IPv6 both work, so
the advertisement is truthful -- which matters: an intermediate experiment
that advertised the address without serving it also read 0.23 s, because the
client resolved it, tried it, and failed over. Fast, and a lie.

Costs about 9 KiB of instruction memory. The NSEC record is kept as well: it
is what the specification requires, and other resolvers may honour it.

The lesson here is the same one this file keeps recording. The mechanism
diagnosis was right first time and the remedy was wrong twice, and the only
thing that settled any of it was measuring after each change as well as
before.

## Switching ADS-B to AIS hung the board (fixed)

Not the bounded-spin bug returning: nothing was stuck. Both decoders were
running at once and the board simply could not keep up, so the sample loop
never finished a buffer before the next arrived and the USB device task
stopped being serviced. No timeout rescues that, because everything is merely
too slow.

Measured, which is what settled it:

    adsb cpu: 679/1000
    ais  cpu: 680/1000   (580 us per buffer)

Two thirds of a core each. Together 136%, plus 22% for the spectrum.

**They are now mutually exclusive in the firmware.** Enabling either switches
the other off and logs that it did. The page already switched ADS-B off when
tuning away, but it sent the enable *before* the retune, so both ran for a
window -- and more to the point, an invariant that keeps the board alive does
not belong in a browser, where two tabs disagreeing could break it.

AIS had also shipped without a CPU measurement at all, while ADS-B has had one
since it was written. That gap is why this took a hang to discover rather than
a log line.

**Worth doing when AIS matters more:** 68% is higher than it needs to be. The
cost is per-sample work -- oscillator, complex multiply, filter push -- run at
2.4 Msps for each of two channels, about 85 cycles per channel-sample. A
shared first decimation stage, by 5 to 480 kHz before the per-channel mixing,
would cut that work fivefold; the filter arithmetic itself is not the
expensive part. Verified fix, not yet an optimised one.

## FUNcube Dongle Pro+: what it needs, measured

Plugged in, it enumerates cleanly and describes itself:

    vid=0x04d8 pid=0xfb31   full speed (12 Mbit/s)   ep0=8

    iface 0 alt 0  class=0x01/0x01  Audio Control
    iface 1 alt 0  class=0x01/0x02  Audio Streaming (idle)
    iface 1 alt 1  class=0x01/0x02  Audio Streaming
        ep 0x81 IN  isochronous  max_packet=792  interval=1
    iface 2 alt 0  class=0x03/0x00  HID
        ep 0x82 IN   interrupt  max_packet=64
        ep 0x02 OUT  interrupt  max_packet=64

792 bytes per 1 ms frame is 792 kB/s; as 16-bit stereo that is 192 kHz of
complex bandwidth. A USB Audio Class capture device with the streaming
endpoint on alternate setting 1, and a separate HID interface for tuning.

**The control-pipe shortcut was tried and does not work.** The HID
specification requires devices to accept GET_REPORT and SET_REPORT on
endpoint zero, which this driver could already do, so the tuner looked
reachable without any new transfer type. Every such request times out --
both directions, 64 bytes and 8, with the device configured. It is not the
request shape or the eight-byte endpoint zero: enumeration reads a 132-byte
configuration descriptor through that same pipe, and the same driver drives
class requests to an interface on a full-speed CDC-ACM adapter. The dongle
answers reports only on its interrupt endpoints.

So **both halves need the EHCI periodic schedule**, which this driver does not
have at all -- `ASYNCLISTADDR` is written, `PERIODICLISTBASE` never is. There
is no cheap way in.

Interrupt is the smaller half and would make the tuner work: it reuses queue
heads and qTDs linked into a frame list. Isochronous needs a different
descriptor form and bandwidth reservation. One genuine unknown: for a
full-speed device attached directly rather than behind a hub, the reference
manual has to say which descriptor form the periodic schedule uses.

Worth it for what it unlocks -- 150 kHz to 240 MHz means HF without an
upconverter, and far better dynamic range than the RTL-SDR -- but it is a
project on the scale of the streaming ring, not an afternoon.

`pico-io-bridge` has both pieces working on RP2040 and is the reference:
`embassy-rp-pio-usb-host/src/hid.rs` and `.../audio.rs` (USB Audio Class 1.0
capture, full-speed, one isochronous IN packet per frame).

## AIS: the receiver works, the band is empty

Two channels at 161.975 and 162.025 MHz, tuned between them so one pass
covers both, GMSK at 9600 baud through the FM discriminator. 2.4 Msps gives
exactly 250 samples per symbol and so ten per symbol after decimating by 25;
2.048 would give 213.33 and need resampling.

On air it reports zero frames. The counters are what make that readable
rather than ambiguous:

    flags: ~75/s     candidates: ~63/s     frames: 0     peak: 13/1000

Seventy-five flags a second is exactly what noise produces. Two channels at
9600 baud is 19200 bits/s, and `0x7E` falls at one bit position in 256:
19200/256 = 75. So every stage -- bit clock, NRZI, flag detection, framing --
is working on noise, and the frame check sequence is rejecting all of it.

**The chain was then validated against a real signal.** A burst was visible on
the waterfall at 161.442 MHz. Retuning to 161.417 puts it in the upper AIS
channel, and the peak level went from 4-18 to **584** -- a hundredfold jump,
caught by the channel filter. That confirms the mixing, decimation, filtering
and level path all work on real RF, and confirms the frequency axis at
162 MHz, since the burst appeared exactly where predicted.

Note that the waterfall is a poor AIS detector and its silence proves little:
a spectrum frame is a 1024-point FFT, 427 microseconds of signal at 2.4 Msps,
taken once per display period. It samples well under 1% of the time, while an
AIS slot is 26.7 ms. The decoder sees every sample and is far more sensitive.

So: no ships in range of this antenna, which has no counterpoise. The ADS-B
remedy is the one to try -- get the antenna to the window.

**Still unproven:** the field offsets. The tests build their own bursts from
M.1371, and the FCS is pinned to the CRC-16/X-25 catalogue value, but only a
real decoded vessel will show that the position and name offsets are right.
Treat "no ships" as unproven rather than as working.

## FM stereo: the same complicit-test trap, again

The pilot loop locked and the tests passed at 20 dB of channel separation. On
air it added noise and no width at all.

The regenerated 38 kHz carrier was `cos(2*phi)` where it had to be
`sin(2*phi)`. The loop locks with `osc.im` in phase with the 19 kHz pilot, and
the difference channel rides on the pilot's second harmonic *in that same
phase*, so a cosine is 90 degrees out. In quadrature the product with L-R
averages to zero: no difference signal is recovered, and the only thing that
survives into the audio is the noise around 38 kHz -- added to one channel and
subtracted from the other.

**The test's own multiplex generator put the difference channel on a cosine
while the pilot was a sine.** Generator and demodulator shared the same
misunderstanding, agreed perfectly, and the separation assertion sailed
through. This is the second time in this project that a test manufacturing its
own input has confirmed only that the author was self-consistent -- the ADS-B
chip-timing bug below was the first.

Fixed in the order that proves it: the generator was corrected first and the
existing code confirmed to fail against it, and only then the demodulator. The
lock test was correlating against a cosine too, which would have accepted a
quadrature carrier as perfect; it now correlates against the true subcarrier.
Both tests carry a comment saying why sine and not cosine, because the mistake
is invisible once written.

Found by listening, not by testing. Worth remembering for the next DSP test:
derive the reference from the standard, never from the implementation.

There is also a bandpass in front of the phase detector now. Without it the
detector sees the raw composite, where programme audio is ten times the pilot,
and the loop tracks the music: a mono station read 0.018 against a stereo
station's 0.028. With a Q-20 resonator at 19 kHz the mono floor is 0.0000029
against 0.050 for a nominal pilot -- four orders of magnitude, and the 0.004
threshold has room on both sides.

## ADS-B: a real timing bug, then self-interference

### The bug the tests were complicit in

Chip probe positions were computed by truncating `us * samples_per_us`. At any
rate that is not a whole number of samples per microsecond -- 2.048 and 2.4
among them -- that lands in the *previous* chip. At 2.4 Msps the pulse at
4.5 us begins at sample 10.8 and truncation read sample 10, still the gap.

The round-trip test passed anyway, at every rate, because `transmit()` built
its waveform with the same truncation. Test and decoder agreed on a convention
that was wrong. The test now states the physical condition -- a sample at index
`i` is high when `i / rate` falls inside a pulse -- so agreement means both are
right rather than that they share a mistake.

Ceiling was not enough either. At 2.048 Msps chip 125 begins at sample
128.000000, exactly on a boundary, where floating point rounding decides which
side the probe lands on. One bit read from the wrong half, parity failed,
nothing decoded. Chip boundaries are exact multiples of half a microsecond, so
they are now computed in integer arithmetic and the ambiguity does not exist.

`every_probe_lands_inside_its_chip` checks all four supported rates, and is
itself stated in integers -- a float version cannot judge the boundary case it
exists to catch.

### Why there are still no aircraft

Not the decoder. An independent Python implementation, run over the same raw
I/Q captured through this board's own `rtl_tcp` server, also finds zero frames
from 8350 candidates. Two implementations agreeing is what rules the software
out.

Analysing those captured pulses says what is actually arriving:

- **Width is one sample.** Median 0.42 us at 2.4 Msps, with the 10th and 90th
  percentiles also 0.42. A real 0.5 us pulse through this receiver's ~1.2 MHz
  passband is *smeared wider*, never narrower.
- **2341 per second**, far above any plausible aircraft message rate.
- **No gaps near 20.3 us**, so not Mode A/C transponder replies either.

Single-sample spikes at that rate are impulse noise. A bare wire beside a
600 MHz processor streaming several megabytes a second over USB is an efficient
antenna for the board's own switching noise, and being resonant at 1090 MHz it
couples more of everything there -- which explains the higher mean at 1090 than
at 1000 without any aircraft being involved.

**That was the whole problem.** Moving to a mag-mount whip by the window, on
coax away from the board, produced aircraft immediately:

```
4CA84B RYR4SE   5600 ft  59.736 N 18.191 E  247 kt  hdg 004  -576 fpm
4ACA86 NSZ4505 17900 ft  59.327 N 18.553 E  353 kt  hdg 177
4CAD95          5075 ft  59.567 N 17.891 E  221 kt  hdg 245
4CAF24 SAS96X  10325 ft  59.554 N 17.539 E  320 kt  hdg 274
```

Positions cluster around Arlanda, and RYR4SE descending at 5600 ft north-east
of the field is an approach. Real callsigns, plausible geometry, CPR positions
resolving from message pairs -- the chain works end to end.

About one frame a second, which is modest: the antenna is a coil-loaded
2 m/70 cm mobile whip rather than anything cut for 1090 MHz, and it is indoors.
A purpose-built antenna outdoors would give orders of magnitude more. But the
receiver is no longer the limit.

## The ADS-B display

The "ADS-B" control on the page is now a toggle rather than a frequency
preset. It tunes to 1090 MHz, enables decoding, requests 2.4 Msps and maximum
gain, and reveals a panel with:

- a plan view of everything that has a position, drawn as triangles pointing
  the way each aircraft is going and labelled with callsign and flight level;
- a table of ICAO address, callsign, altitude, speed, heading, vertical rate,
  position and message count.

Longitude is scaled by the cosine of the latitude, or the picture is stretched
east-west and the headings look wrong. There are no map tiles -- the board has
no internet access and the useful information is the geometry.

### Two faults found getting there

**The button was only a frequency preset.** It tuned to 1090 and did nothing
else: no decoding, no display. The decoder and its JSON endpoint existed and
nothing in the interface reached them.

**The receiver was not rebuilt when the sample rate changed.** Enabling ADS-B
asks for 2.4 Msps, but only the audio chain was reconstructed, so the decoder
kept chip offsets computed for 2.048 and read every bit from the wrong place.
It had worked earlier only because that session already happened to be at
2.4 Msps, so no rate change occurred -- a passing test that depended entirely
on the order the tests ran in.

### Moving the antenna cut the noise floor by 17 dB

Mean sample power at 1090 MHz fell from about 110 with the bare wire beside the
board to **2** with the whip on coax by the window, while real pulses arrive at
several thousand. That is the whole reason it decodes: the signal was never the
thing that changed.

## De-emphasis (done) and stereo (written, does not fit)

Broadcast FM pre-emphasises treble before transmission and the receiver must
undo it. Without that the result is bright and hissy -- the rising noise the
pre-emphasis existed to hide. A one-pole filter at the European 50 microsecond
time constant now runs on both FM modes.

**Stereo is written and tested but will not fit.** `crates/demod` gains a
`StereoPilot` -- a phase-locked loop on the 19 kHz pilot, regenerating the
38 kHz subcarrier -- with tests proving it locks, that the channels separate by
better than ten to one, and that a mono signal produces no lock. The firmware
wiring overflowed instruction memory by about a kilobyte and has been reverted;
the tested signal processing remains.

Two mistakes in the loop worth keeping:

- **The phase detector was inverted.** Against a pilot `sin(theta)` with local
  phase `phi`, the product with `cos(phi)` averages to `sin(theta - phi)` --
  zero at lock, and signed by which way to move. The product with `sin(phi)`
  averages to `cos(theta - phi)`, which is *maximum* at lock and says nothing
  about direction. Swapping them locks the loop in quadrature and the doubled
  carrier comes out inverted: left and right change places.
- **The lock indicator was rectified rather than averaged.** Rectifying
  measures how loud the signal is, so a strong mono station reads exactly like
  a stereo one. Averaging the signed product cancels everything not at the
  oscillator's frequency.

The gains also had to follow from the detector gain -- half the pilot
amplitude, about 0.05 -- rather than being guessed. Constants of order ten left
the loop far too slack: it settled tens of degrees off, and at twice the
frequency that is a carrier well out of phase and channels that bleed.

## Instruction memory is now the binding constraint

Three features in a row have been blocked by it, and each was paid for by
deleting something else. Removed so far: the port-9999 debug endpoint
(superseded by `/api/status`), the boot-time benchmark sweep (its numbers are
recorded above), the per-region CPU breakdown and the port-register dump.

The proper fix remains rebalancing the FlexRAM banks -- six of sixteen go to
code and ten to data, while over a hundred kilobytes of data memory sits
unused. Moving three banks would give 288 KB of instruction memory and end the
rationing.

An attempt got most of the way: dropping `teensy4-bsp`'s `rt` feature and
generating the linker script from `imxrt-rt` directly works, `__pre_init`
resolves once `imxrt-rt` is a runtime dependency and is referenced, and thin
LTO avoids a bitcode error that fat LTO produces. It then fails on undefined
interrupt vectors, because whatever includes `device.x` in the board support
crate's arrangement is not happening in ours. That is the thread to pull next.

The alternative is turning off `overflow-checks` in release, which recovers
7.3 KB immediately. That is a real reduction in safety on firmware that does a
great deal of index arithmetic over DMA rings, and it was enabled deliberately,
so it is a decision to take rather than a saving to help oneself to.
