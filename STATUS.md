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

1. **`_rtl_tcp._tcp` is advertised with nothing listening.** Either implement
   the server or stop advertising it.

2. **`AUTO_RESET_ON_LINK_FAILURE` in `main.rs` is a debugging harness**, not a
   feature. It reboots if the link does not come up within 12s. It was built
   for a misdiagnosis (the link comes up fine and used to die later) and
   should be removed or reconsidered.

3. **Bulk transfers are polled with a single 512-byte bounce buffer.** Fine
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

The boot log takes ~26 s to fully emit, because the CDC-NCM link with the host
takes many seconds to establish. A capture window shorter than that shows the
first few messages and then apparent silence, which looks exactly like a hang
and is not one. Capture for 45 s or more before concluding anything about boot.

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
   below 28.8 MHz the V4 upconverts by the crystal frequency with an inverted
   spectrum (negate Q).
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

### Spectrum inversion (done)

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
- The intermittent CDC-NCM link failure at boot, which the auto-reset harness
  papers over. Seen several times per session.

  **It is probably not our driver.** The same symptom appears on the
  pico-io-bridge (RP2040, Rust) and on RP2040 under Zephyr's new USB stack.
  Three independent device stacks across two MCU families cannot share a bug in
  this ChipIdea driver, so the common factor is the host: macOS's CDC-NCM
  support.

  Worth investigating when it comes up the list: macOS needs the interrupt
  notification endpoint to report the link, and the plausible race is the
  device sending NETWORK_CONNECTION before the host has selected data-interface
  alt setting 1, so the notification lands nowhere and macOS never learns the
  link is up. That would be timing-dependent and host-specific, matching all
  three observations. `AUTO_RESET_ON_LINK_FAILURE` currently hides it -- and
  note that harness was built for a different bug that turned out to be a
  misdiagnosis, so it should not be taken as evidence of anything.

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

`.text` is 195068 bytes against an ITCM region of 196608 -- **1540 bytes
spare**. The next feature will not fit.

Two things were done to get there, both of which should be revisited:

- `opt-level` moved from `"s"` to `"z"`. This has **not** been measured against
  the DSP, and the audio chain was already the most expensive thing on the
  board at 23% of a core.
- The proper fix was attempted and abandoned: `teensy4-bsp` hard-codes the
  FlexRAM split at six 32 KiB banks of instruction memory and ten of data,
  while this firmware leaves over a hundred kilobytes of data memory unused.
  Overriding it means dropping the BSP's `rt` feature and supplying our own
  `RuntimeBuilder`, but that feature is what provides `cortex-m-rt`, and the
  build fails to link. Worth solving properly before adding anything else.

## Resuming

The board currently holds an **unverified** build: ADS-B included, `opt-level`
changed, and no hardware confirmation of any of it. When the host connector is
repaired, re-check in this order:

1. That the dongle enumerates and the spectrum returns at all.
2. That the previously working modes still behave -- `opt-level="z"` is
   untested and audio is the most timing-sensitive path.
3. Then ADS-B: tune 1090 MHz, send `a1`, and read `/api/aircraft`. Expect
   nothing without a suitable antenna; a quarter wave is about 6.5 cm.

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
