# teensy-bridge

A Rust/embassy USB bridge for the Teensy 4.1 (i.MX RT1062).

- **Device side (USB1)** — enumerates as CDC-NCM ethernet, runs a DHCP server
  for the attached host, and answers mDNS/DNS-SD as `teensy-bridge.local`.
- **Host side (USB2)** — enumerates downstream devices; drives CDC-ACM serial
  adapters and an RTL-SDR Blog V4 (RTL2832U + R828D), exposing the SDR as an
  `rtl_tcp` server so desktop SDR apps can point at the board.

## Status

Everything below runs on a Teensy 4.1 and has been verified on hardware;
[STATUS.md](STATUS.md) has the measurements and the history.

| Component | State |
|---|---|
| `embassy-time` driver on GPT2 | working |
| embassy-usb driver for the i.MXRT device controller | working, high speed |
| CDC-NCM + embassy-net, DHCP server, mDNS/DNS-SD | working: macOS, iOS/iPadOS, Linux, Windows 11 |
| EHCI host driver: enumeration, control, bulk, interrupt and isochronous transfers | working |
| CDC-ACM serial bridge on TCP 7000 | working |
| RTL-SDR (RTL2832U + R820T/R828D) and FUNcube Dongle | working |
| `rtl_tcp` server on TCP 1234 | working, SDR++ and iOS clients |
| TCI server on TCP 40001, for WSJT-X, JTDX and the like | works with qFT8 3.50 on a Mac, which decodes FT8 from it while the board decodes its own; not yet tried with WSJT-X or JTDX. In qFT8 the port goes with the address, `192.168.10.1:40001`. Tuning, mode and 48 kHz audio over one WebSocket; transmitting is refused |
| Spectrum, waterfall and demodulation (NFM, WFM stereo, AM, USB, LSB, CW) in the browser | working |
| ADS-B and AIS decoding | working |
| FT8 decoding (RTL-SDR at 256 kHz, FUNcube at 192 kHz) | runs on the board, slots decode in about 0.6 s; 160 m to 70 cm in the menu, short wave with a FUNcube or an RTL-SDR Blog V4 (through its upconverter). Heard off air with a FUNcube on 160, 80, 40, 20 and 15 m and with the V4 on 40 m, nothing yet on VHF. While it is on, `rtl_tcp` is closed: FT8 borrows its buffer |
| Slim RTL-SDR-only build (`flash.sh --rtl-sdr`) | unproven: faulted in August, ran cleanly in one short test in December; see `firmware/Cargo.toml` |
| Debug build | does not fit ITCM; use release |

Plugged into a computer, the board enumerates at high speed as CDC-NCM, hands
the host `192.168.10.2` over DHCP, answers at `192.168.10.1` and
`teensy-bridge.local`, and serves its web page there.

### Bugs that only hardware found

Worth recording, because none of them are visible to the compiler or to host
tests, and three of the four look identical from the outside (a dead board):

1. `StaticCell::init(NetDeviceState::new())` builds ~24 KB of NCM packet
   buffers **on the stack** before moving them into the static. The stack is
   16 KiB, so it hard faulted before USB started. Use `ConstStaticCell` for
   anything large.
2. embassy-usb only calls `Bus::enable()` in response to
   `Event::PowerDetected`. A driver that never reports it never sets the
   run/stop bit, so the D+ pull-up never engages and the host sees nothing at
   all.
3. smoltcp does not answer pings without `auto-icmp-echo-reply`.
4. mDNS needs the `multicast` feature **and** an explicit
   `join_multicast_group(224.0.0.251)`. Binding a socket to the mDNS address
   is not sufficient — queries are filtered before smoltcp sees them.

### Bring-up without a debug probe

The Teensy has no SWD probe attached by default, so defmt/RTT is silent. The
firmware blinks pin 13 instead: counted bursts at each boot stage, then a
brief blip every two seconds once the executor is running, and a hard fault
blinks slowly at 50% duty. Keep those patterns obviously distinct — an earlier
version used 700 ms for the fault against a 500 ms heartbeat, and they were
impossible to tell apart by eye. A panic does not blink: it records its source
line and resets, and the next boot prints what happened.

`embassy_usb_imxrt::diagnostics::<1>()` returns a snapshot of the controller
(enable count, bus resets, SETUP packets, run/stop, connect status, speed) for
the same reason.

The heartbeat blip count doubles as the host port state: 1 idle, 2 reset
failed, 3/4/5 enabled at low/full/high speed, 6 controller init failed.

Once the bridge link is up, `http://192.168.10.1/api/status` reports what the
board is doing: attached radio, tuning, sample rate and the services it
offers.

## What had to be written from scratch

Two substantial pieces of this project do not exist in the Rust ecosystem and
are being written here:

1. **An async USB *device* driver.** `imxrt-usbd` implements the blocking
   `usb-device` traits only. embassy-usb (and therefore its CDC-NCM class and
   the embassy-net integration) needs `embassy-usb-driver` implemented over the
   same ChipIdea dQH/dTD queue heads.

2. **A USB *host* stack.** Nothing in Rust drives the i.MX RT's EHCI host
   controller. The reference implementation is
   [A-Dunstan/Teensy4_usbhost](https://github.com/A-Dunstan/Teensy4_usbhost),
   which is C++; the schedules, QH/qTD handling, and enumeration are ported
   rather than wrapped.

A third, smaller gap — no `embassy-time` driver for this chip — is closed by
`crates/embassy-time-imxrt`.

## Hardware notes

- **Teensy 4.1 required** for the broken-out USB host header (USB2/OTG2). On a
  4.0 the host D+/D- are bottom-side pads only.
- **`teensy4-bsp` never starts PLL7.** Board setup restarts PLL3 for USB1
  only, so a host on USB2 must start PLL7 itself or the PHY has no 480 MHz
  clock and the port is silently dead.
- **VBUS on the host header is software-gated.** `GPIO_EMC_40` (GPIO3_IO26)
  drives a TPD3S014 current-limit switch; until it is high there is no 5 V on
  the connector and nothing can even signal a connect. This is what
  `USBHost.begin()` does in the Arduino library. The pad is not a numbered
  Teensy pin, so `teensy4-pins` does not hand it out.
- Host mode needs the PHY UTMI level shifters (`ENUTMILEVEL2/3`) that device
  mode can leave alone.
- The RTL-SDR draws ~300 mA. Feed the host port from a supply that can carry
  it rather than from a laptop-powered Teensy alone.
- The M7 has a D-cache. Every USB descriptor and data buffer must live in
  non-cacheable memory or be explicitly cleaned/invalidated. This is the single
  most common source of "works until it doesn't" bugs on this chip.

## Throughput ceiling

`rtl_tcp` at 2.4 Msps is 4.8 MB/s of 8-bit IQ, i.e. ~38 Mbit/s that has to
cross USB host -> RAM -> CDC-NCM -> smoltcp -> TCP. Both USB ports are
high-speed so the wire is not the limit; NCM framing plus the TCP stack on a
600 MHz M7 is. Expect to characterise this and cap the advertised sample rate
accordingly, with an explicit drop policy on overrun rather than silent
corruption.

## Build and flash

```bash
./flash.sh            # release build, objcopy to hex, teensy_loader_cli
./flash.sh --debug    # same with the dev profile
```

Prerequisites:

```bash
rustup target add thumbv7em-none-eabihf
brew install teensy_loader_cli arm-none-eabi-gcc
```

## Logging

**A Teensy 4.x has no usable SWD.** An OTP fuse configures the i.MXRT1062 for
JTAG only — five signals rather than SWD's two — and PJRC does not break them
out; reaching them needs a [board modification](https://forum.pjrc.com/threads/66180-Teensy-4-1-Debug-Mod-Project).
An SWD-only probe (a Raspberry Pi Debug Probe, for instance) cannot drive it at
all. So RTT is not an option and logs go out over a UART.

defmt is sent over LPUART6, which is the Teensy's `Serial1`:

| Teensy pin | Signal | Wire to |
|---|---|---|
| 1 | TX | FTDI RX |
| 0 | RX | FTDI TX |
| GND | — | FTDI GND |

**The Teensy is 3.3 V.** Set the dongle to 3.3 V logic — a 5 V dongle can
damage the board. Leave the dongle's VCC unconnected; the board is powered
over USB. With FTDI's TTL-232R-3V3 cable that is black to GND, orange (the
cable's TX) to pin 0 and yellow (its RX) to pin 1.

TX and GND are enough to read logs. Pin 0 carries single-character commands
the other way (`firmware/src/serial_cmd.rs`), since the Teensy has no reset
pin:

| Send | Effect |
|---|---|
| `r` | reboot |
| `b` | drop into the HalfKay bootloader, so flashing needs no button press (`tools/enter_bootloader.py`) |
| `?` | log the command list |

`tools/link_cycle_test.py` uses `r` to reboot the board repeatedly and time
how long the host takes to get a working address.

Decode on the host (note the subcommand form, and match the baud to
`LOG_BAUD` in `main.rs`):

```bash
defmt-print -e target/thumbv7em-none-eabihf/release/teensy-bridge serial --path /dev/cu.usbserial-XXXX --baud 1000000
```

Only one decoder can hold the port; a second gets "Device or resource busy".

**Log writes are blocking, so the baud rate is an executor cost.** Measured at
115200, one defmt frame took about 1 ms, which showed up as 1 ms/s of apparent
clock drift. 1 Mbaud brings that to roughly 0.12 ms. Keep this in mind before
adding logging to the SDR streaming path.

This matters more than it sounds. Both bugs that cost real time in this project
— a hard fault before USB started, and a busy loop starving the executor —
happen where a network-based log cannot reach: too early, or with the stack
already starved. A blocking UART still gets the message out. The hard-fault
handler logs through it before falling back to its blink code; panics and the
other faults are recorded in RAM that survives the reset, and reported on the
next boot.

## Tests

The firmware binary only links for `thumbv7em-none-eabihf`, so it cannot be
unit tested. Logic worth testing lives in the library crates instead and runs
on the host:

```bash
cargo test --target aarch64-apple-darwin \
    -p bridge-core -p embassy-usb-imxrt -p embassy-time-imxrt -p imxrt-usbh \
    -p cdc-ncm -p rtl2832 -p fcd -p spectrum -p demod -p adsb -p ais -p ft8 -p tci
```

`crates/ft8` also decodes the off-air recordings from ft8_lib's test set and
compares with what WSJT-X found in them. They are not in this repository: the
test looks in `$FT8_WAV_DIR`, or in `ft8_lib-ref/test/wav` beside the
checkout, and skips when neither is there.

## Network layout

The board is a peer on a private link, not a gateway. The DHCP offer carries
no router and no DNS option on purpose — advertising a default route would
make the host try to send its internet traffic down a USB cable that goes
nowhere.

| | |
|---|---|
| Board | `192.168.10.1/24`, `teensy-bridge.local` |
| Host | `192.168.10.2/24`, via DHCP |
| `rtl_tcp` | TCP 1234, advertised as `_rtl_tcp._tcp.local` |
| Bridged serial | TCP 7000, advertised as `_usbserial._tcp.local` |
| TCI | TCP 40001, a WebSocket; receiving only |

### Service advertisement conventions

Port 7000 and the TXT keys `txtvers=1` / `protocol=raw` match the sibling
`pico-io-fruit-jam` board, so one discovery tool sees both the same way.

One deliberate difference: the Fruit Jam registers `_usbserial._tcp` behind a
compile-time feature and reports actual attachment separately in its HTTP
status API. This board instead advertises the service **only while a CDC-ACM
device is really attached**, and withdraws it on unplug, so the service list
never contains an endpoint that cannot be connected to.

The hostname stays plain `teensy-bridge.local` with no UID suffix. If a second
board ever appears on the same network, mDNS will rename it and the suffix
question comes back.

**The addresses are fixed, so two of these boards on one computer collide.**
The subnet is `192.168.10.0/24` rather than the `192.168.7.0/24` that Linux
boards in USB gadget mode and many other USB-network devices use, so it does
not clash with those. Two teensy-bridges on one computer would still give the
host two interfaces on the same subnet, and `192.168.10.1` would reach
whichever it routes to first; address each through its own interface (for
example `curl --interface en25 http://192.168.10.1/api/status` on macOS).

## Layout

```
firmware/                     the application binary
crates/bridge-core/           pure logic, host-testable
crates/embassy-time-imxrt/    embassy-time driver on GPT2
crates/embassy-usb-imxrt/     embassy-usb driver for the device controller
crates/imxrt-usbh/            EHCI host controller driver
crates/cdc-ncm/               embassy-usb's CDC-NCM class, with the macOS fixes
crates/rtl2832/               RTL2832U + R82xx tuner driver
crates/fcd/                   FUNcube Dongle driver
crates/spectrum/              FFT and spectrum frames for the web page
crates/demod/                 NFM, WFM stereo, AM, SSB and CW demodulators
crates/adsb/                  ADS-B (Mode S extended squitter) decoder
crates/ais/                   AIS decoder
crates/ft8/                   FT8 decoder
tools/                        bench scripts: flashing, link cycling, captures
```

## EHCI notes

Three structure-layout traps, each of which fails silently rather than loudly,
and each now covered by a host test:

- **A qTD is 32 bytes here, not 52.** The spec's extra high-address dwords
  exist only when the controller advertises 64-bit addressing in `HCCPARAMS`.
  Including them corrupts the stride between chained descriptors.
- **A QH is 48 bytes**, so anything placed after one in a plain struct lands on
  a 16-byte boundary, violating both the 32-byte alignment the controller
  requires and the cache-line ownership that invalidation depends on.
  Alignment therefore lives on per-field wrapper types.
- **`Mult` in the endpoint capabilities must be at least 1.** Zero means the
  controller issues no transactions at all, with everything else looking
  perfectly configured.

Completion is currently polled rather than interrupt-driven. Enumeration is not
throughput-critical and the poll yields to the executor, but bulk streaming for
the SDR will need real interrupt completion.

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT license ([LICENSE-MIT](LICENSE-MIT))

at your option.

`crates/cdc-ncm` is a modified copy of `embassy_usb::class::cdc_ncm` from
[embassy](https://github.com/embassy-rs/embassy), which is under the same two
licenses.

The R820T/R828D register values and PLL algorithm in
`crates/rtl2832/src/r82xx.rs` follow [rs-rtl](https://crates.io/crates/rs-rtl),
part of [desperado](https://github.com/xoolive/desperado) (MIT, Copyright 2025
Xavier Olive); see the provenance note at the top of that file.

`crates/ft8` is a port of [ft8_lib](https://github.com/kgoba/ft8_lib) (MIT,
Copyright 2018 Kārlis Goba), and its LDPC tables are transcribed from it.
