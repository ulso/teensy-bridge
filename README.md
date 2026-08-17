# teensy-bridge

A Rust/embassy USB bridge for the Teensy 4.1 (i.MX RT1062).

- **Device side (USB1)** — enumerates as CDC-NCM ethernet, runs a DHCP server
  for the attached host, and answers mDNS/DNS-SD as `teensy-bridge.local`.
- **Host side (USB2)** — enumerates downstream devices; drives CDC-ACM serial
  adapters and an RTL-SDR Blog V4 (RTL2832U + R828D), exposing the SDR as an
  `rtl_tcp` server so desktop SDR apps can point at the board.

## Status

| Component | State |
|---|---|
| Workspace, boot, linker, flashing | done |
| `embassy-time` driver on GPT2 | done |
| embassy-usb driver for the i.MXRT device controller | written, **not yet tested on hardware** |
| CDC-NCM + embassy-net | written, **not yet tested on hardware** |
| DHCP server + mDNS/DNS-SD | written, **not yet tested on hardware** |
| EHCI USB host controller driver | not started |
| Host enumeration + CDC-ACM class | not started |
| RTL2832U/R828D driver | not started |
| `rtl_tcp` server | not started |

Everything above builds clean and the host-testable logic passes its unit
tests, but nothing has been run against a real Teensy or a real host yet. The
device side is the next thing to bring up on the bench.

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

Logging is defmt over RTT. With a debug probe attached to the SWD pads:

```bash
probe-rs attach --chip MIMXRT1062 target/thumbv7em-none-eabihf/release/teensy-bridge
```

## Tests

The firmware binary only links for `thumbv7em-none-eabihf`, so it cannot be
unit tested. Logic worth testing lives in the library crates instead and runs
on the host:

```bash
cargo test --target aarch64-apple-darwin -p bridge-core -p embassy-usb-imxrt -p embassy-time-imxrt
```

## Network layout

The board is a peer on a private link, not a gateway. The DHCP offer carries
no router and no DNS option on purpose — advertising a default route would
make the host try to send its internet traffic down a USB cable that goes
nowhere.

| | |
|---|---|
| Board | `192.168.7.1/24`, `teensy-bridge.local` |
| Host | `192.168.7.2/24`, via DHCP |
| `rtl_tcp` | TCP 1234, advertised as `_rtl_tcp._tcp.local` |
| Bridged serial | TCP 2000 |

## Layout

```
firmware/                     the application binary
crates/bridge-core/           pure logic, host-testable
crates/embassy-time-imxrt/    embassy-time driver on GPT2
crates/embassy-usb-imxrt/     embassy-usb driver for the device controller
```
