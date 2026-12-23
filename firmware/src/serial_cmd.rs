//! Single-character commands over the defmt log UART.
//!
//! The Teensy has no reset pin and the Beagle's digital outputs are
//! match-triggered rather than settable, so there is no external way to
//! restart the board. This gives one over the wire that is already attached:
//! send `r` on the FTDI's TX and the board reboots, or `b` to drop into the
//! bootloader so the next `flash.sh` needs no button press.
//!
//! That turns "reproduce an intermittent boot fault" from a cable-pulling
//! exercise into a loop that can run unattended while the analyzer captures.
//!
//! # Sharing the UART with defmt
//!
//! `defmt-serial` owns the `Lpuart` instance, so this reads the receive
//! registers directly instead. That is sound here because transmit and receive
//! are separate paths: reading `DATA` takes a received byte and does not
//! disturb a transmit in progress, and the flags consulted (`RDRF`) are not
//! the ones the transmitter uses (`TDRE`).

use embassy_time::{Duration, Timer};
use imxrt_ral as ral;

/// `STAT.RDRF`: receive data register full.
const STAT_RDRF: u32 = 1 << 21;
/// `STAT`'s receive errors, cleared by writing ones: overrun, noise, framing
/// and parity.
const STAT_ERRORS: u32 = 0xf << 16;
/// The other flags in `STAT` that a one clears, which are left as they are.
const STAT_OTHER_W1C: u32 = 0b11 << 30 | 1 << 20 | 0b11 << 14;
/// `CTRL.RE`: receiver enable.
const CTRL_RE: u32 = 1 << 18;

/// Polls the log UART for commands.
///
/// Polled rather than interrupt-driven deliberately: an interrupt handler on
/// the same peripheral defmt logs through is a good way to create exactly the
/// kind of re-entrancy bug this whole exercise is trying to find.
#[embassy_executor::task]
pub async fn run() -> ! {
    // SAFETY: LPUART6's register block is static. defmt-serial writes DATA to
    // transmit; this only reads DATA and STAT, which does not disturb it.
    let uart = unsafe { &*ral::lpuart::LPUART6 };

    // board::lpuart configures the pins but the receiver may be left off, and
    // nothing else in this firmware reads from it.
    uart.CTRL.write(uart.CTRL.read() | CTRL_RE);

    defmt::info!("serial commands ready: 'r' = reboot, 'b' = bootloader, '?' = help");

    loop {
        Timer::after(Duration::from_millis(20)).await;

        // After an overrun nothing more is received until the flag is
        // cleared. Bytes sent faster than this polls are enough: a radio
        // program that opened the port to look for a transceiver left the
        // board deaf to 'b' until its next power cycle.
        let stat = uart.STAT.read();
        if stat & STAT_ERRORS != 0 {
            uart.STAT.write(stat & !STAT_OTHER_W1C);
        }

        while uart.STAT.read() & STAT_RDRF != 0 {
            let byte = (uart.DATA.read() & 0xff) as u8;
            match byte {
                b'r' | b'R' => {
                    defmt::warn!("reboot requested over serial");
                    crate::reboot().await;
                }
                b'b' | b'B' => {
                    defmt::warn!("bootloader requested over serial");
                    Timer::after(Duration::from_millis(50)).await;
                    bootloader();
                }
                b'?' => defmt::info!("commands: r = reboot, b = bootloader"),
                // Ignore line endings and anything else rather than echoing
                // noise into the log.
                b'\r' | b'\n' => {}
                other => defmt::debug!("unknown serial command: {=u8:#04x}", other),
            }
        }
    }
}

/// Hands control to the HalfKay bootloader.
///
/// The bootloader lives on a separate MKL02 chip that watches this one's debug
/// interface, and `bkpt #251` is the signal it takes as a request to take
/// over. That is the only software route in: the Teensy 4.x has no reset pin,
/// and `sys_reset` restarts the application rather than the bootloader.
///
/// USB is shut down first. Leaving the device controller running means the
/// host still sees the old device on a bus the bootloader is about to
/// re-enumerate, and the stale connection can outlive the handover.
///
/// If the chip does not take the request -- with a debugger attached it halts
/// the core instead -- this falls through to the hard-fault handler and blinks,
/// which is recoverable with the program button.
fn bootloader() -> ! {
    cortex_m::interrupt::disable();

    // SAFETY: stopping the device controller during teardown; nothing runs
    // after this.
    unsafe {
        let usb1 = &*ral::usb::USB1;
        usb1.USBCMD.write(0);
    }

    // SAFETY: the request the MKL02 is listening for.
    unsafe { core::arch::asm!("bkpt #251") };

    loop {
        cortex_m::asm::wfi();
    }
}
