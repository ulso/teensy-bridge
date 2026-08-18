//! Single-character commands over the defmt log UART.
//!
//! The Teensy has no reset pin and the Beagle's digital outputs are
//! match-triggered rather than settable, so there is no external way to
//! restart the board. This gives one over the wire that is already attached:
//! send `r` on the FTDI's TX and the board reboots.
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

    defmt::info!("serial commands ready: 'r' = reboot, '?' = help");

    loop {
        Timer::after(Duration::from_millis(20)).await;

        while uart.STAT.read() & STAT_RDRF != 0 {
            let byte = (uart.DATA.read() & 0xff) as u8;
            match byte {
                b'r' | b'R' => {
                    defmt::warn!("reboot requested over serial");
                    // Let the message reach the wire before the core resets.
                    Timer::after(Duration::from_millis(50)).await;
                    cortex_m::peripheral::SCB::sys_reset();
                }
                b'?' => defmt::info!("commands: r = reboot"),
                // Ignore line endings and anything else rather than echoing
                // noise into the log.
                b'\r' | b'\n' => {}
                other => defmt::debug!("unknown serial command: {=u8:#04x}", other),
            }
        }
    }
}
