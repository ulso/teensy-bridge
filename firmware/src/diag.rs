//! Bring-up diagnostics over the on-board LED.
//!
//! The Teensy has no debug probe attached by default, so defmt/RTT tells us
//! nothing. These helpers drive pin 13 with busy-wait delays and raw register
//! writes, depending on nothing but the CPU clock — no executor, no time
//! driver, no logging. That makes them usable at any point during boot,
//! including before the executor starts and inside code that may be hanging.
//!
//! Pin 13 on a Teensy 4.x is GPIO_B0_03, which is GPIO2 bit 3. The pad still
//! has to be muxed and set to output first, which `board::led()` does.

use imxrt_ral as ral;

/// GPIO2 bit for pin 13.
const LED_BIT: u32 = 1 << 3;

/// CPU frequency, for the busy-wait delays.
const CPU_HZ: u32 = 600_000_000;

fn gpio2() -> &'static ral::gpio::RegisterBlock {
    // SAFETY: points at GPIO2's static MMIO. Only DR_SET/DR_CLEAR are written,
    // which are write-1-to-act on a single bit, so this cannot disturb other
    // pins on the port even if something else owns them.
    unsafe { &*ral::gpio::GPIO2 }
}

fn led_on() {
    gpio2().DR_SET.write(LED_BIT);
}

fn led_off() {
    gpio2().DR_CLEAR.write(LED_BIT);
}

/// Busy-waits. Accurate enough for blink codes.
fn delay_ms(ms: u32) {
    cortex_m::asm::delay((CPU_HZ / 1000).saturating_mul(ms));
}

/// Flashes the LED `stage` times, then pauses.
///
/// Call this at successive checkpoints during boot. Whatever count the board
/// ends on is the last checkpoint it reached, so a board that dies during USB
/// setup sits there flashing nothing after the previous stage's count.
pub fn stage(stage: u32) {
    led_off();
    delay_ms(400);
    for _ in 0..stage {
        led_on();
        delay_ms(150);
        led_off();
        delay_ms(250);
    }
    delay_ms(600);
}

/// Flashes fast and forever: the board panicked.
///
/// Visually distinct from both the staged codes and the 1 Hz heartbeat, so a
/// panic can never be mistaken for a hang.
pub fn panic_blink() -> ! {
    loop {
        led_on();
        delay_ms(40);
        led_off();
        delay_ms(40);
    }
}

/// Long, even on/off forever: the CPU took a hard fault.
///
/// Deliberately a 50% duty cycle at ~0.7 Hz, where the healthy heartbeat is a
/// brief blip every two seconds. An earlier version used 700 ms against a
/// 500 ms heartbeat, which was impossible to tell apart by eye.
pub fn hardfault_blink() -> ! {
    loop {
        led_on();
        delay_ms(700);
        led_off();
        delay_ms(700);
    }
}
