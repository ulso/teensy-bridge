//! An [`embassy-time`] driver for NXP i.MX RT10xx, built on GPT2.
//!
//! There is no upstream embassy HAL for the i.MX RT1062, so `embassy-time`
//! has no time driver on this chip. This crate provides one.
//!
//! # How it works
//!
//! GPT2 runs free-running off PERCLK. On a Teensy 4.x, `teensy4-bsp` divides
//! the 24 MHz crystal by 24, so PERCLK is exactly 1 MHz; with a prescaler of 1
//! that gives a 1 µs tick and a 32-bit counter that wraps every ~71.6 minutes.
//!
//! The 32-bit counter is extended to 64 bits with the usual embassy trick: a
//! `period` counter is bumped twice per wrap — once by an output compare at
//! 0x8000_0000 (OCR2) and once by the rollover interrupt — and `now()` is
//! reconstructed so that a race between reading `period` and reading the
//! counter still yields a monotonic result. Alarms use OCR1.
//!
//! Because the counter is exactly 32 bits and the half-period boundary is
//! 2^31, the low 32 bits of a 64-bit timestamp *are* the raw counter value,
//! so arming an alarm is just `OCR1 = timestamp as u32`.
//!
//! # Usage
//!
//! ```ignore
//! let board = teensy4_bsp::board::t41(teensy4_bsp::board::instances());
//! embassy_time_imxrt::init(board.gpt2);
//! // embassy_time is usable from here on.
//! ```
//!
//! [`embassy-time`]: https://docs.rs/embassy-time

#![no_std]

use core::cell::{Cell, RefCell};
use core::sync::atomic::{compiler_fence, AtomicU32, Ordering};
use core::task::Waker;

use critical_section::{CriticalSection, Mutex};
use embassy_time_driver::Driver;
use embassy_time_queue_utils::Queue;
use imxrt_ral as ral;

/// The register block this driver drives. Hard-wired to GPT2 because the
/// interrupt handler below has to be named after a specific vector.
const GPT: *const ral::gpt::RegisterBlock = ral::gpt::GPT2;

// GPT_SR / GPT_IR bits. Both registers use the same bit positions.
const OF1: u32 = 1 << 0; // output compare 1 -- our alarm
const OF2: u32 = 1 << 1; // output compare 2 -- half-period tick
const ROV: u32 = 1 << 5; // rollover        -- wrap tick

/// Counter value at which the half-period interrupt fires.
const HALF_PERIOD: u32 = 0x8000_0000;

/// Reads a GPT register.
///
/// # Safety
/// `GPT` points at valid, `'static` peripheral memory, and every register we
/// touch is a plain 32-bit MMIO word.
#[inline(always)]
fn gpt() -> &'static ral::gpt::RegisterBlock {
    unsafe { &*GPT }
}

struct ImxrtDriver {
    /// Half-periods elapsed. Bumped by both OCR2 and rollover, so its low bit
    /// is the "which half of the counter are we in" parity.
    period: AtomicU32,
    /// The timestamp OCR1 is currently programmed for.
    alarm_at: Mutex<Cell<u64>>,
    queue: Mutex<RefCell<Queue>>,
}

embassy_time_driver::time_driver_impl!(
    static DRIVER: ImxrtDriver = ImxrtDriver {
        period: AtomicU32::new(0),
        alarm_at: Mutex::new(Cell::new(u64::MAX)),
        queue: Mutex::new(RefCell::new(Queue::new())),
    }
);

/// Reconstructs a 64-bit tick count from the half-period counter and the raw
/// 32-bit counter.
///
/// The XOR keeps the result monotonic when `period` and `counter` are read on
/// opposite sides of a half-period boundary: if `period` is stale by one, the
/// counter has already wrapped past the boundary and the XOR cancels the
/// missing carry.
#[inline]
fn calc_now(period: u32, counter: u32) -> u64 {
    ((period as u64) << 31) + ((counter ^ ((period & 1) << 31)) as u64)
}

impl ImxrtDriver {
    /// Called from the ISR on each half-period boundary.
    fn next_period(&self) {
        let period = self.period.fetch_add(1, Ordering::Relaxed) + 1;
        // Start of the half-period we just entered.
        let t = (period as u64) << 31;

        critical_section::with(|cs| {
            let at = self.alarm_at.borrow(cs).get();
            // If the alarm now falls inside the half-period we just entered,
            // OCR1 will actually be reached, so let it interrupt.
            if at < t + HALF_PERIOD as u64 {
                gpt().IR.write(gpt().IR.read() | OF1);
            }
        })
    }

    /// Programs OCR1 for `timestamp`.
    ///
    /// Returns `false` if the timestamp is already in the past, in which case
    /// the caller must pull the next expiration off the queue and retry.
    fn set_alarm(&self, cs: CriticalSection, timestamp: u64) -> bool {
        self.alarm_at.borrow(cs).set(timestamp);

        let t = self.now();
        if timestamp <= t {
            // Disarm: the caller is about to fire this one by hand.
            gpt().IR.write(gpt().IR.read() & !OF1);
            return false;
        }

        // The low 32 bits of a timestamp are exactly the raw counter value,
        // so this is all the arithmetic the compare needs.
        gpt().OCR[0].write(timestamp as u32);

        // Only enable the compare interrupt if the counter will actually reach
        // this value before the next half-period tick; otherwise next_period()
        // will enable it at the right time.
        if timestamp - t < HALF_PERIOD as u64 {
            gpt().IR.write(gpt().IR.read() | OF1);
        } else {
            gpt().IR.write(gpt().IR.read() & !OF1);
        }

        // Re-check for a race: if the counter passed OCR1 while we were
        // programming it, the compare will not fire for another full wrap.
        if self.now() >= timestamp {
            gpt().IR.write(gpt().IR.read() & !OF1);
            return false;
        }

        true
    }

    fn trigger_alarm(&self, cs: CriticalSection) {
        let mut queue = self.queue.borrow_ref_mut(cs);
        let mut next = queue.next_expiration(self.now());
        while !self.set_alarm(cs, next) {
            next = queue.next_expiration(self.now());
        }
    }

    fn on_interrupt(&self) {
        let sr = gpt().SR.read();

        // Status bits are write-1-to-clear.
        if sr & ROV != 0 {
            gpt().SR.write(ROV);
            self.next_period();
        }
        if sr & OF2 != 0 {
            gpt().SR.write(OF2);
            self.next_period();
        }
        if sr & OF1 != 0 {
            gpt().SR.write(OF1);
            gpt().IR.write(gpt().IR.read() & !OF1);
            critical_section::with(|cs| self.trigger_alarm(cs));
        }
    }
}

impl Driver for ImxrtDriver {
    fn now(&self) -> u64 {
        let period = self.period.load(Ordering::Relaxed);
        compiler_fence(Ordering::Acquire);
        let counter = gpt().CNT.read();
        calc_now(period, counter)
    }

    fn schedule_wake(&self, at: u64, waker: &Waker) {
        critical_section::with(|cs| {
            let mut queue = self.queue.borrow_ref_mut(cs);
            if queue.schedule_wake(at, waker) {
                let mut next = queue.next_expiration(self.now());
                while !self.set_alarm(cs, next) {
                    next = queue.next_expiration(self.now());
                }
            }
        })
    }
}

/// Starts the time driver on GPT2.
///
/// Pass `board.gpt2` from `teensy4-bsp`. Taking the HAL timer by value is how
/// this crate claims exclusive ownership of GPT2 — the driver drops it and
/// talks to the registers directly, because `now()` must be lock-free.
///
/// # Panics
///
/// Panics if called more than once.
///
/// # Note
///
/// This crate hard-wires GPT2 (it defines the `GPT2` interrupt handler), so
/// passing `board.gpt1` here would leave GPT1 running unmanaged and the time
/// driver reading a timer nobody started. There is no way to check that at
/// compile time with the type-erased `imxrt_hal::gpt::Gpt`.
pub fn init(gpt2: imxrt_hal::gpt::Gpt) {
    static INITIALIZED: AtomicU32 = AtomicU32::new(0);
    if INITIALIZED.swap(1, Ordering::SeqCst) != 0 {
        panic!("embassy-time-imxrt: init() called twice");
    }

    // The HAL timer is only an ownership token; from here on we drive the
    // registers ourselves.
    drop(gpt2);

    let gpt = gpt();

    // Stop the timer and reset it to a known state before reconfiguring.
    gpt.CR.write(0);
    gpt.CR.write(1 << 15); // SWR: software reset
    while gpt.CR.read() & (1 << 15) != 0 {}

    gpt.PR.write(0); // prescaler = 1 -> 1 MHz from PERCLK
    gpt.SR.write(0x3f); // clear every status bit
    gpt.IR.write(0); // all interrupts off while we set up

    gpt.OCR[0].write(0); // OCR1: alarm, armed on demand
    gpt.OCR[1].write(HALF_PERIOD); // OCR2: half-period tick
    gpt.OCR[2].write(0); // OCR3: unused

    // CLKSRC=001 (peripheral clock), FRR=1 (free-running: compares do not
    // reset the counter), ENMOD=1 (counter resets to 0 when enabled).
    const CLKSRC_PERCLK: u32 = 0b001 << 6;
    const FRR: u32 = 1 << 9;
    const ENMOD: u32 = 1 << 1;
    const EN: u32 = 1 << 0;
    gpt.CR.write(CLKSRC_PERCLK | FRR | ENMOD);

    // Half-period and rollover ticks drive the 64-bit extension; the alarm
    // compare is enabled only when an alarm is actually pending.
    gpt.IR.write(OF2 | ROV);

    gpt.CR.write(gpt.CR.read() | EN);

    unsafe {
        let mut nvic = cortex_m::Peripherals::steal().NVIC;
        // Timekeeping should preempt most work but stay below the USB
        // interrupts, which have hard servicing deadlines.
        nvic.set_priority(ral::Interrupt::GPT2, 0x40);
        cortex_m::peripheral::NVIC::unmask(ral::Interrupt::GPT2);
    }
}

/// GPT2 interrupt handler.
///
/// `imxrt-ral`'s `rt` feature declares the vector table entry; defining a
/// `#[no_mangle]` function with the vector's name fills it in.
#[no_mangle]
extern "C" fn GPT2() {
    DRIVER.on_interrupt();
}

#[cfg(test)]
mod tests {
    use super::calc_now;

    #[test]
    fn now_is_monotonic_across_half_periods() {
        // Within the first half period, ticks are the raw counter.
        assert_eq!(calc_now(0, 0), 0);
        assert_eq!(calc_now(0, 0x1234), 0x1234);
        assert_eq!(calc_now(0, 0x7fff_ffff), 0x7fff_ffff);

        // Second half of the counter: period is 1, ticks keep counting up.
        assert_eq!(calc_now(1, 0x8000_0000), 0x8000_0000);
        assert_eq!(calc_now(1, 0xffff_ffff), 0xffff_ffff);

        // After the wrap the counter restarts but ticks continue.
        assert_eq!(calc_now(2, 0), 0x1_0000_0000);
        assert_eq!(calc_now(2, 0x10), 0x1_0000_0010);

        // A stale period read (period behind by one because the counter
        // wrapped between the two loads) must not go backwards.
        assert_eq!(calc_now(1, 0x0000_0010), 0x1_0000_0010);
    }

    #[test]
    fn low_32_bits_of_timestamp_are_the_counter() {
        // This is what lets set_alarm write `timestamp as u32` directly.
        for (period, counter) in [(0u32, 0x1234u32), (1, 0x8000_0000), (2, 0x10), (7, 0xdead_beef)]
        {
            assert_eq!(calc_now(period, counter) as u32, counter);
        }
    }
}
