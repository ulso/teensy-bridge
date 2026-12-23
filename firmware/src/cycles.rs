//! Cycle-accurate timing, for answering "how much CPU is left" with a
//! measurement rather than an estimate.
//!
//! Uses the Cortex-M7 debug cycle counter, which increments once per core
//! clock and is free to read. `embassy_time` cannot do this job: its tick is
//! 1 MHz, so a 30 microsecond operation would land in one or two ticks and the
//! answer would be mostly quantisation error.

// `portable-atomic` rather than `core`: this target has no 64-bit atomics, and
// a 32-bit accumulator overflows in seven seconds at full occupancy -- which
// would make a busy system report as idle.
use portable_atomic::{AtomicU32, AtomicU64, Ordering};

/// Core clock, for converting cycles to time.
pub const CORE_HZ: u64 = 600_000_000;

/// Enables the cycle counter.
///
/// The counter is part of the debug unit and is dormant until the trace block
/// is powered, which is why this is needed even though no debugger is attached.
pub fn init() {
    // SAFETY: enabling a counter in the debug block. Nothing else in this
    // firmware uses DWT.
    unsafe {
        let mut core = cortex_m::Peripherals::steal();
        core.DCB.enable_trace();
        core.DWT.enable_cycle_counter();
    }
}

#[inline(always)]
pub fn now() -> u32 {
    // SAFETY: a plain register read.
    cortex_m::peripheral::DWT::cycle_count()
}

/// Accumulated time in one region of code.
pub struct Meter {
    cycles: AtomicU64,
    calls: AtomicU32,
}

impl Meter {
    pub const fn new() -> Self {
        Self {
            cycles: AtomicU64::new(0),
            calls: AtomicU32::new(0),
        }
    }

    /// Records one pass. `start` comes from [`now`].
    ///
    /// The subtraction wraps, which is correct: the counter is 32 bits and
    /// rolls over every 7.2 seconds at 600 MHz, so an absolute comparison
    /// would give a wildly negative answer roughly once every few seconds.
    #[inline(always)]
    pub fn record(&self, start: u32) {
        let elapsed = now().wrapping_sub(start);
        self.cycles.fetch_add(elapsed as u64, Ordering::Relaxed);
        self.calls.fetch_add(1, Ordering::Relaxed);
    }

    /// Cycles and calls since the last call to this, which is then reset.
    pub fn take(&self) -> (u64, u32) {
        (
            self.cycles.swap(0, Ordering::Relaxed),
            self.calls.swap(0, Ordering::Relaxed),
        )
    }
}

/// Per-thousand of one core, given cycles accumulated over `window_ms`.
///
/// Per-thousand rather than percent because the interesting quantities here
/// are fractions of a percent, and integer percent would report most of them
/// as zero.
pub fn permille(cycles: u64, window_ms: u64) -> u64 {
    if window_ms == 0 {
        return 0;
    }
    let window_cycles = CORE_HZ * window_ms / 1000;
    cycles.saturating_mul(1000) / window_cycles.max(1)
}

/// Microseconds for a cycle count.
pub fn micros(cycles: u64) -> u64 {
    cycles * 1_000_000 / CORE_HZ
}

/// The measured regions.
pub static FFT: Meter = Meter::new();
pub static SAMPLE_PATH: Meter = Meter::new();
pub static AUDIO: Meter = Meter::new();
pub static ADSB: Meter = Meter::new();
pub static AIS: Meter = Meter::new();
/// FT8's channel filter, per buffer of samples.
pub static FT8: Meter = Meter::new();
/// Waiting for a FUNcube's next packet, copying it out included.
pub static IQ_READ: Meter = Meter::new();
/// Everything else on the board, let in between steps of a decode.
pub static FT8_YIELD: Meter = Meter::new();
/// FT8 decoding, per run of steps.
pub static FT8_DECODE: Meter = Meter::new();

// A note on measuring total occupancy.
//
// An earlier version here spun on `yield_now` and timed how long it waited to
// be rescheduled, on the theory that the wait equals time spent elsewhere. It
// does not. A task that is always ready stops the executor ever sleeping, so
// the loop mostly measures the executor overhead it is itself causing -- three
// million polls a second, and a reading of 72% busy on an otherwise idle board.
//
// Measuring true occupancy needs a hook in the executor's idle path, which
// embassy does not expose. The practical substitute is empirical: raise the
// work until something misses a deadline, and see how far that is from where
// the system normally runs. Overruns and dropped buffers are already counted,
// so the system reports its own limit.
