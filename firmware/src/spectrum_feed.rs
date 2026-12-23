//! Handoff of finished spectrum frames from the sample reader to the browser.
//!
//! # Departure from the sibling board
//!
//! pico-io-bridge uses a lock-free triple-slot buffer for its audio path,
//! because there the producer runs in a time-critical USB context that can
//! preempt the consumer. Here both ends are cooperative async tasks on a
//! single-threaded executor, so nothing can preempt anything mid-frame and a
//! plain mutex is both correct and far easier to reason about. The lock-free
//! machinery would be complexity without a corresponding hazard.

use core::cell::RefCell;
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::Mutex as BlockingMutex;
use embassy_sync::mutex::Mutex;
use embassy_sync::signal::Signal;
use embassy_sync::waitqueue::MultiWakerRegistration;
use microfft::Complex32;
use spectrum::{Window, FFT_LEN, IQ_BYTES};

/// One frame, plus what the display needs to label its axes.
#[derive(Clone, Copy)]
pub struct Frame {
    pub sequence: u32,
    pub center_hz: u32,
    pub sample_rate_hz: u32,
    /// Whether the spectrum was mirrored by the V4's upconverter and has
    /// already been corrected.
    pub inverted: bool,
    pub bins: [u8; FFT_LEN],
}

impl Frame {
    const fn new() -> Self {
        Self {
            sequence: 0,
            center_hz: 0,
            sample_rate_hz: 0,
            inverted: false,
            bins: [0; FFT_LEN],
        }
    }
}

static LATEST: Mutex<CriticalSectionRawMutex, Frame> = Mutex::new(Frame::new());

/// A retune asked for by a browser client.
///
/// The tuner belongs to the sample loop, which owns the control pipe and is
/// the only thing allowed to talk to the dongle. Rather than share that, a
/// request is left here and the sample loop picks it up between buffers --
/// so tuning happens at a point where no transfer is in flight.
///
/// Only the most recent request survives, which is what dragging across a
/// waterfall should do: follow the finger, not replay every position it
/// passed through.
pub static TUNE_REQUEST: Signal<CriticalSectionRawMutex, u32> = Signal::new();

/// A sample-rate change asked for by a browser client.
pub static RATE_REQUEST: Signal<CriticalSectionRawMutex, u32> = Signal::new();

pub fn request_rate(hz: u32) {
    RATE_REQUEST.signal(hz);
}

pub fn take_rate_request() -> Option<u32> {
    RATE_REQUEST.try_take()
}

/// A gain change asked for by a browser client, in tenths of a dB.
///
/// A negative value means automatic.
pub static GAIN_REQUEST: Signal<CriticalSectionRawMutex, i16> = Signal::new();

pub fn request_gain(tenth_db: i16) {
    GAIN_REQUEST.signal(tenth_db);
}

pub fn take_gain_request() -> Option<i16> {
    GAIN_REQUEST.try_take()
}

/// Asks the sample loop to retune.
pub fn request_tune(hz: u32) {
    TUNE_REQUEST.signal(hz);
}

/// Takes a pending retune request, if any.
pub fn take_tune_request() -> Option<u32> {
    TUNE_REQUEST.try_take()
}

/// Browser clients waiting for the next frame.
///
/// Not a `Signal`, which holds one waker: a second client displaces the first
/// and wakes it, the first then displaces the second, and two open tabs kept
/// the executor spinning between them for as long as both were connected.
static WAITING: BlockingMutex<
    CriticalSectionRawMutex,
    RefCell<MultiWakerRegistration<{ crate::http::LISTENERS }>>,
> = BlockingMutex::new(RefCell::new(MultiWakerRegistration::new()));

/// The sequence number of the frame in [`LATEST`].
static SEQUENCE: AtomicU32 = AtomicU32::new(0);
/// What that frame says of the radio, for those who want nothing else of it.
static CENTRE_HZ: AtomicU32 = AtomicU32::new(0);
static RATE_HZ: AtomicU32 = AtomicU32::new(0);

/// Computes a frame from raw I/Q and publishes it.
///
/// Costs one 1024-point complex FFT. On a 600 MHz Cortex-M7 with an FPU that
/// is tens of microseconds, which is why this can run inside the sample loop
/// without disturbing a 4.8 MB/s stream -- but only because the caller invokes
/// it a few dozen times a second rather than on every buffer.
pub async fn publish(iq: &[u8], center_hz: u32, sample_rate_hz: u32, inverted: bool) {
    publish_inner(iq, center_hz, sample_rate_hz, inverted, false).await
}

/// Publishes a frame from 16-bit signed I/Q.
pub async fn publish_iq16(iq: &[u8], center_hz: u32, sample_rate_hz: u32, inverted: bool) {
    publish_inner(iq, center_hz, sample_rate_hz, inverted, true).await
}

async fn publish_inner(
    iq: &[u8],
    center_hz: u32,
    sample_rate_hz: u32,
    inverted: bool,
    sixteen_bit: bool,
) {
    crate::faultlog::phase(4);
    let needed = if sixteen_bit { spectrum::IQ16_BYTES } else { IQ_BYTES };
    if iq.len() < needed {
        return;
    }

    // Built once and kept: recomputing 1024 cosines per frame would cost more
    // than the transform itself.
    static WINDOW: static_cell::StaticCell<Window> = static_cell::StaticCell::new();
    static WINDOW_REF: Mutex<CriticalSectionRawMutex, Option<&'static Window>> = Mutex::new(None);

    let window = {
        let mut slot = WINDOW_REF.lock().await;
        match *slot {
            Some(w) => w,
            None => {
                let w: &'static Window = WINDOW.init(Window::new());
                *slot = Some(w);
                w
            }
        }
    };

    let started = crate::cycles::now();
    let mut samples = [Complex32::new(0.0, 0.0); FFT_LEN];
    if sixteen_bit {
        spectrum::to_complex_iq16(iq, window, &mut samples);
    } else {
        spectrum::to_complex(iq, window, &mut samples);
    }

    let mut frame = LATEST.lock().await;
    let next = frame.sequence.wrapping_add(1);
    spectrum::frame(&mut samples, &mut frame.bins);
    crate::cycles::FFT.record(started);
    frame.sequence = next;
    frame.center_hz = center_hz;
    frame.sample_rate_hz = sample_rate_hz;
    frame.inverted = inverted;
    drop(frame);

    CENTRE_HZ.store(center_hz, Ordering::Relaxed);
    RATE_HZ.store(sample_rate_hz, Ordering::Relaxed);
    SEQUENCE.store(next, Ordering::Relaxed);
    WAITING.lock(|w| w.borrow_mut().wake());
}

/// The radio's centre and sample rate as of the last frame, once there is one.
pub fn tuned() -> Option<(u32, u32)> {
    let rate = RATE_HZ.load(Ordering::Relaxed);
    (rate != 0).then(|| (CENTRE_HZ.load(Ordering::Relaxed), rate))
}

/// Copies the most recent frame.
pub async fn latest(out: &mut Frame) {
    *out = *LATEST.lock().await;
}

/// Waits until a frame newer than `seen` exists, then copies it.
pub async fn next_after(seen: u32, out: &mut Frame) {
    loop {
        {
            let frame = LATEST.lock().await;
            if frame.sequence != seen {
                *out = *frame;
                return;
            }
        }
        core::future::poll_fn(|cx| {
            WAITING.lock(|w| w.borrow_mut().register(cx.waker()));
            if SEQUENCE.load(Ordering::Relaxed) != seen {
                core::task::Poll::Ready(())
            } else {
                core::task::Poll::Pending
            }
        })
        .await;
    }
}
