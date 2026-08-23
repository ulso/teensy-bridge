//! Serves a FUNcube's I/Q on the rtl_tcp port, so ordinary SDR software works.
//!
//! # Why pretend to be an RTL-SDR
//!
//! Because everything speaks it. GQRX, SDR#, `rtl_tcp` clients and a dozen
//! scripts already know the protocol: twelve bytes of greeting, then raw
//! samples, with five-byte commands coming the other way. Inventing a second
//! protocol for the FUNcube would mean writing a client for it too.
//!
//! # What is lost, and it is not nothing
//!
//! rtl_tcp carries *unsigned eight-bit* samples. A FUNcube converts at sixteen
//! bits, and that extra dynamic range is most of why it is the better
//! receiver. Serving it here throws eight bits away.
//!
//! It is served anyway because the alternative is not serving it at all: a
//! sixteen-bit stream on this port would be silently misread by every client
//! that connects. The board's own web interface takes the full-precision path
//! and is unaffected; this is for the times when someone wants to point other
//! software at it.
//!
//! # The sample rate cannot be negotiated
//!
//! A FUNcube runs at 192 kHz and nothing changes that. Clients will ask for
//! something else -- rtl_tcp has no way for a device to answer back, so the
//! request is logged and ignored, and the client must be set to 192000 by hand
//! or its frequency axis will be wrong. That is a limitation of the protocol
//! rather than of this bridge.

use embassy_net::tcp::TcpSocket;
use embassy_net::Stack;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Timer};
use rtl2832::rtl_tcp as proto;

use core::sync::atomic::{AtomicBool, Ordering};

/// The same port the RTL-SDR path serves. Only one dongle is ever attached,
/// so only one of the two is ever listening.
pub const PORT: u16 = crate::rtl_tcp::PORT;

/// The queue between the sample loop and the client, in OCRAM.
///
/// Not a `Channel` of blocks, which is what this was first written as: two
/// kilobytes of them would not fit, because DTCM on this board has some eighty
/// bytes to spare. Every large buffer here lives in OCRAM for the same reason,
/// and a byte ring is a better shape anyway -- a client that reads slowly
/// loses the oldest samples rather than whole blocks.
const QUEUE_LEN: usize = 8192;

/// Bits discarded turning 16-bit samples into the 8 bits rtl_tcp carries.
/// See the note where it is applied.
const SAMPLE_SHIFT: u32 = 4;

#[repr(C, align(4))]
struct Ocram<const N: usize>(core::cell::UnsafeCell<core::mem::MaybeUninit<[u8; N]>>);
// SAFETY: one writer in the sample loop, one reader in the server task, and
// the indices below order the two.
unsafe impl<const N: usize> Sync for Ocram<N> {}

#[unsafe(link_section = ".uninit")]
static QUEUE: Ocram<QUEUE_LEN> = Ocram(core::cell::UnsafeCell::new(
    core::mem::MaybeUninit::uninit(),
));

static HEAD: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);
static TAIL: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);
static WAKE: embassy_sync::signal::Signal<CriticalSectionRawMutex, ()> =
    embassy_sync::signal::Signal::new();

/// Whether a client is connected, so the sample loop does not convert samples
/// nobody will read.
static STREAMING: AtomicBool = AtomicBool::new(false);

pub fn is_streaming() -> bool {
    STREAMING.load(Ordering::Relaxed)
}

fn queue() -> *mut u8 {
    QUEUE.0.get() as *mut u8
}

/// Converts one buffer of signed 16-bit I/Q and queues it.
///
/// Overwrites the oldest samples rather than waiting when the ring is full:
/// blocking here would stall the sample loop and stop the radio, which costs
/// far more than a client that has fallen behind losing some samples.
pub fn offer(iq16: &[u8]) {
    if !is_streaming() {
        return;
    }
    let mut head = HEAD.load(Ordering::Relaxed);
    let tail = TAIL.load(Ordering::Acquire);
    for pair in iq16.chunks_exact(2) {
        let next = (head + 1) % QUEUE_LEN;
        if next == tail {
            break; // full; the rest of this buffer is dropped
        }
        // Signed 16-bit to offset binary eight-bit.
        //
        // Shifted by four, not eight. Taking the top byte is the obvious
        // conversion and produces a stream of one constant value: measured on
        // a quiet channel this radio peaks at about 165 counts of 32768, some
        // 46 dB below full scale, so the top eight bits are all sign. Four
        // puts that noise floor at ten counts of 127, near where an RTL-SDR
        // sits, which is what a client's waterfall is scaled for.
        //
        // The cost is headroom: anything past 2032 counts clips, about 22 dB
        // above the noise floor. That is inherent to eight bits, and is why
        // the amplifier rather than this is the gain control.
        let sample = i16::from_le_bytes([pair[0], pair[1]]);
        let scaled = (sample >> SAMPLE_SHIFT).clamp(-128, 127) as i8;
        // SAFETY: `head` is this writer's own index and stays short of `tail`.
        unsafe { queue().add(head).write((scaled as u8) ^ 0x80) };
        head = next;
    }
    HEAD.store(head, Ordering::Release);
    WAKE.signal(());
}

/// Copies out whatever is queued, up to `out.len()`.
fn drain(out: &mut [u8]) -> usize {
    let head = HEAD.load(Ordering::Acquire);
    let mut tail = TAIL.load(Ordering::Relaxed);
    let mut n = 0;
    while tail != head && n < out.len() {
        // SAFETY: `tail` trails `head`, which the writer published above.
        out[n] = unsafe { queue().add(tail).read() };
        tail = (tail + 1) % QUEUE_LEN;
        n += 1;
    }
    TAIL.store(tail, Ordering::Release);
    n
}

/// Serves one client at a time, for as long as a FUNcube is attached.
#[embassy_executor::task]
pub async fn run(stack: Stack<'static>) -> ! {
    loop {
        // Nothing to serve until a dongle is answering, and the buffers belong
        // to the RTL-SDR path until then.
        while !crate::funcube::is_ready() {
            Timer::after(Duration::from_millis(500)).await;
        }

        let (tx, rx) = crate::rtl_tcp::claim_buffers();
        let mut socket = TcpSocket::new(stack, rx, tx);
        socket.set_timeout(None);
        defmt::info!("funcube: rtl_tcp listening on port {=u16}", PORT);

        if socket.accept(PORT).await.is_err() {
            socket.abort();
            crate::rtl_tcp::release_buffers();
            continue;
        }
        defmt::info!("funcube: rtl_tcp client connected");

        // Honest about what this is: no recognised tuner, and two gain
        // settings, which is what the low-noise amplifier offers.
        let greeting = proto::greeting(proto::tuner_type::UNKNOWN, 2);
        if socket.write(&greeting).await.is_err() {
            finish(&mut socket);
            continue;
        }

        // Start from empty, so a client is not handed samples from before it
        // connected.
        TAIL.store(HEAD.load(Ordering::Acquire), Ordering::Release);
        STREAMING.store(true, Ordering::Relaxed);

        let result = serve(&mut socket).await;
        STREAMING.store(false, Ordering::Relaxed);
        if let Err(()) = result {
            defmt::info!("funcube: rtl_tcp client gone");
        }
        finish(&mut socket);
    }
}

fn finish(socket: &mut TcpSocket<'_>) {
    socket.abort();
    crate::rtl_tcp::release_buffers();
}

async fn serve(socket: &mut TcpSocket<'_>) -> Result<(), ()> {
    let mut command = [0u8; proto::COMMAND_LEN];
    let mut filled = 0usize;
    // Half a kilobyte, and the size is not arbitrary: this lives in the task's
    // future, which is in DTCM, and DTCM here has tens of bytes to spare. A
    // FUNcube frame converts to 390 bytes, so one pass carries a frame anyway.
    let mut out = [0u8; 512];

    while crate::funcube::is_ready() {
        // Commands first, and checked rather than raced.
        //
        // This was a `select` between draining samples and reading the socket,
        // which starved the reads completely: at 192 kSps the sample arm is
        // ready on every pass, so it won every time and commands were never
        // collected. Tuning appeared to work only because the first command
        // arrives before the ring has filled. Anything sent afterwards was
        // silently ignored -- the gain requests in the first test went
        // nowhere.
        if socket.recv_queue() > 0 {
            match socket.read(&mut command[filled..]).await {
                Ok(0) | Err(_) => return Err(()),
                Ok(n) => {
                    filled += n;
                    if filled == proto::COMMAND_LEN {
                        filled = 0;
                        if let Some(cmd) = proto::parse_command(&command) {
                            apply(cmd).await;
                        }
                    }
                }
            }
            continue;
        }

        // Only when there is room to put it. A write with a full send buffer
        // waits for the client to read, and while it waits nothing else in
        // this loop runs -- so a client that stops reading also stops being
        // able to tune. Samples are dropped instead, which is what a client
        // that cannot keep up should get.
        if socket.send_queue() + out.len() <= crate::rtl_tcp::TX_LEN {
            let n = drain(&mut out);
            if n > 0 {
                if socket.write(&out[..n]).await.is_err() {
                    return Err(());
                }
                continue;
            }
        } else {
            // Discard what has queued up rather than let it go stale.
            TAIL.store(HEAD.load(Ordering::Acquire), Ordering::Release);
        }

        // Nothing either way: wait to be woken rather than spinning.
        WAKE.wait().await;
    }
    Ok(())
}

/// Maps an rtl_tcp command onto what a FUNcube can actually do.
///
/// The tuning and gain requests go through the same signals the web interface
/// uses, so this never touches the USB task directly -- there is one endpoint
/// pair and one request at a time on it, and that is already arbitrated.
async fn apply(cmd: proto::Command) {
    use proto::Command::*;
    match cmd {
        SetCenterFreq(hz) => {
            match crate::funcube::request_tune(hz).await {
                Some(actual) => defmt::info!("funcube: rtl_tcp tuned to {=u32} Hz", actual),
                None => defmt::warn!("funcube: rtl_tcp tune to {=u32} Hz refused", hz),
            }
        }
        SetSampleRate(hz) => {
            // Logged rather than obeyed. See the module note: the protocol has
            // no way to tell the client the answer is no.
            if hz != crate::funcube::SAMPLE_RATE_HZ {
                defmt::warn!(
                    "funcube: rtl_tcp asked for {=u32} Hz; this radio is fixed at {=u32}",
                    hz,
                    crate::funcube::SAMPLE_RATE_HZ
                );
            }
        }
        // A FUNcube has no continuous gain to set, only the amplifier. Any
        // request for gain at all is taken as wanting it on, and automatic
        // gain as wanting it off, which is the closest honest mapping.
        SetGainMode(manual) => {
            let _ = crate::funcube::request_lna(manual).await;
        }
        SetGain(tenth) => {
            let _ = crate::funcube::request_lna(tenth > 0).await;
        }
        SetGainByIndex(index) => {
            let _ = crate::funcube::request_lna(index > 0).await;
        }
        other => defmt::info!("funcube: rtl_tcp ignoring {}", other),
    }
}
