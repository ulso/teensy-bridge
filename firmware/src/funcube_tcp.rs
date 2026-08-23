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
/// See [`drain`], where it is applied.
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
/// How many clients are connected, across both ports.
///
/// A count and not a flag: the two servers share the queue, and with a flag
/// the first client to disconnect switched the feed off for the other one.
static CLIENTS: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);

pub fn is_streaming() -> bool {
    CLIENTS.load(Ordering::Relaxed) > 0
}

/// Working buffer for whichever server is running, in OCRAM.
///
/// One buffer, not one per task: these live in the tasks' futures, which are
/// in DTCM, and DTCM here has tens of bytes spare -- two of them overflowed
/// the link by 588 bytes. Only one FUNcube server has a client at a time in
/// practice, since only one radio is attached and a client picks a protocol.
#[unsafe(link_section = ".uninit")]
static SCRATCH: [Ocram<512>; 2] = [
    Ocram(core::cell::UnsafeCell::new(core::mem::MaybeUninit::uninit())),
    Ocram(core::cell::UnsafeCell::new(core::mem::MaybeUninit::uninit())),
];

/// The raw server's own socket buffers.
///
/// Its own, and not the rtl_tcp pair, because a server holds those while it is
/// merely *listening* -- so whichever task started first took them and the
/// other port could never be reached at all. Sixteen kilobytes of transmit is
/// twenty milliseconds at this radio's rate, which is ample; the rtl_tcp
/// path's 256 KiB is sized for an RTL-SDR's twenty times the data.
const RAW_TX_LEN: usize = 16 * 1024;
const RAW_RX_LEN: usize = 512;

#[unsafe(link_section = ".uninit")]
static RAW_TX: Ocram<RAW_TX_LEN> = Ocram(core::cell::UnsafeCell::new(
    core::mem::MaybeUninit::uninit(),
));
#[unsafe(link_section = ".uninit")]
static RAW_RX: Ocram<RAW_RX_LEN> = Ocram(core::cell::UnsafeCell::new(
    core::mem::MaybeUninit::uninit(),
));

fn raw_buffers() -> (&'static mut [u8], &'static mut [u8]) {
    // SAFETY: one raw server task, and it is the only user.
    unsafe {
        let tx = RAW_TX.0.get() as *mut u8;
        let rx = RAW_RX.0.get() as *mut u8;
        core::ptr::write_bytes(tx, 0, RAW_TX_LEN);
        core::ptr::write_bytes(rx, 0, RAW_RX_LEN);
        (
            core::slice::from_raw_parts_mut(tx, RAW_TX_LEN),
            core::slice::from_raw_parts_mut(rx, RAW_RX_LEN),
        )
    }
}

/// # Safety
///
/// Each index belongs to exactly one server task: 0 to the rtl_tcp bridge,
/// 1 to the raw stream. They listen on different ports with their own sockets
/// and can both have a client at once, so they cannot share one.
fn scratch(which: usize) -> &'static mut [u8] {
    // SAFETY: exclusive to the server holding the socket buffers.
    unsafe { core::slice::from_raw_parts_mut(SCRATCH[which].0.get() as *mut u8, 512) }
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
    for &byte in iq16 {
        let next = (head + 1) % QUEUE_LEN;
        if next == tail {
            break; // full; the rest of this buffer is dropped
        }
        // Stored exactly as the radio sent it: signed 16-bit little-endian,
        // interleaved. Both servers read from here, and the one that needs
        // eight-bit samples converts on the way out -- keeping the ring in the
        // radio's own format is what lets the raw port hand them over
        // untouched.
        // SAFETY: `head` is this writer's own index and stays short of `tail`.
        unsafe { queue().add(head).write(byte) };
        head = next;
    }
    HEAD.store(head, Ordering::Release);
    WAKE.signal(());
}

/// How many bytes are queued.
fn queued() -> usize {
    let head = HEAD.load(Ordering::Acquire);
    let tail = TAIL.load(Ordering::Relaxed);
    (head + QUEUE_LEN - tail) % QUEUE_LEN
}

/// Copies out raw bytes, exactly as the radio sent them.
pub fn drain_raw(out: &mut [u8]) -> usize {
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

/// Copies out samples converted to the eight bits rtl_tcp carries.
///
/// Four bytes in, two out: one 16-bit I and Q become one byte each.
///
/// Shifted by four, not eight. Taking the top byte is the obvious conversion
/// and produces a stream of one constant value: measured on a quiet channel
/// this radio peaks at about 165 counts of 32768, some 46 dB below full scale,
/// so the top eight bits are all sign. Four puts that noise floor at ten
/// counts of 127, near where an RTL-SDR's sits, which is what a client's
/// waterfall is scaled for. The cost is clipping about 22 dB above the noise,
/// which is inherent to eight bits and is why the amplifier rather than this
/// is the gain control.
fn drain(out: &mut [u8]) -> usize {
    let head = HEAD.load(Ordering::Acquire);
    let mut tail = TAIL.load(Ordering::Relaxed);
    let mut n = 0;
    while n + 1 < out.len() && (head + QUEUE_LEN - tail) % QUEUE_LEN >= 4 {
        let mut raw = [0u8; 4];
        for byte in raw.iter_mut() {
            // SAFETY: `tail` trails `head`, which the writer published above.
            *byte = unsafe { queue().add(tail).read() };
            tail = (tail + 1) % QUEUE_LEN;
        }
        for (k, pair) in raw.chunks_exact(2).enumerate() {
            let sample = i16::from_le_bytes([pair[0], pair[1]]);
            let scaled = (sample >> SAMPLE_SHIFT).clamp(-128, 127) as i8;
            out[n + k] = (scaled as u8) ^ 0x80;
        }
        n += 2;
    }
    TAIL.store(tail, Ordering::Release);
    n
}

/// Serves one client at a time, for as long as a FUNcube is attached.
#[embassy_executor::task]
pub async fn run(stack: Stack<'static>) -> ! {
    // Nothing to serve until a dongle is answering, and the buffers belong to
    // the RTL-SDR path until then.
    while !crate::funcube::is_ready() {
        Timer::after(Duration::from_millis(500)).await;
    }
    let (tx, rx) = loop {
        match crate::rtl_tcp::try_claim_buffers() {
            Some(pair) => break pair,
            None => Timer::after(Duration::from_millis(500)).await,
        }
    };

    // One socket, reused, and claimed once. Building a fresh one per
    // connection takes another handle from the stack's pool every time and
    // eventually starves every other service on the board -- `rtl_tcp` says
    // so in as many words, and this was written with a socket per loop
    // anyway. The symptom was both of these ports refusing connections after
    // a few clients had come and gone.
    let mut socket = TcpSocket::new(stack, rx, tx);
    socket.set_timeout(None);
    defmt::info!("funcube: rtl_tcp listening on port {=u16}", PORT);

    loop {
        if socket.accept(PORT).await.is_err() {
            socket.abort();
            continue;
        }
        defmt::info!("funcube: rtl_tcp client connected");

        // Honest about what this is: no recognised tuner, and two gain
        // settings, which is what the low-noise amplifier offers.
        let greeting = proto::greeting(proto::tuner_type::UNKNOWN, 2);
        if socket.write(&greeting).await.is_err() {
            socket.abort();
            continue;
        }

        // Start from empty, so a client is not handed samples from before it
        // connected.
        TAIL.store(HEAD.load(Ordering::Acquire), Ordering::Release);
        CLIENTS.fetch_add(1, Ordering::Relaxed);

        let result = serve(&mut socket).await;
        CLIENTS.fetch_sub(1, Ordering::Relaxed);
        if result.is_err() {
            defmt::info!("funcube: rtl_tcp client gone");
        }
        socket.abort();
    }
}

async fn serve(socket: &mut TcpSocket<'_>) -> Result<(), ()> {
    let mut command = [0u8; proto::COMMAND_LEN];
    let mut filled = 0usize;
    let out = scratch(0);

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
            let n = drain(out);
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


/// Serves the radio's own samples, unconverted, on a second port.
///
/// # Why a second protocol at all
///
/// Because rtl_tcp cannot carry this radio. It is defined around unsigned
/// eight-bit samples at a rate the client chooses from an RTL-SDR's list, and
/// a FUNcube is sixteen bits at 192 kHz. Bridging it means throwing away half
/// the resolution and then either interpolating tenfold to a rate a client
/// will accept or leaving the client to starve -- SDR++ asked for 2.4 Msps,
/// received a twelfth of that, and howled until it crashed.
///
/// SDR++'s network source takes a raw stream instead: no greeting, no
/// commands, just interleaved samples in a format and at a rate the operator
/// states. That is exactly what this radio produces, so this port hands its
/// bytes over untouched -- full sixteen bits, native rate, nothing computed.
///
/// Set the source to Int16 at 192000 and point it here. Tuning is not part of
/// this protocol; use the web interface, or the rtl_tcp port, for that.
#[embassy_executor::task]
pub async fn run_raw(stack: Stack<'static>) -> ! {
    while !crate::funcube::is_ready() {
        Timer::after(Duration::from_millis(500)).await;
    }
    let (tx, rx) = raw_buffers();
    // One socket, reused -- see the note in `run`.
    let mut socket = TcpSocket::new(stack, rx, tx);
    socket.set_timeout(None);
    defmt::info!("funcube: raw 16-bit I/Q listening on port {=u16}", RAW_PORT);

    let out = scratch(1);
    loop {
        if socket.accept(RAW_PORT).await.is_err() {
            socket.abort();
            continue;
        }
        defmt::info!(
            "funcube: raw client connected -- {=u32} Hz, signed 16-bit interleaved",
            crate::funcube::SAMPLE_RATE_HZ
        );

        TAIL.store(HEAD.load(Ordering::Acquire), Ordering::Release);
        CLIENTS.fetch_add(1, Ordering::Relaxed);

        while crate::funcube::is_ready() {
            // Only when there is room: a write against a full buffer waits for
            // the client, and a client that stops reading would otherwise
            // wedge this task.
            if socket.send_queue() + out.len() <= RAW_TX_LEN {
                let n = drain_raw(out);
                if n > 0 {
                    if socket.write(&out[..n]).await.is_err() {
                        break;
                    }
                    continue;
                }
            } else {
                TAIL.store(HEAD.load(Ordering::Acquire), Ordering::Release);
            }
            WAKE.wait().await;
        }

        CLIENTS.fetch_sub(1, Ordering::Relaxed);
        defmt::info!("funcube: raw client gone");
        socket.abort();
    }
}

/// Where the unconverted stream is served.
pub const RAW_PORT: u16 = 1235;
