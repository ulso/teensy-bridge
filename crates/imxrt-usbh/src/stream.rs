//! Sustained bulk IN streaming.
//!
//! [`BulkPipe`](crate::BulkPipe) keeps one transfer outstanding, which is the
//! right shape for a serial console: request, wait, answer. It is the wrong
//! shape for a radio. Between one transfer completing and software queueing
//! the next, the host NAKs, and a device that samples continuously has nowhere
//! to put what arrives in the meantime. An RTL-SDR at 2.048 Msps produces
//! ~4 MB/s and drops samples the moment the host stops asking.
//!
//! This keeps several transfers in flight at once. See [`crate::ring`] for the
//! bookkeeping; this module is the hardware half.
//!
//! # Layout
//!
//! Each slot is a whole 4 KiB page, or an even fraction of one. That is not
//! just tidiness: a qTD describes its buffer as a list of page pointers, and a
//! buffer that lies within one page needs no second pointer. It also
//! guarantees each slot owns its cache lines, so invalidating one slot cannot
//! discard a neighbour's data.
//!
//! A slot holds one transfer, and a transfer ends at a short packet. An
//! isochronous device sends one packet a frame, so there a slot is a
//! millisecond however large it is, and small slots buy time: see the `L`
//! parameter of [`StreamMemory`].

use core::cell::UnsafeCell;

use embassy_time::{Duration, Instant, Timer};

use crate::dcache;
use crate::descriptor::{pid, status, Qh, Qtd};
use crate::ring::RingState;
use crate::transfer::Endpoint;
use crate::Error;

/// Transfers kept in flight.
///
/// Four is enough to cover a scheduling gap without making a stall expensive
/// to recover from: at 4 MB/s each slot is about 1 ms of signal, so the ring
/// tolerates roughly 4 ms of software latency.
///
/// The default. A stream at a lower rate covers more time per slot but may
/// also be read by a busier loop; it can ask for more with the `S` parameter
/// of [`StreamMemory`] and [`StreamPipe`], up to [`MAX_RING_SLOTS`].
pub const RING_SLOTS: usize = 4;

/// Most slots a ring may have; [`StreamSnapshot`] has room for this many.
pub const MAX_RING_SLOTS: usize = 16;

/// Bytes per slot unless asked otherwise. One page -- see the layout note above.
pub const SLOT_LEN: usize = 4096;

#[repr(C, align(32))]
struct AlignedQtd(UnsafeCell<Qtd>);

#[repr(C, align(4096))]
struct Slots<const S: usize, const L: usize>([UnsafeCell<[u8; L]>; S]);

/// Descriptors and buffers for one streaming endpoint.
///
/// `S` slots of `L` bytes. `L` must divide a page, and hold at least one of
/// the endpoint's packets.
///
/// Must be `static`: the controller holds pointers into it.
#[repr(C)]
pub struct StreamMemory<const S: usize = RING_SLOTS, const L: usize = SLOT_LEN> {
    qtds: [AlignedQtd; S],
    slots: Slots<S, L>,
}

// SAFETY: a `StreamPipe` owns its `StreamMemory` exclusively; the cells exist
// because the controller writes into it behind our back.
unsafe impl<const S: usize, const L: usize> Sync for StreamMemory<S, L> {}

impl<const S: usize, const L: usize> Default for StreamMemory<S, L> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const S: usize, const L: usize> StreamMemory<S, L> {
    pub const fn new() -> Self {
        assert!(S >= 2 && S <= MAX_RING_SLOTS);
        // Within a page, and a whole number of cache lines.
        assert!(L >= 32 && L.is_multiple_of(32) && 4096usize.is_multiple_of(L));
        Self {
            qtds: [const { AlignedQtd(UnsafeCell::new(Qtd::new())) }; S],
            slots: Slots([const { UnsafeCell::new([0; L]) }; S]),
        }
    }

    #[allow(clippy::mut_from_ref)]
    fn qtd(&self, index: usize) -> &mut Qtd {
        // SAFETY: exclusive by ownership -- see the Sync note above.
        unsafe { &mut *self.qtds[index].0.get() }
    }

    fn slot_ptr(&self, index: usize) -> *mut u8 {
        self.slots.0[index].get() as *mut u8
    }
}

/// A bulk IN endpoint driven as a continuous stream.
pub struct StreamPipe<const N: u8, const S: usize = RING_SLOTS, const L: usize = SLOT_LEN> {
    mem: &'static StreamMemory<S, L>,
    qh: &'static UnsafeCell<Qh>,
    state: RingState<S>,
    running: bool,
    /// Bytes handed to the caller since `start`.
    delivered: u64,
}

impl<const N: u8, const S: usize, const L: usize> StreamPipe<N, S, L> {
    /// Binds a stream to a queue head that is already linked into the
    /// asynchronous schedule.
    ///
    /// # Safety
    ///
    /// `qh` must be in the schedule and used by nothing else, and `mem` must
    /// live for the controller's lifetime.
    pub unsafe fn new(mem: &'static StreamMemory<S, L>, qh: &'static UnsafeCell<Qh>) -> Self {
        Self {
            mem,
            qh,
            state: RingState::new(),
            running: false,
            delivered: 0,
        }
    }

    #[allow(clippy::mut_from_ref)]
    fn qh(&self) -> &mut Qh {
        // SAFETY: exclusive by ownership.
        unsafe { &mut *self.qh.get() }
    }

    /// Points the queue head at an endpoint and fills the ring.
    ///
    /// Call once per device. Calling it again resets the data toggle, which is
    /// correct only if the endpoint has itself been reset.
    pub fn start(&mut self, device: Endpoint, endpoint: u8, max_packet_size: u16) {
        let qh = self.qh();
        qh.configure(
            device.address,
            endpoint,
            device.qh_speed(),
            max_packet_size,
            false,
            false,
            // The queue head owns the data toggle across the whole stream.
            // Letting each descriptor carry it would restart at DATA0 every
            // slot and desynchronise after the first.
            false,
        );
        qh.clean_invalidate();

        self.arm_ring();
        self.running = true;
        self.delivered = 0;
    }

    /// Starts a stream on the periodic schedule.
    ///
    /// Same ring, different schedule. `start` alone is not enough for a
    /// periodic endpoint: `Qh::configure` rewrites the capabilities word, so
    /// the interrupt schedule mask has to go back afterwards -- and a periodic
    /// queue head with a zero mask is walked every frame and never executed,
    /// which looks exactly like a device that has stopped sending.
    pub fn start_periodic(
        &mut self,
        device: Endpoint,
        endpoint: u8,
        max_packet_size: u16,
        s_mask: u32,
    ) {
        let qh = self.qh();
        qh.configure(
            device.address,
            endpoint,
            device.qh_speed(),
            max_packet_size,
            false,
            false,
            // The descriptor owns the toggle, not the queue head -- the
            // opposite of every other endpoint type here.
            //
            // An isochronous endpoint has no data toggle at all: every packet
            // is DATA0. A queue head that owns the toggle flips it after each
            // transfer, so the second packet arrives as DATA0 while the queue
            // head expects DATA1, and the transfer fails. That is exactly what
            // happened: one good packet, then `TransferFailed` for ever.
            //
            // Taking the toggle from the descriptor, and arming every
            // descriptor with DATA0, makes each frame expect what the device
            // actually sends.
            true,
        );
        qh.set_capabilities_mask(s_mask);
        qh.clean_invalidate();

        self.arm_ring();
        self.running = true;
        self.delivered = 0;
    }

    /// Arms every descriptor and hands the chain to the controller.
    fn arm_ring(&mut self) {
        for index in 0..S {
            self.arm_slot(index);
        }
        // Chain circularly, so the controller walks slot to slot without
        // returning to the queue head between transfers.
        for index in 0..S {
            self.chain(index);
        }

        self.state.arm_all();

        let qh = self.qh();
        qh.queue(self.mem.qtd(0) as *const Qtd);
        qh.clean_invalidate();
    }

    /// Prepares one descriptor to receive a full slot.
    fn arm_slot(&self, index: usize) {
        let ptr = self.mem.slot_ptr(index);
        // Clean before the controller writes: a dirty line evicted later would
        // land on top of received data.
        dcache::clean_invalidate(ptr as usize, L);

        let next = self.mem.qtd((index + 1) % S) as *const Qtd;
        let qtd = self.mem.qtd(index);
        // Interrupt on every slot. Interrupting less often would be cheaper,
        // but a partially filled ring must still wake software or a device
        // that goes quiet mid-ring would stall until the backstop timer.
        //
        // Linked before it is made active -- see `Qtd::prepare_linked`.
        qtd.prepare_linked(pid::IN, ptr, L, false, true, next);
    }

    /// Points a descriptor at its successor, for both the normal and the
    /// short-packet path.
    ///
    /// Both pointers go to the same place. A device sending less than a full
    /// slot is the common case here, not an exception, so ending early must
    /// carry on to the next slot rather than stopping the queue head.
    fn chain(&self, index: usize) {
        let next = self.mem.qtd((index + 1) % S) as *const Qtd;
        let qtd = self.mem.qtd(index);
        qtd.set_next(next);
        qtd.set_alt_next(next);
        qtd.clean_invalidate();
    }

    /// Waits for the next filled slot and copies it out.
    ///
    /// Returns 0 if nothing arrived within `timeout`, which for a streaming
    /// endpoint means the device has gone quiet rather than that anything
    /// failed.
    pub async fn read(&mut self, buf: &mut [u8], timeout: Duration) -> Result<usize, Error> {
        if !self.running {
            return Err(Error::NotConfigured);
        }

        let deadline = Instant::now() + timeout;
        let index = self.state.head();
        let qtd = self.mem.qtd(index);

        loop {
            // Sampled before the descriptor is read, so a completion arriving
            // in the gap is still observed. Same reasoning as the control
            // path -- see `interrupt.rs`.
            let seen = crate::interrupt::generation::<N>();

            qtd.invalidate();
            if !qtd.is_active() {
                break;
            }

            let now = Instant::now();
            if now >= deadline {
                return Ok(0);
            }

            let nap = Duration::from_millis(1).min(deadline - now);
            let _ = embassy_futures::select::select(
                crate::interrupt::wait_for_completion::<N>(seen),
                Timer::after(nap),
            )
            .await;
        }

        if qtd.error_bits() != 0 {
            self.running = false;
            return Err(Error::TransferFailed);
        }

        let received = L - qtd.bytes_remaining();
        let copied = received.min(buf.len());
        if copied > 0 {
            dcache::invalidate(self.mem.slot_ptr(index) as usize, L);
            // SAFETY: bounded by both the slot length and the caller's buffer.
            unsafe {
                core::ptr::copy_nonoverlapping(self.mem.slot_ptr(index), buf.as_mut_ptr(), copied);
            }
        }

        // The slot behind this one is the last the controller comes to. Filled,
        // it has nowhere left to put what the device sends.
        let last = self.mem.qtd((index + S - 1) % S);
        last.invalidate();
        if !last.is_active() {
            self.state.note_overrun();
        }

        self.state.consume();
        self.delivered += copied as u64;

        // Whether the ring ran dry. This is the only reliable stall signal:
        // an idle queue head on its own means nothing, because the controller
        // is briefly idle between every pair of descriptors, and treating that
        // as a stall counted an overrun on the very first transfer.
        let drained = self.state.is_stalled();

        // Re-arm behind the controller. Safe precisely because this slot is
        // the one just consumed: the controller has finished with it and has
        // moved on to the next.
        self.arm_slot(index);
        self.chain(index);
        self.state.rearm();

        // The controller stops at the first descriptor it finds unarmed and
        // does not resume by itself, so a ring that ran dry needs a kick.
        if drained {
            self.restart();
        }
        self.check_halted();

        Ok(copied)
    }

    /// Whether a filled slot is waiting, so that the next [`Self::read`] will
    /// return at once. For a loop with other work that can wait.
    pub fn is_waiting(&self) -> bool {
        let qtd = self.mem.qtd(self.state.head());
        qtd.invalidate();
        self.running && !qtd.is_active()
    }

    /// Points the queue head back at the ring after it ran dry.
    ///
    /// `Qh::queue` preserves the data toggle, so the stream resumes where it
    /// left off rather than restarting at DATA0 and desynchronising against
    /// the device.
    fn restart(&mut self) {
        let head = self.mem.qtd(self.state.head()) as *const Qtd;
        let qh = self.qh();
        qh.queue(head);
        qh.clean_invalidate();
    }

    /// Stops the stream if the controller gave up on the endpoint.
    ///
    /// A halted queue head is an error rather than a stall: the controller
    /// exhausted its retry count. Requeueing would only halt again, so this
    /// surfaces it as a dead stream instead of an infinite retry loop.
    fn check_halted(&mut self) {
        let qh = self.qh();
        qh.invalidate();
        if qh.overlay_token() & status::HALTED != 0 {
            self.running = false;
        }
    }

    /// Buffers lost because software did not keep up.
    ///
    /// The count is the health signal that matters while streaming: nonzero
    /// means samples were dropped, which for a radio is a gap in the signal
    /// rather than an error anyone will see.
    pub fn overruns(&self) -> u32 {
        self.state.overruns()
    }

    /// How full the ring is, in tenths. Trending towards zero means an
    /// overrun is coming.
    pub fn margin_tenths(&self) -> u32 {
        self.state.margin_tenths()
    }

    pub fn delivered(&self) -> u64 {
        self.delivered
    }

    /// Takes the stream out of the schedule.
    ///
    /// Must be called when the device goes away. The queue head stays linked
    /// -- unlinking a live schedule needs the doorbell handshake and is not
    /// worth it -- but every descriptor is deactivated, and a queue head with
    /// no active descriptor is walked and skipped.
    ///
    /// Leaving it armed is not harmless. The descriptors still name a device
    /// address and endpoint, and the next device to enumerate is given the
    /// same address: an RTL-SDR's bulk data endpoint is endpoint 1 IN, which
    /// is exactly what a FUNcube's isochronous endpoint was. The controller
    /// would then drive one endpoint from two queue heads in two different
    /// schedules.
    pub fn stop(&mut self) {
        for index in 0..S {
            let qtd = self.mem.qtd(index);
            qtd.deactivate();
            qtd.set_terminate();
            qtd.clean_invalidate();
        }
        let qh = self.qh();
        qh.halt();
        qh.clean_invalidate();
        self.running = false;
        self.state = RingState::new();
    }

    pub fn is_running(&self) -> bool {
        self.running
    }

    /// Points the queue head back at the descriptor software waits on, as
    /// after the ring ran dry. The gentlest way to restart a stream that has
    /// gone quiet: nothing is re-armed and the device is not touched.
    pub fn requeue(&mut self) {
        self.restart();
    }

    /// What software and the controller each believe about the ring, read
    /// fresh from memory.
    pub fn snapshot(&self) -> StreamSnapshot {
        let mut qtd_tokens = [0u32; MAX_RING_SLOTS];
        for (index, token) in qtd_tokens.iter_mut().take(S).enumerate() {
            let qtd = self.mem.qtd(index);
            qtd.invalidate();
            *token = qtd.token();
        }
        let qh = self.qh();
        qh.invalidate();
        StreamSnapshot {
            head: self.state.head() as u8,
            armed: self.state.armed() as u8,
            qtd0: self.mem.qtd(0) as *const Qtd as u32,
            qtd_tokens,
            qh: qh.words(),
        }
    }
}

/// See [`StreamPipe::snapshot`].
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct StreamSnapshot {
    /// The descriptor software waits on next.
    pub head: u8,
    /// Descriptors software believes are armed.
    pub armed: u8,
    /// Address of descriptor 0; they are 32 bytes apart.
    pub qtd0: u32,
    /// Each descriptor's token: bit 7 active, bit 6 halted, bits 16-30 bytes
    /// still to transfer.
    /// Only the first as many as the ring has slots mean anything.
    pub qtd_tokens: [u32; MAX_RING_SLOTS],
    /// [`crate::descriptor::Qh::words`].
    pub qh: [u32; 7],
}
