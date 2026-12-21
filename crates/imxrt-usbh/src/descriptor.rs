//! EHCI queue heads and transfer descriptors.
//!
//! Layouts are fixed by the EHCI 1.0 specification, sections 3.5 (qTD) and 3.6
//! (QH). The controller reads and writes these in memory, so every field is
//! volatile and every structure is aligned as the spec requires.
//!
//! These are host-side structures and are *not* the same as the device-side
//! dQH/dTD in `embassy-usb-imxrt`, despite the similar names and the shared
//! silicon.

use core::cell::UnsafeCell;

use crate::dcache;

/// A volatile cell.
#[repr(transparent)]
pub struct VCell<T: Copy>(UnsafeCell<T>);

impl<T: Copy> VCell<T> {
    pub const fn new(value: T) -> Self {
        Self(UnsafeCell::new(value))
    }

    #[inline(always)]
    pub fn read(&self) -> T {
        // SAFETY: the pointer comes from a live UnsafeCell of the right type.
        unsafe { self.0.get().read_volatile() }
    }

    #[inline(always)]
    pub fn write(&self, value: T) {
        // SAFETY: as above.
        unsafe { self.0.get().write_volatile(value) }
    }
}

// --- qTD ------------------------------------------------------------------

/// Terminate bit, set in a link pointer that points nowhere.
pub const TERMINATE: u32 = 1;

/// qTD token status bits (EHCI 3.5.3).
pub mod status {
    pub const ACTIVE: u32 = 1 << 7;
    pub const HALTED: u32 = 1 << 6;
    pub const DATA_BUFFER_ERROR: u32 = 1 << 5;
    pub const BABBLE: u32 = 1 << 4;
    pub const TRANSACTION_ERROR: u32 = 1 << 3;
    pub const MISSED_MICROFRAME: u32 = 1 << 2;
    /// Any condition that means the transfer failed rather than progressed.
    pub const ANY_ERROR: u32 =
        HALTED | DATA_BUFFER_ERROR | BABBLE | TRANSACTION_ERROR | MISSED_MICROFRAME;
}

/// Token PID codes.
pub mod pid {
    pub const OUT: u32 = 0;
    pub const IN: u32 = 1;
    pub const SETUP: u32 = 2;
}

const TOKEN_PID_SHIFT: u32 = 8;
const TOKEN_CERR_SHIFT: u32 = 10;
const TOKEN_IOC: u32 = 1 << 15;
const TOKEN_BYTES_SHIFT: u32 = 16;
const TOKEN_BYTES_MASK: u32 = 0x7fff << TOKEN_BYTES_SHIFT;
const TOKEN_TOGGLE: u32 = 1 << 31;

/// Largest transfer one qTD can describe: five 4 KiB pages, but the first may
/// start part-way into its page, so only 20 KiB is guaranteed.
pub const MAX_QTD_BYTES: usize = 20 * 1024;

/// A queue element transfer descriptor.
#[repr(C)]
pub struct Qtd {
    next: VCell<u32>,
    alt_next: VCell<u32>,
    token: VCell<u32>,
    buffers: [VCell<u32>; 5],
}

// 8 dwords. The spec's extra high-address dwords exist only when the
// controller advertises 64-bit addressing in HCCPARAMS; this part does not,
// so including them would corrupt the stride between chained descriptors.
const _: () = assert!(core::mem::size_of::<Qtd>() == 32);

impl Qtd {
    pub const fn new() -> Self {
        Qtd {
            next: VCell::new(TERMINATE),
            alt_next: VCell::new(TERMINATE),
            token: VCell::new(0),
            buffers: [
                VCell::new(0),
                VCell::new(0),
                VCell::new(0),
                VCell::new(0),
                VCell::new(0),
            ],
        }
    }

    /// Prepares a transfer stage.
    ///
    /// `toggle` is the DATA0/DATA1 bit. Control transfers drive it explicitly
    /// rather than letting the queue head track it, which is why the queue
    /// head sets DTC.
    pub fn prepare(&mut self, pid: u32, buffer: *const u8, len: usize, toggle: bool, ioc: bool) {
        debug_assert!(len <= MAX_QTD_BYTES);

        self.next.write(TERMINATE);
        self.alt_next.write(TERMINATE);

        let token = Self::active_token(pid, len, toggle, ioc);
        self.token.write(token);

        self.set_buffer(buffer, len);
    }

    /// Like [`Self::prepare`], for a descriptor in a ring: it points at
    /// `next` for both the normal and the short-packet path, and is made
    /// active only once everything else is in place.
    ///
    /// The order is the point. `prepare` followed by `set_next` leaves a
    /// moment in which the descriptor is active and says "nothing follows".
    /// A controller that reads it then -- it polls a queue head whose
    /// current descriptor is done -- takes the terminate with it, fills
    /// the slot and stops, while software believes the whole ring is armed.
    /// An RTL-SDR at 256 kHz stalled that way every half minute or so.
    pub fn prepare_linked(
        &mut self,
        pid: u32,
        buffer: *const u8,
        len: usize,
        toggle: bool,
        ioc: bool,
        next: *const Qtd,
    ) {
        debug_assert!(len <= MAX_QTD_BYTES);

        self.next.write(next as u32);
        self.alt_next.write(next as u32);
        self.set_buffer(buffer, len);
        // Everything above reaches memory before the token says active.
        core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);
        self.token.write(Self::active_token(pid, len, toggle, ioc));
    }

    fn active_token(pid: u32, len: usize, toggle: bool, ioc: bool) -> u32 {
        let mut token = status::ACTIVE
            | (pid << TOKEN_PID_SHIFT)
            // Three retries before the controller halts the queue. Zero would
            // mean "retry forever", which hangs on a broken device.
            | (3 << TOKEN_CERR_SHIFT)
            | ((len as u32) << TOKEN_BYTES_SHIFT);
        if toggle {
            token |= TOKEN_TOGGLE;
        }
        if ioc {
            token |= TOKEN_IOC;
        }
        token
    }

    /// Fills the buffer pointer array.
    ///
    /// The first pointer carries a byte offset into its page; each subsequent
    /// pointer must be the next 4 KiB page boundary.
    fn set_buffer(&mut self, buffer: *const u8, len: usize) {
        if len == 0 {
            for b in &self.buffers {
                b.write(0);
            }
            return;
        }

        const PAGE: u32 = 4096;
        let base = buffer as u32;
        self.buffers[0].write(base);
        for idx in 1..self.buffers.len() {
            let prev = self.buffers[idx - 1].read();
            self.buffers[idx].write((prev & !(PAGE - 1)) + PAGE);
        }
    }

    /// Chains this descriptor to the next stage.
    /// Sets the pointer the controller follows when a transfer ends early.
    ///
    /// A device that sends less than was asked for retires the descriptor
    /// immediately, and the controller then follows this pointer rather than
    /// `next`. Leaving it as TERMINATE -- which `prepare` does, because a
    /// short packet legitimately ends a control transfer -- makes the queue
    /// head go idle instead. In a ring, where each descriptor is its own
    /// transfer and short packets are routine, that would stop the stream on
    /// the first one.
    pub fn set_alt_next(&mut self, next: *const Qtd) {
        self.alt_next.write(next as u32);
    }

    pub fn set_next(&mut self, next: *const Qtd) {
        self.next.write(next as u32);
    }

    pub fn set_terminate(&mut self) {
        self.next.write(TERMINATE);
    }

    pub fn token(&self) -> u32 {
        self.token.read()
    }

    pub fn is_active(&self) -> bool {
        self.token.read() & status::ACTIVE != 0
    }

    pub fn error_bits(&self) -> u32 {
        self.token.read() & status::ANY_ERROR
    }

    /// Bytes the controller did *not* transfer. It decrements the count as it
    /// goes, so a non-zero remainder on a completed qTD means a short packet.
    pub fn bytes_remaining(&self) -> usize {
        ((self.token.read() & TOKEN_BYTES_MASK) >> TOKEN_BYTES_SHIFT) as usize
    }

    /// Clears the Active bit so the controller stops issuing transactions for
    /// this descriptor. Used to abandon a transfer that timed out.
    pub fn deactivate(&mut self) {
        self.token.write(self.token.read() & !status::ACTIVE);
    }

    pub fn clean_invalidate(&self) {
        dcache::clean_invalidate(self as *const Qtd as usize, core::mem::size_of::<Qtd>());
    }

    pub fn invalidate(&self) {
        dcache::invalidate(self as *const Qtd as usize, core::mem::size_of::<Qtd>());
    }
}

// --- QH -------------------------------------------------------------------

/// Link pointer type field: this pointer refers to a queue head.
pub const LINK_TYPE_QH: u32 = 1 << 1;

const EP_ADDR_SHIFT: u32 = 0;
const EP_NUMBER_SHIFT: u32 = 8;
const EP_SPEED_SHIFT: u32 = 12;
/// Data toggle control: take the toggle from the qTD, not the queue head.
const EP_DTC: u32 = 1 << 14;
/// Head of the reclamation list.
const EP_HEAD: u32 = 1 << 15;
const EP_MAX_PACKET_SHIFT: u32 = 16;
/// Control endpoint flag, needed for full and low speed control endpoints.
const EP_CONTROL: u32 = 1 << 27;
const EP_NAK_RELOAD_SHIFT: u32 = 28;

const CAP_MULT_SHIFT: u32 = 30;

/// Endpoint speed encoding in the queue head (EHCI 3.6.2). Note this differs
/// from the port speed encoding in `PORTSC`.
pub mod ep_speed {
    pub const FULL: u32 = 0;
    pub const LOW: u32 = 1;
    pub const HIGH: u32 = 2;
}

/// A queue head.
#[repr(C)]
pub struct Qh {
    horizontal_link: VCell<u32>,
    endpoint_characteristics: VCell<u32>,
    endpoint_capabilities: VCell<u32>,
    current_qtd: VCell<u32>,
    /// Transfer overlay: the controller copies the active qTD in here.
    overlay: Qtd,
}

// 12 dwords: four of our own plus the 8-dword overlay.
const _: () = assert!(core::mem::size_of::<Qh>() == 48);

impl Qh {
    pub const fn new() -> Self {
        Qh {
            horizontal_link: VCell::new(TERMINATE),
            endpoint_characteristics: VCell::new(0),
            endpoint_capabilities: VCell::new(0),
            current_qtd: VCell::new(0),
            overlay: Qtd::new(),
        }
    }

    /// Configures this queue head for one endpoint.
    ///
    /// `is_head` marks it as the head of the asynchronous reclamation list;
    /// exactly one queue head in the ring must have it set or the controller
    /// cannot detect an empty list and will spin.
    ///
    /// `toggle_from_qtd` selects who owns the DATA0/DATA1 toggle. Control
    /// transfers set it: each stage's toggle is dictated by the protocol
    /// (SETUP is DATA0, the data stage starts at DATA1, status is DATA1).
    /// Bulk and interrupt endpoints must clear it, so the queue head carries
    /// the toggle across transfers -- software cannot track it correctly
    /// through short packets and retries.
    ///
    /// This does **not** touch the horizontal link: the ring is built once at
    /// init and reconfiguring an endpoint must not unlink it.
    #[allow(clippy::too_many_arguments)]
    pub fn configure(
        &mut self,
        address: u8,
        endpoint: u8,
        speed: u32,
        max_packet_size: u16,
        is_control: bool,
        is_head: bool,
        toggle_from_qtd: bool,
    ) {
        let mut chars = ((address as u32) << EP_ADDR_SHIFT)
            | ((endpoint as u32) << EP_NUMBER_SHIFT)
            | (speed << EP_SPEED_SHIFT)
            | ((max_packet_size as u32) << EP_MAX_PACKET_SHIFT)
            // Retry a NAKing endpoint rather than giving up immediately.
            | (15 << EP_NAK_RELOAD_SHIFT);

        if toggle_from_qtd {
            chars |= EP_DTC;
        }

        // The control flag is only meaningful for full and low speed control
        // endpoints; a high speed control endpoint must leave it clear.
        if is_control && speed != ep_speed::HIGH {
            chars |= EP_CONTROL;
        }
        if is_head {
            chars |= EP_HEAD;
        }
        self.endpoint_characteristics.write(chars);

        // Mult must be at least 1 or the controller never issues a
        // transaction. This bites every from-scratch EHCI driver once.
        self.endpoint_capabilities.write(1 << CAP_MULT_SHIFT);

        self.current_qtd.write(0);
        self.overlay = Qtd::new();
        // Clear the overlay's status so a stale Active bit cannot make the
        // controller execute a descriptor we never queued.
        self.overlay.token.write(0);
    }

    /// Clears the overlay so the controller finds nothing to execute.
    ///
    /// Not a halt in the error sense: this queue head stays in the schedule
    /// and stays valid, it simply has no work. That is the state a queue head
    /// should be left in when its device is unplugged.
    pub fn halt(&mut self) {
        self.current_qtd.write(0);
        self.overlay = Qtd::new();
        self.overlay.token.write(0);
    }

    /// Ends a horizontal-link chain.
    ///
    /// The asynchronous ring is circular and never terminates; a periodic
    /// chain must, or the controller follows the link into whatever the
    /// pointer field happened to contain.
    pub fn set_terminate_link(&mut self) {
        self.horizontal_link.write(TERMINATE);
    }

    /// Sets the interrupt schedule mask, keeping Mult.
    ///
    /// Only meaningful for a queue head in the periodic schedule. The mask
    /// says which microframes the controller may start a transaction in, and
    /// a periodic queue head with a zero mask is walked but never executed.
    pub fn set_capabilities_mask(&mut self, s_mask: u32) {
        let caps = self.endpoint_capabilities.read();
        self.endpoint_capabilities
            .write((caps & !0xff) | (s_mask & 0xff));
    }

    /// Points the horizontal link at the next queue head in the ring.
    pub fn set_next_qh(&mut self, next: *const Qh) {
        self.horizontal_link.write((next as u32) | LINK_TYPE_QH);
    }

    /// Queues a transfer chain by pointing the overlay at its first qTD.
    pub fn queue(&mut self, first: *const Qtd) {
        // Preserve the data toggle.
        //
        // With DTC clear -- which is how bulk and interrupt endpoints are
        // configured -- the queue head owns DATA0/DATA1 across transfers and
        // keeps it in bit 31 of the overlay token. Zeroing the whole token
        // resets the toggle to DATA0 on every transfer, so the first transfer
        // works, the second desynchronises, the controller retries until CERR
        // is exhausted, and the queue head halts. The symptom is a bulk
        // endpoint that carries exactly one exchange and then fails forever.
        let toggle = self.overlay.token.read() & TOKEN_TOGGLE;

        self.overlay.next.write(first as u32);
        self.overlay.alt_next.write(TERMINATE);
        // Status cleared, toggle kept.
        self.overlay.token.write(toggle);
        self.current_qtd.write(0);
    }

    /// The address this queue head links to, with the type and terminate bits
    /// masked off.
    pub fn next_qh_address(&self) -> u32 {
        let link = self.horizontal_link.read();
        if link & TERMINATE != 0 {
            0
        } else {
            link & !0b11111
        }
    }

    /// Detaches whatever chain is queued, so the controller finds nothing to
    /// execute on the next pass.
    pub fn detach(&mut self) {
        // Same reasoning as `queue`: abandoning a transfer must not lose the
        // endpoint's data toggle, or the next one starts out of sync.
        let toggle = self.overlay.token.read() & TOKEN_TOGGLE;

        self.overlay.next.write(TERMINATE);
        self.overlay.alt_next.write(TERMINATE);
        self.overlay.token.write(toggle);
        self.current_qtd.write(0);
    }

    pub fn overlay_token(&self) -> u32 {
        self.overlay.token.read()
    }

    /// The words that say where the controller is: link, characteristics,
    /// capabilities, current qTD, then the overlay's next, alternate next
    /// and token. For diagnosing a queue head that has stopped moving.
    pub fn words(&self) -> [u32; 7] {
        [
            self.horizontal_link.read(),
            self.endpoint_characteristics.read(),
            self.endpoint_capabilities.read(),
            self.current_qtd.read(),
            self.overlay.next.read(),
            self.overlay.alt_next.read(),
            self.overlay.token.read(),
        ]
    }

    pub fn clean_invalidate(&self) {
        dcache::clean_invalidate(self as *const Qh as usize, core::mem::size_of::<Qh>());
    }

    pub fn invalidate(&self) {
        dcache::invalidate(self as *const Qh as usize, core::mem::size_of::<Qh>());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn token_of(qtd: &Qtd) -> u32 {
        qtd.token.read()
    }

    #[test]
    fn qtd_prepare_sets_the_documented_token_layout() {
        let mut qtd = Qtd::new();
        let buf = [0u8; 64];

        qtd.prepare(pid::SETUP, buf.as_ptr(), 8, false, true);
        let token = token_of(&qtd);

        assert_ne!(token & status::ACTIVE, 0, "must start active");
        assert_eq!((token >> TOKEN_PID_SHIFT) & 0b11, pid::SETUP);
        assert_eq!((token >> TOKEN_CERR_SHIFT) & 0b11, 3, "CERR must be non-zero");
        assert_ne!(token & TOKEN_IOC, 0);
        assert_eq!(qtd.bytes_remaining(), 8);
        assert_eq!(token & TOKEN_TOGGLE, 0, "DATA0 requested");
    }

    #[test]
    fn prepare_linked_matches_prepare_but_points_onward() {
        let buf = [0u8; 4096];
        let other = Qtd::new();
        let mut plain = Qtd::new();
        plain.prepare(pid::IN, buf.as_ptr(), 4096, false, true);
        let mut linked = Qtd::new();
        linked.prepare_linked(pid::IN, buf.as_ptr(), 4096, false, true, &other);

        assert_eq!(token_of(&linked), token_of(&plain), "same token");
        assert_eq!(linked.next.read(), &other as *const Qtd as u32);
        assert_eq!(linked.alt_next.read(), &other as *const Qtd as u32);
        assert_eq!(plain.next.read(), TERMINATE, "plain prepare still terminates");
        for (a, b) in linked.buffers.iter().zip(plain.buffers.iter()) {
            assert_eq!(a.read(), b.read());
        }
    }

    #[test]
    fn qtd_toggle_is_independent_of_length() {
        let mut qtd = Qtd::new();
        let buf = [0u8; 64];

        qtd.prepare(pid::IN, buf.as_ptr(), 64, true, false);
        assert_ne!(token_of(&qtd) & TOKEN_TOGGLE, 0, "DATA1 requested");
        assert_eq!(qtd.bytes_remaining(), 64);
        assert_eq!(token_of(&qtd) & TOKEN_IOC, 0);
    }

    #[test]
    fn qtd_buffer_pointers_walk_pages() {
        let mut qtd = Qtd::new();
        let buf = [0u8; 64];
        qtd.prepare(pid::IN, buf.as_ptr(), 64, false, false);

        assert_eq!(qtd.buffers[0].read(), buf.as_ptr() as u32);
        for idx in 1..5 {
            let expected = (qtd.buffers[idx - 1].read() & !4095) + 4096;
            assert_eq!(qtd.buffers[idx].read(), expected);
        }
    }

    #[test]
    fn zero_length_qtd_clears_buffer_pointers() {
        let mut qtd = Qtd::new();
        let buf = [0u8; 64];
        qtd.prepare(pid::IN, buf.as_ptr(), 64, false, false);
        qtd.prepare(pid::OUT, core::ptr::null(), 0, true, true);

        for b in &qtd.buffers {
            assert_eq!(b.read(), 0);
        }
        assert_eq!(qtd.bytes_remaining(), 0);
    }

    #[test]
    fn short_transfer_is_visible_as_a_remainder() {
        let mut qtd = Qtd::new();
        let buf = [0u8; 64];
        qtd.prepare(pid::IN, buf.as_ptr(), 64, false, false);

        // Controller consumed 18 of 64 bytes and cleared Active.
        let token = token_of(&qtd) & !status::ACTIVE & !TOKEN_BYTES_MASK;
        qtd.token.write(token | (46 << TOKEN_BYTES_SHIFT));

        assert!(!qtd.is_active());
        assert_eq!(qtd.bytes_remaining(), 46);
        assert_eq!(qtd.error_bits(), 0);
    }

    #[test]
    fn error_bits_are_reported() {
        let mut qtd = Qtd::new();
        qtd.token.write(status::HALTED | status::TRANSACTION_ERROR);
        assert_ne!(qtd.error_bits(), 0);

        qtd.token.write(status::ACTIVE);
        assert_eq!(qtd.error_bits(), 0);
    }

    #[test]
    fn qh_configure_high_speed_control_omits_the_control_flag() {
        let mut qh = Qh::new();
        qh.configure(0, 0, ep_speed::HIGH, 64, true, true, true);
        let chars = qh.endpoint_characteristics.read();

        assert_eq!(
            chars & EP_CONTROL,
            0,
            "a high speed control endpoint must not set C"
        );
        assert_ne!(chars & EP_HEAD, 0);
        assert_ne!(chars & EP_DTC, 0);
        assert_eq!((chars >> EP_MAX_PACKET_SHIFT) & 0x7ff, 64);
        assert_eq!((chars >> EP_SPEED_SHIFT) & 0b11, ep_speed::HIGH);
    }

    #[test]
    fn qh_configure_full_speed_control_sets_the_control_flag() {
        let mut qh = Qh::new();
        qh.configure(5, 0, ep_speed::FULL, 8, true, false, true);
        let chars = qh.endpoint_characteristics.read();

        assert_ne!(chars & EP_CONTROL, 0);
        assert_eq!(chars & EP_HEAD, 0);
        assert_eq!(chars & 0x7f, 5, "device address");
        assert_eq!((chars >> EP_MAX_PACKET_SHIFT) & 0x7ff, 8);
    }

    #[test]
    fn qh_non_control_endpoint_never_sets_the_control_flag() {
        let mut qh = Qh::new();
        qh.configure(3, 2, ep_speed::FULL, 64, false, false, false);
        assert_eq!(qh.endpoint_characteristics.read() & EP_CONTROL, 0);
        assert_eq!((qh.endpoint_characteristics.read() >> EP_NUMBER_SHIFT) & 0xf, 2);
    }

    #[test]
    fn qh_mult_is_never_zero() {
        // Mult of zero means the controller issues no transactions at all.
        let mut qh = Qh::new();
        qh.configure(0, 0, ep_speed::HIGH, 64, true, true, true);
        assert_ne!(
            (qh.endpoint_capabilities.read() >> CAP_MULT_SHIFT) & 0b11,
            0
        );
    }

    #[test]
    fn bulk_endpoints_let_the_queue_head_own_the_toggle() {
        // With DTC clear the controller carries DATA0/DATA1 across transfers.
        // Setting it for bulk would restart every transfer at the qTD's toggle
        // and the device would reject alternate packets.
        let mut qh = Qh::new();
        qh.configure(1, 1, ep_speed::FULL, 64, false, false, false);
        assert_eq!(qh.endpoint_characteristics.read() & EP_DTC, 0);

        qh.configure(1, 0, ep_speed::FULL, 8, true, false, true);
        assert_ne!(qh.endpoint_characteristics.read() & EP_DTC, 0);
    }

    #[test]
    fn configure_does_not_disturb_the_horizontal_link() {
        // The ring is built once; reconfiguring an endpoint mid-session must
        // not unlink its queue head from the schedule.
        let mut qh = Qh::new();
        let other = Qh::new();
        qh.set_next_qh(&other);
        let link = qh.horizontal_link.read();

        qh.configure(3, 1, ep_speed::FULL, 64, false, false, false);
        assert_eq!(qh.horizontal_link.read(), link);
    }

    #[test]
    fn qh_link_pointer_carries_the_queue_head_type() {
        let mut qh = Qh::new();
        let other = Qh::new();
        qh.set_next_qh(&other);

        let link = qh.horizontal_link.read();
        assert_eq!(link & LINK_TYPE_QH, LINK_TYPE_QH);
        assert_eq!(link & TERMINATE, 0, "a linked pointer must not terminate");
        assert_eq!(link & !0b11, &other as *const Qh as u32);
    }

    #[test]
    fn queueing_clears_status_but_keeps_the_data_toggle() {
        // An earlier version of this test asserted the whole token was zeroed,
        // which is precisely the bug: it encoded the wrong invariant and so
        // passed while bulk endpoints failed after one transfer.
        let mut qh = Qh::new();
        qh.configure(1, 1, ep_speed::HIGH, 512, false, false, false);

        // Controller has advanced the toggle to DATA1 and then halted.
        qh.overlay.token.write(TOKEN_TOGGLE | status::HALTED | status::ACTIVE);

        let qtd = Qtd::new();
        qh.queue(&qtd);

        assert_eq!(
            qh.overlay_token() & TOKEN_TOGGLE,
            TOKEN_TOGGLE,
            "the queue head owns the toggle when DTC is clear; losing it \
             desynchronises the very next transfer"
        );
        assert_eq!(qh.overlay_token() & 0xff, 0, "status must be cleared");
        assert_eq!(qh.overlay.next.read(), &qtd as *const Qtd as u32);
    }

    #[test]
    fn detaching_also_keeps_the_data_toggle() {
        let mut qh = Qh::new();
        qh.configure(1, 1, ep_speed::HIGH, 512, false, false, false);
        qh.overlay.token.write(TOKEN_TOGGLE | status::ACTIVE);

        qh.detach();

        assert_eq!(qh.overlay_token() & TOKEN_TOGGLE, TOKEN_TOGGLE);
        assert_eq!(qh.overlay.next.read(), TERMINATE);
    }

    #[test]
    fn a_fresh_queue_head_starts_at_data0() {
        // Endpoints begin at DATA0 after configuration; only the controller
        // advances it from there.
        let mut qh = Qh::new();
        qh.configure(1, 1, ep_speed::HIGH, 512, false, false, false);
        let qtd = Qtd::new();
        qh.queue(&qtd);
        assert_eq!(qh.overlay_token() & TOKEN_TOGGLE, 0);
    }
}

#[cfg(test)]
mod layout_tests {
    use super::*;

    #[test]
    fn structures_match_the_spec_sizes() {
        // A wrong size here silently changes the stride between chained
        // descriptors, which the controller follows by address.
        assert_eq!(core::mem::size_of::<Qtd>(), 32);
        assert_eq!(core::mem::size_of::<Qh>(), 48);
    }

    #[test]
    fn the_overlay_sits_where_the_controller_expects_it() {
        let qh = Qh::new();
        let base = &qh as *const Qh as usize;
        let overlay = &qh.overlay as *const Qtd as usize;
        // EHCI 3.6: the transfer overlay begins at dword 4.
        assert_eq!(overlay - base, 16);
    }
}
