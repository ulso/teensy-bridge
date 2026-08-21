//! Control transfers over the EHCI asynchronous schedule.
//!
//! # Shape of the schedule
//!
//! The asynchronous schedule is a circular list of queue heads. This driver
//! keeps it minimal: one queue head that links to itself and is marked as the
//! head of the reclamation list. Transfers reconfigure that single queue head
//! for whichever endpoint is being addressed, which is enough for enumeration
//! and for talking to one device at a time. Multiple concurrent pipes will
//! need a real ring.
//!
//! # Completion
//!
//! Completion is interrupt-driven, with a short timer as a backstop. See
//! `interrupt.rs` for why the interrupt only says "something finished" rather
//! than naming the endpoint, and `ring.rs` for the streaming arrangement built
//! on top.

use core::cell::UnsafeCell;

use embassy_time::{Duration, Instant, Timer};

use crate::dcache;
use crate::descriptor::{ep_speed, pid, Qh, Qtd};
use crate::regs::{usbcmd, PortSpeed};
use crate::Error;

/// A USB control request, exactly as it goes on the wire (USB 2.0, 9.3).
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SetupPacket {
    pub request_type: u8,
    pub request: u8,
    pub value: u16,
    pub index: u16,
    pub length: u16,
}

impl SetupPacket {
    pub fn to_bytes(self) -> [u8; 8] {
        let mut out = [0u8; 8];
        out[0] = self.request_type;
        out[1] = self.request;
        out[2..4].copy_from_slice(&self.value.to_le_bytes());
        out[4..6].copy_from_slice(&self.index.to_le_bytes());
        out[6..8].copy_from_slice(&self.length.to_le_bytes());
        out
    }

    /// Whether the data stage flows device-to-host.
    pub fn is_in(self) -> bool {
        self.request_type & 0x80 != 0
    }
}

/// Standard request codes used during enumeration.
pub mod request {
    pub const GET_DESCRIPTOR: u8 = 6;
    pub const SET_ADDRESS: u8 = 5;
    pub const SET_CONFIGURATION: u8 = 9;
    /// Selects an alternate setting. Needed by any device whose streaming
    /// endpoint lives on a non-zero alternate, which is every USB audio
    /// device: alternate 0 is the zero-bandwidth one, present precisely so a
    /// host can park the interface without giving up its bus allocation.
    pub const SET_INTERFACE: u8 = 11;
}

/// Descriptor types.
pub mod descriptor_type {
    pub const DEVICE: u16 = 1;
    pub const CONFIGURATION: u16 = 2;
    pub const STRING: u16 = 3;
}

/// The device this transfer is addressed to.
#[derive(Clone, Copy, Debug)]
pub struct Endpoint {
    pub address: u8,
    pub endpoint: u8,
    pub max_packet_size: u16,
    pub speed: PortSpeed,
}

impl Endpoint {
    /// The default pipe of an unaddressed device, straight after port reset.
    pub fn default_pipe(speed: PortSpeed) -> Self {
        Self {
            address: 0,
            endpoint: 0,
            max_packet_size: speed.initial_max_packet_size(),
            speed,
        }
    }

    pub(crate) fn qh_speed(self) -> u32 {
        match self.speed {
            PortSpeed::Full => ep_speed::FULL,
            PortSpeed::Low => ep_speed::LOW,
            PortSpeed::High => ep_speed::HIGH,
        }
    }
}

/// A queue head, individually aligned.
///
/// The alignment lives on wrappers rather than on `HostMemory` as a whole:
/// a `Qh` is 48 bytes, so anything following it in a plain struct would land
/// on a 16-byte boundary and violate both the controller's 32-byte alignment
/// requirement and the cache-line ownership that invalidation depends on.
#[repr(C, align(32))]
struct AlignedQh(UnsafeCell<Qh>);

#[repr(C, align(32))]
struct AlignedQtd(UnsafeCell<Qtd>);

#[repr(C, align(32))]
struct AlignedBuffer(UnsafeCell<[u8; 512]>);

/// Memory the host controller reads and writes.
///
/// Must be `static`: the controller keeps pointers to it.
#[repr(C)]
pub struct HostMemory {
    /// Queue heads forming the asynchronous schedule ring: control, bulk IN,
    /// bulk OUT, stream. All four are always linked; a queue head with no
    /// active descriptor is simply skipped by the controller, which avoids
    /// having to add and remove entries from a running schedule.
    ///
    /// The stream head is built here rather than alongside the streaming
    /// buffers so that schedule construction stays in one place -- a queue
    /// head that is not in the ring is invisible to the controller, and that
    /// is a quiet failure rather than a loud one.
    qh: [AlignedQh; QH_COUNT],
    /// SETUP, DATA and STATUS stages of one control transfer.
    qtds: [AlignedQtd; 3],
    /// One descriptor each for bulk IN and bulk OUT.
    bulk_qtds: [AlignedQtd; 2],
    /// Bounce buffer for control transfers.
    buffer: AlignedBuffer,
    /// Bounce buffers for bulk IN and bulk OUT.
    bulk_buffers: [AlignedBuffer; 2],
    /// One descriptor and buffer each for interrupt IN and interrupt OUT.
    ///
    /// Separate from the bulk pair rather than shared, because an interrupt
    /// endpoint is polled continuously while a bulk transfer is in flight;
    /// sharing a descriptor would mean one clobbering the other's overlay
    /// mid-transaction.
    #[cfg(feature = "periodic")]
    int_qtds: [AlignedQtd; 2],
    #[cfg(feature = "periodic")]
    int_buffers: [AlignedBuffer; 2],
    /// One descriptor and a full-size buffer for the isochronous endpoint.
    ///
    /// A full-speed isochronous packet runs to 1023 bytes, and the FUNcube
    /// asks for 792, so the 512-byte bounce buffers above will not do.
    #[cfg(feature = "periodic")]
    iso_qtd: AlignedQtd,
    #[cfg(feature = "periodic")]
    iso_buffer: AlignedIsoBuffer,
}

/// Queue heads in the schedule memory.
///
/// Four for the asynchronous ring -- control, bulk IN, bulk OUT, stream --
/// plus three for the periodic schedule when it is built in.
#[cfg(feature = "periodic")]
const QH_COUNT: usize = 7;
#[cfg(not(feature = "periodic"))]
const QH_COUNT: usize = 4;

#[cfg(feature = "periodic")]
#[repr(C, align(4096))]
struct AlignedIsoBuffer(UnsafeCell<[u8; 1024]>);

/// Index of each queue head within [`HostMemory::qh`].
mod qh_index {
    pub const CONTROL: usize = 0;
    pub const BULK_IN: usize = 1;
    pub const BULK_OUT: usize = 2;
    pub const STREAM: usize = 3;
    /// The two periodic heads. These are *not* in the asynchronous ring: they
    /// are reached from the frame list instead, and linking them into both
    /// would let the controller execute the same queue head twice per frame.
    #[cfg(feature = "periodic")]
    pub const INT_IN: usize = 4;
    #[cfg(feature = "periodic")]
    pub const INT_OUT: usize = 5;
    /// The isochronous head, also periodic.
    #[cfg(feature = "periodic")]
    pub const ISO: usize = 6;
}

// SAFETY: a `HostController` owns its `HostMemory` exclusively; the cells exist
// because the controller mutates the contents behind our back.
unsafe impl Sync for HostMemory {}

/// The periodic frame list.
///
/// `static` rather than owned by `HostMemory` because it must be 4 KiB
/// aligned, and burying a 4 KiB-aligned 4 KiB array inside another struct
/// forces that struct's alignment too.
static FRAME_LIST: crate::periodic::FrameList = crate::periodic::FrameList::new();

impl Default for HostMemory {
    fn default() -> Self {
        Self::new()
    }
}

impl HostMemory {
    pub const fn new() -> Self {
        Self {
            qh: [const { AlignedQh(UnsafeCell::new(Qh::new())) }; QH_COUNT],
            qtds: [
                AlignedQtd(UnsafeCell::new(Qtd::new())),
                AlignedQtd(UnsafeCell::new(Qtd::new())),
                AlignedQtd(UnsafeCell::new(Qtd::new())),
            ],
            bulk_qtds: [
                AlignedQtd(UnsafeCell::new(Qtd::new())),
                AlignedQtd(UnsafeCell::new(Qtd::new())),
            ],
            buffer: AlignedBuffer(UnsafeCell::new([0; 512])),
            bulk_buffers: [
                AlignedBuffer(UnsafeCell::new([0; 512])),
                AlignedBuffer(UnsafeCell::new([0; 512])),
            ],
            #[cfg(feature = "periodic")]
            int_qtds: [
                AlignedQtd(UnsafeCell::new(Qtd::new())),
                AlignedQtd(UnsafeCell::new(Qtd::new())),
            ],
            #[cfg(feature = "periodic")]
            int_buffers: [
                AlignedBuffer(UnsafeCell::new([0; 512])),
                AlignedBuffer(UnsafeCell::new([0; 512])),
            ],
            #[cfg(feature = "periodic")]
            iso_qtd: AlignedQtd(UnsafeCell::new(Qtd::new())),
            #[cfg(feature = "periodic")]
            iso_buffer: AlignedIsoBuffer(UnsafeCell::new([0; 1024])),
        }
    }

    /// Size of the bounce buffer.
    const BUFFER_LEN: usize = 512;

    /// Largest data stage a single control transfer can carry.
    ///
    /// The SETUP packet occupies the first 8 bytes of the same buffer, so the
    /// data stage has that much less room. Checking against the full buffer
    /// size would overflow it by exactly 8 bytes on a maximum-length transfer.
    pub const MAX_DATA_LEN: usize = Self::BUFFER_LEN - 8;

    /// Largest single bulk transfer.
    pub const MAX_BULK_LEN: usize = Self::BUFFER_LEN;

    #[allow(clippy::mut_from_ref)]
    fn qh(&self) -> &mut Qh {
        self.qh_at(qh_index::CONTROL)
    }

    #[allow(clippy::mut_from_ref)]
    fn qh_at(&self, index: usize) -> &mut Qh {
        // SAFETY: exclusive by ownership -- see the Sync note above.
        unsafe { &mut *self.qh[index].0.get() }
    }

    #[allow(clippy::mut_from_ref)]
    fn bulk_qtd(&self, index: usize) -> &mut Qtd {
        // SAFETY: as above.
        unsafe { &mut *self.bulk_qtds[index].0.get() }
    }

    fn bulk_buffer_ptr(&self, index: usize) -> *mut u8 {
        self.bulk_buffers[index].0.get() as *mut u8
    }

    #[allow(clippy::mut_from_ref)]
    #[cfg(feature = "periodic")]
    fn int_qtd(&self, index: usize) -> &mut Qtd {
        // SAFETY: exclusive by ownership -- see the Sync note above.
        unsafe { &mut *self.int_qtds[index].0.get() }
    }

    #[cfg(feature = "periodic")]
    fn int_buffer_ptr(&self, index: usize) -> *mut u8 {
        self.int_buffers[index].0.get() as *mut u8
    }

    #[allow(clippy::mut_from_ref)]
    #[cfg(feature = "periodic")]
    fn iso_qtd(&self) -> &mut Qtd {
        // SAFETY: exclusive by ownership -- see the Sync note above.
        unsafe { &mut *self.iso_qtd.0.get() }
    }

    #[cfg(feature = "periodic")]
    fn iso_buffer_ptr(&self) -> *mut u8 {
        self.iso_buffer.0.get() as *mut u8
    }

    pub const MAX_ISO_LEN: usize = 1024;

    /// The isochronous queue head, for binding a stream to it.
    ///
    /// Already linked into the periodic schedule by `init_schedule`; a queue
    /// head outside the schedule is invisible to the controller, which is a
    /// quiet failure rather than a loud one.
    #[cfg(feature = "periodic")]
    pub fn iso_qh(&'static self) -> &'static UnsafeCell<Qh> {
        &self.qh[qh_index::ISO].0
    }

    #[allow(clippy::mut_from_ref)]
    fn qtd(&self, index: usize) -> &mut Qtd {
        // SAFETY: as above.
        unsafe { &mut *self.qtds[index].0.get() }
    }

    /// The queue head reserved for streaming, for [`crate::StreamPipe`].
    pub fn stream_qh(&'static self) -> &'static UnsafeCell<Qh> {
        &self.qh[qh_index::STREAM].0
    }

    fn buffer_ptr(&self) -> *mut u8 {
        self.buffer.0.get() as *mut u8
    }
}

/// Drives control transfers on one host controller.
pub struct ControlPipe<const N: u8> {
    mem: &'static HostMemory,
}

/// Builds the asynchronous schedule and returns the pipes that drive it.
///
/// The ring is control -> bulk IN -> bulk OUT -> control, built once. Only the
/// control queue head is marked as the head of the reclamation list; without
/// exactly one such head the controller cannot detect an empty list and spins.
pub fn init_schedule<const N: u8>(
    mem: &'static HostMemory,
) -> (ControlPipe<N>, BulkPipe<N>, InterruptPipe<N>) {
    let usb = crate::regs_usb::<N>();

    let control = mem.qh_at(qh_index::CONTROL);
    control.configure(0, 0, ep_speed::HIGH, 64, true, true, true);

    // The bulk queue heads start unconfigured but linked. A queue head with no
    // active descriptor costs the controller one pointer chase per pass.
    for index in [qh_index::BULK_IN, qh_index::BULK_OUT, qh_index::STREAM] {
        mem.qh_at(index).configure(0, 0, ep_speed::HIGH, 64, false, false, false);
    }

    mem.qh_at(qh_index::CONTROL)
        .set_next_qh(mem.qh_at(qh_index::BULK_IN) as *const Qh);
    mem.qh_at(qh_index::BULK_IN)
        .set_next_qh(mem.qh_at(qh_index::BULK_OUT) as *const Qh);
    mem.qh_at(qh_index::BULK_OUT)
        .set_next_qh(mem.qh_at(qh_index::STREAM) as *const Qh);
    mem.qh_at(qh_index::STREAM)
        .set_next_qh(mem.qh_at(qh_index::CONTROL) as *const Qh);

    for index in 0..4 {
        mem.qh_at(index).clean_invalidate();
    }

    usb.ASYNCLISTADDR
        .write(mem.qh_at(qh_index::CONTROL) as *const Qh as u32);

    #[cfg(feature = "periodic")]
    {
        // The periodic schedule. Both interrupt heads are linked into every frame
        // and left unconfigured; a queue head whose overlay holds no active
        // descriptor is walked and skipped, so it is safe to install them before a
        // device is known and configure them afterwards.
        //
        // Chained to each other rather than given separate frame-list entries:
        // each entry holds one pointer, and the controller follows horizontal
        // links from there.
        mem.qh_at(qh_index::INT_IN)
            .set_next_qh(mem.qh_at(qh_index::INT_OUT) as *const Qh);
        mem.qh_at(qh_index::INT_OUT)
            .set_next_qh(mem.qh_at(qh_index::ISO) as *const Qh);
        mem.qh_at(qh_index::ISO).set_terminate_link();
        for index in [qh_index::INT_IN, qh_index::INT_OUT, qh_index::ISO] {
            mem.qh_at(index).clean_invalidate();
        }
        let base = crate::periodic::install(
            &FRAME_LIST,
            &[(mem.qh_at(qh_index::INT_IN) as *const Qh, 1)],
        );
        // `PERIODICLISTBASE` in host mode. The RAL names this register
        // `DEVICEADDR` because the same offset is the device address in device
        // mode -- the i.MX RT core is one block that changes meaning wholesale
        // with `USBMODE`. Writing what looks like a device address here is
        // correct and is the sort of thing worth saying out loud.
        usb.DEVICEADDR.write(base);

    }

    // The asynchronous schedule always; the periodic one only when something
    // needs it -- see `enable_periodic`.
    usb.USBCMD.write(usb.USBCMD.read() | usbcmd::ASE);

    (
        ControlPipe { mem },
        BulkPipe { mem, configured: false, in_pending: None },
        InterruptPipe { mem, configured: false },
    )
}

impl<const N: u8> ControlPipe<N> {

    /// Performs one control transfer, returning the number of data bytes moved.
    ///
    /// `data` is the data stage buffer; its direction comes from `setup`.
    pub async fn transfer(
        &mut self,
        endpoint: Endpoint,
        setup: SetupPacket,
        data: &mut [u8],
    ) -> Result<usize, Error> {
        let length = setup.length as usize;
        if length > data.len() || length > HostMemory::MAX_DATA_LEN {
            return Err(Error::BufferTooSmall);
        }

        let mem = self.mem;
        let qh = mem.qh();
        let is_in = setup.is_in();

        // Point the queue head at this endpoint. Re-configuring between
        // transfers is what lets one queue head serve the whole enumeration.
        qh.configure(
            endpoint.address,
            endpoint.endpoint,
            endpoint.qh_speed(),
            endpoint.max_packet_size,
            true,
            true,
            true,
        );
        // Deliberately not re-linking: configure leaves the horizontal link
        // alone, and pointing this queue head at itself would drop the bulk
        // queue heads out of the ring.

        // --- SETUP stage: always DATA0, always 8 bytes ---
        let setup_bytes = setup.to_bytes();
        // SAFETY: the bounce buffer is at least 8 bytes and owned by us.
        unsafe {
            core::ptr::copy_nonoverlapping(setup_bytes.as_ptr(), mem.buffer_ptr(), 8);
        }
        if !is_in && length > 0 {
            // An OUT data stage shares the bounce buffer, placed after SETUP.
            // SAFETY: bounds checked against BUFFER_LEN above.
            unsafe {
                core::ptr::copy_nonoverlapping(data.as_ptr(), mem.buffer_ptr().add(8), length);
            }
        }
        dcache::clean(mem.buffer_ptr() as usize, HostMemory::BUFFER_LEN);

        let setup_qtd = mem.qtd(0);
        setup_qtd.prepare(pid::SETUP, mem.buffer_ptr(), 8, false, false);

        // --- DATA stage: starts at DATA1 ---
        let data_qtd = mem.qtd(1);
        if length > 0 {
            let direction = if is_in { pid::IN } else { pid::OUT };
            // SAFETY: offset 8 is within the buffer.
            let ptr = unsafe { mem.buffer_ptr().add(8) };
            data_qtd.prepare(direction, ptr, length, true, false);
        }

        // --- STATUS stage: opposite direction, zero length, always DATA1 ---
        let status_qtd = mem.qtd(2);
        let status_pid = if is_in { pid::OUT } else { pid::IN };
        status_qtd.prepare(status_pid, core::ptr::null(), 0, true, true);
        status_qtd.set_terminate();

        // Chain the stages.
        if length > 0 {
            setup_qtd.set_next(data_qtd as *const Qtd);
            data_qtd.set_next(status_qtd as *const Qtd);
            data_qtd.clean_invalidate();
        } else {
            setup_qtd.set_next(status_qtd as *const Qtd);
        }
        setup_qtd.clean_invalidate();
        status_qtd.clean_invalidate();

        // Hand the chain to the controller.
        qh.queue(setup_qtd as *const Qtd);
        qh.clean_invalidate();

        // Wait for the last stage to retire.
        self.wait_for(status_qtd).await?;

        // Work out how much of the data stage actually moved.
        let transferred = if length > 0 {
            data_qtd.invalidate();
            if data_qtd.error_bits() != 0 {
                return Err(Error::TransferFailed);
            }
            length - data_qtd.bytes_remaining()
        } else {
            0
        };

        if is_in && transferred > 0 {
            dcache::invalidate(mem.buffer_ptr() as usize, HostMemory::BUFFER_LEN);
            // SAFETY: `transferred` never exceeds `length`, which was bounds
            // checked against both `data` and the bounce buffer.
            unsafe {
                core::ptr::copy_nonoverlapping(
                    mem.buffer_ptr().add(8),
                    data.as_mut_ptr(),
                    transferred,
                );
            }
        }

        Ok(transferred)
    }

    /// Polls a descriptor until the controller retires it.
    async fn wait_for(&mut self, qtd: &Qtd) -> Result<(), Error> {
        // USB 2.0 allows a device 5 s to answer a standard request; a shorter
        // bound keeps a dead device from wedging enumeration.
        const TIMEOUT: Duration = Duration::from_millis(1000);
        let deadline = Instant::now() + TIMEOUT;

        loop {
            qtd.invalidate();
            if !qtd.is_active() {
                break;
            }

            if Instant::now() > deadline {
                return Err(Error::TransferTimeout);
            }
            // Yields, so nothing else is starved while we wait. A full speed
            // control transfer takes on the order of a millisecond, so polling
            // faster than this only burns executor time competing with the
            // device-side USB stack.
            Timer::after(Duration::from_millis(1)).await;
        }

        if qtd.error_bits() != 0 {
            return Err(Error::TransferFailed);
        }

        // A halted queue head stays halted until software clears it, so a
        // single failure would poison every later transfer.
        let qh = self.mem.qh();
        qh.invalidate();
        if qh.overlay_token() & crate::descriptor::status::HALTED != 0 {
            return Err(Error::TransferFailed);
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn setup_packet_serialises_little_endian() {
        let setup = SetupPacket {
            request_type: 0x80,
            request: request::GET_DESCRIPTOR,
            value: (descriptor_type::DEVICE << 8) | 0,
            index: 0,
            length: 18,
        };
        assert_eq!(setup.to_bytes(), [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x12, 0x00]);
    }

    #[test]
    fn direction_comes_from_the_request_type_high_bit() {
        let mut setup = SetupPacket {
            request_type: 0x80,
            request: 0,
            value: 0,
            index: 0,
            length: 0,
        };
        assert!(setup.is_in());

        setup.request_type = 0x00;
        assert!(!setup.is_in());

        // Class request, host to device.
        setup.request_type = 0x21;
        assert!(!setup.is_in());
    }

    #[test]
    fn set_address_is_an_out_request_with_no_data() {
        let setup = SetupPacket {
            request_type: 0x00,
            request: request::SET_ADDRESS,
            value: 7,
            index: 0,
            length: 0,
        };
        assert!(!setup.is_in());
        assert_eq!(setup.to_bytes(), [0x00, 0x05, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00]);
    }

    #[test]
    fn default_pipe_uses_the_speed_appropriate_packet_size() {
        assert_eq!(Endpoint::default_pipe(PortSpeed::High).max_packet_size, 64);
        assert_eq!(Endpoint::default_pipe(PortSpeed::Full).max_packet_size, 8);
        assert_eq!(Endpoint::default_pipe(PortSpeed::Low).max_packet_size, 8);
        assert_eq!(Endpoint::default_pipe(PortSpeed::High).address, 0);
    }

    #[test]
    fn the_schedule_ring_is_closed_and_has_exactly_one_head() {
        // A ring that does not close leaves the controller chasing a dangling
        // pointer; more or fewer than one head and it cannot detect an empty
        // list. Both are silent failures on hardware.
        let mem = HostMemory::new();

        mem.qh_at(qh_index::CONTROL)
            .set_next_qh(mem.qh_at(qh_index::BULK_IN) as *const Qh);
        mem.qh_at(qh_index::BULK_IN)
            .set_next_qh(mem.qh_at(qh_index::BULK_OUT) as *const Qh);
        mem.qh_at(qh_index::BULK_OUT)
            .set_next_qh(mem.qh_at(qh_index::CONTROL) as *const Qh);

        // Compare stored links against expected addresses rather than walking
        // by dereference: these structures store 32-bit addresses because the
        // controller is 32-bit, which truncates a 64-bit host pointer. Chasing
        // one of those on the host segfaults.
        let addr_of = |i: usize| mem.qh_at(i) as *const Qh as usize as u32;

        assert_eq!(
            mem.qh_at(qh_index::CONTROL).next_qh_address(),
            addr_of(qh_index::BULK_IN)
        );
        assert_eq!(
            mem.qh_at(qh_index::BULK_IN).next_qh_address(),
            addr_of(qh_index::BULK_OUT)
        );
        assert_eq!(
            mem.qh_at(qh_index::BULK_OUT).next_qh_address(),
            addr_of(qh_index::CONTROL),
            "the ring must close back to the head"
        );

        // None of the links may carry the terminate bit.
        for index in 0..3 {
            assert_ne!(mem.qh_at(index).next_qh_address(), 0, "link terminates");
        }
    }

    #[test]
    fn every_queue_head_and_bulk_buffer_is_aligned() {
        let mem = HostMemory::new();
        for index in 0..3 {
            assert_eq!(mem.qh_at(index) as *const Qh as usize % 32, 0);
        }
        for index in 0..2 {
            assert_eq!(mem.bulk_qtd(index) as *const Qtd as usize % 32, 0);
            assert_eq!(mem.bulk_buffer_ptr(index) as usize % 32, 0);
        }
    }

    #[test]
    fn the_data_limit_leaves_room_for_the_setup_packet() {
        // The SETUP packet shares the bounce buffer, so the usable data length
        // must be short of the buffer by those 8 bytes.
        assert_eq!(HostMemory::MAX_DATA_LEN + 8, HostMemory::BUFFER_LEN);
    }

    #[test]
    fn host_memory_fields_are_all_32_byte_aligned() {
        // The controller requires 32-byte alignment for queue heads and
        // transfer descriptors, and cache invalidation requires each buffer to
        // own its lines outright. A 48-byte Qh makes this easy to get wrong.
        let mem = HostMemory::new();
        assert_eq!(mem.qh() as *const Qh as usize % 32, 0);
        for i in 0..3 {
            assert_eq!(mem.qtd(i) as *const Qtd as usize % 32, 0);
        }
        assert_eq!(mem.buffer_ptr() as usize % 32, 0);
    }

    #[test]
    fn endpoint_speed_maps_to_the_queue_head_encoding() {
        // The queue head encoding is not the same as the PORTSC one, so this
        // mapping is worth pinning down.
        assert_eq!(Endpoint::default_pipe(PortSpeed::Full).qh_speed(), ep_speed::FULL);
        assert_eq!(Endpoint::default_pipe(PortSpeed::Low).qh_speed(), ep_speed::LOW);
        assert_eq!(Endpoint::default_pipe(PortSpeed::High).qh_speed(), ep_speed::HIGH);
    }
}

/// Drives bulk transfers on one host controller.
///
/// Unlike the control pipe, the queue heads here are configured **once** for
/// their endpoints and then left alone. Reconfiguring between transfers would
/// reset the data toggle the queue head is tracking, and the device would
/// start rejecting alternate packets.
pub struct BulkPipe<const N: u8> {
    mem: &'static HostMemory,
    configured: bool,
    /// Length of an IN transfer already handed to the controller.
    ///
    /// A polled read leaves the transfer posted rather than cancelling it.
    /// Cancelling meant rewriting a queue head that is still linked into the
    /// running schedule -- EHCI requires unlinking and waiting on the async
    /// advance doorbell first -- and doing it in place corrupted the endpoint
    /// after the first poll.
    in_pending: Option<usize>,
}

impl<const N: u8> BulkPipe<N> {
    /// Points the bulk queue heads at a device's endpoints.
    ///
    /// Call once, after `SET_CONFIGURATION`. Calling it again resets the data
    /// toggles, which is correct only when the device has itself been reset.
    pub fn configure(
        &mut self,
        device: Endpoint,
        bulk_in: Option<crate::EndpointDescriptor>,
        bulk_out: Option<crate::EndpointDescriptor>,
    ) {
        if let Some(ep) = bulk_in {
            let qh = self.mem.qh_at(qh_index::BULK_IN);
            qh.configure(
                device.address,
                ep.number(),
                device.qh_speed(),
                ep.max_packet_size,
                false,
                false,
                // Queue head owns the toggle.
                false,
            );
            qh.clean_invalidate();
        }
        if let Some(ep) = bulk_out {
            let qh = self.mem.qh_at(qh_index::BULK_OUT);
            qh.configure(
                device.address,
                ep.number(),
                device.qh_speed(),
                ep.max_packet_size,
                false,
                false,
                false,
            );
            qh.clean_invalidate();
        }
        self.configured = true;
    }

    /// Polls the bulk IN endpoint, returning 0 if nothing arrived in time.
    ///
    /// Intended for bridging, where an idle device is the normal case and a
    /// timeout is not an error.
    ///
    /// A transfer that has not completed is left posted, and the next call
    /// simply waits on it again. That is how a bulk IN endpoint is meant to be
    /// driven -- the host keeps a read outstanding and the device answers when
    /// it has something -- and it avoids cancelling, which cannot be done
    /// safely on a queue head that is still linked into the running schedule.
    pub async fn poll_read(&mut self, buf: &mut [u8], timeout: Duration) -> Result<usize, Error> {
        if !self.configured {
            return Err(Error::NotConfigured);
        }
        let len = buf.len().min(HostMemory::MAX_BULK_LEN);
        if len == 0 {
            return Ok(0);
        }

        let mem = self.mem;
        let ptr = mem.bulk_buffer_ptr(0);
        let qtd = mem.bulk_qtd(0);
        let qh = mem.qh_at(qh_index::BULK_IN);

        // Post a read only if one is not already outstanding.
        let posted = match self.in_pending {
            Some(n) => n,
            None => {
                dcache::clean_invalidate(ptr as usize, HostMemory::MAX_BULK_LEN);
                qtd.prepare(pid::IN, ptr, len, false, true);
                qtd.set_terminate();
                qtd.clean_invalidate();
                qh.queue(qtd as *const Qtd);
                qh.clean_invalidate();
                self.in_pending = Some(len);
                len
            }
        };

        match wait_for_qtd_timeout::<N>(qtd, qh, timeout).await {
            Ok(()) => {}
            // Still outstanding: leave it posted for the next poll.
            Err(Error::TransferTimeout) => return Ok(0),
            Err(e) => {
                self.in_pending = None;
                return Err(e);
            }
        }

        self.in_pending = None;
        let received = posted - qtd.bytes_remaining();
        if received > 0 {
            dcache::invalidate(ptr as usize, HostMemory::MAX_BULK_LEN);
            let copy = received.min(buf.len());
            // SAFETY: bounded by both the posted length and the caller's buffer.
            unsafe {
                core::ptr::copy_nonoverlapping(ptr, buf.as_mut_ptr(), copy);
            }
            return Ok(copy);
        }
        Ok(0)
    }

    /// Reads up to `buf.len()` bytes from the bulk IN endpoint.
    ///
    /// Returns the number of bytes actually received; a short read is normal
    /// and simply means the device had less to say.
    pub async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Error> {
        self.read_inner(buf, Duration::from_millis(1000)).await
    }

    async fn read_inner(&mut self, buf: &mut [u8], timeout: Duration) -> Result<usize, Error> {
        if !self.configured {
            return Err(Error::NotConfigured);
        }
        let len = buf.len().min(HostMemory::MAX_BULK_LEN);
        if len == 0 {
            return Ok(0);
        }

        let mem = self.mem;
        let ptr = mem.bulk_buffer_ptr(0);
        let qtd = mem.bulk_qtd(0);

        // Invalidate before the controller writes, so a later read of the
        // buffer cannot be satisfied from a stale cache line.
        dcache::clean_invalidate(ptr as usize, HostMemory::MAX_BULK_LEN);

        // The toggle argument is ignored: the queue head owns it here.
        qtd.prepare(pid::IN, ptr, len, false, true);
        qtd.set_terminate();
        qtd.clean_invalidate();

        let qh = mem.qh_at(qh_index::BULK_IN);
        qh.queue(qtd as *const Qtd);
        qh.clean_invalidate();

        wait_for_qtd_timeout::<N>(qtd, qh, timeout).await?;

        let received = len - qtd.bytes_remaining();
        if received > 0 {
            dcache::invalidate(ptr as usize, HostMemory::MAX_BULK_LEN);
            // SAFETY: `received` cannot exceed `len`, which is bounded by both
            // the caller's buffer and the bounce buffer.
            unsafe {
                core::ptr::copy_nonoverlapping(ptr, buf.as_mut_ptr(), received);
            }
        }
        Ok(received)
    }

    /// Writes `data` to the bulk OUT endpoint.
    pub async fn write(&mut self, data: &[u8]) -> Result<usize, Error> {
        if !self.configured {
            return Err(Error::NotConfigured);
        }
        if data.len() > HostMemory::MAX_BULK_LEN {
            return Err(Error::BufferTooSmall);
        }
        if data.is_empty() {
            return Ok(0);
        }

        let mem = self.mem;
        let ptr = mem.bulk_buffer_ptr(1);
        let qtd = mem.bulk_qtd(1);

        // SAFETY: bounded by MAX_BULK_LEN above.
        unsafe {
            core::ptr::copy_nonoverlapping(data.as_ptr(), ptr, data.len());
        }
        dcache::clean(ptr as usize, HostMemory::MAX_BULK_LEN);

        qtd.prepare(pid::OUT, ptr, data.len(), false, true);
        qtd.set_terminate();
        qtd.clean_invalidate();

        let qh = mem.qh_at(qh_index::BULK_OUT);
        qh.queue(qtd as *const Qtd);
        qh.clean_invalidate();

        wait_for_qtd::<N>(qtd, qh).await?;

        Ok(data.len() - qtd.bytes_remaining())
    }
}

/// One interrupt endpoint pair on the periodic schedule.
///
/// The FUNcube's tuner lives here: HID reports in and out on interrupt
/// endpoints, because that dongle refuses them on the control pipe.
pub struct InterruptPipe<const N: u8> {
    mem: &'static HostMemory,
    configured: bool,
}

#[cfg(feature = "periodic")]
impl<const N: u8> InterruptPipe<N> {
    /// Points the interrupt queue heads at a device's endpoints.
    ///
    /// The schedule mask is set here rather than in `Qh::configure`, which is
    /// shared with the asynchronous ring where those bits must stay clear.
    pub fn configure(
        &mut self,
        device: Endpoint,
        int_in: Option<crate::EndpointDescriptor>,
        int_out: Option<crate::EndpointDescriptor>,
    ) {
        let speed = device.qh_speed();
        for (descriptor, index) in [
            (int_in, qh_index::INT_IN),
            (int_out, qh_index::INT_OUT),
        ] {
            let Some(descriptor) = descriptor else { continue };
            let qh = self.mem.qh_at(index);
            qh.configure(
                device.address,
                descriptor.number(),
                speed,
                descriptor.max_packet_size,
                false,
                false,
                // Clear: the queue head owns the toggle across transfers, as
                // for bulk. Software cannot track it through a NAK.
                false,
            );
            crate::periodic::set_interrupt_schedule(qh, crate::periodic::S_MASK_FRAME_START);
            qh.clean_invalidate();
        }
        self.configured = int_in.is_some() || int_out.is_some();
    }

    /// Takes both interrupt queue heads out of service.
    ///
    /// Same reasoning as `StreamPipe::stop`: the descriptors name a device
    /// address that the next device to enumerate will be given.
    pub fn stop(&mut self) {
        for index in [qh_index::INT_IN, qh_index::INT_OUT, qh_index::ISO] {
            let qh = self.mem.qh_at(index);
            qh.halt();
            qh.clean_invalidate();
        }
        for index in 0..2 {
            let qtd = self.mem.int_qtd(index);
            qtd.deactivate();
            qtd.clean_invalidate();
        }
        self.configured = false;
    }

    /// Sends one report on the interrupt OUT endpoint.
    pub async fn write(&mut self, data: &[u8]) -> Result<usize, Error> {
        if !self.configured {
            return Err(Error::NotConfigured);
        }
        if data.len() > HostMemory::MAX_BULK_LEN {
            return Err(Error::BufferTooSmall);
        }
        let mem = self.mem;
        let ptr = mem.int_buffer_ptr(1);
        let qtd = mem.int_qtd(1);

        // SAFETY: bounded above.
        unsafe { core::ptr::copy_nonoverlapping(data.as_ptr(), ptr, data.len()) };
        dcache::clean(ptr as usize, HostMemory::MAX_BULK_LEN);

        qtd.prepare(pid::OUT, ptr, data.len(), false, true);
        qtd.set_terminate();
        qtd.clean_invalidate();

        let qh = mem.qh_at(qh_index::INT_OUT);
        qh.queue(qtd as *const Qtd);
        qh.clean_invalidate();

        wait_for_qtd::<N>(qtd, qh).await?;
        Ok(data.len() - qtd.bytes_remaining())
    }

    /// Reads one report from the interrupt IN endpoint.
    ///
    /// A device with nothing to say NAKs, and the controller retries in each
    /// frame until the reload count runs out; a timeout here means the device
    /// stayed silent, not that anything failed.
    pub async fn read(&mut self, buf: &mut [u8], timeout: Duration) -> Result<usize, Error> {
        if !self.configured {
            return Err(Error::NotConfigured);
        }
        let len = buf.len().min(HostMemory::MAX_BULK_LEN);
        if len == 0 {
            return Ok(0);
        }
        let mem = self.mem;
        let ptr = mem.int_buffer_ptr(0);
        let qtd = mem.int_qtd(0);

        dcache::clean_invalidate(ptr as usize, HostMemory::MAX_BULK_LEN);
        qtd.prepare(pid::IN, ptr, len, false, true);
        qtd.set_terminate();
        qtd.clean_invalidate();

        let qh = mem.qh_at(qh_index::INT_IN);
        qh.queue(qtd as *const Qtd);
        qh.clean_invalidate();

        wait_for_qtd_timeout::<N>(qtd, qh, timeout).await?;

        let received = len - qtd.bytes_remaining();
        dcache::invalidate(ptr as usize, HostMemory::MAX_BULK_LEN);
        let copy = received.min(buf.len());
        // SAFETY: bounded by both the posted length and the caller's buffer.
        unsafe { core::ptr::copy_nonoverlapping(ptr, buf.as_mut_ptr(), copy) };
        Ok(copy)
    }
}

#[cfg(feature = "periodic")]
impl<const N: u8> InterruptPipe<N> {
    /// Points the isochronous queue head at an endpoint and posts one IN.
    ///
    /// A probe rather than a streaming interface, and deliberately so: it is
    /// not obvious that this works at all.
    ///
    /// EHCI describes isochronous transfers with iTDs, not queue heads, and
    /// reaches a full-speed device only through a transaction translator. This
    /// core has neither -- `HCSPARAMS` reports no companion controller, and
    /// the port runs at full speed natively. Full-speed *interrupt* transfers
    /// already work here through a plain queue head with no split-transaction
    /// fields, which standard EHCI would not allow either, so the question is
    /// whether isochronous behaves the same way.
    ///
    /// The reason to doubt it: a queue head has no transfer-type field, so the
    /// controller treats it as control, bulk or interrupt and waits for a
    /// handshake. Isochronous endpoints do not send one. If that is how this
    /// core behaves, this returns a timeout and the answer is that iTDs are
    /// needed after all -- which is worth one experiment to find out rather
    /// than a day of speculative descriptor work.
    pub async fn iso_probe(
        &mut self,
        device: Endpoint,
        iso_in: crate::EndpointDescriptor,
        timeout: Duration,
    ) -> Result<usize, Error> {
        let mem = self.mem;
        let qh = mem.qh_at(qh_index::ISO);
        qh.configure(
            device.address,
            iso_in.number(),
            device.qh_speed(),
            iso_in.max_packet_size,
            false,
            false,
            false,
        );
        crate::periodic::set_interrupt_schedule(qh, crate::periodic::S_MASK_FRAME_START);
        qh.clean_invalidate();

        let len = (iso_in.max_packet_size as usize).min(HostMemory::MAX_ISO_LEN);
        let ptr = mem.iso_buffer_ptr();
        let qtd = mem.iso_qtd();

        dcache::clean_invalidate(ptr as usize, HostMemory::MAX_ISO_LEN);
        qtd.prepare(pid::IN, ptr, len, false, true);
        qtd.set_terminate();
        qtd.clean_invalidate();

        qh.queue(qtd as *const Qtd);
        qh.clean_invalidate();

        wait_for_qtd_timeout::<N>(qtd, qh, timeout).await?;

        let received = len - qtd.bytes_remaining();
        dcache::invalidate(ptr as usize, HostMemory::MAX_ISO_LEN);
        Ok(received)
    }

    /// The first bytes of the last isochronous packet, for inspection.
    pub fn iso_bytes(&self, out: &mut [u8]) {
        let ptr = self.mem.iso_buffer_ptr();
        let n = out.len().min(HostMemory::MAX_ISO_LEN);
        // SAFETY: bounded by the buffer length.
        unsafe { core::ptr::copy_nonoverlapping(ptr, out.as_mut_ptr(), n) };
    }
}

/// Starts the periodic schedule.
///
/// Deliberately not done at initialisation. The periodic schedule is walked
/// every microframe forever once enabled, and until a device that needs it is
/// attached its queue heads are unconfigured -- zero endpoint, zero maximum
/// packet size, zero multiplier. A device with no periodic endpoints, such as
/// an RTL-SDR, has no use for any of it.
///
/// Left running regardless, that produced an imprecise bus fault inside the
/// host interrupt and a board that rebooted every couple of seconds. Enabling
/// it only when there is something to schedule is both the fix and the more
/// honest description of what it is for.
#[cfg(feature = "periodic")]
pub fn enable_periodic<const N: u8>() {
    let usb = crate::regs_usb::<N>();
    usb.USBCMD.write(usb.USBCMD.read() | usbcmd::PSE);
}

/// Stops the periodic schedule, for when the device that needed it is gone.
#[cfg(feature = "periodic")]
pub fn disable_periodic<const N: u8>() {
    let usb = crate::regs_usb::<N>();
    usb.USBCMD.write(usb.USBCMD.read() & !usbcmd::PSE);
}

/// Polls a descriptor to completion.
///
/// Shared by control and bulk. A halted queue head stays halted until software
/// clears it, so a single failure would otherwise poison every later transfer
/// on that endpoint.
async fn wait_for_qtd<const N: u8>(qtd: &Qtd, qh: &Qh) -> Result<(), Error> {
    wait_for_qtd_timeout::<N>(qtd, qh, Duration::from_millis(1000)).await
}

/// Rings the asynchronous advance doorbell and waits for the acknowledgement.
///
/// This is the controller's guarantee that it has finished with descriptors
/// software has just unlinked. Bounded, because the doorbell never completes
/// if the asynchronous schedule is not actually running.
async fn ring_doorbell<const N: u8>() {
    use crate::regs::usbsts;

    let usb = crate::regs_usb::<N>();

    // Acknowledge any stale completion before asking for a new one.
    usb.USBSTS.write(usbsts::AAI);
    usb.USBCMD.write(usb.USBCMD.read() | usbcmd::IAA);

    let deadline = Instant::now() + Duration::from_millis(50);
    while usb.USBSTS.read() & usbsts::AAI == 0 {
        if Instant::now() > deadline {
            return;
        }
        Timer::after(Duration::from_micros(500)).await;
    }
    usb.USBSTS.write(usbsts::AAI);
}

/// Backstop interval for the completion wait.
///
/// With interrupts enabled this timer never fires -- the interrupt wakes the
/// waiter first. It exists because enumeration may run before
/// `interrupt::enable`, and a missed interrupt should degrade to the old
/// polling behaviour rather than hang until the transfer deadline.
const COMPLETION_BACKSTOP: Duration = Duration::from_millis(2);

async fn wait_for_qtd_timeout<const N: u8>(
    qtd: &Qtd,
    qh: &Qh,
    timeout: Duration,
) -> Result<(), Error> {
    use embassy_futures::select::{select, Either};

    let deadline = Instant::now() + timeout;

    loop {
        // Sampled *before* the descriptor is inspected. A completion landing
        // between the two moves the generation, so the wait below returns
        // immediately instead of sleeping through an event that already
        // happened.
        let seen = crate::interrupt::generation::<N>();

        qtd.invalidate();
        if !qtd.is_active() {
            break;
        }

        let now = Instant::now();
        if now >= deadline {
            return Err(Error::TransferTimeout);
        }

        // Whichever comes first: the controller says something finished, or
        // the backstop expires. Both just re-check the descriptor.
        let remaining = deadline - now;
        let nap = COMPLETION_BACKSTOP.min(remaining);
        match select(
            crate::interrupt::wait_for_completion::<N>(seen),
            Timer::after(nap),
        )
        .await
        {
            Either::First(()) | Either::Second(()) => {}
        }
    }

    if qtd.error_bits() != 0 {
        return Err(Error::TransferFailed);
    }

    qh.invalidate();
    if qh.overlay_token() & crate::descriptor::status::HALTED != 0 {
        return Err(Error::TransferFailed);
    }

    Ok(())
}
