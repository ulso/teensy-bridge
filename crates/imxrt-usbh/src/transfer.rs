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
//! Completion is polled rather than interrupt-driven. Enumeration is not
//! throughput-critical and polling avoids a second interrupt handler while the
//! basics are being proven. The poll yields to the executor, so it does not
//! starve anything. Bulk streaming for the SDR will want interrupts.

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

    fn qh_speed(self) -> u32 {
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
    /// The single queue head forming the asynchronous schedule.
    qh: AlignedQh,
    /// SETUP, DATA and STATUS stages of one control transfer.
    qtds: [AlignedQtd; 3],
    /// Bounce buffer. Transfers copy through here so the controller only ever
    /// touches memory this driver owns and has aligned properly.
    buffer: AlignedBuffer,
}

// SAFETY: a `HostController` owns its `HostMemory` exclusively; the cells exist
// because the controller mutates the contents behind our back.
unsafe impl Sync for HostMemory {}

impl Default for HostMemory {
    fn default() -> Self {
        Self::new()
    }
}

impl HostMemory {
    pub const fn new() -> Self {
        Self {
            qh: AlignedQh(UnsafeCell::new(Qh::new())),
            qtds: [
                AlignedQtd(UnsafeCell::new(Qtd::new())),
                AlignedQtd(UnsafeCell::new(Qtd::new())),
                AlignedQtd(UnsafeCell::new(Qtd::new())),
            ],
            buffer: AlignedBuffer(UnsafeCell::new([0; 512])),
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

    #[allow(clippy::mut_from_ref)]
    fn qh(&self) -> &mut Qh {
        // SAFETY: exclusive by ownership -- see the Sync note above.
        unsafe { &mut *self.qh.0.get() }
    }

    #[allow(clippy::mut_from_ref)]
    fn qtd(&self, index: usize) -> &mut Qtd {
        // SAFETY: as above.
        unsafe { &mut *self.qtds[index].0.get() }
    }

    fn buffer_ptr(&self) -> *mut u8 {
        self.buffer.0.get() as *mut u8
    }
}

/// Drives control transfers on one host controller.
pub struct ControlPipe<const N: u8> {
    mem: &'static HostMemory,
}

impl<const N: u8> ControlPipe<N> {
    /// Installs `mem` as the asynchronous schedule and enables it.
    pub fn new(mem: &'static HostMemory) -> Self {
        let usb = crate::regs_usb::<N>();

        // A one-element ring: the queue head links to itself and is the head of
        // the reclamation list. Without a head marked, the controller cannot
        // recognise an empty list and spins forever.
        let qh = mem.qh();
        qh.configure(0, 0, ep_speed::HIGH, 64, true, true);
        qh.set_next_qh(qh as *const Qh);
        qh.clean_invalidate();

        usb.ASYNCLISTADDR.write(qh as *const Qh as u32);
        usb.USBCMD.write(usb.USBCMD.read() | usbcmd::ASE);

        Self { mem }
    }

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
        );
        qh.set_next_qh(qh as *const Qh);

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
