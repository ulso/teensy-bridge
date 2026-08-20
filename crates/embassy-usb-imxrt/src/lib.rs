//! An [`embassy-usb`] device driver for the ChipIdea USB controller found in
//! NXP i.MX RT10xx parts (Teensy 4.x, i.MX RT1060 EVK, and friends).
//!
//! The existing `imxrt-usbd` crate implements the blocking `usb-device`
//! traits. This crate implements [`embassy_usb_driver`] instead, so
//! `embassy-usb`'s classes — CDC-NCM in particular, which feeds `embassy-net`
//! — can run on this chip.
//!
//! # Usage
//!
//! ```ignore
//! static EP_MEMORY: EndpointMemory<4096> = EndpointMemory::new();
//! static STATE: State = State::new();
//!
//! // teensy4-bsp hands out the USB1 instances as `board.usb`.
//! let driver = Driver::<1>::new(instances, &EP_MEMORY, &STATE, Speed::High);
//! let mut builder = embassy_usb::Builder::new(driver, config, ...);
//!
//! // The interrupt handler must be wired up by name:
//! #[unsafe(no_mangle)]
//! extern "C" fn USB_OTG1() {
//!     embassy_usb_imxrt::on_interrupt::<1>();
//! }
//! ```
//!
//! # Clocking
//!
//! This crate does not touch CCM. PLL3 must be running and the USB clock gate
//! open before [`Driver::start`] is called. `teensy4-bsp`'s board setup already
//! does both.
//!
//! # Cache coherency
//!
//! The Cortex-M7's data cache is not coherent with the USB controller. Every
//! descriptor and buffer is explicitly cleaned or invalidated around each
//! transfer, and [`EndpointMemory`] hands out cache-line aligned, cache-line
//! padded buffers so that invalidating one endpoint's buffer can never discard
//! another's pending writes.
//!
//! [`embassy-usb`]: https://docs.rs/embassy-usb

#![no_std]

use core::cell::UnsafeCell;
use core::future::poll_fn;
use core::marker::PhantomData;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};
use core::task::Poll;

use embassy_usb_driver::{
    Direction, Driver as DriverTrait, EndpointAddress, EndpointAllocError, EndpointInfo,
    EndpointType, Event, Unsupported,
};
use imxrt_ral as ral;

mod control;
mod dcache;
mod descriptor;
mod ep;
mod regs;
mod shared;

pub use control::ControlPipe;
pub use ep::{EndpointIn, EndpointOut};
pub use shared::MAX_ENDPOINTS;

use descriptor::{Qh, Td};
use regs::{endptctrl, portsc, usbcmd, usbmode, usbphy_ctrl, usbsts};
use shared::{core_index, event, slot, wake_endpoints, EP_SLOTS, SHARED};

/// Bus speed to advertise.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum Speed {
    /// Never chirp for high speed, even if the host supports it. Useful when
    /// signal integrity on the D+/D- routing is marginal.
    LowFull,
    /// Negotiate high speed. A high-speed device still works with a full-speed
    /// host, so this is the usual choice.
    #[default]
    High,
}

/// The `imxrt-ral` instances for one USB core.
///
/// Mirrors `imxrt_usbd::Instances`, so `teensy4-bsp`'s `board.usb` can be
/// destructured straight into it.
pub struct Instances<const N: u8> {
    /// USB core registers.
    pub usb: ral::usb::Instance<N>,
    /// USB non-core registers.
    pub usbnc: ral::usbnc::Instance<N>,
    /// USB PHY registers.
    pub usbphy: ral::usbphy::Instance<N>,
}

/// A slice of endpoint memory owned by one endpoint.
pub(crate) struct Buffer {
    pub(crate) ptr: *mut u8,
    /// Always a whole number of cache lines — see [`EndpointMemory`].
    pub(crate) len: usize,
}

/// Backing memory for endpoint data buffers.
///
/// Size this for the sum of every endpoint's max packet size, each rounded up
/// to 32 bytes. A CDC-NCM device with 512-byte bulk endpoints and a 64-byte
/// control endpoint needs roughly 1.2 KiB.
#[repr(C, align(32))]
pub struct EndpointMemory<const SIZE: usize> {
    buf: UnsafeCell<[u8; SIZE]>,
    offset: AtomicUsize,
}

// SAFETY: allocation is a single atomic bump, and each handed-out region is
// disjoint from every other, so no two endpoints ever alias.
unsafe impl<const SIZE: usize> Sync for EndpointMemory<SIZE> {}

impl<const SIZE: usize> Default for EndpointMemory<SIZE> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const SIZE: usize> EndpointMemory<SIZE> {
    pub const fn new() -> Self {
        Self {
            buf: UnsafeCell::new([0; SIZE]),
            offset: AtomicUsize::new(0),
        }
    }

    /// Carves out `size` bytes, rounded up to a whole number of cache lines so
    /// the region can be invalidated without touching its neighbours.
    fn allocate(&self, size: usize) -> Option<Buffer> {
        let padded = dcache::round_up_to_line(size);
        let mut offset = self.offset.load(Ordering::Relaxed);
        loop {
            let end = offset.checked_add(padded)?;
            if end > SIZE {
                return None;
            }
            match self.offset.compare_exchange_weak(
                offset,
                end,
                Ordering::AcqRel,
                Ordering::Relaxed,
            ) {
                Ok(_) => {
                    // SAFETY: `offset..end` is within the array and, because
                    // the bump only moves forward, is handed out exactly once.
                    let ptr = unsafe { (self.buf.get() as *mut u8).add(offset) };
                    return Some(Buffer { ptr, len: padded });
                }
                Err(current) => offset = current,
            }
        }
    }
}

/// Queue heads and transfer descriptors for every endpoint.
///
/// The controller indexes the queue head list as `2 * endpoint + direction`,
/// so the list is always full-size regardless of how many endpoints are used.
/// The whole structure must start on a 2 KiB boundary.
#[repr(C, align(2048))]
pub struct State {
    /// First, so that the 2 KiB alignment of `State` applies to the list the
    /// controller is pointed at.
    qhs: QhList,
    tds: TdList,
    taken: AtomicBool,
    /// Which slots have been handed to an endpoint.
    allocated: AtomicU32,
}

/// Queue heads, 2 KiB aligned as the controller requires.
#[repr(C, align(2048))]
struct QhList([UnsafeCell<Qh>; EP_SLOTS]);

/// Transfer descriptors. Each must be 32-byte aligned; aligning the array and
/// keeping `Td` exactly 32 bytes gives that to every element.
#[repr(C, align(32))]
struct TdList([UnsafeCell<Td>; EP_SLOTS]);

// SAFETY: each slot is handed out at most once, guarded by `allocated`.
unsafe impl Sync for State {}

impl Default for State {
    fn default() -> Self {
        Self::new()
    }
}

impl State {
    pub const fn new() -> Self {
        Self {
            qhs: QhList([const { UnsafeCell::new(Qh::new()) }; EP_SLOTS]),
            tds: TdList([const { UnsafeCell::new(Td::new()) }; EP_SLOTS]),
            taken: AtomicBool::new(false),
            allocated: AtomicU32::new(0),
        }
    }

    fn qh_list_addr(&self) -> u32 {
        self.qhs.0.as_ptr() as u32
    }

    /// Claims the queue head and descriptor for one endpoint slot.
    ///
    /// Returns `None` if the slot is already in use.
    fn claim(&self, slot: usize) -> Option<(&mut Qh, &mut Td)> {
        let bit = 1u32 << slot;
        if self.allocated.fetch_or(bit, Ordering::AcqRel) & bit != 0 {
            return None;
        }
        // SAFETY: this slot was previously unallocated and the bit is now set,
        // so no other reference to these cells exists or can be created. The
        // returned references borrow `self`, which outlives the driver.
        unsafe {
            Some((&mut *self.qhs.0[slot].get(), &mut *self.tds.0[slot].get()))
        }
    }
}

/// The embassy-usb driver for USB core `N` (1 or 2).
///
/// Only device mode is supported. On a Teensy 4.x that means `N = 1`; USB2 is
/// the host-capable port.
pub struct Driver<'d, const N: u8> {
    state: &'d State,
    ep_memory: &'d dyn Allocate,
    speed: Speed,
    _instances: PhantomData<&'d ()>,
}

/// Object-safe view of [`EndpointMemory`], so `Driver` need not carry its size.
trait Allocate {
    fn allocate(&self, size: usize) -> Option<Buffer>;
}

impl<const SIZE: usize> Allocate for EndpointMemory<SIZE> {
    fn allocate(&self, size: usize) -> Option<Buffer> {
        EndpointMemory::allocate(self, size)
    }
}

impl<'d, const N: u8> Driver<'d, N> {
    /// Creates a driver, taking ownership of the USB peripheral instances.
    ///
    /// No hardware is touched until [`DriverTrait::start`].
    ///
    /// # Panics
    ///
    /// Panics if `state` is already in use by another driver, or if `N` is not
    /// 1 or 2.
    pub fn new<const SIZE: usize>(
        instances: Instances<N>,
        ep_memory: &'d EndpointMemory<SIZE>,
        state: &'d State,
        speed: Speed,
    ) -> Self {
        assert!(N == 1 || N == 2, "i.MX RT10xx has only USB1 and USB2");

        // The instances exist to prove exclusive ownership of the peripheral.
        // From here on the driver reaches the registers through `regs`, which
        // the interrupt handler also needs and cannot borrow.
        drop(instances);

        assert!(
            !state.taken.swap(true, Ordering::SeqCst),
            "USB State is already in use"
        );

        Self {
            state,
            ep_memory,
            speed,
            _instances: PhantomData,
        }
    }

    fn usb(&self) -> &'static regs::Usb {
        // SAFETY: `N` was checked in `new`, and this driver owns the core.
        unsafe { &*regs::usb(N) }
    }

    fn usbphy(&self) -> &'static regs::Usbphy {
        // SAFETY: as above.
        unsafe { &*regs::usbphy(N) }
    }

    /// Finds a free endpoint number for `dir`, or honours the requested one.
    fn alloc_slot(
        &mut self,
        dir: Direction,
        ep_addr: Option<EndpointAddress>,
    ) -> Result<(usize, usize), EndpointAllocError> {
        let is_in = dir == Direction::In;

        match ep_addr {
            Some(addr) => {
                let index = addr.index();
                if index == 0 || index >= MAX_ENDPOINTS {
                    return Err(EndpointAllocError);
                }
                Ok((index, slot(index, is_in)))
            }
            None => {
                // Endpoint 0 is reserved for control.
                for index in 1..MAX_ENDPOINTS {
                    let candidate = slot(index, is_in);
                    let bit = 1u32 << candidate;
                    if self.state.allocated.load(Ordering::Acquire) & bit == 0 {
                        return Ok((index, candidate));
                    }
                }
                Err(EndpointAllocError)
            }
        }
    }


    /// Converts a polling interval into what `bInterval` must hold on this bus.
    ///
    /// `embassy-usb` names this field `interval_ms` and writes it into the
    /// endpoint descriptor unchanged, which is only right at full speed. At
    /// high speed `bInterval` is an exponent: the period is
    /// `2^(bInterval - 1)` microframes of 125 us, and only 1..=16 is legal.
    ///
    /// Passing a millisecond count straight through is not a small error. The
    /// CDC-NCM class asks for 255, which a host clamps to 16 -- a period of
    /// 2^15 microframes, or 4.096 seconds. The class sends its
    /// NETWORK_CONNECTION notification on that endpoint and the host waits for
    /// it before bringing the link up, so the link comes up only when the
    /// host's patience happens to outlast a four-second poll. That was
    /// measured on the wire: polls exactly 4096.405 ms apart.
    ///
    /// Rounding down to a power of two polls slightly more often than asked,
    /// which is always safe -- an interval is an upper bound on latency, not a
    /// promise to stay quiet.
    ///
    /// The speed used here is the one this driver was configured to advertise,
    /// because descriptors are built before any reset has negotiated a speed.
    /// If such a device does end up on a full-speed host, the value reads as
    /// milliseconds and is merely smaller than requested.
    fn polling_interval(&self, ep_type: EndpointType, interval_ms: u8) -> u8 {
        polling_interval(self.speed, ep_type, interval_ms)
    }
}

/// See [`Driver::polling_interval`].
fn polling_interval(speed: Speed, ep_type: EndpointType, interval_ms: u8) -> u8 {
    if speed != Speed::High {
        return interval_ms;
    }
    match ep_type {
        EndpointType::Interrupt | EndpointType::Isochronous => {
            // Microframes in the requested period, at 8 per millisecond.
            //
            // Capping this at 1 ms was tried, on the theory that the link
            // failure was the notification missing the host's window. It was
            // measured over 30 reboots and made no difference to the
            // first-attempt success rate -- 17/30 either way -- so the
            // failure is not a race against this cadence.
            let microframes = (interval_ms as u32).max(1) * 8;
            // Largest exponent whose period still fits: bInterval is that
            // exponent plus one, held to the legal range.
            let exponent = 31 - microframes.leading_zeros();
            (exponent + 1).clamp(1, 16) as u8
        }
        // Ignored for control, and a NAK rate rather than a period for bulk,
        // where zero means "no limit".
        _ => interval_ms,
    }
}

impl<'d, const N: u8> Driver<'d, N> {
    fn alloc(
        &mut self,
        ep_type: EndpointType,
        dir: Direction,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<ep::Ep<'d, N>, EndpointAllocError> {
        if ep_type == EndpointType::Isochronous {
            // The descriptor ring here queues one transfer at a time, which
            // cannot sustain an isochronous schedule. Rejecting is better than
            // enumerating and then underrunning.
            return Err(EndpointAllocError);
        }

        let (index, slot) = self.alloc_slot(dir, ep_addr)?;
        let (qh, td) = self.state.claim(slot).ok_or(EndpointAllocError)?;
        let buf = self
            .ep_memory
            .allocate(max_packet_size as usize)
            .ok_or(EndpointAllocError)?;

        let info = EndpointInfo {
            addr: EndpointAddress::from_parts(index, dir),
            ep_type,
            max_packet_size,
            interval_ms: self.polling_interval(ep_type, interval_ms),
        };

        let mut endpoint = ep::Ep::<N> {
            info,
            qh,
            td,
            buf,
        };
        endpoint.init_qh(ep_type == EndpointType::Control);
        Ok(endpoint)
    }

    /// Brings up the PHY and the controller, in device mode.
    fn initialize(&mut self) {
        let phy = self.usbphy();
        let usb = self.usb();

        // Reset the PHY, then release its clock gate and power down nothing.
        phy.CTRL_SET.write(usbphy_ctrl::SFTRST);
        phy.CTRL_CLR.write(usbphy_ctrl::SFTRST);
        phy.CTRL_CLR.write(usbphy_ctrl::CLKGATE);
        phy.PWD.write(0);

        // Controller reset. This clears the endpoint list pointer, so it must
        // happen before ASYNCLISTADDR is written.
        usb.USBCMD.write(usbcmd::RST);
        if !regs::spin_until_clear(&usb.USBCMD, usbcmd::RST) {
            // Nothing useful can follow a controller that will not reset, but
            // carrying on and failing visibly beats hanging here forever.
            #[cfg(feature = "defmt")]
            defmt::error!("usb{=u8}: controller reset never completed", N);
        }

        // The interrupt threshold resets to a value that batches completions
        // over several microframes. Zero means "interrupt immediately", which
        // is what an async driver wants.
        usb.USBCMD.write(0);

        usb.USBMODE
            .write(usbmode::CM_DEVICE | usbmode::SLOM);

        let mut portsc = usb.PORTSC1.read();
        if self.speed == Speed::LowFull {
            portsc |= portsc::PFSC;
        } else {
            portsc &= !portsc::PFSC;
        }
        usb.PORTSC1.write(portsc);

        // Acknowledge anything latched from before, and start with interrupts
        // off; `Bus::enable` turns on the sources it wants.
        usb.USBSTS.write(usb.USBSTS.read());
        usb.USBINTR.write(0);
        usb.DEVICEADDR.write(0);

        usb.ASYNCLISTADDR.write(self.state.qh_list_addr());
    }
}

impl<'d, const N: u8> DriverTrait<'d> for Driver<'d, N> {
    type EndpointOut = EndpointOut<'d, N>;
    type EndpointIn = EndpointIn<'d, N>;
    type ControlPipe = ControlPipe<'d, N>;
    type Bus = Bus<N>;

    fn alloc_endpoint_out(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Self::EndpointOut, EndpointAllocError> {
        Ok(EndpointOut(self.alloc(
            ep_type,
            Direction::Out,
            ep_addr,
            max_packet_size,
            interval_ms,
        )?))
    }

    fn alloc_endpoint_in(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Self::EndpointIn, EndpointAllocError> {
        Ok(EndpointIn(self.alloc(
            ep_type,
            Direction::In,
            ep_addr,
            max_packet_size,
            interval_ms,
        )?))
    }

    fn start(mut self, control_max_packet_size: u16) -> (Self::Bus, Self::ControlPipe) {
        let ep_out = self
            .alloc_control(Direction::Out, control_max_packet_size)
            .expect("endpoint 0 OUT unavailable");
        let ep_in = self
            .alloc_control(Direction::In, control_max_packet_size)
            .expect("endpoint 0 IN unavailable");

        self.initialize();

        let control = ControlPipe {
            max_packet_size: control_max_packet_size,
            ep_out,
            ep_in,
        };

        (Bus::<N> { powered: false }, control)
    }
}

impl<'d, const N: u8> Driver<'d, N> {
    /// Endpoint 0 bypasses the usual allocator: its number is fixed, and the
    /// generic path reserves index 0.
    fn alloc_control(
        &mut self,
        dir: Direction,
        max_packet_size: u16,
    ) -> Result<ep::Ep<'d, N>, EndpointAllocError> {
        let is_in = dir == Direction::In;
        let (qh, td) = self
            .state
            .claim(slot(0, is_in))
            .ok_or(EndpointAllocError)?;
        let buf = self
            .ep_memory
            .allocate(max_packet_size as usize)
            .ok_or(EndpointAllocError)?;

        let info = EndpointInfo {
            addr: EndpointAddress::from_parts(0, dir),
            ep_type: EndpointType::Control,
            max_packet_size,
            interval_ms: 0,
        };

        let mut endpoint = ep::Ep::<N> {
            info,
            qh,
            td,
            buf,
        };
        endpoint.init_qh(true);
        Ok(endpoint)
    }
}

/// Bus control for USB core `N`.
pub struct Bus<const N: u8> {
    /// Whether `Event::PowerDetected` has been reported yet.
    ///
    /// embassy-usb only calls `Bus::enable` in response to that event, so a
    /// driver that never reports it never attaches to the bus at all.
    powered: bool,
}

impl<const N: u8> Bus<N> {
    fn usb(&self) -> &'static regs::Usb {
        // SAFETY: the `Driver` that produced this `Bus` owns the core.
        unsafe { &*regs::usb(N) }
    }

    fn shared(&self) -> &'static shared::Shared {
        &SHARED[core_index(N)]
    }

    fn endptctrl(&self, index: usize) -> &'static ral::RWRegister<u32> {
        let usb = self.usb();
        if index == 0 {
            &usb.ENDPTCTRL0
        } else {
            &usb.ENDPTCTRL[index - 1]
        }
    }

    /// Puts the endpoints back into their post-reset state.
    ///
    /// The controller does not clear `ENDPTCTRL` on a bus reset, so software
    /// must. This has to finish while the reset is still asserted, which is
    /// why it runs at the head of `poll` rather than being deferred.
    fn handle_reset(&mut self) {
        let usb = self.usb();

        usb.ENDPTSETUPSTAT.write(usb.ENDPTSETUPSTAT.read());
        usb.ENDPTCOMPLETE.write(usb.ENDPTCOMPLETE.read());
        usb.ENDPTNAK.write(usb.ENDPTNAK.read());
        usb.ENDPTNAKEN.write(0);

        // Both of these are the controller finishing with the endpoint list.
        // A bus reset can arrive while a transfer is primed, which is exactly
        // when they are slowest to clear -- and exactly when hanging would be
        // worst, since the host is waiting for the device to come back.
        if !regs::spin_until_clear(&usb.ENDPTPRIME, u32::MAX) {
            #[cfg(feature = "defmt")]
            defmt::warn!("usb{=u8}: primes outstanding through a bus reset", N);
        }
        usb.ENDPTFLUSH.write(u32::MAX);
        if !regs::spin_until_clear(&usb.ENDPTFLUSH, u32::MAX) {
            #[cfg(feature = "defmt")]
            defmt::warn!("usb{=u8}: flush outstanding through a bus reset", N);
        }

        // Disable every data endpoint; the host will re-configure us.
        for index in 1..MAX_ENDPOINTS {
            self.endptctrl(index).write(0);
        }

        self.shared().reset();

        #[cfg(feature = "defmt")]
        if usb.PORTSC1.read() & portsc::PR == 0 {
            defmt::warn!("USB bus reset handled after the reset window closed");
        }
    }
}

impl<const N: u8> embassy_usb_driver::Bus for Bus<N> {
    async fn enable(&mut self) {
        let usb = self.usb();

        // Everything the driver reacts to. `UI` covers transfer completion and
        // short packets; the rest are bus state changes.
        usb.USBINTR
            .write(usbsts::UI | usbsts::UEI | usbsts::PCI | usbsts::URI | usbsts::SLI);

        // SAFETY: enabling this core's interrupt. The handler is defined by the
        // application and only touches this core's registers and shared state.
        unsafe {
            cortex_m::peripheral::NVIC::unmask(match N {
                1 => ral::Interrupt::USB_OTG1,
                _ => ral::Interrupt::USB_OTG2,
            });
        }

        // Run: attach the pull-up and start answering the host.
        usb.USBCMD.write(usb.USBCMD.read() | usbcmd::RS);

        self.shared().enables.fetch_add(1, Ordering::Relaxed);
    }

    async fn disable(&mut self) {
        let usb = self.usb();
        usb.USBCMD.write(usb.USBCMD.read() & !usbcmd::RS);
        usb.USBINTR.write(0);
    }

    async fn poll(&mut self) -> Event {
        let shared = self.shared();

        // embassy-usb gates `Bus::enable` on this event, so it has to come
        // first — without it the run/stop bit is never set, the D+ pull-up
        // never engages, and the host never sees the device.
        //
        // The i.MX RT can report VBUS through OTGSC, but a bus-powered board
        // is by definition powered whenever this code is executing, so report
        // it unconditionally on the first poll.
        if !self.powered {
            self.powered = true;
            return Event::PowerDetected;
        }

        loop {
            let events = poll_fn(|cx| {
                shared.bus_waker.register(cx.waker());
                let events = shared.bus_events.swap(0, Ordering::AcqRel);
                if events == 0 {
                    Poll::Pending
                } else {
                    Poll::Ready(events)
                }
            })
            .await;

            if events & event::RESET != 0 {
                #[cfg(feature = "defmt")]
                defmt::info!("usb1: bus RESET (events {=u32:#06x})", events);
                self.handle_reset();
                return Event::Reset;
            }
            if events & event::SUSPEND != 0 {
                #[cfg(feature = "defmt")]
                defmt::info!("usb1: bus SUSPEND (events {=u32:#06x})", events);
                return Event::Suspend;
            }
            if events & event::PORT_CHANGE != 0 {
                // A port change after a suspend is the host resuming us. Any
                // other port change (speed negotiated, for instance) is not an
                // event embassy-usb models, so keep waiting.
                let usb = self.usb();
                if usb.PORTSC1.read() & portsc::SUSP == 0 {
                    return Event::Resume;
                }
            }
        }
    }

    fn endpoint_set_enabled(&mut self, ep_addr: EndpointAddress, enabled: bool) {
        // The `Ep` that owns this endpoint's descriptors lives in the class
        // task, so reach the hardware directly. Only `ENDPTCTRL` and the
        // enabled bitmap are touched here; priming stays with the endpoint.
        let index = ep_addr.index();
        if index == 0 || index >= MAX_ENDPOINTS {
            return;
        }

        let ctrl = self.endptctrl(index);
        let mut value = ctrl.read();
        if ep_addr.is_in() {
            value &= !(endptctrl::TXE | endptctrl::TXS);
            if enabled {
                value |= endptctrl::TXE | endptctrl::TXR;
            }
        } else {
            value &= !(endptctrl::RXE | endptctrl::RXS);
            if enabled {
                value |= endptctrl::RXE | endptctrl::RXR;
            }
        }
        ctrl.write(value);

        let bit = regs::ep_bit(index, ep_addr.is_in());
        self.shared().set_enabled(bit, enabled);
        self.shared().ep_waker[slot(index, ep_addr.is_in())].wake();
        #[cfg(feature = "defmt")]
        defmt::info!(
            "usb1: ep {=u8:#04x} {} (enabled mask {=u32:#010x})",
            (if ep_addr.is_in() { 0x80 } else { 0 }) | index as u8,
            if enabled { "ENABLED" } else { "disabled" },
            self.shared().ep_enabled.load(Ordering::Relaxed),
        );
    }

    fn endpoint_set_stalled(&mut self, ep_addr: EndpointAddress, stalled: bool) {
        let index = ep_addr.index();
        let ctrl = self.endptctrl(index);
        let mut value = ctrl.read();

        let (stall_bit, reset_bit) = if ep_addr.is_in() {
            (endptctrl::TXS, endptctrl::TXR)
        } else {
            (endptctrl::RXS, endptctrl::RXR)
        };

        if stalled {
            value |= stall_bit;
        } else {
            value &= !stall_bit;
            if index != 0 {
                value |= reset_bit;
            }
        }
        ctrl.write(value);
    }

    fn endpoint_is_stalled(&mut self, ep_addr: EndpointAddress) -> bool {
        let value = self.endptctrl(ep_addr.index()).read();
        let bit = if ep_addr.is_in() {
            endptctrl::TXS
        } else {
            endptctrl::RXS
        };
        value & bit != 0
    }

    async fn remote_wakeup(&mut self) -> Result<(), Unsupported> {
        let usb = self.usb();
        if usb.PORTSC1.read() & portsc::SUSP == 0 {
            // Not suspended; nothing to wake from.
            return Ok(());
        }
        usb.PORTSC1.write(usb.PORTSC1.read() | portsc::FPR);
        Ok(())
    }
}

/// Interrupt handler for USB core `N`.
///
/// The application must route the vector here:
///
/// ```ignore
/// #[unsafe(no_mangle)]
/// extern "C" fn USB_OTG1() {
///     embassy_usb_imxrt::on_interrupt::<1>();
/// }
/// ```
pub fn on_interrupt<const N: u8>() {
    // SAFETY: reads and write-1-to-clear writes against this core's registers.
    // Every register written here is either write-1-to-clear or write-1-to-act,
    // so there is no read-modify-write that could race with a task.
    let usb = unsafe { &*regs::usb(N) };
    let shared = &SHARED[core_index(N)];

    // Only act on sources we asked for; the controller sets status bits
    // regardless of the interrupt enables.
    let status = usb.USBSTS.read() & usb.USBINTR.read();
    if status == 0 {
        return;
    }
    usb.USBSTS.write(status);

    let mut events = 0;
    if status & usbsts::URI != 0 {
        events |= event::RESET;
        shared.resets.fetch_add(1, Ordering::Relaxed);
    }
    if status & usbsts::SLI != 0 {
        events |= event::SUSPEND;
    }
    if status & usbsts::PCI != 0 {
        events |= event::PORT_CHANGE;
    }
    if events != 0 {
        shared.bus_events.fetch_or(events, Ordering::AcqRel);
        shared.bus_waker.wake();
    }

    if status & (usbsts::UI | usbsts::UEI) != 0 {
        // A SETUP packet is latched in the queue head. Leave ENDPTSETUPSTAT
        // set: the control pipe clears it as part of the tripwire protocol.
        if usb.ENDPTSETUPSTAT.read() & 1 != 0 {
            shared.setups.fetch_add(1, Ordering::Relaxed);
            shared.setup_pending.store(true, Ordering::Release);
            shared.ep_waker[slot(0, false)].wake();
        }

        let complete = usb.ENDPTCOMPLETE.read();
        if complete != 0 {
            usb.ENDPTCOMPLETE.write(complete);
            shared.ep_complete.fetch_or(complete, Ordering::AcqRel);
            wake_endpoints(shared, complete);
        }
    }
}

/// A snapshot of controller state, for bring-up without a debug probe.
#[derive(Clone, Copy, Debug)]
pub struct Diagnostics {
    /// Times `Bus::enable` ran. Zero means embassy-usb never asked us to
    /// attach, so the pull-up was never engaged.
    pub enables: u32,
    /// Bus resets seen. Non-zero means the host is talking to us.
    pub resets: u32,
    /// SETUP packets latched. Non-zero means enumeration is under way.
    pub setups: u32,
    /// `USBCMD.RS`: the run/stop bit that drives the D+ pull-up.
    pub run_stop: bool,
    /// `PORTSC1.CCS`: the controller's view of the cable.
    pub connected: bool,
    /// `PORTSC1.PSPD`: 0 full, 1 low, 2 high speed.
    pub speed: u8,
}

/// Drops the D+ pull-up on USB core `N`, so the host sees a disconnect.
///
/// Resetting the core is not by itself a re-plug. The board is back and
/// re-attached within a few tens of milliseconds, which is well inside the
/// window a host debounces disconnects over: the host keeps the stale device
/// state, never re-enumerates, and the link never comes up -- so a board that
/// reboots to recover from a failed link reboots into the same dead state
/// forever. Clearing run/stop and staying detached long enough for the host
/// to notice turns the reset into something the host will act on.
pub fn detach<const N: u8>() {
    // SAFETY: a single register write to a core this crate owns.
    let usb = unsafe { &*regs::usb(N) };
    usb.USBCMD.write(usb.USBCMD.read() & !usbcmd::RS);
}

/// Reads a snapshot of USB core `N`'s state.
pub fn diagnostics<const N: u8>() -> Diagnostics {
    // SAFETY: plain reads of this core's status registers.
    let usb = unsafe { &*regs::usb(N) };
    let shared = &SHARED[core_index(N)];
    let portsc = usb.PORTSC1.read();

    Diagnostics {
        enables: shared.enables.load(Ordering::Relaxed),
        resets: shared.resets.load(Ordering::Relaxed),
        setups: shared.setups.load(Ordering::Relaxed),
        run_stop: usb.USBCMD.read() & usbcmd::RS != 0,
        connected: portsc & portsc::CCS != 0,
        speed: ((portsc & portsc::PSPD_MASK) >> portsc::PSPD_SHIFT) as u8,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A microframe is 125 us, and `bInterval` is the exponent plus one.
    fn period_ms(b_interval: u8) -> f32 {
        (1u32 << (b_interval - 1)) as f32 * 0.125
    }

    #[test]
    fn full_speed_passes_milliseconds_through() {
        for ms in [1u8, 10, 255] {
            let got = polling_interval(Speed::LowFull, EndpointType::Interrupt, ms);
            assert_eq!(got, ms, "full speed must not re-encode {ms}");
        }
    }

    #[test]
    fn the_cdc_ncm_interval_stops_being_four_seconds() {
        // The bug: 255 written through unchanged is clamped by the host to 16,
        // which is 2^15 microframes -- 4.096 s, measured on the wire.
        let unfixed = period_ms(16);
        assert!(unfixed > 4000.0, "expected the 4 s failure, got {unfixed}");

        let fixed = polling_interval(Speed::High, EndpointType::Interrupt, 255);
        assert!(
            period_ms(fixed) <= 255.0,
            "bInterval {fixed} polls every {} ms, slower than the 255 ms asked for",
            period_ms(fixed)
        );
        assert!(period_ms(fixed) > 127.0, "needlessly fast: {}", period_ms(fixed));
    }

    #[test]
    fn high_speed_intervals_never_exceed_what_was_asked() {
        for ms in 1u8..=255 {
            let b = polling_interval(Speed::High, EndpointType::Interrupt, ms);
            assert!((1..=16).contains(&b), "bInterval {b} out of legal range for {ms} ms");
            assert!(
                period_ms(b) <= ms as f32,
                "{ms} ms became {} ms, which is slower than requested",
                period_ms(b)
            );
        }
    }

    #[test]
    fn bulk_and_control_are_left_alone() {
        // Not a period: zero means "no NAK rate limit" on bulk, and the field
        // is ignored entirely for control. Re-encoding either would be wrong.
        for ep_type in [EndpointType::Bulk, EndpointType::Control] {
            assert_eq!(polling_interval(Speed::High, ep_type, 0), 0);
            assert_eq!(polling_interval(Speed::High, ep_type, 255), 255);
        }
    }
}
