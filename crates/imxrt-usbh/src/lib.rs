//! A USB *host* controller driver for NXP i.MX RT10xx.
//!
//! Nothing in Rust drives the i.MX RT's EHCI host controller. The working
//! reference implementation is [Teensy4_usbhost], which is C++; the register
//! sequences and schedule handling here are ported from the EHCI specification
//! and the i.MX RT1060 reference manual rather than wrapped.
//!
//! Implemented so far: clocks, PHY, port power, connect/reset/speed detection,
//! the asynchronous schedule, control transfers, and device enumeration.
//! Bulk and interrupt transfers come next.
//!
//! # Board wiring on a Teensy 4.1
//!
//! Two things are easy to miss and both leave the port completely dead:
//!
//! 1. **PLL7 (`PLL_USB2`) is not started by `teensy4-bsp`.** The board setup
//!    only restarts PLL3 for USB1. Without PLL7 the USB2 PHY has no 480 MHz
//!    clock.
//! 2. **VBUS on the host connector is software-gated.** `GPIO_EMC_40`
//!    (GPIO3_IO26) drives a TPD3S014 current-limit switch. Until it is driven
//!    high there is no 5 V on the header, so no device can even signal a
//!    connect. This is what `USBHost.begin()` does in the Arduino library.
//!
//! [Teensy4_usbhost]: https://github.com/A-Dunstan/Teensy4_usbhost

#![no_std]

use embassy_time::{Duration, Timer};
use imxrt_ral as ral;

mod dcache;
mod descriptor;
mod descriptors;
pub mod interrupt;
mod ring;
mod stream;
mod regs;
pub mod periodic;
mod transfer;

pub use descriptor::status as qtd_status;
pub use interrupt::{on_interrupt, Shared as InterruptShared, system_errors};
pub use ring::RingState;
pub use stream::{StreamMemory, StreamPipe, StreamSnapshot, MAX_RING_SLOTS, RING_SLOTS, SLOT_LEN};
pub use descriptors::{
    IsoEndpoint,
    class, parse_configuration, transfer_type, ConfigurationInfo, DescriptorIter,
    EndpointDescriptor, InterfaceInfo,
};
pub use regs::PortSpeed;
pub use transfer::{
    descriptor_type, init_schedule, request, BulkPipe, ControlPipe, Endpoint, HostMemory,
    InterruptPipe,
};
#[cfg(feature = "periodic")]
pub use transfer::{disable_periodic, enable_periodic};
#[allow(unused_imports)]
pub use transfer::{
    SetupPacket,
};

use regs::{portsc, usbcmd, usbmode, usbphy_ctrl};

/// Register block accessor shared with the transfer module.
pub(crate) fn regs_usb<const N: u8>() -> &'static regs::Usb {
    // SAFETY: the `HostController` for core N owns this block.
    unsafe { &*regs::usb(N) }
}

/// Errors from host controller bring-up.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The controller did not leave reset.
    ResetTimeout,
    /// The controller did not start running.
    RunTimeout,
    /// A port reset did not complete.
    PortResetTimeout,
    /// The port did not enable after reset. For a full/low speed device this
    /// means the controller handed the port to a companion controller that
    /// does not exist here.
    PortNotEnabled,
    /// A transfer did not complete in time.
    TransferTimeout,
    /// The device stalled, or the controller reported a transaction error.
    TransferFailed,
    /// The caller's buffer, or the driver's bounce buffer, is too small.
    BufferTooSmall,
    /// A descriptor came back malformed.
    BadDescriptor,
    /// A bulk transfer was attempted before the endpoints were configured.
    NotConfigured,
}

/// What enumeration learned about the attached device.
#[derive(Clone, Copy, Debug, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DeviceInfo {
    pub vendor_id: u16,
    pub product_id: u16,
    /// Class, subclass and protocol from the device descriptor. A value of 0
    /// means "look at the interface descriptors instead", which is what
    /// composite devices and most CDC-ACM adapters do.
    pub class: u8,
    pub subclass: u8,
    pub protocol: u8,
    pub max_packet_size: u16,
    pub num_configurations: u8,
    /// The address assigned during enumeration.
    pub address: u8,
}

/// State of the downstream port.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PortState {
    /// Nothing plugged in.
    Disconnected,
    /// A device is attached but has not been reset yet.
    Connected,
    /// Reset completed and the port is enabled at the given speed.
    Enabled(PortSpeed),
}

/// The USB host controller for core `N`.
///
/// On a Teensy 4.1 this is `N = 2`: USB1 is the device-side micro-USB socket,
/// USB2 is the five-pin host header.
/// Whether a device is physically present on controller `N`'s port.
///
/// Reads the port status register directly, so it reflects the cable rather
/// than anything cached at enumeration time. Free-standing because presence is
/// a property of the port, not of an owned `HostController` -- callers that
/// need it, like the bridge tasks, do not hold one.
pub fn port_connected<const N: u8>() -> bool {
    // SAFETY: a single-word read of one status register.
    let usb = unsafe { &*regs::usb(N) };
    usb.PORTSC1.read() & regs::portsc::CCS != 0
}

/// Raw port and command registers, for diagnosing what the port reports.
///
/// Returns `(PORTSC1, USBCMD, USBSTS)`. Presence, enable state, suspend and
/// the PHY low-power bit all live in PORTSC1, and whether the controller is
/// running -- and so whether it is transmitting the traffic that disconnect
/// detection depends on -- lives in USBCMD.
pub fn port_diagnostics<const N: u8>() -> (u32, u32, u32) {
    // SAFETY: reads of three status registers.
    let usb = unsafe { &*regs::usb(N) };
    (usb.PORTSC1.read(), usb.USBCMD.read(), usb.USBSTS.read())
}

pub struct HostController<const N: u8> {
    _private: (),
}

impl<const N: u8> HostController<N> {
    /// Brings up clocks, the PHY, and the controller in host mode.
    ///
    /// `ccm_analog` is needed to start PLL7; take it from `board.ccm_analog`.
    ///
    /// # Safety
    ///
    /// The caller must own USB core `N` and its PHY. `teensy4-bsp` drops the
    /// USB2 instances during board setup rather than handing them out, so
    /// there is no token to pass; this asserts ownership by contract.
    pub async unsafe fn new(
        ccm_analog: &mut ral::ccm_analog::CCM_ANALOG,
    ) -> Result<Self, Error> {
        assert!(N == 1 || N == 2, "i.MX RT10xx has only USB1 and USB2");

        Self::start_pll(ccm_analog);
        Self::init_phy();
        Self::init_controller().await?;

        Ok(Self { _private: () })
    }

    /// Starts the USB PLL feeding this core's PHY.
    ///
    /// `teensy4-bsp` starts PLL3 for USB1 but never PLL7, so a host on USB2
    /// has to do it here or the PHY silently has no clock.
    fn start_pll(ccm_analog: &mut ral::ccm_analog::CCM_ANALOG) {
        if N == 1 {
            imxrt_hal::ccm::analog::pll3::restart(ccm_analog);
        } else {
            imxrt_hal::ccm::analog::pll7::restart(ccm_analog);
        }
    }

    fn phy() -> &'static regs::Usbphy {
        // SAFETY: this driver owns core N's PHY, per `new`'s contract.
        unsafe { &*regs::usbphy(N) }
    }

    fn usb() -> &'static regs::Usb {
        // SAFETY: as above.
        unsafe { &*regs::usb(N) }
    }

    fn init_phy() {
        let phy = Self::phy();

        // Setting SFTRST forces CLKGATE high, so the order matters: release
        // reset first, then ungate, then power up every block.
        phy.CTRL_SET.write(usbphy_ctrl::SFTRST);
        phy.CTRL_CLR.write(usbphy_ctrl::SFTRST);
        phy.CTRL_CLR.write(usbphy_ctrl::CLKGATE);
        phy.PWD.write(0);

        // Host mode needs the UTMI level shifters that device mode can leave
        // alone, or full-speed and low-speed devices fail to signal.
        phy.CTRL_SET
            .write(usbphy_ctrl::ENUTMILEVEL2 | usbphy_ctrl::ENUTMILEVEL3);
    }

    async fn init_controller() -> Result<(), Error> {
        let usb = Self::usb();

        // Stop the controller before resetting it.
        usb.USBCMD.write(usb.USBCMD.read() & !usbcmd::RS);
        for _ in 0..100 {
            if usb.USBSTS.read() & regs::usbsts::HCH != 0 {
                break;
            }
            Timer::after(Duration::from_millis(1)).await;
        }

        usb.USBCMD.write(usbcmd::RST);
        let mut waited = 0;
        while usb.USBCMD.read() & usbcmd::RST != 0 {
            Timer::after(Duration::from_millis(1)).await;
            waited += 1;
            if waited > 100 {
                return Err(Error::ResetTimeout);
            }
        }

        // Host mode. Setting the mode is only legal while the controller is
        // halted, which the reset above guarantees.
        usb.USBMODE.write(usbmode::CM_HOST);

        // What the controller says about itself.
        //
        // This decides how full-speed isochronous has to be built. Standard
        // EHCI reaches a full-speed device only through a transaction
        // translator, using split-transaction descriptors; a core that runs
        // its port at full speed natively does not. HCSPARAMS bit 4 (PPC) and
        // the companion-controller fields say which this is, and HCCPARAMS
        // reports whether the frame list length is programmable -- both are
        // cheaper to read than to infer.
        #[cfg(feature = "defmt")]
        defmt::info!(
            "host caps: HCSPARAMS={=u32:#010x} HCCPARAMS={=u32:#010x} HWHOST={=u32:#010x} ID={=u32:#010x}",
            usb.HCSPARAMS.read(),
            usb.HCCPARAMS.read(),
            usb.HWHOST.read(),
            usb.ID.read()
        );

        // Interrupt threshold 0: report completions immediately rather than
        // batching them across microframes.
        usb.USBCMD.write(0);
        usb.USBSTS.write(usb.USBSTS.read());
        usb.USBINTR.write(0);

        Ok(())
    }

    /// Enables VBUS on the Teensy 4.1 host header.
    ///
    /// `GPIO_EMC_40` (GPIO3_IO26) gates a TPD3S014 current-limit switch. This
    /// pad is not one of the numbered Teensy pins, so `teensy4-pins` does not
    /// hand it out and the mux and GPIO registers are driven directly.
    ///
    /// The switch limits to roughly 500 mA. An RTL-SDR draws around 300 mA, so
    /// it fits, but a powered hub is the safer choice for anything larger.
    pub fn enable_vbus(&mut self) {
        const EMC_40_MUX: *mut u32 = 0x401f_80b4 as *mut u32;
        const EMC_40_PAD: *mut u32 = 0x401f_82a4 as *mut u32;
        /// ALT5 selects the GPIO function for this pad.
        const ALT5: u32 = 5;
        /// Drive strength R0/6, fast slew: this is a static enable line, so
        /// only the drive strength matters.
        const PAD_CONFIG: u32 = 0x0000_10b0;
        /// GPIO3_IO26.
        const VBUS_BIT: u32 = 1 << 26;

        // SAFETY: these are fixed IOMUXC register addresses for a pad that no
        // other code in this project claims -- it is not a numbered Teensy pin.
        unsafe {
            EMC_40_MUX.write_volatile(ALT5);
            EMC_40_PAD.write_volatile(PAD_CONFIG);
        }

        // SAFETY: GPIO3's static MMIO. Only this pin's bit is touched, and
        // both writes are to bit-set registers rather than read-modify-write.
        let gpio3 = unsafe { &*ral::gpio::GPIO3 };
        gpio3.GDIR.write(gpio3.GDIR.read() | VBUS_BIT);
        gpio3.DR_SET.write(VBUS_BIT);
    }

    /// Starts the controller and powers the port.
    pub async fn run(&mut self) -> Result<(), Error> {
        let usb = Self::usb();

        // Port power on. On this part the port power switch is external, but
        // the bit still gates the controller's own port logic.
        usb.PORTSC1.write(usb.PORTSC1.read() | portsc::PP);

        usb.USBCMD.write(usb.USBCMD.read() | usbcmd::RS);

        let mut waited = 0;
        while usb.USBSTS.read() & regs::usbsts::HCH != 0 {
            Timer::after(Duration::from_millis(1)).await;
            waited += 1;
            if waited > 100 {
                return Err(Error::RunTimeout);
            }
        }

        Ok(())
    }

    /// Current port state, without changing anything.
    pub fn port_state(&self) -> PortState {
        let portsc = Self::usb().PORTSC1.read();

        if portsc & portsc::CCS == 0 {
            return PortState::Disconnected;
        }
        if portsc & portsc::PE == 0 {
            return PortState::Connected;
        }
        PortState::Enabled(PortSpeed::from_portsc(portsc))
    }

    /// Waits for a device to be plugged in, then debounces the connection.
    pub async fn wait_for_connect(&mut self) {
        let usb = Self::usb();

        loop {
            while usb.PORTSC1.read() & portsc::CCS == 0 {
                Timer::after(Duration::from_millis(10)).await;
            }

            // USB 2.0 spec: 100 ms of stable connection before reset, or a
            // bouncing connector looks like repeated attach/detach.
            Timer::after(Duration::from_millis(100)).await;
            if usb.PORTSC1.read() & portsc::CCS != 0 {
                return;
            }
        }
    }

    /// Resets the attached device and enables the port.
    ///
    /// Returns the negotiated speed. High-speed devices complete the chirp
    /// handshake during reset and the controller enables the port itself; a
    /// full or low speed device leaves the port disabled, because a real EHCI
    /// controller would hand it to a companion controller. This part has an
    /// integrated transceiver that handles all three speeds, so the port
    /// enabling is the signal that reset succeeded.
    pub async fn reset_port(&mut self) -> Result<PortSpeed, Error> {
        let usb = Self::usb();

        // The disconnect detector must be off across reset: it samples the
        // line during the chirp handshake and can corrupt speed negotiation.
        // It goes back on below, once the port is up at high speed.
        Self::phy()
            .CTRL_CLR
            .write(usbphy_ctrl::ENHOSTDISCONDETECT);

        // Clear the sticky change bits so we can tell a new event from an old
        // one. They are write-1-to-clear and sit alongside bits that are not,
        // so write them explicitly rather than writing back the whole word.
        let portsc = usb.PORTSC1.read() & !(portsc::PE);
        usb.PORTSC1
            .write(portsc | portsc::CSC | portsc::PEC | portsc::OCC);

        // Assert reset. The enable bit must be clear while reset is asserted.
        let portsc = usb.PORTSC1.read() & !portsc::PE;
        usb.PORTSC1.write(portsc | portsc::PR);

        // USB 2.0 requires at least 50 ms of asserted reset.
        Timer::after(Duration::from_millis(50)).await;

        let portsc = usb.PORTSC1.read() & !portsc::PR;
        usb.PORTSC1.write(portsc);

        // The controller finishes the reset and clears PR itself; the spec
        // allows it up to 2 ms.
        let mut waited = 0;
        while usb.PORTSC1.read() & portsc::PR != 0 {
            Timer::after(Duration::from_millis(1)).await;
            waited += 1;
            if waited > 100 {
                return Err(Error::PortResetTimeout);
            }
        }

        // Give the port a moment to come up before judging it.
        Timer::after(Duration::from_millis(10)).await;

        let portsc = usb.PORTSC1.read();
        if portsc & portsc::PE == 0 {
            return Err(Error::PortNotEnabled);
        }

        let speed = PortSpeed::from_portsc(portsc);

        // Now that the port is up, arm the detector -- but only for high
        // speed. Full and low speed disconnects show up as SE0 on the bus and
        // the core sees those unaided; the amplitude comparator exists because
        // a high-speed device idles at a level the core cannot distinguish
        // from an empty port.
        //
        // Without this the port reports a device as present forever after it
        // is unplugged, and every layer above -- disconnect waits, bridge
        // teardown, re-enumeration -- waits on a bit that never changes.
        if speed == PortSpeed::High {
            Self::phy()
                .CTRL_SET
                .write(usbphy_ctrl::ENHOSTDISCONDETECT);
        }

        Ok(speed)
    }

    /// Whether the device is still attached.
    pub fn is_connected(&self) -> bool {
        Self::usb().PORTSC1.read() & portsc::CCS != 0
    }

    /// Reads and clears the connect-change bit, reporting whether the
    /// connection state changed since last asked.
    pub fn take_connect_change(&mut self) -> bool {
        let usb = Self::usb();
        let portsc = usb.PORTSC1.read();
        if portsc & portsc::CSC == 0 {
            return false;
        }
        // Write-1-to-clear, while preserving the bits that are not.
        usb.PORTSC1.write((portsc & !portsc::PE) | portsc::CSC);
        true
    }
}

/// Enumeration: address the device and read its identity.
impl<const N: u8> HostController<N> {
    /// Runs standard enumeration on the freshly reset port.
    ///
    /// Follows the usual sequence: read the first 8 bytes of the device
    /// descriptor to learn the real control endpoint size, assign an address,
    /// then read the descriptor in full.
    ///
    /// `address` is what to assign; 1 is fine when only one device is
    /// supported.
    pub async fn enumerate(
        &mut self,
        pipe: &mut ControlPipe<N>,
        speed: PortSpeed,
        address: u8,
    ) -> Result<DeviceInfo, Error> {
        let mut buf = [0u8; 64];

        // --- Learn the control endpoint's real packet size ---
        //
        // Only the first 8 bytes are requested, because until bMaxPacketSize0
        // is known the host must assume the conservative minimum, and asking
        // for more than one packet's worth would be undefined.
        let mut endpoint = Endpoint::default_pipe(speed);
        let got = pipe
            .transfer(
                endpoint,
                SetupPacket {
                    request_type: 0x80,
                    request: request::GET_DESCRIPTOR,
                    value: descriptor_type::DEVICE << 8,
                    index: 0,
                    length: 8,
                },
                &mut buf[..8],
            )
            .await?;

        if got < 8 || buf[1] != descriptor_type::DEVICE as u8 {
            return Err(Error::BadDescriptor);
        }
        // bMaxPacketSize0 is byte 7.
        endpoint.max_packet_size = buf[7] as u16;
        if endpoint.max_packet_size == 0 {
            return Err(Error::BadDescriptor);
        }

        // --- Assign an address ---
        pipe.transfer(
            endpoint,
            SetupPacket {
                request_type: 0x00,
                request: request::SET_ADDRESS,
                value: address as u16,
                index: 0,
                length: 0,
            },
            &mut [],
        )
        .await?;

        // USB 2.0 9.2.6.3: the device has 2 ms to take on the new address.
        Timer::after(Duration::from_millis(10)).await;
        endpoint.address = address;

        // --- Read the whole descriptor, now correctly addressed ---
        let got = pipe
            .transfer(
                endpoint,
                SetupPacket {
                    request_type: 0x80,
                    request: request::GET_DESCRIPTOR,
                    value: descriptor_type::DEVICE << 8,
                    index: 0,
                    length: 18,
                },
                &mut buf[..18],
            )
            .await?;

        if got < 18 {
            return Err(Error::BadDescriptor);
        }

        Ok(DeviceInfo {
            vendor_id: u16::from_le_bytes([buf[8], buf[9]]),
            product_id: u16::from_le_bytes([buf[10], buf[11]]),
            class: buf[4],
            subclass: buf[5],
            protocol: buf[6],
            max_packet_size: endpoint.max_packet_size,
            num_configurations: buf[17],
            address,
        })
    }
}

/// Configuration handling: read the descriptor, then select it.
impl<const N: u8> HostController<N> {
    /// Reads the full configuration descriptor into `buf`.
    ///
    /// Two transfers: the 9-byte header gives `wTotalLength`, then the whole
    /// thing. Asking for more than the device has is legal but some devices
    /// dislike it, and the second read exercises a multi-packet control IN,
    /// which is where data toggle handling is first put under real strain.
    pub async fn read_configuration<'a>(
        &mut self,
        pipe: &mut ControlPipe<N>,
        endpoint: Endpoint,
        index: u8,
        buf: &'a mut [u8],
    ) -> Result<&'a [u8], Error> {
        let mut header = [0u8; 9];
        let got = pipe
            .transfer(
                endpoint,
                SetupPacket {
                    request_type: 0x80,
                    request: request::GET_DESCRIPTOR,
                    value: (descriptor_type::CONFIGURATION << 8) | index as u16,
                    index: 0,
                    length: 9,
                },
                &mut header,
            )
            .await?;
        if got < 9 {
            return Err(Error::BadDescriptor);
        }

        let total = u16::from_le_bytes([header[2], header[3]]) as usize;
        if total < 9 {
            return Err(Error::BadDescriptor);
        }
        // Clamp rather than fail: a partial configuration still tells us about
        // the interfaces it does contain.
        let want = total.min(buf.len()).min(HostMemory::MAX_DATA_LEN);

        let got = pipe
            .transfer(
                endpoint,
                SetupPacket {
                    request_type: 0x80,
                    request: request::GET_DESCRIPTOR,
                    value: (descriptor_type::CONFIGURATION << 8) | index as u16,
                    index: 0,
                    length: want as u16,
                },
                &mut buf[..want],
            )
            .await?;

        Ok(&buf[..got])
    }

    /// Selects a configuration by its `bConfigurationValue`.
    ///
    /// Note this is the descriptor's value field, not its index; they are
    /// commonly both 1, which hides the difference until they are not.
    pub async fn set_configuration(
        &mut self,
        pipe: &mut ControlPipe<N>,
        endpoint: Endpoint,
        value: u8,
    ) -> Result<(), Error> {
        pipe.transfer(
            endpoint,
            SetupPacket {
                request_type: 0x00,
                request: request::SET_CONFIGURATION,
                value: value as u16,
                index: 0,
                length: 0,
            },
            &mut [],
        )
        .await?;

        // The device reconfigures its endpoints; give it a moment before use.
        Timer::after(Duration::from_millis(10)).await;
        Ok(())
    }
}

/// CDC-ACM class requests.
///
/// A CDC-ACM device typically stays silent until the host asserts DTR, so
/// these are not optional extras: without them a bulk read just NAKs forever
/// and looks identical to a schedule that is not running.
pub mod cdc_acm {
    /// SET_LINE_CODING: baud, stop bits, parity, data bits.
    pub const SET_LINE_CODING: u8 = 0x20;
    /// SET_CONTROL_LINE_STATE: DTR and RTS.
    pub const SET_CONTROL_LINE_STATE: u8 = 0x22;

    pub const DTR: u16 = 1 << 0;
    pub const RTS: u16 = 1 << 1;

    /// Builds a `SET_LINE_CODING` payload.
    ///
    /// Seven bytes: 32-bit baud little-endian, stop bits, parity, data bits.
    pub fn line_coding(baud: u32, stop_bits: u8, parity: u8, data_bits: u8) -> [u8; 7] {
        let mut out = [0u8; 7];
        out[0..4].copy_from_slice(&baud.to_le_bytes());
        out[4] = stop_bits;
        out[5] = parity;
        out[6] = data_bits;
        out
    }
}

/// CDC-ACM class operations.
impl<const N: u8> HostController<N> {
    /// Sets the line coding on a CDC-ACM device.
    ///
    /// `interface` is the *control* interface number, not the data interface.
    /// Sends a HID report through endpoint zero.
    ///
    /// The HID specification requires every device to accept `SET_REPORT` and
    /// `GET_REPORT` on the control pipe, not only on its interrupt endpoints.
    /// That matters here: interrupt transfers live on the periodic schedule,
    /// which this driver does not implement, so control is the only way to
    /// talk to a HID device at all -- and for something like a tuner, where
    /// the reports are commands rather than a stream, it is entirely
    /// sufficient.
    /// Selects an alternate setting on an interface.
    ///
    /// A USB audio streaming interface advertises alternate 0 with no
    /// endpoints at all and the real one on a later alternate. Selecting the
    /// wrong alternate gives a device that is configured, reports no error,
    /// and never sends a sample.
    pub async fn set_interface(
        &mut self,
        pipe: &mut ControlPipe<N>,
        endpoint: Endpoint,
        interface: u8,
        alternate: u8,
    ) -> Result<(), Error> {
        pipe.transfer(
            endpoint,
            SetupPacket {
                // Standard request, host to device, to an interface.
                request_type: 0x01,
                request: request::SET_INTERFACE,
                value: alternate as u16,
                index: interface as u16,
                length: 0,
            },
            &mut [],
        )
        .await?;
        Ok(())
    }

    pub async fn hid_set_report(
        &mut self,
        pipe: &mut ControlPipe<N>,
        endpoint: Endpoint,
        interface: u8,
        report_type: u8,
        report_id: u8,
        report: &mut [u8],
    ) -> Result<(), Error> {
        pipe.transfer(
            endpoint,
            SetupPacket {
                // Class request, host to device, to an interface.
                request_type: 0x21,
                request: 0x09,
                value: ((report_type as u16) << 8) | report_id as u16,
                index: interface as u16,
                length: report.len() as u16,
            },
            report,
        )
        .await?;
        Ok(())
    }

    /// Reads a HID report through endpoint zero. Returns the byte count.
    pub async fn hid_get_report(
        &mut self,
        pipe: &mut ControlPipe<N>,
        endpoint: Endpoint,
        interface: u8,
        report_type: u8,
        report_id: u8,
        out: &mut [u8],
    ) -> Result<usize, Error> {
        pipe.transfer(
            endpoint,
            SetupPacket {
                // Class request, device to host, from an interface.
                request_type: 0xa1,
                request: 0x01,
                value: ((report_type as u16) << 8) | report_id as u16,
                index: interface as u16,
                length: out.len() as u16,
            },
            out,
        )
        .await
    }

    pub async fn set_line_coding(
        &mut self,
        pipe: &mut ControlPipe<N>,
        endpoint: Endpoint,
        interface: u8,
        baud: u32,
    ) -> Result<(), Error> {
        // 1 stop bit, no parity, 8 data bits.
        let mut coding = cdc_acm::line_coding(baud, 0, 0, 8);
        pipe.transfer(
            endpoint,
            SetupPacket {
                // Class request, host to device, to an interface.
                request_type: 0x21,
                request: cdc_acm::SET_LINE_CODING,
                value: 0,
                index: interface as u16,
                length: coding.len() as u16,
            },
            &mut coding,
        )
        .await?;
        Ok(())
    }

    /// Asserts or clears DTR and RTS.
    pub async fn set_control_line_state(
        &mut self,
        pipe: &mut ControlPipe<N>,
        endpoint: Endpoint,
        interface: u8,
        dtr: bool,
        rts: bool,
    ) -> Result<(), Error> {
        let mut value = 0;
        if dtr {
            value |= cdc_acm::DTR;
        }
        if rts {
            value |= cdc_acm::RTS;
        }

        pipe.transfer(
            endpoint,
            SetupPacket {
                request_type: 0x21,
                request: cdc_acm::SET_CONTROL_LINE_STATE,
                value,
                index: interface as u16,
                length: 0,
            },
            &mut [],
        )
        .await?;
        Ok(())
    }
}
