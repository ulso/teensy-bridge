//! A USB *host* controller driver for NXP i.MX RT10xx.
//!
//! Nothing in Rust drives the i.MX RT's EHCI host controller. The working
//! reference implementation is [Teensy4_usbhost], which is C++; the register
//! sequences and schedule handling here are ported from the EHCI specification
//! and the i.MX RT1060 reference manual rather than wrapped.
//!
//! This module is currently the **bring-up layer**: clocks, PHY, port power,
//! and connect/reset/speed detection. Transfers come next.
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

mod regs;

pub use regs::PortSpeed;
use regs::{portsc, usbcmd, usbmode, usbphy_ctrl};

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

        Ok(PortSpeed::from_portsc(portsc))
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
