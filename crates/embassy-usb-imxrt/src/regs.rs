//! Register access for the ChipIdea device controller.
//!
//! `imxrt-ral` gives us the register block layout; the bit definitions here
//! are spelled out rather than using the RAL's field macros, so that the
//! sequences below read like the reference manual. Field positions are from
//! the i.MX RT1060 reference manual rev. 3, chapter "USB".

#![allow(dead_code)]

use imxrt_ral as ral;

pub type Usb = ral::usb::RegisterBlock;
pub type Usbphy = ral::usbphy::RegisterBlock;

/// Register block for USB core `N`.
pub const fn usb(n: u8) -> *const Usb {
    match n {
        1 => ral::usb::USB1,
        2 => ral::usb::USB2,
        _ => panic!("i.MX RT10xx has only USB1 and USB2"),
    }
}

/// PHY register block for USB core `N`.
pub const fn usbphy(n: u8) -> *const Usbphy {
    match n {
        1 => ral::usbphy::USBPHY1,
        2 => ral::usbphy::USBPHY2,
        _ => panic!("i.MX RT10xx has only USBPHY1 and USBPHY2"),
    }
}

pub mod usbcmd {
    /// Run/stop: pull up D+ and start responding.
    pub const RS: u32 = 1 << 0;
    /// Controller reset.
    pub const RST: u32 = 1 << 1;
    /// Setup tripwire.
    pub const SUTW: u32 = 1 << 13;
    /// Add dTD tripwire.
    pub const ATDTW: u32 = 1 << 14;
    /// Interrupt threshold control.
    pub const ITC_MASK: u32 = 0xff << 16;
}

/// Status bits. Also the layout of `USBINTR`, one enable per status bit.
pub mod usbsts {
    /// A transfer completed, or a short packet was received.
    pub const UI: u32 = 1 << 0;
    /// Transfer error.
    pub const UEI: u32 = 1 << 1;
    /// Port change: connect, disconnect, or a resume finishing.
    pub const PCI: u32 = 1 << 2;
    /// Bus reset received.
    pub const URI: u32 = 1 << 6;
    /// Start of frame.
    pub const SRI: u32 = 1 << 7;
    /// Suspend.
    pub const SLI: u32 = 1 << 8;
}

pub mod deviceaddr {
    /// Defer the address change until the status stage completes.
    pub const USBADRA: u32 = 1 << 24;
    pub const USBADR_SHIFT: u32 = 25;
}

pub mod portsc {
    /// Current connect status.
    pub const CCS: u32 = 1 << 0;
    /// Force resume.
    pub const FPR: u32 = 1 << 6;
    /// Suspend.
    pub const SUSP: u32 = 1 << 7;
    /// Port reset in progress.
    pub const PR: u32 = 1 << 8;
    /// PHY low power clock disable.
    pub const PHCD: u32 = 1 << 23;
    /// Port force full speed connect: prevents high-speed chirp.
    pub const PFSC: u32 = 1 << 24;
    pub const PSPD_SHIFT: u32 = 26;
    pub const PSPD_MASK: u32 = 0b11 << PSPD_SHIFT;
}

pub mod usbmode {
    pub const CM_MASK: u32 = 0b11;
    /// Controller mode: device.
    pub const CM_DEVICE: u32 = 0b10;
    /// Setup lockout off, so the tripwire protocol is used instead.
    pub const SLOM: u32 = 1 << 3;
}

/// `ENDPTCTRLn` bits. RX is the OUT direction, TX is IN.
pub mod endptctrl {
    pub const RXS: u32 = 1 << 0;
    pub const RXT_SHIFT: u32 = 2;
    pub const RXT_MASK: u32 = 0b11 << RXT_SHIFT;
    /// Reset the data toggle.
    pub const RXR: u32 = 1 << 6;
    pub const RXE: u32 = 1 << 7;
    pub const TXS: u32 = 1 << 16;
    pub const TXT_SHIFT: u32 = 18;
    pub const TXT_MASK: u32 = 0b11 << TXT_SHIFT;
    pub const TXR: u32 = 1 << 22;
    pub const TXE: u32 = 1 << 23;
}

pub mod usbphy_ctrl {
    pub const SFTRST: u32 = 1 << 31;
    pub const CLKGATE: u32 = 1 << 30;
}

/// OUT (receive) endpoint bits live in 0..8, IN (transmit) bits in 16..24, in
/// `ENDPTPRIME`, `ENDPTSTAT`, `ENDPTCOMPLETE`, and `ENDPTNAK`.
pub const TX_BIT_SHIFT: u32 = 16;

/// The bit for endpoint `index` in the given direction.
pub const fn ep_bit(index: usize, is_in: bool) -> u32 {
    1 << (index as u32 + if is_in { TX_BIT_SHIFT } else { 0 })
}

/// Maps an `EndpointType` to the two-bit `ENDPTCTRL` transfer type encoding.
pub fn transfer_type(ep_type: embassy_usb_driver::EndpointType) -> u32 {
    use embassy_usb_driver::EndpointType;
    match ep_type {
        EndpointType::Control => 0b00,
        EndpointType::Isochronous => 0b01,
        EndpointType::Bulk => 0b10,
        EndpointType::Interrupt => 0b11,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn endpoint_bits_split_by_direction() {
        assert_eq!(ep_bit(0, false), 1);
        assert_eq!(ep_bit(3, false), 1 << 3);
        assert_eq!(ep_bit(0, true), 1 << 16);
        assert_eq!(ep_bit(3, true), 1 << 19);
    }

    #[test]
    fn transfer_types_match_hardware_encoding() {
        use embassy_usb_driver::EndpointType;
        assert_eq!(transfer_type(EndpointType::Control), 0b00);
        assert_eq!(transfer_type(EndpointType::Isochronous), 0b01);
        assert_eq!(transfer_type(EndpointType::Bulk), 0b10);
        assert_eq!(transfer_type(EndpointType::Interrupt), 0b11);
    }
}

/// Iterations to spin before giving up on a hardware handshake.
///
/// These waits normally clear in microseconds. The bound only has to be far
/// enough above that to never trip in ordinary use: each pass is an
/// uncached MMIO read, tens of cycles, so this is milliseconds of grace at
/// 600 MHz.
const SPIN_LIMIT: u32 = 200_000;

/// Waits for `mask` to clear in `reg`, giving up rather than spinning forever.
///
/// Returns false if it gave up.
///
/// Every one of these waits is on the controller acting. If it is halted,
/// suspended, or reset midway, the bit never clears -- and an unbounded spin
/// in a task takes the whole executor with it, because the executor is
/// cooperative and this loop never yields. That failure is silent and total:
/// no logging, no fault handler, no watchdog, and the LED frozen wherever it
/// happened to be. Giving up instead leaves one endpoint stalled, which the
/// class layer above is built to recover from.
#[must_use]
pub fn spin_until_clear(reg: &imxrt_ral::RWRegister<u32>, mask: u32) -> bool {
    spin_until(|| reg.read() & mask == 0)
}

/// The bounded-spin policy on its own, so it can be tested without hardware.
#[must_use]
pub fn spin_until(mut done: impl FnMut() -> bool) -> bool {
    for _ in 0..SPIN_LIMIT {
        if done() {
            return true;
        }
        core::hint::spin_loop();
    }
    false
}

#[cfg(test)]
mod spin_tests {
    use super::*;

    #[test]
    fn a_condition_that_comes_true_is_reported_as_success() {
        let mut polls = 0;
        assert!(spin_until(|| {
            polls += 1;
            polls == 5
        }));
        assert_eq!(polls, 5, "should stop as soon as the condition holds");
    }

    #[test]
    fn an_already_true_condition_costs_one_poll() {
        let mut polls = 0;
        assert!(spin_until(|| {
            polls += 1;
            true
        }));
        assert_eq!(polls, 1);
    }

    #[test]
    fn a_condition_that_never_holds_gives_up_rather_than_hanging() {
        // The whole point: hardware that never acts must not take the
        // executor with it. If this test hangs, the bug is back.
        let mut polls = 0u32;
        assert!(!spin_until(|| {
            polls += 1;
            false
        }));
        assert_eq!(polls, SPIN_LIMIT, "gave up early or late");
    }
}
