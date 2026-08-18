//! Register definitions for the EHCI host controller.
//!
//! The i.MX RT's USB core is the same register block in host and device mode,
//! but many fields change meaning. These are the host-mode definitions, from
//! the i.MX RT1060 reference manual rev. 3 and the EHCI 1.0 specification.

#![allow(dead_code)]

use imxrt_ral as ral;

pub type Usb = ral::usb::RegisterBlock;
pub type Usbphy = ral::usbphy::RegisterBlock;

pub const fn usb(n: u8) -> *const Usb {
    match n {
        1 => ral::usb::USB1,
        2 => ral::usb::USB2,
        _ => panic!("i.MX RT10xx has only USB1 and USB2"),
    }
}

pub const fn usbphy(n: u8) -> *const Usbphy {
    match n {
        1 => ral::usbphy::USBPHY1,
        2 => ral::usbphy::USBPHY2,
        _ => panic!("i.MX RT10xx has only USBPHY1 and USBPHY2"),
    }
}

pub mod usbcmd {
    /// Run/stop.
    pub const RS: u32 = 1 << 0;
    /// Controller reset.
    pub const RST: u32 = 1 << 1;
    /// Periodic schedule enable.
    pub const PSE: u32 = 1 << 4;
    /// Asynchronous schedule enable.
    pub const ASE: u32 = 1 << 5;
    /// Interrupt on async advance doorbell.
    pub const IAA: u32 = 1 << 6;
    /// Interrupt threshold control.
    pub const ITC_MASK: u32 = 0xff << 16;
}

pub mod usbsts {
    /// Transfer completed.
    pub const UI: u32 = 1 << 0;
    /// Transfer error.
    pub const UEI: u32 = 1 << 1;
    /// Port change detected.
    pub const PCI: u32 = 1 << 2;
    /// Frame list rollover.
    pub const FRI: u32 = 1 << 3;
    /// Host system error.
    pub const SEI: u32 = 1 << 4;
    /// Interrupt on async advance.
    pub const AAI: u32 = 1 << 5;
    /// Controller halted. Set while the controller is stopped.
    pub const HCH: u32 = 1 << 12;
    /// Periodic schedule status.
    pub const PS: u32 = 1 << 14;
    /// Asynchronous schedule status.
    pub const AS: u32 = 1 << 15;
}

pub mod usbmode {
    pub const CM_MASK: u32 = 0b11;
    /// Controller mode: host.
    pub const CM_HOST: u32 = 0b11;
    /// Controller mode: device.
    pub const CM_DEVICE: u32 = 0b10;
}

/// `PORTSC1` in host mode.
///
/// Several bits here are write-1-to-clear (`CSC`, `PEC`, `OCC`) and sit in the
/// same word as bits that are not. Writing the register back unmodified would
/// clear them by accident, so always mask deliberately.
pub mod portsc {
    /// Current connect status.
    pub const CCS: u32 = 1 << 0;
    /// Connect status change. Write 1 to clear.
    pub const CSC: u32 = 1 << 1;
    /// Port enabled.
    pub const PE: u32 = 1 << 2;
    /// Port enable change. Write 1 to clear.
    pub const PEC: u32 = 1 << 3;
    /// Over-current active.
    pub const OCA: u32 = 1 << 4;
    /// Over-current change. Write 1 to clear.
    pub const OCC: u32 = 1 << 5;
    /// Force port resume.
    pub const FPR: u32 = 1 << 6;
    /// Suspend.
    pub const SUSP: u32 = 1 << 7;
    /// Port reset.
    pub const PR: u32 = 1 << 8;
    /// High-speed port, valid after reset.
    pub const HSP: u32 = 1 << 9;
    /// Line status, D+/D- during connect.
    pub const LS_SHIFT: u32 = 10;
    pub const LS_MASK: u32 = 0b11 << LS_SHIFT;
    /// Port power.
    pub const PP: u32 = 1 << 12;
    /// PHY low power clock disable.
    pub const PHCD: u32 = 1 << 23;
    /// Port force full speed connect.
    pub const PFSC: u32 = 1 << 24;
    /// Port speed, valid once enabled.
    pub const PSPD_SHIFT: u32 = 26;
    pub const PSPD_MASK: u32 = 0b11 << PSPD_SHIFT;
}

pub mod usbphy_ctrl {
    pub const SFTRST: u32 = 1 << 31;
    pub const CLKGATE: u32 = 1 << 30;
    /// Enables the high-speed disconnect detector.
    ///
    /// The EHCI core does not detect the removal of a high-speed device by
    /// itself: it depends on the PHY comparing signal amplitude at the end of
    /// each frame, and that comparator is off out of reset. Without this bit
    /// the port reports a device as connected forever after it is unplugged.
    ///
    /// It must be off across a port reset -- it would otherwise interfere with
    /// the chirp handshake -- and only turned on once the port has come up in
    /// high speed.
    pub const ENHOSTDISCONDETECT: u32 = 1 << 1;
    /// Enables the UTMI level shifters. Host mode needs these for full and
    /// low speed signalling.
    pub const ENUTMILEVEL2: u32 = 1 << 14;
    pub const ENUTMILEVEL3: u32 = 1 << 15;
}

/// Speed negotiated with the attached device.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PortSpeed {
    Full,
    Low,
    High,
}

impl PortSpeed {
    /// Decodes `PORTSC1.PSPD`. Only meaningful once the port is enabled.
    pub fn from_portsc(portsc: u32) -> Self {
        match (portsc & portsc::PSPD_MASK) >> portsc::PSPD_SHIFT {
            0 => PortSpeed::Full,
            1 => PortSpeed::Low,
            _ => PortSpeed::High,
        }
    }

    /// Maximum control endpoint packet size a device of this speed must
    /// support before its descriptors have been read.
    pub fn initial_max_packet_size(self) -> u16 {
        match self {
            // Low speed control endpoints are always 8 bytes.
            PortSpeed::Low => 8,
            // Full speed may be 8, 16, 32 or 64; 8 is always safe for the
            // first descriptor fetch.
            PortSpeed::Full => 8,
            // High speed control endpoints are always 64.
            PortSpeed::High => 64,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_port_speed() {
        assert_eq!(PortSpeed::from_portsc(0), PortSpeed::Full);
        assert_eq!(PortSpeed::from_portsc(1 << 26), PortSpeed::Low);
        assert_eq!(PortSpeed::from_portsc(2 << 26), PortSpeed::High);
    }

    #[test]
    fn speed_decoding_ignores_other_bits() {
        // PSPD must be read out of a word full of unrelated status.
        let portsc = portsc::CCS | portsc::PE | portsc::PP | (2 << 26);
        assert_eq!(PortSpeed::from_portsc(portsc), PortSpeed::High);
    }

    #[test]
    fn initial_packet_sizes_match_the_spec() {
        assert_eq!(PortSpeed::Low.initial_max_packet_size(), 8);
        assert_eq!(PortSpeed::Full.initial_max_packet_size(), 8);
        assert_eq!(PortSpeed::High.initial_max_packet_size(), 64);
    }

    #[test]
    fn change_bits_do_not_overlap_state_bits() {
        // The write-1-to-clear bits must be distinct from the level bits they
        // sit beside, or clearing a change would disturb the state.
        let change = portsc::CSC | portsc::PEC | portsc::OCC;
        let state = portsc::CCS | portsc::PE | portsc::OCA | portsc::PP | portsc::PR;
        assert_eq!(change & state, 0);
    }
}
