//! Talking to a FUNcube Dongle Pro+ over its HID control interface.
//!
//! The dongle is a USB Audio Class capture device with a separate HID
//! interface for tuning. Streaming its I/Q needs isochronous transfers on the
//! periodic schedule, which this host driver does not implement -- but the
//! control interface does not: the HID specification requires devices to
//! accept reports on endpoint zero, so the tuner can be driven with the
//! control transfers already in use for the RTL-SDR.
//!
//! **That shortcut does not work on this device, and this module records why.**
//! Every HID class request through endpoint zero times out: GET_REPORT and
//! SET_REPORT alike, at 64 bytes and at 8. The device is configured when they
//! are sent, and the same driver issues class requests to an interface
//! successfully on a full-speed CDC-ACM adapter, so it is not the request
//! shape, the direction, the size, or the eight-byte endpoint zero --
//! enumeration reads a 132-byte configuration descriptor through that same
//! pipe.
//!
//! The conclusion is that this dongle answers HID reports only on its
//! interrupt endpoints, which the specification permits a host to rely on and
//! which is what `hidapi` uses on the desktop. Interrupt transfers live on the
//! EHCI periodic schedule, exactly like the isochronous stream.
//!
//! So both halves of FUNcube support need the same missing piece, and there is
//! no cheap way in. Interrupt is the smaller half: it reuses queue heads and
//! qTDs, linked into a frame list, where isochronous needs a different
//! descriptor form entirely. Interrupt first would make the tuner work; the
//! I/Q stream is a second step.
//!
//! What is left here is identification and an honest failure, which is worth
//! more than nothing: the dongle is recognised, and the log says precisely
//! what is missing rather than falling through to "no bulk endpoints".

use imxrt_usbh::{ControlPipe, Endpoint, HostController};

/// Microchip's vendor ID, which the dongle's PIC uses.
pub const VENDOR_ID: u16 = 0x04d8;
pub const PRODUCT_ID: u16 = 0xfb31;

/// Reports are a fixed 64 bytes in each direction.
const REPORT_LEN: usize = 64;

/// HID report types, from the HID specification.
const REPORT_OUTPUT: u8 = 2;
const REPORT_INPUT: u8 = 1;

/// The dongle's identify command. Byte 0 of a report is the command; this one
/// is read-only and so is safe to send at something that may not be a FUNcube
/// at all.
const CMD_QUERY: u8 = 1;

pub fn is_funcube(vendor: u16, product: u16) -> bool {
    vendor == VENDOR_ID && product == PRODUCT_ID
}

/// Sends the identify command and logs whatever comes back.
pub async fn query<const N: u8>(
    host: &mut HostController<N>,
    pipe: &mut ControlPipe<N>,
    endpoint: Endpoint,
    interface: u8,
) {
    // Read first, and separately. Enumeration has already proved multi-packet
    // control IN works against this device's eight-byte endpoint zero, while a
    // 64-byte control OUT is a path nothing has exercised. Trying them one at
    // a time says which direction is at fault rather than leaving one timeout
    // to stand for both.
    let mut probe = [0u8; REPORT_LEN];
    match host
        .hid_get_report(pipe, endpoint, interface, REPORT_INPUT, 0, &mut probe)
        .await
    {
        Ok(n) => defmt::info!(
            "funcube: GET_REPORT alone returned {=usize} bytes: {=[u8]:#04x}",
            n,
            &probe[..n.min(12)]
        ),
        Err(e) => defmt::warn!("funcube: GET_REPORT alone failed: {}", e),
    }

    let mut out = [0u8; REPORT_LEN];
    out[0] = CMD_QUERY;
    if let Err(e) = host
        .hid_set_report(pipe, endpoint, interface, REPORT_OUTPUT, 0, &mut out)
        .await
    {
        defmt::warn!("funcube: SET_REPORT failed: {}", e);
        // A short OUT tests whether size is the problem rather than direction.
        let mut small = [CMD_QUERY, 0, 0, 0, 0, 0, 0, 0];
        match host
            .hid_set_report(pipe, endpoint, interface, REPORT_OUTPUT, 0, &mut small)
            .await
        {
            Ok(()) => defmt::info!("funcube: an 8-byte SET_REPORT was accepted"),
            Err(e) => defmt::warn!("funcube: 8-byte SET_REPORT also failed: {}", e),
        }
        return;
    }

    let mut reply = [0u8; REPORT_LEN];
    let n = match host
        .hid_get_report(pipe, endpoint, interface, REPORT_INPUT, 0, &mut reply)
        .await
    {
        Ok(n) => n,
        Err(e) => {
            defmt::warn!("funcube: GET_REPORT failed: {}", e);
            return;
        }
    };

    defmt::info!("funcube: replied {=usize} bytes: {=[u8]:#04x}", n, &reply[..n.min(16)]);

    // The identifying string is ASCII somewhere in the reply. Printing the
    // printable run rather than assuming an offset keeps this honest about a
    // layout that has not been confirmed on this device.
    let mut text = [b' '; REPORT_LEN];
    let mut len = 0;
    for &b in &reply[..n] {
        if (0x20..0x7f).contains(&b) {
            text[len] = b;
            len += 1;
        } else if len > 0 {
            break;
        }
    }
    if len >= 4 {
        defmt::info!(
            "funcube: identifies as \"{=str}\"",
            core::str::from_utf8(&text[..len]).unwrap_or("")
        );
    } else {
        defmt::warn!("funcube: no readable identity in the reply");
    }
}
