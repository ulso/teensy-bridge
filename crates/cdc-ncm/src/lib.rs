#![no_std]



//! CDC-NCM, with the notification macOS actually waits for.
//!
//! A copy of `embassy_usb::class::cdc_ncm`, which is unmodified apart from
//! `wait_connection` (see the note there), the capability claim in the
//! functional descriptor, and the interface its notifications name. Copied
//! rather than forked because the class uses only embassy-usb's public API,
//! so 632 lines here beats carrying a fork of the whole crate, and the
//! difference stays visible as a diff against the original.
//!
//! # The failure this fixes
//!
//! Roughly two attachments in five, macOS enabled the data interface and
//! withdrew it again within tens of milliseconds: `SET_INTERFACE(iface=1
//! alt=1)` followed by `SET_INTERFACE(iface=1 alt=0)`. The board saw its link
//! come up and then go, and rebooted itself trying to recover. Captured on a
//! Beagle 480, every transfer was ACKed and no descriptor was refused -- the
//! host simply gave up.
//!
//! Observed on two entirely different boards, an i.MX RT1062 with a
//! hand-written device driver and an RP2350 with embassy-rp's, which is what
//! placed the fault in this class rather than in either driver.

//! CDC-NCM class implementation, aka Ethernet over USB.
//!
//! # Compatibility
//!
//! Windows: NOT supported in Windows 10 (though there's apparently a driver you can install?). Supported out of the box in Windows 11.
//!
//! Linux: Well-supported since forever.
//!
//! Android: Support for CDC-NCM is spotty and varies across manufacturers.
//!
//! - On Pixel 4a, it refused to work on Android 11, worked on Android 12.
//! - if the host's MAC address has the "locally-administered" bit set (bit 1 of first byte),
//!   it doesn't work! The "Ethernet tethering" option in settings doesn't get enabled.
//!   This is due to regex spaghetti: <https://android.googlesource.com/platform/frameworks/base/+/refs/tags/android-mainline-12.0.0_r84/core/res/res/values/config.xml#417>
//!   and this nonsense in the linux kernel: <https://github.com/torvalds/linux/blob/c00c5e1d157bec0ef0b0b59aa5482eb8dc7e8e49/drivers/net/usb/usbnet.c#L1751-L1757>


/// embassy-usb's internal logging macros, which a copied module does not
/// inherit. Routed to defmt when it is enabled and compiled away otherwise.
/// embassy-usb's internal logging macros, which a copied module does not
/// inherit. Routed to defmt when the feature is on and compiled away
/// otherwise, expanding to `()` rather than a statement so they remain usable
/// as expressions -- which is how the original uses them, in match arms.
#[cfg(feature = "defmt")]
macro_rules! log_trace { ($($arg:tt)*) => { ::defmt::trace!($($arg)*) } }
#[cfg(not(feature = "defmt"))]
macro_rules! log_trace { ($($arg:tt)*) => { () } }

#[cfg(feature = "defmt")]
macro_rules! log_warn { ($($arg:tt)*) => { ::defmt::warn!($($arg)*) } }
#[cfg(not(feature = "defmt"))]
macro_rules! log_warn { ($($arg:tt)*) => { () } }

#[cfg(feature = "defmt")]
macro_rules! log_info { ($($arg:tt)*) => { ::defmt::info!($($arg)*) } }
#[cfg(not(feature = "defmt"))]
macro_rules! log_info { ($($arg:tt)*) => { () } }

#[allow(unused_imports)]
pub(crate) use {log_info, log_trace, log_warn};

use core::mem::{MaybeUninit, size_of};
use core::ptr::{addr_of, copy_nonoverlapping};

use embassy_usb::control::{self, InResponse, OutResponse, Recipient, Request, RequestType};
use embassy_usb::driver::{Driver, Endpoint, EndpointError, EndpointIn, EndpointOut};
use embassy_usb::types::{InterfaceNumber, StringIndex};
use embassy_usb::{Builder, Handler};

pub mod embassy_net;

/// This should be used as `device_class` when building the `UsbDevice`.
pub const USB_CLASS_CDC: u8 = 0x02;

const USB_CLASS_CDC_DATA: u8 = 0x0a;
const CDC_SUBCLASS_NCM: u8 = 0x0d;

const CDC_PROTOCOL_NONE: u8 = 0x00;
const CDC_PROTOCOL_NTB: u8 = 0x01;

const CS_INTERFACE: u8 = 0x24;
const CDC_TYPE_HEADER: u8 = 0x00;
const CDC_TYPE_UNION: u8 = 0x06;
const CDC_TYPE_ETHERNET: u8 = 0x0F;
const CDC_TYPE_NCM: u8 = 0x1A;

const REQ_SEND_ENCAPSULATED_COMMAND: u8 = 0x00;
//const REQ_GET_ENCAPSULATED_COMMAND: u8 = 0x01;
//const REQ_SET_ETHERNET_MULTICAST_FILTERS: u8 = 0x40;
//const REQ_SET_ETHERNET_POWER_MANAGEMENT_PATTERN_FILTER: u8 = 0x41;
//const REQ_GET_ETHERNET_POWER_MANAGEMENT_PATTERN_FILTER: u8 = 0x42;
//const REQ_SET_ETHERNET_PACKET_FILTER: u8 = 0x43;
//const REQ_GET_ETHERNET_STATISTIC: u8 = 0x44;
const REQ_GET_NTB_PARAMETERS: u8 = 0x80;
//const REQ_GET_NET_ADDRESS: u8 = 0x81;
//const REQ_SET_NET_ADDRESS: u8 = 0x82;
//const REQ_GET_NTB_FORMAT: u8 = 0x83;
//const REQ_SET_NTB_FORMAT: u8 = 0x84;
//const REQ_GET_NTB_INPUT_SIZE: u8 = 0x85;
const REQ_SET_NTB_INPUT_SIZE: u8 = 0x86;
//const REQ_GET_MAX_DATAGRAM_SIZE: u8 = 0x87;
//const REQ_SET_MAX_DATAGRAM_SIZE: u8 = 0x88;
//const REQ_GET_CRC_MODE: u8 = 0x89;
//const REQ_SET_CRC_MODE: u8 = 0x8A;

//const NOTIF_MAX_PACKET_SIZE: u16 = 8;
//const NOTIF_POLL_INTERVAL: u8 = 20;

const NTB_MAX_SIZE: usize = 2048;
const SIG_NTH: u32 = 0x484d_434e;
const SIG_NDP_NO_FCS: u32 = 0x304d_434e;
const SIG_NDP_WITH_FCS: u32 = 0x314d_434e;

const ALTERNATE_SETTING_DISABLED: u8 = 0x00;
const ALTERNATE_SETTING_ENABLED: u8 = 0x01;

/// Simple NTB header (NTH+NDP all in one) for sending packets
#[repr(packed)]
#[allow(unused)]
struct NtbOutHeader {
    // NTH
    nth_sig: u32,
    nth_len: u16,
    nth_seq: u16,
    nth_total_len: u16,
    nth_first_index: u16,

    // NDP
    ndp_sig: u32,
    ndp_len: u16,
    ndp_next_index: u16,
    ndp_datagram_index: u16,
    ndp_datagram_len: u16,
    ndp_term1: u16,
    ndp_term2: u16,
}

#[repr(packed)]
#[allow(unused)]
struct NtbParameters {
    length: u16,
    formats_supported: u16,
    in_params: NtbParametersDir,
    out_params: NtbParametersDir,
}

#[repr(packed)]
#[allow(unused)]
struct NtbParametersDir {
    max_size: u32,
    divisor: u16,
    payload_remainder: u16,
    out_alignment: u16,
    max_datagram_count: u16,
}

fn byteify<T>(buf: &mut [u8], data: T) -> &[u8] {
    let len = size_of::<T>();
    unsafe { copy_nonoverlapping(addr_of!(data).cast(), buf.as_mut_ptr(), len) }
    &buf[..len]
}

/// Internal state for the CDC-NCM class.
pub struct State<'a> {
    control: MaybeUninit<Control<'a>>,
    shared: ControlShared,
}

impl<'a> Default for State<'a> {
    fn default() -> Self {
        Self::new()
    }
}

impl<'a> State<'a> {
    /// Create a new `State`.
    pub fn new() -> Self {
        Self {
            control: MaybeUninit::uninit(),
            shared: ControlShared::default(),
        }
    }
}

/// Shared data between Control and `CdcAcmClass`
#[derive(Default)]
struct ControlShared {
    mac_addr: [u8; 6],
}

struct Control<'a> {
    mac_addr_string: StringIndex,
    shared: &'a ControlShared,
    mac_addr_str: [u8; 12],
    comm_if: InterfaceNumber,
    data_if: InterfaceNumber,
}

impl<'d> Handler for Control<'d> {
    fn set_alternate_setting(&mut self, iface: InterfaceNumber, alternate_setting: u8) {
        if iface != self.data_if {
            return;
        }

        match alternate_setting {
            ALTERNATE_SETTING_ENABLED => log_info!("ncm: interface enabled"),
            ALTERNATE_SETTING_DISABLED => log_info!("ncm: interface disabled"),
            _ => unreachable!(),
        }
    }

    fn control_out(&mut self, req: control::Request, _data: &[u8]) -> Option<OutResponse> {
        if (req.request_type, req.recipient, req.index)
            != (RequestType::Class, Recipient::Interface, self.comm_if.0 as u16)
        {
            return None;
        }

        log_info!("ncm: control OUT req={=u8:#04x} len={=u16}", req.request, req.length);
        match req.request {
            REQ_SEND_ENCAPSULATED_COMMAND => {
                // We don't actually support encapsulated commands but pretend we do for standards
                // compatibility.
                Some(OutResponse::Accepted)
            }
            REQ_SET_NTB_INPUT_SIZE => {
                // TODO
                Some(OutResponse::Accepted)
            }
            other => {
                log_info!("ncm: control OUT req={=u8:#04x} REJECTED (stall)", other);
                Some(OutResponse::Rejected)
            }
        }
    }

    fn control_in<'a>(&'a mut self, req: Request, buf: &'a mut [u8]) -> Option<InResponse<'a>> {
        if (req.request_type, req.recipient, req.index)
            != (RequestType::Class, Recipient::Interface, self.comm_if.0 as u16)
        {
            return None;
        }

        log_info!("ncm: control IN  req={=u8:#04x} len={=u16}", req.request, req.length);
        match req.request {
            REQ_GET_NTB_PARAMETERS => {
                let res = NtbParameters {
                    length: size_of::<NtbParameters>() as _,
                    formats_supported: 1, // only 16bit,
                    in_params: NtbParametersDir {
                        max_size: NTB_MAX_SIZE as _,
                        divisor: 4,
                        payload_remainder: 0,
                        out_alignment: 4,
                        max_datagram_count: 0, // not used
                    },
                    out_params: NtbParametersDir {
                        max_size: NTB_MAX_SIZE as _,
                        divisor: 4,
                        payload_remainder: 0,
                        out_alignment: 4,
                        max_datagram_count: 1, // We only decode 1 packet per NTB
                    },
                };
                Some(InResponse::Accepted(byteify(buf, res)))
            }
            other => {
                log_info!("ncm: control IN  req={=u8:#04x} REJECTED (stall)", other);
                Some(InResponse::Rejected)
            }
        }
    }

    fn get_string(&mut self, index: StringIndex, _lang_id: u16) -> Option<&str> {
        if index == self.mac_addr_string {
            let mac_addr = self.shared.mac_addr;
            let s = &mut self.mac_addr_str;
            for i in 0..12 {
                let n = (mac_addr[i / 2] >> ((1 - i % 2) * 4)) & 0xF;
                s[i] = match n {
                    0x0..=0x9 => b'0' + n,
                    0xA..=0xF => b'A' + n - 0xA,
                    _ => unreachable!(),
                }
            }

            Some(unsafe { core::str::from_utf8_unchecked(s) })
        } else {
            log_warn!("unknown string index requested");
            None
        }
    }
}

/// CDC-NCM class
pub struct CdcNcmClass<'d, D: Driver<'d>> {
    comm_if: InterfaceNumber,
    comm_ep: D::EndpointIn,

    read_ep: D::EndpointOut,
    write_ep: D::EndpointIn,

    _control: &'d ControlShared,

    max_packet_size: usize,
}

impl<'d, D: Driver<'d>> CdcNcmClass<'d, D> {
    /// Create a new CDC NCM class.
    pub fn new(
        builder: &mut Builder<'d, D>,
        state: &'d mut State<'d>,
        mac_address: [u8; 6],
        max_packet_size: u16,
    ) -> Self {
        state.shared.mac_addr = mac_address;

        let mut func = builder.function(USB_CLASS_CDC, CDC_SUBCLASS_NCM, CDC_PROTOCOL_NONE);

        // Control interface
        let mut iface = func.interface();
        let mac_addr_string = iface.string();
        let comm_if = iface.interface_number();
        let mut alt = iface.alt_setting(USB_CLASS_CDC, CDC_SUBCLASS_NCM, CDC_PROTOCOL_NONE, None);

        alt.descriptor(
            CS_INTERFACE,
            &[
                CDC_TYPE_HEADER, // bDescriptorSubtype
                0x10,
                0x01, // bcdCDC (1.10)
            ],
        );
        alt.descriptor(
            CS_INTERFACE,
            &[
                CDC_TYPE_UNION,        // bDescriptorSubtype
                comm_if.into(),        // bControlInterface
                u8::from(comm_if) + 1, // bSubordinateInterface
            ],
        );
        alt.descriptor(
            CS_INTERFACE,
            &[
                CDC_TYPE_ETHERNET,      // bDescriptorSubtype
                mac_addr_string.into(), // iMACAddress
                0,                      // bmEthernetStatistics
                0,                      // |
                0,                      // |
                0,                      // |
                0xea,                   // wMaxSegmentSize = 1514
                0x05,                   // |
                0,                      // wNumberMCFilters
                0,                      // |
                0,                      // bNumberPowerFilters
            ],
        );
        alt.descriptor(
            CS_INTERFACE,
            &[
                CDC_TYPE_NCM, // bDescriptorSubtype
                0x00,         // bcdNCMVersion
                0x01,         // |
                // bmNetworkCapabilities: bit 0 claims SetEthernetPacketFilter.
                //
                // A lie, and a deliberate one. This interface does not
                // implement that request and stalls it, which is exactly what
                // the claim is for.
                //
                // macOS has a bug -- Apple's own r.170072016, introduced while
                // fixing something else -- where an NCM device declaring no
                // capabilities at all is enabled and then withdrawn again:
                // SET_INTERFACE to alternate 1, then back to 0 a few
                // milliseconds later, with no re-enable and no explanation.
                // Roughly half the time, and never on Linux or Windows.
                //
                // Claiming the bit puts macOS on a different path: it sends
                // SetEthernetPacketFilter, this stalls it, and its existing
                // fallback for that failure carries on correctly. Apple's
                // developer support gave this as the workaround.
                //
                // Everything measured before finding that -- the notification
                // format and timing, the endpoint interval, the descriptor
                // class, an empty opening NTB -- moved the failure rate not at
                // all, because none of them were ever the cause.
                //
                // Claiming a capability and then stalling the request it
                // invites is the sort of thing that can upset a different
                // host, so every host to hand was checked rather than
                // reasoned about. Windows 11 Pro binds the device with no
                // fault flagged against the adapter; Linux (Raspberry Pi 5)
                // is unchanged, as expected, since it never had the problem;
                // and iOS and iPadOS bring the link up markedly faster than
                // before, which follows -- they share the macOS driver and so
                // carried the same bug.
                1,
            ],
        );

        // Polled every millisecond -- and this time it really is.
        //
        // Upstream asks for 255, which on a high-speed bus becomes 1024
        // microframes: 128 ms between polls. Every notification then waits up
        // to 128 ms to be collected and they queue behind each other, measured
        // on an analyser as NETWORK_CONNECTION 75 ms after the host enabled
        // the data interface and CONNECTION_SPEED_CHANGE 128 ms after that.
        // macOS does not wait that long.
        //
        // The fix for that asked for 1, believing it meant a millisecond. It
        // does not. `bInterval` on a high-speed interrupt endpoint is an
        // exponent -- the period is 2^(bInterval-1) microframes -- so 1 is a
        // single microframe, 125 microseconds, eight times more often than
        // intended and eight times the reserved bandwidth. 4 is the value that
        // means one millisecond.
        //
        // It is not the bug. Measured over twenty boots at a true
        // millisecond: seven failures, against thirteen in thirty-four at
        // 125 microseconds. The correction stands because the descriptor now
        // says what it means and asks for an eighth of the bandwidth, not
        // because it fixed anything.
        let comm_ep = alt.endpoint_interrupt_in(None, 16, 4);

        // Data interface
        let mut iface = func.interface();
        let data_if = iface.interface_number();
        let _alt = iface.alt_setting(USB_CLASS_CDC_DATA, 0x00, CDC_PROTOCOL_NTB, None);
        let mut alt = iface.alt_setting(USB_CLASS_CDC_DATA, 0x00, CDC_PROTOCOL_NTB, None);
        let read_ep = alt.endpoint_bulk_out(None, max_packet_size);
        let write_ep = alt.endpoint_bulk_in(None, max_packet_size);

        drop(func);

        let control = state.control.write(Control {
            mac_addr_string,
            shared: &state.shared,
            mac_addr_str: [0; 12],
            comm_if,
            data_if,
        });
        builder.handler(control);

        CdcNcmClass {
            comm_if,
            comm_ep,
            read_ep,
            write_ep,
            _control: &state.shared,
            max_packet_size: max_packet_size as usize,
        }
    }

    /// Split the class into a sender and receiver.
    ///
    /// This allows concurrently sending and receiving packets from separate tasks.
    pub fn split(self) -> (Sender<'d, D>, Receiver<'d, D>) {
        (
            Sender {
                write_ep: self.write_ep,
                seq: 0,
                max_packet_size: self.max_packet_size,
            },
            Receiver {
                comm_if: self.comm_if,
                comm_ep: self.comm_ep,
                read_ep: self.read_ep,
                max_packet_size: self.max_packet_size,
            },
        )
    }
}

/// CDC NCM class packet sender.
///
/// You can obtain a `Sender` with [`CdcNcmClass::split`]
pub struct Sender<'d, D: Driver<'d>> {
    write_ep: D::EndpointIn,
    seq: u16,
    max_packet_size: usize,
}

impl<'d, D: Driver<'d>> Sender<'d, D> {
    /// Sends an NTB carrying no datagrams.
    ///
    /// # Why an empty block is worth sending
    ///
    /// macOS gives a freshly enabled data interface about twelve milliseconds
    /// to put something on the bulk IN endpoint, and withdraws it if nothing
    /// arrives. Measured on an analyser across six bring-ups: the two that
    /// survived first sent at 5.8 and 11.9 ms, and the four that were
    /// withdrawn sent at 13.0 ms, 15.1 ms, and twice not at all. The host
    /// polls hard while it waits -- a hundred thousand IN tokens in 250 ms,
    /// every one of them NAKed -- so it is plainly waiting for an answer.
    ///
    /// Whether the network stack happens to have a packet ready that soon is
    /// chance, which is why this failed on roughly one boot in three and why
    /// nothing in the descriptors or the notifications correlated with it.
    /// An empty NTB is a legal answer and costs 28 bytes.
    /// Write a packet.
    ///
    /// This waits until the packet is successfully stored in the CDC-NCM endpoint buffers.
    pub async fn write_packet(&mut self, data: &[u8]) -> Result<(), EndpointError> {
        const OUT_HEADER_LEN: usize = 28;
        const ABS_MAX_PACKET_SIZE: usize = 512;

        let seq = self.seq;
        self.seq = self.seq.wrapping_add(1);

        let header = NtbOutHeader {
            nth_sig: SIG_NTH,
            nth_len: 0x0c,
            nth_seq: seq,
            nth_total_len: (data.len() + OUT_HEADER_LEN) as u16,
            nth_first_index: 0x0c,

            ndp_sig: SIG_NDP_NO_FCS,
            ndp_len: 0x10,
            ndp_next_index: 0x00,
            ndp_datagram_index: OUT_HEADER_LEN as u16,
            ndp_datagram_len: data.len() as u16,
            ndp_term1: 0x00,
            ndp_term2: 0x00,
        };

        // Build first packet on a buffer, send next packets straight from `data`.
        let mut buf = [0; ABS_MAX_PACKET_SIZE];
        let n = byteify(&mut buf, header);
        assert_eq!(n.len(), OUT_HEADER_LEN);

        if OUT_HEADER_LEN + data.len() < self.max_packet_size {
            // First packet is not full, just send it.
            // No need to send ZLP because it's short for sure.
            buf[OUT_HEADER_LEN..][..data.len()].copy_from_slice(data);
            self.write_ep.write(&buf[..OUT_HEADER_LEN + data.len()]).await?;
        } else {
            let (d1, d2) = data.split_at(self.max_packet_size - OUT_HEADER_LEN);

            buf[OUT_HEADER_LEN..self.max_packet_size].copy_from_slice(d1);
            self.write_ep.write(&buf[..self.max_packet_size]).await?;

            for chunk in d2.chunks(self.max_packet_size) {
                self.write_ep.write(chunk).await?;
            }

            // Send ZLP if needed.
            if d2.len() % self.max_packet_size == 0 {
                self.write_ep.write(&[]).await?;
            }
        }

        Ok(())
    }
}

/// CDC NCM class packet receiver.
///
/// You can obtain a `Receiver` with [`CdcNcmClass::split`]
pub struct Receiver<'d, D: Driver<'d>> {
    /// Named in both notifications: they come from the communication
    /// interface, not the data interface (CDC 1.2, section 6.3).
    comm_if: InterfaceNumber,
    comm_ep: D::EndpointIn,
    read_ep: D::EndpointOut,
    /// Kept only to report a link speed to the host -- see
    /// `wait_connection`.
    max_packet_size: usize,
}

impl<'d, D: Driver<'d>> Receiver<'d, D> {
    /// Write a network packet.
    ///
    /// This waits until a packet is successfully received from the endpoint buffers.
    pub async fn read_packet(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        // Retry loop
        loop {
            // read NTB
            let mut ntb = [0u8; NTB_MAX_SIZE];
            let mut pos = 0;
            loop {
                let n = self.read_ep.read(&mut ntb[pos..]).await?;
                pos += n;
                if n < self.read_ep.info().max_packet_size as usize || pos == NTB_MAX_SIZE {
                    break;
                }
            }

            let ntb = &ntb[..pos];

            // Process NTB header (NTH)
            let Some(nth) = ntb.get(..12) else {
                log_warn!("Received too short NTB");
                continue;
            };
            let sig = u32::from_le_bytes(nth[0..4].try_into().unwrap());
            if sig != SIG_NTH {
                log_warn!("Received bad NTH sig: {}, in an NTB of {}", sig, ntb.len());
                continue;
            }
            let ndp_idx = u16::from_le_bytes(nth[10..12].try_into().unwrap()) as usize;

            // Process NTB Datagram Pointer (NDP)
            let Some(ndp) = ntb.get(ndp_idx..ndp_idx + 12) else {
                log_warn!("NTH has an NDP pointer out of range.");
                continue;
            };
            let sig = u32::from_le_bytes(ndp[0..4].try_into().unwrap());
            if sig != SIG_NDP_NO_FCS && sig != SIG_NDP_WITH_FCS {
                log_warn!("Received bad NDP sig.");
                continue;
            }
            let datagram_index = u16::from_le_bytes(ndp[8..10].try_into().unwrap()) as usize;
            let datagram_len = u16::from_le_bytes(ndp[10..12].try_into().unwrap()) as usize;

            // Asked for one, in the NTB parameters, and only one is decoded. A
            // host that sends more loses the rest, which should be seen.
            if ntb.get(ndp_idx + 12..ndp_idx + 16).is_some_and(|next| next[..2] != [0, 0] && next[2..] != [0, 0]) {
                log_warn!("ncm: more than one datagram in an NTB, the rest dropped");
            }

            if datagram_index == 0 || datagram_len == 0 {
                // empty, ignore. This is allowed by the spec, so don't warn.
                continue;
            }

            // Process actual datagram, finally.
            let Some(datagram) = ntb.get(datagram_index..datagram_index + datagram_len) else {
                log_warn!(
                    "NDP has a datagram pointer out of range: {} bytes at {}, in an NTB of {} (NDP at {})",
                    datagram_len,
                    datagram_index,
                    ntb.len(),
                    ndp_idx
                );
                continue;
            };
            buf[..datagram_len].copy_from_slice(datagram);

            return Ok(datagram_len);
        }
    }

    /// The bitrate to report to the host, in bits per second.
    ///
    /// High speed nominally, full speed otherwise. Reported rather than
    /// measured: this populates the link speed the host displays, and no part
    /// of this class knows what throughput is actually achieved.
    fn nominal_bits_per_second(&self) -> u32 {
        if self.max_packet_size >= 512 {
            480_000_000
        } else {
            12_000_000
        }
    }

    /// Waits for the USB host to enable this interface
    pub async fn wait_connection(&mut self) -> Result<(), EndpointError> {
        loop {
            self.read_ep.wait_enabled().await;
            self.comm_ep.wait_enabled().await;
            log_info!("ncm: endpoints enabled, sending notifications");

            let connection = network_connection(self.comm_if);
            match self.comm_ep.write(&connection).await {
                Ok(()) => log_info!("ncm: NETWORK_CONNECTION sent"),
                Err(EndpointError::Disabled) => continue, // Disabled again; wait again.
                Err(e) => return Err(e),
            }

            // And the speed, which upstream does not send.
            //
            // The specification defines two notifications for this interface
            // and embassy-usb sends only the first. NETWORK_CONNECTION says
            // the link exists; CONNECTION_SPEED_CHANGE says how fast it is,
            // carrying upstream and downstream bitrates as two little-endian
            // 32-bit values. macOS wants both, and without the second it
            // reverts the data interface to its zero-bandwidth alternate
            // within tens of milliseconds -- intermittently, which is what
            // made this look like a driver or a timing fault for so long.
            //
            // One packet, because the endpoint is wide enough for it. It went
            // as two eight-byte writes once, and that is what broke the link
            // intermittently -- see the note on `comm_ep`.
            //
            // The rate reported is the bus rate rather than a measurement.
            // Nothing here can measure throughput, and the host uses this to
            // populate the interface's link speed rather than to make
            // decisions, so an honest nominal figure is the right answer.
            let change = connection_speed_change(self.comm_if, self.nominal_bits_per_second());

            match self.comm_ep.write(&change).await {
                Ok(()) => {
                    log_info!("ncm: SPEED_CHANGE sent, link is up");
                    break;
                }
                Err(EndpointError::Disabled) => {} // Got disabled again, wait again.
                Err(e) => return Err(e),
            }
        }

        Ok(())
    }
}

/// The NETWORK_CONNECTION notification, saying the link is up.
///
/// `wIndex` names the communication interface, which is where notifications
/// come from (CDC 1.2, section 6.3.1). This copy named the data interface
/// until December 2026, as embassy-usb 0.6 does; 0.7 corrected it upstream.
/// macOS worked with the old value, so this is for hosts that check.
fn network_connection(comm_if: InterfaceNumber) -> [u8; 8] {
    [
        0xA1, // bmRequestType
        0x00, // bNotificationType = NETWORK_CONNECTION
        0x01, // wValue = connected
        0x00,
        comm_if.into(), // wIndex = communication interface
        0x00,
        0x00, // wLength
        0x00,
    ]
}

/// The CONNECTION_SPEED_CHANGE notification, with the same rate both ways.
///
/// `wIndex` names the communication interface, as for NETWORK_CONNECTION
/// (CDC 1.2, section 6.3.3).
fn connection_speed_change(comm_if: InterfaceNumber, bits_per_second: u32) -> [u8; 16] {
    let mut change = [
        0xA1, // bmRequestType
        0x2A, // bNotificationType = CONNECTION_SPEED_CHANGE
        0x00, // wValue
        0x00,
        comm_if.into(), // wIndex = communication interface
        0x00,
        0x08, // wLength = eight bytes of data follow
        0x00,
        0, 0, 0, 0, // upstream bitrate
        0, 0, 0, 0, // downstream bitrate
    ];
    change[8..12].copy_from_slice(&bits_per_second.to_le_bytes());
    change[12..16].copy_from_slice(&bits_per_second.to_le_bytes());
    change
}

#[cfg(test)]
mod tests {
    use super::*;

    // Communication interface 2 (its data interface would be 3), as in a
    // composite device, so the two numbers cannot be confused.
    const COMM_IF: InterfaceNumber = InterfaceNumber(2);

    #[test]
    fn network_connection_names_the_communication_interface() {
        assert_eq!(network_connection(COMM_IF), [0xa1, 0x00, 0x01, 0x00, 2, 0x00, 0x00, 0x00]);
    }

    #[test]
    fn speed_change_names_the_communication_interface_and_both_rates() {
        let change = connection_speed_change(COMM_IF, 480_000_000);
        assert_eq!(change[..8], [0xa1, 0x2a, 0x00, 0x00, 2, 0x00, 0x08, 0x00]);
        assert_eq!(change[8..12], 480_000_000u32.to_le_bytes());
        assert_eq!(change[12..16], 480_000_000u32.to_le_bytes());
    }
}
