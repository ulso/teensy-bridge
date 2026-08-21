//! Parsing of USB configuration descriptors.
//!
//! A configuration descriptor is a flat run of variable-length descriptors:
//! the configuration, then interfaces, each followed by its class-specific
//! descriptors and endpoints. Finding an endpoint means walking that run and
//! tracking which interface is currently in scope.
//!
//! This is pure byte handling, so it is covered by host tests against real
//! descriptor dumps rather than by plugging hardware in.

/// Descriptor type codes that appear inside a configuration.
pub mod descriptor {
    pub const CONFIGURATION: u8 = 2;
    pub const INTERFACE: u8 = 4;
    pub const ENDPOINT: u8 = 5;
}

/// USB class codes this bridge cares about.
pub mod class {
    /// Communications and CDC Control.
    pub const CDC_CONTROL: u8 = 0x02;
    /// CDC Data.
    pub const CDC_DATA: u8 = 0x0a;
    /// Human interface device. A FUNcube Dongle Pro+ presents its tuner this
    /// way, on interrupt endpoints rather than through endpoint zero.
    pub const HID: u8 = 0x03;
    /// Vendor specific. The RTL2832U presents this.
    pub const VENDOR: u8 = 0xff;
}

/// Endpoint transfer types, from `bmAttributes`.
pub mod transfer_type {
    pub const CONTROL: u8 = 0;
    pub const ISOCHRONOUS: u8 = 1;
    pub const BULK: u8 = 2;
    pub const INTERRUPT: u8 = 3;
}

/// One endpoint found in a configuration descriptor.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct EndpointDescriptor {
    /// Including the direction bit, as it appears on the wire.
    pub address: u8,
    pub attributes: u8,
    pub max_packet_size: u16,
    pub interval: u8,
}

impl EndpointDescriptor {
    /// Endpoint number, without the direction bit.
    pub fn number(self) -> u8 {
        self.address & 0x0f
    }

    /// Whether data flows device-to-host.
    pub fn is_in(self) -> bool {
        self.address & 0x80 != 0
    }

    pub fn transfer_type(self) -> u8 {
        self.attributes & 0b11
    }

    pub fn is_bulk(self) -> bool {
        self.transfer_type() == transfer_type::BULK
    }

    pub fn is_interrupt(self) -> bool {
        self.transfer_type() == transfer_type::INTERRUPT
    }

    pub fn is_isochronous(self) -> bool {
        self.transfer_type() == transfer_type::ISOCHRONOUS
    }
}

/// The endpoints of one interface.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct InterfaceInfo {
    pub number: u8,
    pub alternate: u8,
    pub class: u8,
    pub subclass: u8,
    pub protocol: u8,
    pub bulk_in: Option<EndpointDescriptor>,
    pub bulk_out: Option<EndpointDescriptor>,
    pub interrupt_in: Option<EndpointDescriptor>,
    /// Interrupt OUT, needed by devices that take commands on the periodic
    /// schedule rather than through endpoint zero. A FUNcube Dongle Pro+ is
    /// one: it refuses HID reports on the control pipe entirely.
    pub interrupt_out: Option<EndpointDescriptor>,
}

/// What a parsed configuration offers.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ConfigurationInfo {
    /// `bConfigurationValue`, which is what SET_CONFIGURATION takes. It is not
    /// necessarily the configuration's index.
    pub value: u8,
    pub total_length: u16,
    pub num_interfaces: u8,
    /// The interface carrying bulk data, if one was found.
    pub data_interface: Option<InterfaceInfo>,
    /// The first HID interface, if any.
    ///
    /// Kept separately from `data_interface` because they are usually not the
    /// same interface: on a FUNcube the streaming and control functions are
    /// distinct, and selecting one by class would lose the other.
    pub hid_interface: Option<InterfaceInfo>,
    /// The isochronous IN endpoint that carries streamed samples, with the
    /// interface and alternate it belongs to.
    ///
    /// The alternate matters as much as the endpoint. An audio streaming
    /// interface advertises alternate 0 with no endpoints at all, so the
    /// endpoint alone is not enough to use it -- a host that selects the
    /// wrong alternate gets a device that is configured, reports no error,
    /// and never sends a sample.
    pub iso_in: Option<IsoEndpoint>,
}

/// An isochronous IN endpoint and where it lives.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct IsoEndpoint {
    pub interface: u8,
    pub alternate: u8,
    pub endpoint: EndpointDescriptor,
}

/// Walks a descriptor run, yielding `(type, body)` for each entry.
///
/// Stops at the first malformed length rather than looping forever, which is
/// the failure mode that matters when a device returns garbage.
pub struct DescriptorIter<'a> {
    data: &'a [u8],
    offset: usize,
}

impl<'a> DescriptorIter<'a> {
    pub fn new(data: &'a [u8]) -> Self {
        Self { data, offset: 0 }
    }
}

impl<'a> Iterator for DescriptorIter<'a> {
    type Item = (u8, &'a [u8]);

    fn next(&mut self) -> Option<Self::Item> {
        // Need at least bLength and bDescriptorType.
        if self.offset + 2 > self.data.len() {
            return None;
        }

        let length = self.data[self.offset] as usize;
        let kind = self.data[self.offset + 1];

        // A zero or oversized length would either spin forever or read past
        // the end; treat both as the end of the run.
        if length < 2 || self.offset + length > self.data.len() {
            return None;
        }

        let body = &self.data[self.offset..self.offset + length];
        self.offset += length;
        Some((kind, body))
    }
}

/// Parses a full configuration descriptor.
///
/// `prefer_class` selects which interface to report as the data interface; the
/// first interface of that class carrying bulk endpoints wins. Passing `None`
/// takes the first interface with bulk endpoints regardless of class, which is
/// what vendor-specific devices like the RTL2832U need.
pub fn parse_configuration(data: &[u8], prefer_class: Option<u8>) -> Option<ConfigurationInfo> {
    if data.len() < 9 || data[1] != descriptor::CONFIGURATION {
        return None;
    }

    let mut info = ConfigurationInfo {
        total_length: u16::from_le_bytes([data[2], data[3]]),
        num_interfaces: data[4],
        value: data[5],
        data_interface: None,
        hid_interface: None,
        iso_in: None,
    };

    let mut current: Option<InterfaceInfo> = None;
    let mut best: Option<InterfaceInfo> = None;
    let mut hid: Option<InterfaceInfo> = None;

    for (kind, body) in DescriptorIter::new(data) {
        match kind {
            descriptor::INTERFACE if body.len() >= 9 => {
                // Finish the previous interface before starting a new one.
                consider(&mut best, current.take(), prefer_class);
                current = Some(InterfaceInfo {
                    number: body[2],
                    alternate: body[3],
                    class: body[5],
                    subclass: body[6],
                    protocol: body[7],
                    bulk_in: None,
                    bulk_out: None,
                    interrupt_in: None,
                    interrupt_out: None,
                });
            }
            descriptor::ENDPOINT if body.len() >= 7 => {
                if let Some(iface) = current.as_mut() {
                    let ep = EndpointDescriptor {
                        address: body[2],
                        attributes: body[3],
                        max_packet_size: u16::from_le_bytes([body[4], body[5]]),
                        interval: body[6],
                    };
                    if ep.is_bulk() {
                        if ep.is_in() {
                            iface.bulk_in.get_or_insert(ep);
                        } else {
                            iface.bulk_out.get_or_insert(ep);
                        }
                    } else if ep.is_isochronous() && ep.is_in() {
                        // Recorded straight into the configuration rather than
                        // the interface, because the useful fact is which
                        // alternate to select, and the alternate is a property
                        // of the interface descriptor this endpoint follows.
                        if info.iso_in.is_none() && iface.alternate != 0 {
                            info.iso_in = Some(IsoEndpoint {
                                interface: iface.number,
                                alternate: iface.alternate,
                                endpoint: ep,
                            });
                        }
                    } else if ep.is_interrupt() {
                        if ep.is_in() {
                            iface.interrupt_in.get_or_insert(ep);
                        } else {
                            iface.interrupt_out.get_or_insert(ep);
                        }
                    }
                }
            }
            _ => {}
        }
    }

    consider_hid(&mut hid, current);
    consider(&mut best, current, prefer_class);
    info.data_interface = best;
    info.hid_interface = hid;
    Some(info)
}

/// Keeps `candidate` if it is a better data interface than what we have.
/// Keeps the first HID interface that has an interrupt endpoint.
///
/// Class 3 with no interrupt endpoint is a device that expects to be driven
/// through endpoint zero, which needs no periodic schedule and no queue heads
/// here.
fn consider_hid(best: &mut Option<InterfaceInfo>, candidate: Option<InterfaceInfo>) {
    let Some(candidate) = candidate else { return };
    if candidate.class != class::HID || candidate.alternate != 0 {
        return;
    }
    if candidate.interrupt_in.is_none() && candidate.interrupt_out.is_none() {
        return;
    }
    if best.is_none() {
        *best = Some(candidate);
    }
}

fn consider(best: &mut Option<InterfaceInfo>, candidate: Option<InterfaceInfo>, prefer: Option<u8>) {
    let Some(candidate) = candidate else { return };

    // Only interfaces that can actually move bulk data are eligible.
    if candidate.bulk_in.is_none() && candidate.bulk_out.is_none() {
        return;
    }
    // Alternate settings other than 0 need an explicit SET_INTERFACE, which
    // this driver does not issue yet.
    if candidate.alternate != 0 {
        return;
    }
    if let Some(class) = prefer {
        if candidate.class != class {
            return;
        }
    }
    if best.is_none() {
        *best = Some(candidate);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A real CDC-ACM configuration: control interface with an interrupt
    /// endpoint and CDC functional descriptors, then a data interface with two
    /// bulk endpoints.
    const CDC_ACM_CONFIG: &[u8] = &[
        // Configuration: 67 bytes total, 2 interfaces, value 1
        0x09, 0x02, 0x43, 0x00, 0x02, 0x01, 0x00, 0xc0, 0x32,
        // Interface 0, alt 0, class 02/02/01 (CDC control)
        0x09, 0x04, 0x00, 0x00, 0x01, 0x02, 0x02, 0x01, 0x00,
        // CDC header functional
        0x05, 0x24, 0x00, 0x10, 0x01,
        // CDC call management
        0x05, 0x24, 0x01, 0x00, 0x01,
        // CDC ACM functional
        0x04, 0x24, 0x02, 0x02,
        // CDC union
        0x05, 0x24, 0x06, 0x00, 0x01,
        // Endpoint 0x82, interrupt, 8 bytes, interval 255
        0x07, 0x05, 0x82, 0x03, 0x08, 0x00, 0xff,
        // Interface 1, alt 0, class 0a/00/00 (CDC data)
        0x09, 0x04, 0x01, 0x00, 0x02, 0x0a, 0x00, 0x00, 0x00,
        // Endpoint 0x01, bulk out, 64 bytes
        0x07, 0x05, 0x01, 0x02, 0x40, 0x00, 0x00,
        // Endpoint 0x81, bulk in, 64 bytes
        0x07, 0x05, 0x81, 0x02, 0x40, 0x00, 0x00,
    ];

    /// An RTL-SDR style vendor-specific interface with one bulk IN endpoint.
    const RTL_SDR_CONFIG: &[u8] = &[
        0x09, 0x02, 0x20, 0x00, 0x01, 0x01, 0x00, 0x80, 0xfa,
        // Interface 0, alt 0, class ff/ff/ff
        0x09, 0x04, 0x00, 0x00, 0x01, 0xff, 0xff, 0xff, 0x02,
        // Endpoint 0x81, bulk in, 512 bytes (high speed)
        0x07, 0x05, 0x81, 0x02, 0x00, 0x02, 0x00,
    ];

    #[test]
    fn parses_a_cdc_acm_configuration() {
        let config = parse_configuration(CDC_ACM_CONFIG, Some(class::CDC_DATA)).unwrap();

        assert_eq!(config.value, 1);
        assert_eq!(config.total_length, 0x43);
        assert_eq!(config.num_interfaces, 2);

        let data = config.data_interface.expect("data interface");
        assert_eq!(data.number, 1);
        assert_eq!(data.class, class::CDC_DATA);

        let bulk_in = data.bulk_in.expect("bulk in");
        assert_eq!(bulk_in.address, 0x81);
        assert_eq!(bulk_in.number(), 1);
        assert!(bulk_in.is_in());
        assert!(bulk_in.is_bulk());
        assert_eq!(bulk_in.max_packet_size, 64);

        let bulk_out = data.bulk_out.expect("bulk out");
        assert_eq!(bulk_out.address, 0x01);
        assert!(!bulk_out.is_in());
        assert_eq!(bulk_out.max_packet_size, 64);
    }

    #[test]
    fn the_interrupt_endpoint_is_not_mistaken_for_bulk() {
        // Endpoint 0x82 on the control interface is interrupt, not bulk. If
        // the parser confused the two it would try to stream data over it.
        let config = parse_configuration(CDC_ACM_CONFIG, None).unwrap();
        let data = config.data_interface.unwrap();
        assert_eq!(data.number, 1, "must pick the data interface, not control");
        assert!(data.interrupt_in.is_none());
    }

    #[test]
    fn endpoints_are_attributed_to_the_interface_that_precedes_them() {
        // The whole point of the walk: endpoints belong to whichever interface
        // descriptor last appeared, not to the configuration.
        let config = parse_configuration(CDC_ACM_CONFIG, Some(class::CDC_CONTROL));
        // The control interface has only an interrupt endpoint, so it is not
        // eligible as a data interface.
        assert!(config.unwrap().data_interface.is_none());
    }

    #[test]
    fn parses_a_vendor_specific_configuration() {
        let config = parse_configuration(RTL_SDR_CONFIG, None).unwrap();
        let data = config.data_interface.expect("data interface");

        assert_eq!(data.class, class::VENDOR);
        let bulk_in = data.bulk_in.expect("bulk in");
        assert_eq!(bulk_in.address, 0x81);
        assert_eq!(bulk_in.max_packet_size, 512);
        assert!(data.bulk_out.is_none());
    }

    #[test]
    fn class_preference_filters_interfaces() {
        // Asking for CDC data on an RTL-SDR must find nothing rather than
        // returning the vendor interface by accident.
        let config = parse_configuration(RTL_SDR_CONFIG, Some(class::CDC_DATA)).unwrap();
        assert!(config.data_interface.is_none());
    }

    #[test]
    fn line_coding_is_seven_bytes_little_endian() {
        let coding = crate::cdc_acm::line_coding(115_200, 0, 0, 8);
        // 115200 = 0x0001C200
        assert_eq!(coding, [0x00, 0xc2, 0x01, 0x00, 0, 0, 8]);
    }

    #[test]
    fn rejects_a_non_configuration_descriptor() {
        // A device descriptor, not a configuration.
        let device = [0x12, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40, 0x00];
        assert!(parse_configuration(&device, None).is_none());
        assert!(parse_configuration(&[], None).is_none());
        assert!(parse_configuration(&[0x09, 0x02], None).is_none());
    }

    #[test]
    fn a_zero_length_descriptor_terminates_instead_of_looping() {
        // A device returning a zero bLength would otherwise spin forever.
        let mut data = CDC_ACM_CONFIG.to_vec();
        data[9] = 0;
        let count = DescriptorIter::new(&data).count();
        assert_eq!(count, 1, "stops at the malformed entry");
    }

    #[test]
    fn a_truncated_descriptor_does_not_read_past_the_end() {
        // Short reads are normal: the host asks for 9 bytes first, then the
        // full length. The parser must cope with the truncated form.
        let truncated = &CDC_ACM_CONFIG[..20];
        let config = parse_configuration(truncated, None).unwrap();
        assert_eq!(config.total_length, 0x43, "header still parses");
        assert!(config.data_interface.is_none(), "no endpoints seen yet");
    }

    #[test]
    fn alternate_settings_are_skipped() {
        // Alt settings need SET_INTERFACE, which this driver does not send, so
        // selecting one would leave the endpoints unusable.
        let mut data = CDC_ACM_CONFIG.to_vec();
        // Mark the data interface as alternate setting 1.
        let iface_offset = 9 + 9 + 5 + 5 + 4 + 5 + 7;
        assert_eq!(data[iface_offset + 1], descriptor::INTERFACE);
        data[iface_offset + 3] = 1;

        let config = parse_configuration(&data, None).unwrap();
        assert!(config.data_interface.is_none());
    }
}
