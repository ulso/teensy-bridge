//! The FUNcube Dongle Pro+ HID control protocol.
//!
//! Building and parsing only -- no I/O. The dongle is driven by 64-byte HID
//! reports over a pair of interrupt endpoints, and every exchange is a single
//! command report answered by a single response report.
//!
//! # Why this is a crate rather than a few lines in the firmware
//!
//! The protocol is small, and that is exactly the danger: an off-by-one in a
//! byte offset produces a frequency that looks entirely reasonable. Reading
//! from offset 1 instead of 2 turns 144.800 MHz into something that is still a
//! valid number, still in band, and wrong. Failures of that shape do not
//! announce themselves on hardware, so the parsing lives here where it can be
//! tested against known-good byte patterns on a machine that can run tests.

#![cfg_attr(not(test), no_std)]

#[cfg(test)]
extern crate alloc;

/// Every report in both directions is exactly this long.
pub const REPORT_LEN: usize = 64;

/// Command bytes, as used by the reference `qthid`/`fcd` host software.
pub mod command {
    /// Answers with an identifying string; also reveals whether the dongle is
    /// in bootloader or application mode.
    pub const BL_QUERY: u8 = 1;
    pub const SET_FREQ_KHZ: u8 = 100;
    pub const SET_FREQ_HZ: u8 = 101;
    pub const GET_FREQ_HZ: u8 = 102;
    pub const SET_LNA_GAIN: u8 = 110;
    pub const SET_RF_FILTER: u8 = 113;
    pub const SET_MIXER_GAIN: u8 = 114;
    pub const SET_IF_GAIN: u8 = 115;
    pub const SET_BIAS_TEE: u8 = 126;
    pub const GET_LNA_GAIN: u8 = 150;
    pub const GET_RF_FILTER: u8 = 153;
    pub const GET_MIXER_GAIN: u8 = 154;
    pub const GET_IF_GAIN: u8 = 155;
    pub const GET_BIAS_TEE: u8 = 166;
}

/// A response that could not be believed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Fewer bytes than the field being read needs.
    TooShort,
    /// The response echoed a different command than the one sent. Reports are
    /// one-for-one, so this means a reply has been mismatched with a request
    /// -- treating it as valid would attribute one command's data to another.
    Mismatched { expected: u8, found: u8 },
    /// The dongle echoed the command but did not report success.
    Rejected,
    /// The version string was not valid UTF-8.
    NotText,
}

/// Builds a command report with no payload.
pub fn query(command: u8) -> [u8; REPORT_LEN] {
    let mut report = [0u8; REPORT_LEN];
    report[0] = command;
    report
}

/// Builds a `SET_FREQ_HZ` report.
///
/// Hertz rather than kilohertz: the dongle accepts both, but the kilohertz
/// command cannot express an offset finer than 1 kHz, which is coarse next to
/// an SSB signal a few hundred hertz wide.
pub fn set_frequency_hz(hz: u32) -> [u8; REPORT_LEN] {
    let mut report = query(command::SET_FREQ_HZ);
    report[1..5].copy_from_slice(&hz.to_le_bytes());
    report
}

/// Builds a one-byte parameter report, such as a gain setting.
pub fn set_u8(command: u8, value: u8) -> [u8; REPORT_LEN] {
    let mut report = query(command);
    report[1] = value;
    report
}

/// Checks that a response belongs to `command` and reports success.
///
/// Byte 0 echoes the command and byte 1 is the status, where 1 means success.
pub fn check(response: &[u8], command: u8) -> Result<&[u8], Error> {
    if response.len() < 2 {
        return Err(Error::TooShort);
    }
    if response[0] != command {
        return Err(Error::Mismatched {
            expected: command,
            found: response[0],
        });
    }
    if response[1] != 1 {
        return Err(Error::Rejected);
    }
    Ok(&response[2..])
}

/// Parses the payload of a `GET_FREQ_HZ` response.
pub fn frequency_hz(response: &[u8]) -> Result<u32, Error> {
    let payload = check(response, command::GET_FREQ_HZ)?;
    if payload.len() < 4 {
        return Err(Error::TooShort);
    }
    Ok(u32::from_le_bytes([
        payload[0], payload[1], payload[2], payload[3],
    ]))
}

/// Parses the payload of a one-byte getter, such as `GET_IF_GAIN`.
pub fn value_u8(response: &[u8], command: u8) -> Result<u8, Error> {
    let payload = check(response, command)?;
    payload.first().copied().ok_or(Error::TooShort)
}

/// Parses the identifying string from a `BL_QUERY` response.
///
/// The string is NUL-padded to the end of the report, so the trailing zeros
/// are trimmed rather than returned as part of the text.
pub fn version(response: &[u8]) -> Result<&str, Error> {
    let payload = check(response, command::BL_QUERY)?;
    let end = payload.iter().position(|&b| b == 0).unwrap_or(payload.len());
    core::str::from_utf8(&payload[..end]).map_err(|_| Error::NotText)
}

/// True when the identifying string says the dongle is running its
/// application rather than sitting in the bootloader.
///
/// A dongle in bootloader mode answers `BL_QUERY` perfectly well and ignores
/// every tuning command, so "it responded" is not the same as "it is ready".
pub fn is_application(version: &str) -> bool {
    version.starts_with("FCDAPP")
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Builds a response the way the dongle does: command echo, status, then
    /// payload, NUL-padded to the full report length.
    fn response(command: u8, status: u8, payload: &[u8]) -> [u8; REPORT_LEN] {
        let mut report = [0u8; REPORT_LEN];
        report[0] = command;
        report[1] = status;
        report[2..2 + payload.len()].copy_from_slice(payload);
        report
    }

    #[test]
    fn set_frequency_puts_hertz_little_endian_after_the_command() {
        let report = set_frequency_hz(144_800_000);
        assert_eq!(report[0], command::SET_FREQ_HZ);
        assert_eq!(&report[1..5], &144_800_000u32.to_le_bytes());
        // Everything after the payload stays zero.
        assert!(report[5..].iter().all(|&b| b == 0));
    }

    #[test]
    fn frequency_round_trips_through_a_response() {
        for hz in [150_000u32, 144_800_000, 437_500_000, 1_900_000_000] {
            let reply = response(command::GET_FREQ_HZ, 1, &hz.to_le_bytes());
            assert_eq!(frequency_hz(&reply), Ok(hz));
        }
    }

    /// The offset error this crate exists to catch. Reading the frequency one
    /// byte early yields a number that is wrong but entirely plausible, so the
    /// test asserts the exact value rather than merely that parsing succeeded.
    #[test]
    fn frequency_is_read_after_the_status_byte_not_from_it() {
        let reply = response(command::GET_FREQ_HZ, 1, &144_800_000u32.to_le_bytes());
        assert_eq!(frequency_hz(&reply), Ok(144_800_000));
        // Had the payload been read from offset 1, the status byte would have
        // become the low byte and this is what would have come back.
        let shifted = u32::from_le_bytes([1, reply[2], reply[3], reply[4]]);
        assert_ne!(shifted, 144_800_000);
    }

    #[test]
    fn a_response_to_a_different_command_is_refused() {
        let reply = response(command::GET_IF_GAIN, 1, &[20]);
        assert_eq!(
            frequency_hz(&reply),
            Err(Error::Mismatched {
                expected: command::GET_FREQ_HZ,
                found: command::GET_IF_GAIN,
            })
        );
    }

    #[test]
    fn a_zero_status_is_a_rejection_even_with_a_valid_payload() {
        let reply = response(command::GET_FREQ_HZ, 0, &144_800_000u32.to_le_bytes());
        assert_eq!(frequency_hz(&reply), Err(Error::Rejected));
    }

    #[test]
    fn truncated_responses_do_not_parse() {
        assert_eq!(frequency_hz(&[]), Err(Error::TooShort));
        assert_eq!(frequency_hz(&[command::GET_FREQ_HZ]), Err(Error::TooShort));
        // Echo and status present, payload missing.
        assert_eq!(
            frequency_hz(&[command::GET_FREQ_HZ, 1, 0, 0]),
            Err(Error::TooShort)
        );
    }

    #[test]
    fn version_stops_at_the_padding() {
        let reply = response(command::BL_QUERY, 1, b"FCDAPP 20.10");
        assert_eq!(version(&reply), Ok("FCDAPP 20.10"));
        assert!(is_application(version(&reply).unwrap()));
    }

    #[test]
    fn a_bootloader_is_not_an_application() {
        let reply = response(command::BL_QUERY, 1, b"FCDBL");
        assert_eq!(version(&reply), Ok("FCDBL"));
        assert!(!is_application(version(&reply).unwrap()));
    }

    #[test]
    fn single_byte_getters_read_the_first_payload_byte() {
        let reply = response(command::GET_IF_GAIN, 1, &[42, 99, 99]);
        assert_eq!(value_u8(&reply, command::GET_IF_GAIN), Ok(42));
    }

    #[test]
    fn set_u8_places_the_value_immediately_after_the_command() {
        let report = set_u8(command::SET_IF_GAIN, 30);
        assert_eq!(report[0], command::SET_IF_GAIN);
        assert_eq!(report[1], 30);
    }
}

/// The isochronous IN endpoint that carries I/Q samples.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StreamEndpoint {
    pub interface: u8,
    pub alternate: u8,
    pub address: u8,
    pub max_packet_size: u16,
    /// Frames between transfers. One means every frame.
    pub interval: u8,
}

/// Finds the audio-streaming alternate that actually carries data.
///
/// A UAC interface advertises a zero-bandwidth alternate 0 with no endpoints
/// alongside the real one; selecting the wrong alternate yields a device that
/// is configured, reports no error, and never sends a sample. The search is
/// therefore for an audio-streaming alternate *with* an isochronous IN
/// endpoint, not merely for the interface.
pub fn find_streaming_endpoint(configuration: &[u8]) -> Option<StreamEndpoint> {
    const DESC_INTERFACE: u8 = 0x04;
    const DESC_ENDPOINT: u8 = 0x05;
    const CLASS_AUDIO: u8 = 0x01;
    const SUBCLASS_AUDIO_STREAMING: u8 = 0x02;
    const TRANSFER_ISOCHRONOUS: u8 = 0x01;
    const DIRECTION_IN: u8 = 0x80;

    let mut current: Option<(u8, u8)> = None;
    let mut offset = 0usize;
    while offset + 2 <= configuration.len() {
        let length = configuration[offset] as usize;
        if length < 2 || offset + length > configuration.len() {
            break;
        }
        match configuration[offset + 1] {
            DESC_INTERFACE if length >= 9 => {
                let class = configuration[offset + 5];
                let sub_class = configuration[offset + 6];
                current = (class == CLASS_AUDIO && sub_class == SUBCLASS_AUDIO_STREAMING)
                    .then(|| (configuration[offset + 2], configuration[offset + 3]));
            }
            DESC_ENDPOINT if length >= 7 => {
                if let Some((interface, alternate)) = current {
                    let address = configuration[offset + 2];
                    let attributes = configuration[offset + 3];
                    if address & DIRECTION_IN != 0
                        && attributes & 0x03 == TRANSFER_ISOCHRONOUS
                    {
                        let size = u16::from_le_bytes([
                            configuration[offset + 4],
                            configuration[offset + 5],
                        ]) & 0x07ff;
                        if size > 0 {
                            return Some(StreamEndpoint {
                                interface,
                                alternate,
                                address,
                                max_packet_size: size,
                                interval: configuration[offset + 6].max(1),
                            });
                        }
                    }
                }
            }
            _ => {}
        }
        offset += length;
    }
    None
}

/// Builds the `SET_INTERFACE` setup packet that selects a streaming alternate.
pub fn set_interface_setup(interface: u8, alternate: u8) -> [u8; 8] {
    // bmRequestType 0x01 (host-to-device, standard, interface),
    // bRequest 0x0b (SET_INTERFACE), wValue = alternate, wIndex = interface.
    [0x01, 0x0b, alternate, 0, interface, 0, 0, 0]
}

#[cfg(test)]
mod stream_tests {
    use super::*;

    /// The FUNcube's own layout, as read from the dongle over USB: audio
    /// control, a zero-bandwidth streaming alternate, the real streaming
    /// alternate with a 792-byte isochronous IN endpoint, then HID.
    fn funcube_configuration() -> alloc::vec::Vec<u8> {
        let mut bytes = alloc::vec::Vec::new();
        // Interface 0 alt 0: audio control.
        bytes.extend_from_slice(&[9, 0x04, 0, 0, 0, 0x01, 0x01, 0x00, 0]);
        // Interface 1 alt 0: streaming, zero bandwidth, no endpoints.
        bytes.extend_from_slice(&[9, 0x04, 1, 0, 0, 0x01, 0x02, 0x00, 0]);
        // Interface 1 alt 1: streaming with the isochronous IN endpoint.
        bytes.extend_from_slice(&[9, 0x04, 1, 1, 1, 0x01, 0x02, 0x00, 0]);
        bytes.extend_from_slice(&[9, 0x05, 0x81, 0x01, 0x18, 0x03, 1, 0, 0]);
        // Interface 2: HID, two interrupt endpoints.
        bytes.extend_from_slice(&[9, 0x04, 2, 0, 2, 0x03, 0x00, 0x00, 0]);
        bytes.extend_from_slice(&[7, 0x05, 0x83, 0x03, 0x40, 0x00, 1]);
        bytes.extend_from_slice(&[7, 0x05, 0x04, 0x03, 0x40, 0x00, 1]);
        bytes
    }

    #[test]
    fn finds_the_funcube_streaming_endpoint() {
        let found = find_streaming_endpoint(&funcube_configuration()).unwrap();
        assert_eq!(
            found,
            StreamEndpoint {
                interface: 1,
                // Alternate 1, not the zero-bandwidth alternate 0.
                alternate: 1,
                address: 0x81,
                // 0x0318 == 792, the figure the dongle actually asks for.
                max_packet_size: 792,
                interval: 1,
            }
        );
    }

    #[test]
    fn the_zero_bandwidth_alternate_is_not_chosen() {
        let found = find_streaming_endpoint(&funcube_configuration()).unwrap();
        assert_ne!(found.alternate, 0);
    }

    /// The HID interrupt endpoints must not be mistaken for the stream: they
    /// are IN endpoints on a later interface, and matching on direction alone
    /// would pick one of them.
    #[test]
    fn hid_interrupt_endpoints_are_not_mistaken_for_the_stream() {
        let found = find_streaming_endpoint(&funcube_configuration()).unwrap();
        assert_eq!(found.address, 0x81);
        assert_eq!(found.max_packet_size, 792);
    }

    #[test]
    fn a_configuration_without_streaming_yields_nothing() {
        // HID only.
        let bytes = [
            9, 0x04, 0, 0, 1, 0x03, 0x00, 0x00, 0, //
            7, 0x05, 0x81, 0x03, 0x40, 0x00, 1,
        ];
        assert_eq!(find_streaming_endpoint(&bytes), None);
    }

    #[test]
    fn a_truncated_descriptor_does_not_loop_forever() {
        // A zero length would never advance the walk.
        assert_eq!(find_streaming_endpoint(&[0, 0x04, 1, 1]), None);
        // A descriptor claiming to run past the buffer.
        assert_eq!(find_streaming_endpoint(&[40, 0x04, 1, 1, 1]), None);
    }

    #[test]
    fn set_interface_targets_the_alternate_and_interface() {
        let setup = set_interface_setup(1, 1);
        assert_eq!(setup[0], 0x01);
        assert_eq!(setup[1], 0x0b);
        assert_eq!(setup[2], 1, "wValue carries the alternate");
        assert_eq!(setup[4], 1, "wIndex carries the interface");
    }
}
