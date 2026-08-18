//! The `rtl_tcp` wire protocol.
//!
//! An SDR application connects, receives a twelve-byte greeting describing the
//! dongle, and then reads raw interleaved 8-bit I/Q for as long as it stays
//! connected. In the other direction it sends fixed five-byte commands.
//!
//! Everything is big-endian, and the command is *packed* -- one byte of opcode
//! followed immediately by a four-byte parameter, with no alignment padding.
//! A struct-shaped reader that assumes natural alignment reads the parameter
//! three bytes late and silently mistunes.

/// Greeting sent on connect.
pub const MAGIC: [u8; 4] = *b"RTL0";

/// Length of the greeting: magic, tuner type, gain count.
pub const GREETING_LEN: usize = 12;

/// Length of one command.
pub const COMMAND_LEN: usize = 5;

/// Tuner identifiers, as librtlsdr numbers them.
pub mod tuner_type {
    pub const UNKNOWN: u32 = 0;
    pub const E4000: u32 = 1;
    pub const FC0012: u32 = 2;
    pub const FC0013: u32 = 3;
    pub const FC2580: u32 = 4;
    pub const R820T: u32 = 5;
    pub const R828D: u32 = 6;
}

/// Builds the greeting.
///
/// `gain_count` is how many entries the client should expect from the gain
/// list; a client uses it to size its own gain menu.
pub fn greeting(tuner: u32, gain_count: u32) -> [u8; GREETING_LEN] {
    let mut out = [0u8; GREETING_LEN];
    out[0..4].copy_from_slice(&MAGIC);
    out[4..8].copy_from_slice(&tuner.to_be_bytes());
    out[8..12].copy_from_slice(&gain_count.to_be_bytes());
    out
}

/// A command from the client.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Command {
    SetCenterFreq(u32),
    SetSampleRate(u32),
    /// True selects manual gain, false the tuner's own AGC.
    SetGainMode(bool),
    /// Tenths of a dB.
    SetGain(i32),
    /// Parts per million.
    SetFreqCorrection(i32),
    SetIfGain { stage: u16, gain: i16 },
    SetTestMode(bool),
    SetAgcMode(bool),
    SetDirectSampling(u32),
    SetOffsetTuning(bool),
    SetRtlXtal(u32),
    SetTunerXtal(u32),
    SetGainByIndex(u32),
    SetBiasTee(bool),
    /// Recognised as well-formed but not acted on.
    Unknown { opcode: u8, param: u32 },
}

/// Parses one command.
///
/// Returns `None` only if `bytes` is too short; every opcode is accepted, with
/// unrecognised ones reported as [`Command::Unknown`]. Dropping the connection
/// over an unknown opcode would be wrong -- clients send commands this build
/// does not implement, and the stream should carry on regardless.
pub fn parse_command(bytes: &[u8]) -> Option<Command> {
    if bytes.len() < COMMAND_LEN {
        return None;
    }
    let opcode = bytes[0];
    let param = u32::from_be_bytes([bytes[1], bytes[2], bytes[3], bytes[4]]);

    Some(match opcode {
        0x01 => Command::SetCenterFreq(param),
        0x02 => Command::SetSampleRate(param),
        0x03 => Command::SetGainMode(param != 0),
        0x04 => Command::SetGain(param as i32),
        0x05 => Command::SetFreqCorrection(param as i32),
        0x06 => Command::SetIfGain {
            stage: (param >> 16) as u16,
            gain: (param & 0xffff) as i16,
        },
        0x07 => Command::SetTestMode(param != 0),
        0x08 => Command::SetAgcMode(param != 0),
        0x09 => Command::SetDirectSampling(param),
        0x0a => Command::SetOffsetTuning(param != 0),
        0x0b => Command::SetRtlXtal(param),
        0x0c => Command::SetTunerXtal(param),
        0x0d => Command::SetGainByIndex(param),
        0x0e => Command::SetBiasTee(param != 0),
        _ => Command::Unknown { opcode, param },
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn greeting_is_magic_then_two_big_endian_words() {
        let g = greeting(tuner_type::R828D, 29);
        assert_eq!(&g[0..4], b"RTL0");
        assert_eq!(&g[4..8], &[0, 0, 0, 6], "R828D is tuner type 6");
        assert_eq!(&g[8..12], &[0, 0, 0, 29]);
        assert_eq!(g.len(), GREETING_LEN);
    }

    #[test]
    fn commands_are_packed_not_aligned() {
        // The parameter starts at byte 1, not byte 4. Reading it as an aligned
        // struct field takes three bytes of the next command and tunes to
        // something wildly wrong.
        let bytes = [0x01, 0x06, 0x8e, 0x77, 0x80]; // 110_000_000
        assert_eq!(parse_command(&bytes), Some(Command::SetCenterFreq(110_000_000)));
    }

    #[test]
    fn frequency_and_rate_round_trip() {
        let mut bytes = [0u8; COMMAND_LEN];
        bytes[0] = 0x01;
        bytes[1..].copy_from_slice(&1_090_000_000u32.to_be_bytes());
        assert_eq!(parse_command(&bytes), Some(Command::SetCenterFreq(1_090_000_000)));

        bytes[0] = 0x02;
        bytes[1..].copy_from_slice(&2_400_000u32.to_be_bytes());
        assert_eq!(parse_command(&bytes), Some(Command::SetSampleRate(2_400_000)));
    }

    #[test]
    fn negative_gain_and_correction_survive_the_unsigned_wire() {
        // Both travel as u32 and are signed in meaning; treating them as
        // unsigned turns -1 ppm into 4.29 billion.
        let mut bytes = [0u8; COMMAND_LEN];
        bytes[0] = 0x05;
        bytes[1..].copy_from_slice(&(-2i32).to_be_bytes());
        assert_eq!(parse_command(&bytes), Some(Command::SetFreqCorrection(-2)));

        bytes[0] = 0x04;
        bytes[1..].copy_from_slice(&(-10i32).to_be_bytes());
        assert_eq!(parse_command(&bytes), Some(Command::SetGain(-10)));
    }

    #[test]
    fn gain_mode_is_a_flag_not_a_value() {
        let mode = |v: u32| {
            let mut b = [0u8; COMMAND_LEN];
            b[0] = 0x03;
            b[1..].copy_from_slice(&v.to_be_bytes());
            parse_command(&b)
        };
        assert_eq!(mode(0), Some(Command::SetGainMode(false)));
        assert_eq!(mode(1), Some(Command::SetGainMode(true)));
        // Anything non-zero means manual, not just 1.
        assert_eq!(mode(2), Some(Command::SetGainMode(true)));
    }

    #[test]
    fn if_gain_splits_stage_from_gain() {
        let mut bytes = [0u8; COMMAND_LEN];
        bytes[0] = 0x06;
        bytes[1..].copy_from_slice(&0x0003_fff6u32.to_be_bytes());
        assert_eq!(
            parse_command(&bytes),
            Some(Command::SetIfGain { stage: 3, gain: -10 })
        );
    }

    #[test]
    fn unknown_opcodes_are_reported_rather_than_rejected() {
        // Clients send commands this build does not implement. Treating that
        // as a protocol error would drop a working connection.
        let bytes = [0x7f, 0, 0, 0, 5];
        assert_eq!(
            parse_command(&bytes),
            Some(Command::Unknown { opcode: 0x7f, param: 5 })
        );
    }

    #[test]
    fn a_short_read_is_not_a_command() {
        // TCP splits wherever it likes; a partial command must be waited on,
        // not parsed from whatever happens to be in the buffer.
        for len in 0..COMMAND_LEN {
            assert_eq!(parse_command(&[0x01; COMMAND_LEN][..len]), None, "len {len}");
        }
        assert!(parse_command(&[0x01; COMMAND_LEN]).is_some());
    }

    #[test]
    fn extra_bytes_beyond_one_command_are_left_alone() {
        // The caller consumes COMMAND_LEN at a time; parsing must not depend
        // on the buffer holding exactly one.
        let bytes = [0x01, 0, 0, 0, 100, 0x02, 0, 0, 0, 200];
        assert_eq!(parse_command(&bytes), Some(Command::SetCenterFreq(100)));
        assert_eq!(parse_command(&bytes[COMMAND_LEN..]), Some(Command::SetSampleRate(200)));
    }
}
