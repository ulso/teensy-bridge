//! Mode S message decoding.
//!
//! Only what an aircraft broadcasts unprompted is handled: DF17 extended
//! squitter, which is ADS-B proper. Interrogation replies need a radar on the
//! ground and are of no use to a listener.

use libm::{acos, atan2f, cos, floor, sqrtf};

/// Long messages are 112 bits; short ones 56.
pub const LONG_BYTES: usize = 14;
pub const SHORT_BYTES: usize = 7;

/// Remainder after dividing the message by the Mode S generator polynomial.
///
/// For DF17 a valid message leaves zero. Other downlink formats fold the
/// aircraft address into the parity, so a non-zero remainder there is not
/// necessarily an error -- which is why this decoder only trusts DF17.
pub fn syndrome(message: &[u8]) -> u32 {
    const POLY: u32 = 0x00ff_f409;
    let mut rem: u32 = 0;
    for &byte in message {
        rem ^= (byte as u32) << 16;
        for _ in 0..8 {
            rem = if rem & 0x0080_0000 != 0 {
                ((rem << 1) ^ POLY) & 0x00ff_ffff
            } else {
                (rem << 1) & 0x00ff_ffff
            };
        }
    }
    rem
}

/// Reads `count` bits starting at `offset` from the first bit of the message.
///
/// The specification numbers bits from one; callers here use zero-based
/// offsets, so subtract one from the numbers in the documents.
fn bits(message: &[u8], offset: usize, count: usize) -> u32 {
    let mut value = 0u32;
    for i in 0..count {
        let bit = offset + i;
        let byte = message[bit / 8];
        value = (value << 1) | ((byte >> (7 - bit % 8)) & 1) as u32;
    }
    value
}

/// What an extended squitter carries.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Payload {
    /// Callsign, space padded.
    Identification { callsign: [u8; 8] },
    /// One half of a position. A pair of opposite parity gives a position.
    Position {
        altitude_ft: Option<i32>,
        odd: bool,
        lat_cpr: u32,
        lon_cpr: u32,
    },
    Velocity {
        ground_speed_kt: f32,
        heading_deg: f32,
        vertical_rate_fpm: i32,
    },
    /// Recognised as an extended squitter but not decoded.
    Other { type_code: u8 },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Message {
    pub icao: u32,
    pub type_code: u8,
    pub payload: Payload,
}

/// Decodes a 112-bit extended squitter.
///
/// Returns `None` unless the message is DF17 with a zero syndrome. That is
/// deliberately strict: at 1090 MHz the band is full of noise that
/// occasionally resembles a preamble, and the parity is the only thing
/// separating an aircraft from a coincidence.
pub fn decode(message: &[u8]) -> Option<Message> {
    if message.len() != LONG_BYTES {
        return None;
    }
    if bits(message, 0, 5) as u8 != 17 {
        return None;
    }
    if syndrome(message) != 0 {
        return None;
    }

    let icao = bits(message, 8, 24);
    let type_code = bits(message, 32, 5) as u8;

    let payload = match type_code {
        1..=4 => {
            const CHARS: &[u8; 64] =
                b"#ABCDEFGHIJKLMNOPQRSTUVWXYZ##### ###############0123456789######";
            let mut callsign = [b' '; 8];
            for (i, slot) in callsign.iter_mut().enumerate() {
                *slot = CHARS[bits(message, 40 + 6 * i, 6) as usize];
            }
            Payload::Identification { callsign }
        }
        9..=18 | 20..=22 => Payload::Position {
            altitude_ft: altitude_ft(message),
            odd: bits(message, 53, 1) == 1,
            lat_cpr: bits(message, 54, 17),
            lon_cpr: bits(message, 71, 17),
        },
        19 => velocity(message),
        _ => Payload::Other { type_code },
    };

    Some(Message {
        icao,
        type_code,
        payload,
    })
}

/// Barometric altitude.
///
/// The Q bit selects the encoding. With it set the altitude is a plain count
/// of 25 ft steps; without it the value is Gillham coded, used only above
/// 50,000 ft and not decoded here.
fn altitude_ft(message: &[u8]) -> Option<i32> {
    let raw = bits(message, 40, 12);
    if (raw >> 4) & 1 == 0 {
        return None;
    }
    let value = ((raw >> 5) << 4) | (raw & 0x0f);
    Some(value as i32 * 25 - 1000)
}

fn velocity(message: &[u8]) -> Payload {
    let ew_negative = bits(message, 45, 1) == 1;
    let ew_raw = bits(message, 46, 10) as i32;
    let ns_negative = bits(message, 56, 1) == 1;
    let ns_raw = bits(message, 57, 10) as i32;
    let vr_negative = bits(message, 68, 1) == 1;
    let vr_raw = bits(message, 69, 9) as i32;

    // Zero means "not available" and one means zero knots, so subtracting one
    // is the encoding rather than an off-by-one.
    let vx = (ew_raw - 1) * if ew_negative { -1 } else { 1 };
    let vy = (ns_raw - 1) * if ns_negative { -1 } else { 1 };

    let mut heading = atan2f(vx as f32, vy as f32).to_degrees();
    if heading < 0.0 {
        heading += 360.0;
    }

    Payload::Velocity {
        ground_speed_kt: sqrtf((vx * vx + vy * vy) as f32),
        heading_deg: heading,
        vertical_rate_fpm: (vr_raw - 1) * 64 * if vr_negative { -1 } else { 1 },
    }
}

/// Number of longitude zones at a latitude.
///
/// The globe is divided into fewer zones towards the poles so zones stay
/// roughly equal in width. Getting this wrong displaces an aircraft by a whole
/// zone, which looks like a perfectly plausible position somewhere else.
pub fn longitude_zones(lat: f64) -> i32 {
    let lat = if lat < 0.0 { -lat } else { lat };
    if lat >= 87.0 {
        return 1;
    }
    let numerator = 1.0 - cos(core::f64::consts::PI / 30.0);
    let denominator = cos(core::f64::consts::PI / 180.0 * lat);
    floor(2.0 * core::f64::consts::PI / acos(1.0 - numerator / (denominator * denominator))) as i32
}

/// Recovers a position from an even and an odd message.
///
/// A single message does not carry a position: it carries a fraction within a
/// zone, and which zone is ambiguous. Two messages of opposite parity, whose
/// zone sizes differ slightly, resolve it. That is why a newly seen aircraft
/// has no position until its second message of the other parity arrives.
pub fn position(
    even_lat: u32,
    even_lon: u32,
    odd_lat: u32,
    odd_lon: u32,
    even_is_newer: bool,
) -> Option<(f64, f64)> {
    const SCALE: f64 = 131_072.0;
    let lat_even = even_lat as f64 / SCALE;
    let lat_odd = odd_lat as f64 / SCALE;

    let j = floor(59.0 * lat_even - 60.0 * lat_odd + 0.5);

    let mut rlat_even = (360.0 / 60.0) * (rem(j, 60.0) + lat_even);
    let mut rlat_odd = (360.0 / 59.0) * (rem(j, 59.0) + lat_odd);
    if rlat_even >= 270.0 {
        rlat_even -= 360.0;
    }
    if rlat_odd >= 270.0 {
        rlat_odd -= 360.0;
    }

    // Both must land in the same zone, or the pair is inconsistent -- usually
    // because the aircraft crossed a boundary between the two messages.
    let nl = longitude_zones(rlat_even);
    if nl != longitude_zones(rlat_odd) {
        return None;
    }

    let m = floor(
        (even_lon as f64 / SCALE) * (nl - 1) as f64 - (odd_lon as f64 / SCALE) * nl as f64 + 0.5,
    );

    let (lat, ni, lon_cpr) = if even_is_newer {
        (rlat_even, core::cmp::max(nl, 1), even_lon as f64 / SCALE)
    } else {
        (rlat_odd, core::cmp::max(nl - 1, 1), odd_lon as f64 / SCALE)
    };

    let mut lon = (360.0 / ni as f64) * (rem(m, ni as f64) + lon_cpr);
    if lon > 180.0 {
        lon -= 360.0;
    }
    Some((lat, lon))
}

/// Positive remainder, which is what the specification's modulo means and what
/// Rust's `%` does not give for negative operands.
fn rem(value: f64, modulus: f64) -> f64 {
    let r = value - modulus * floor(value / modulus);
    if r < 0.0 {
        r + modulus
    } else {
        r
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;

    const fn hex(text: &[u8; 28]) -> [u8; 14] {
        const fn nibble(c: u8) -> u8 {
            match c {
                b'0'..=b'9' => c - b'0',
                b'A'..=b'F' => c - b'A' + 10,
                _ => 0,
            }
        }
        let mut out = [0u8; 14];
        let mut i = 0;
        while i < 14 {
            out[i] = (nibble(text[i * 2]) << 4) | nibble(text[i * 2 + 1]);
            i += 1;
        }
        out
    }

    // Published examples from the Mode S documentation, so these check the
    // decoder against an outside source rather than against itself.
    const IDENT: [u8; 14] = hex(b"8D4840D6202CC371C32CE0576098");
    const POS_EVEN: [u8; 14] = hex(b"8D40621D58C382D690C8AC2863A7");
    const POS_ODD: [u8; 14] = hex(b"8D40621D58C386435CC412692AD6");
    const VELOCITY: [u8; 14] = hex(b"8D485020994409940838175B284F");

    #[test]
    fn valid_messages_have_a_zero_syndrome() {
        for m in [&IDENT, &POS_EVEN, &POS_ODD, &VELOCITY] {
            assert_eq!(syndrome(m), 0);
        }
    }

    #[test]
    fn a_single_flipped_bit_is_caught() {
        // The parity is the only thing separating an aircraft from noise that
        // happened to look like a preamble, so it has to actually work.
        for bit in [0usize, 7, 40, 63, 111] {
            let mut broken = IDENT;
            broken[bit / 8] ^= 1 << (7 - bit % 8);
            assert_ne!(syndrome(&broken), 0, "flipping bit {bit} went unnoticed");
            assert!(decode(&broken).is_none());
        }
    }

    #[test]
    fn identification_gives_the_callsign() {
        let m = decode(&IDENT).expect("valid");
        assert_eq!(m.icao, 0x4840D6);
        assert_eq!(m.type_code, 4);
        match m.payload {
            Payload::Identification { callsign } => assert_eq!(&callsign, b"KLM1023 "),
            other => panic!("wrong payload: {other:?}"),
        }
    }

    #[test]
    fn position_messages_give_altitude_and_parity() {
        let even = decode(&POS_EVEN).expect("valid");
        let odd = decode(&POS_ODD).expect("valid");
        assert_eq!(even.icao, 0x40621D);
        match (even.payload, odd.payload) {
            (
                Payload::Position { altitude_ft: a, odd: false, .. },
                Payload::Position { odd: true, .. },
            ) => assert_eq!(a, Some(38_000)),
            other => panic!("wrong payloads: {other:?}"),
        }
    }

    #[test]
    fn a_pair_of_messages_gives_a_position() {
        // One message alone cannot: it carries a fraction within a zone and
        // the zone is ambiguous.
        let (
            Payload::Position { lat_cpr: el, lon_cpr: eo, .. },
            Payload::Position { lat_cpr: ol, lon_cpr: oo, .. },
        ) = (
            decode(&POS_EVEN).unwrap().payload,
            decode(&POS_ODD).unwrap().payload,
        ) else {
            panic!("expected positions");
        };

        let (lat, lon) = position(el, eo, ol, oo, true).expect("consistent pair");
        assert!((lat - 52.25720).abs() < 0.0001, "lat {lat}");
        assert!((lon - 3.91937).abs() < 0.0001, "lon {lon}");
    }

    #[test]
    fn velocity_gives_speed_heading_and_climb() {
        match decode(&VELOCITY).expect("valid").payload {
            Payload::Velocity { ground_speed_kt, heading_deg, vertical_rate_fpm } => {
                assert!((ground_speed_kt - 159.2).abs() < 0.5, "speed {ground_speed_kt}");
                assert!((heading_deg - 182.88).abs() < 0.1, "heading {heading_deg}");
                assert_eq!(vertical_rate_fpm, -832);
            }
            other => panic!("wrong payload: {other:?}"),
        }
    }

    #[test]
    fn longitude_zones_shrink_towards_the_poles() {
        assert_eq!(longitude_zones(0.0), 59);
        assert!(longitude_zones(52.0) < 59);
        assert!(longitude_zones(80.0) < longitude_zones(52.0));
        assert_eq!(longitude_zones(89.0), 1);
        assert_eq!(longitude_zones(52.0), longitude_zones(-52.0));
    }

    #[test]
    fn other_downlink_formats_are_refused() {
        // Interrogation replies fold the aircraft address into the parity, so
        // a zero syndrome means nothing there. Accepting them would invent
        // aircraft out of ordinary radar traffic.
        let mut not_df17 = IDENT;
        not_df17[0] = (11 << 3) | (not_df17[0] & 0x07);
        assert!(decode(&not_df17).is_none());
    }
}
