//! Decoding the packed bit fields of an AIS message.
//!
//! Field positions are from ITU-R M.1371. Everything is big-endian within the
//! payload: bit 0 is the most significant bit of the first byte.

/// Reads `len` bits starting at `offset`, most significant bit first.
fn bits(data: &[u8], offset: usize, len: usize) -> u32 {
    let mut v = 0u32;
    for i in 0..len {
        let bit = offset + i;
        let byte = bit / 8;
        if byte >= data.len() {
            return v << (len - i);
        }
        v = (v << 1) | ((data[byte] >> (7 - bit % 8)) & 1) as u32;
    }
    v
}

/// Reads `len` bits as a two's-complement signed value.
fn signed(data: &[u8], offset: usize, len: usize) -> i32 {
    let raw = bits(data, offset, len);
    let sign = 1u32 << (len - 1);
    if raw & sign != 0 {
        (raw as i32) - (1i32 << len)
    } else {
        raw as i32
    }
}

/// Longitude and latitude in degrees.
///
/// AIS carries these as tenths of a thousandth of a minute, so a degree is
/// 600000 units. The out-of-range sentinels -- 181 degrees and 91 degrees --
/// mean "not available" and are reported as absent rather than plotted in the
/// middle of the Indian Ocean.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Position {
    pub longitude: f32,
    pub latitude: f32,
}

const COORD_SCALE: f32 = 600_000.0;
const LON_UNAVAILABLE: i32 = 181 * 600_000;
const LAT_UNAVAILABLE: i32 = 91 * 600_000;

fn position(data: &[u8], lon_offset: usize, lat_offset: usize) -> Option<Position> {
    let lon = signed(data, lon_offset, 28);
    let lat = signed(data, lat_offset, 27);
    if lon == LON_UNAVAILABLE || lat == LAT_UNAVAILABLE {
        return None;
    }
    if !(-180 * 600_000..=180 * 600_000).contains(&lon) {
        return None;
    }
    if !(-90 * 600_000..=90 * 600_000).contains(&lat) {
        return None;
    }
    Some(Position {
        longitude: lon as f32 / COORD_SCALE,
        latitude: lat as f32 / COORD_SCALE,
    })
}

/// A decoded AIS message, limited to what this receiver presents.
#[derive(Debug, Clone, PartialEq)]
pub enum Message {
    /// Types 1, 2 and 3 (Class A) and 18 (Class B) all report a position.
    PositionReport {
        mmsi: u32,
        position: Option<Position>,
        /// Knots. `None` when the field holds its not-available value.
        speed: Option<f32>,
        /// Degrees. Course over ground, which is not the same as heading.
        course: Option<f32>,
        /// Degrees. True heading, reported only by vessels that know it.
        heading: Option<u16>,
        /// True for Class B (type 18), which is the recreational fleet.
        class_b: bool,
    },
    /// Type 5: static and voyage data, which is where the name comes from.
    Static {
        mmsi: u32,
        name: [u8; 20],
        callsign: [u8; 7],
    },
}

/// The six-bit ASCII used for names and call signs.
///
/// Values 0..=31 map to '@' upwards, 32..=63 to ' ' upwards -- that is, the
/// value with bit 6 set when it is below 32.
fn sixbit_char(v: u32) -> u8 {
    if v < 32 {
        b'@' + v as u8
    } else {
        v as u8
    }
}

fn text<const N: usize>(data: &[u8], offset: usize) -> [u8; N] {
    let mut out = [b' '; N];
    for (i, slot) in out.iter_mut().enumerate() {
        *slot = sixbit_char(bits(data, offset + i * 6, 6));
    }
    // Trailing '@' is the padding character, not part of the name.
    for slot in out.iter_mut().rev() {
        if *slot == b'@' || *slot == b' ' {
            *slot = b' ';
        } else {
            break;
        }
    }
    out
}

/// Decodes a frame's payload. `data` is the message without flags or FCS.
pub fn decode(data: &[u8]) -> Option<Message> {
    if data.len() < 21 {
        return None;
    }
    let kind = bits(data, 0, 6);
    let mmsi = bits(data, 8, 30);

    match kind {
        // Class A position reports. Scheduled, assigned and special: the
        // field layout is identical across all three.
        1..=3 => Some(Message::PositionReport {
            mmsi,
            position: position(data, 61, 89),
            speed: match bits(data, 50, 10) {
                1023 => None,
                v => Some(v as f32 / 10.0),
            },
            course: match bits(data, 116, 12) {
                3600.. => None,
                v => Some(v as f32 / 10.0),
            },
            heading: match bits(data, 128, 9) {
                511 => None,
                v => Some(v as u16),
            },
            class_b: false,
        }),
        // Class B. The same quantities at different offsets, because the
        // preceding fields differ -- not a variant of the Class A layout.
        18 => Some(Message::PositionReport {
            mmsi,
            position: position(data, 57, 85),
            speed: match bits(data, 46, 10) {
                1023 => None,
                v => Some(v as f32 / 10.0),
            },
            course: match bits(data, 112, 12) {
                3600.. => None,
                v => Some(v as f32 / 10.0),
            },
            heading: match bits(data, 124, 9) {
                511 => None,
                v => Some(v as u16),
            },
            class_b: true,
        }),
        5 => {
            if data.len() * 8 < 424 {
                return None;
            }
            Some(Message::Static {
                mmsi,
                callsign: text::<7>(data, 70),
                name: text::<20>(data, 112),
            })
        }
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec::Vec;

    /// Builds a payload by writing fields at explicit offsets.
    ///
    /// The offsets here are written from ITU-R M.1371 independently of the
    /// decoder's. If the two disagree the test fails, which is the point --
    /// a builder that shared the decoder's constants could only prove
    /// self-consistency.
    fn payload(fields: &[(usize, usize, u32)]) -> [u8; 53] {
        let mut out = [0u8; 53];
        for &(offset, len, value) in fields {
            for i in 0..len {
                if (value >> (len - 1 - i)) & 1 == 1 {
                    let bit = offset + i;
                    out[bit / 8] |= 1 << (7 - bit % 8);
                }
            }
        }
        out
    }

    #[test]
    fn a_class_a_position_report_decodes() {
        // 60 degrees north, 5 degrees east: Bergen, near enough.
        let lat = 60 * 600_000;
        let lon = 5 * 600_000;
        let data = payload(&[
            (0, 6, 1),              // message type 1
            (8, 30, 265_547_250),   // MMSI
            (50, 10, 123),          // speed over ground, tenths of a knot
            (61, 28, lon as u32),
            (89, 27, lat as u32),
            (116, 12, 900),         // course 90.0 degrees
            (128, 9, 87),           // heading
        ]);
        let Some(Message::PositionReport { mmsi, position, speed, course, heading, class_b }) =
            decode(&data)
        else {
            panic!("did not decode as a position report");
        };
        assert_eq!(mmsi, 265_547_250);
        assert!(!class_b);
        assert_eq!(speed, Some(12.3));
        assert_eq!(course, Some(90.0));
        assert_eq!(heading, Some(87));
        let p = position.expect("position should be present");
        assert!((p.latitude - 60.0).abs() < 1e-4, "latitude {}", p.latitude);
        assert!((p.longitude - 5.0).abs() < 1e-4, "longitude {}", p.longitude);
    }

    #[test]
    fn southern_and_western_positions_are_negative() {
        // Two's complement over 27 and 28 bits. Getting the width wrong puts
        // the ship in the opposite hemisphere rather than failing outright.
        let lon = -(30 * 600_000);
        let lat = -(45 * 600_000);
        let data = payload(&[
            (0, 6, 3),
            (8, 30, 1),
            (61, 28, (lon as u32) & 0x0fff_ffff),
            (89, 27, (lat as u32) & 0x07ff_ffff),
        ]);
        let Some(Message::PositionReport { position, .. }) = decode(&data) else {
            panic!("no position report");
        };
        let p = position.expect("position");
        assert!((p.latitude + 45.0).abs() < 1e-3, "latitude {}", p.latitude);
        assert!((p.longitude + 30.0).abs() < 1e-3, "longitude {}", p.longitude);
    }

    #[test]
    fn the_not_available_sentinels_are_reported_as_absent() {
        // 181 and 91 degrees mean "no fix". Plotting them would put ships in
        // the Indian Ocean, which is the classic AIS display bug.
        let data = payload(&[
            (0, 6, 1),
            (8, 30, 42),
            (50, 10, 1023),               // speed not available
            (61, 28, (181 * 600_000) as u32),
            (89, 27, (91 * 600_000) as u32),
            (116, 12, 3600),              // course not available
            (128, 9, 511),                // heading not available
        ]);
        let Some(Message::PositionReport { position, speed, course, heading, .. }) = decode(&data)
        else {
            panic!("no position report");
        };
        assert_eq!(position, None);
        assert_eq!(speed, None);
        assert_eq!(course, None);
        assert_eq!(heading, None);
    }

    #[test]
    fn class_b_uses_its_own_offsets() {
        // Type 18 carries the same quantities at different bit positions.
        // Decoding it with the Class A layout yields a plausible-looking but
        // wrong position, so this checks the offsets specifically.
        let data = payload(&[
            (0, 6, 18),
            (8, 30, 987_654_321),
            (46, 10, 55),
            (57, 28, (10 * 600_000) as u32),
            (85, 27, (55 * 600_000) as u32),
            (112, 12, 1800),
        ]);
        let Some(Message::PositionReport { mmsi, position, speed, course, class_b, .. }) =
            decode(&data)
        else {
            panic!("no position report");
        };
        assert!(class_b);
        assert_eq!(mmsi, 987_654_321);
        assert_eq!(speed, Some(5.5));
        assert_eq!(course, Some(180.0));
        let p = position.expect("position");
        assert!((p.latitude - 55.0).abs() < 1e-3, "latitude {}", p.latitude);
        assert!((p.longitude - 10.0).abs() < 1e-3, "longitude {}", p.longitude);
    }

    #[test]
    fn six_bit_text_decodes_names() {
        // 'A' is 1 in six-bit ASCII, not 65.
        let mut fields = alloc_name("NORDLYS");
        fields.push((0, 6, 5));
        fields.push((8, 30, 257_000_000));
        let data = payload(&fields);
        let Some(Message::Static { name, .. }) = decode(&data) else {
            panic!("did not decode as static data");
        };
        let text = core::str::from_utf8(&name).unwrap().trim_end();
        assert_eq!(text, "NORDLYS");
    }

    fn alloc_name(name: &str) -> Vec<(usize, usize, u32)> {
        name.bytes()
            .enumerate()
            .map(|(i, c)| {
                let v = if c >= b'@' { c - b'@' } else { c } as u32;
                (112 + i * 6, 6, v)
            })
            .collect()
    }
}
