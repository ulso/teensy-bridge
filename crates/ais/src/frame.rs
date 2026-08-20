//! HDLC framing: the layer between a stream of demodulated bits and a packet.
//!
//! AIS uses the ITU-R M.1371 link layer, which is HDLC as in ISO/IEC 13239:
//! a training sequence, a start flag, NRZI-encoded and bit-stuffed data, a
//! frame check sequence, and an end flag.

/// The flag that opens and closes every frame: `01111110`.
pub const FLAG: u8 = 0x7e;

/// Bits in the most common message: the position reports, types 1, 2, 3
/// and 18, each of which fits one slot.
pub const SLOT_BITS: usize = 168;

/// The longest message worth accepting, in bits.
///
/// Not every message is one slot. Type 5, the static and voyage report, is
/// 424 bits across two slots, and a few run longer still. Treating 168 as
/// universal would silently drop exactly the messages that carry ship names.
pub const MAX_PAYLOAD_BITS: usize = 1008;

/// Bytes needed to hold [`MAX_PAYLOAD_BITS`].
pub const MAX_PAYLOAD_BYTES: usize = MAX_PAYLOAD_BITS / 8;

/// Decodes NRZI: a zero is a transition, a one is no transition.
///
/// Note the sense. NRZI is used in two conventions and they are not
/// interchangeable -- getting it backwards inverts every bit and the frame
/// still passes bit-destuffing, so the error surfaces only as a CRC failure
/// much later. ISO 13239, and so AIS, transitions on zero.
pub fn nrzi_decode(levels: &[bool], out: &mut [bool]) -> usize {
    let mut previous = levels.first().copied().unwrap_or(false);
    let mut n = 0;
    for &level in levels.iter().skip(1) {
        if n == out.len() {
            break;
        }
        out[n] = level == previous;
        previous = level;
        n += 1;
    }
    n
}

/// The X.25 frame check sequence used by AIS.
///
/// CRC-16/X-25: polynomial 0x1021 reflected to 0x8408, initialised to all
/// ones, and complemented at the end. The catalogue check value -- the CRC of
/// the ASCII digits "123456789" -- is 0x906E, which the tests assert against
/// so this is pinned to the published algorithm rather than to itself.
pub fn fcs(data: &[u8]) -> u16 {
    let mut crc = 0xffffu16;
    for &byte in data {
        crc ^= byte as u16;
        for _ in 0..8 {
            crc = if crc & 1 != 0 { (crc >> 1) ^ 0x8408 } else { crc >> 1 };
        }
    }
    !crc
}

/// Removes HDLC bit stuffing: a zero inserted after five consecutive ones.
///
/// Returns the number of bits written, or `None` if the input contains a
/// sequence of six ones, which can only be a flag and so cannot appear inside
/// a frame body.
pub fn destuff(bits: &[bool], out: &mut [bool]) -> Option<usize> {
    let mut ones = 0;
    let mut n = 0;
    for &bit in bits {
        if ones == 5 {
            // The stuffed zero is discarded; a one here would make six, which
            // is a flag and must not occur mid-frame.
            if bit {
                return None;
            }
            ones = 0;
            continue;
        }
        if n == out.len() {
            return Some(n);
        }
        out[n] = bit;
        n += 1;
        ones = if bit { ones + 1 } else { 0 };
    }
    Some(n)
}

/// Packs bits into bytes, most significant bit first.
pub fn pack(bits: &[bool], out: &mut [u8]) -> usize {
    let bytes = (bits.len() / 8).min(out.len());
    for (i, byte) in out[..bytes].iter_mut().enumerate() {
        let mut v = 0u8;
        for bit in &bits[i * 8..i * 8 + 8] {
            v = (v << 1) | (*bit as u8);
        }
        *byte = v;
    }
    bytes
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_fcs_matches_the_published_check_value() {
        // CRC-16/X-25's catalogue check value: the CRC of "123456789". This
        // pins the implementation to the published algorithm rather than to
        // whatever it happens to compute.
        assert_eq!(fcs(b"123456789"), 0x906e);
    }

    #[test]
    fn an_empty_message_still_has_a_defined_fcs() {
        // All-ones initial value, complemented, with nothing folded in.
        assert_eq!(fcs(b""), 0x0000);
    }

    #[test]
    fn nrzi_transitions_on_zero() {
        // Levels:      H H L L H
        // Transition?  - n y n y   -> bits 1 0 1 0
        let levels = [true, true, false, false, true];
        let mut bits = [false; 4];
        assert_eq!(nrzi_decode(&levels, &mut bits), 4);
        assert_eq!(bits, [true, false, true, false]);
    }

    #[test]
    fn a_steady_level_decodes_to_all_ones() {
        // No transitions at all means no zeroes. This is the case that would
        // silently invert if the convention were reversed.
        let levels = [true; 9];
        let mut bits = [false; 8];
        assert_eq!(nrzi_decode(&levels, &mut bits), 8);
        assert!(bits.iter().all(|&b| b));
    }

    #[test]
    fn destuffing_drops_the_zero_after_five_ones() {
        // 1 1 1 1 1 0 1  ->  the zero is stuffing, not data.
        let bits = [true, true, true, true, true, false, true];
        let mut out = [false; 8];
        assert_eq!(destuff(&bits, &mut out), Some(6));
        assert_eq!(out[..6], [true, true, true, true, true, true]);
    }

    #[test]
    fn five_ones_not_followed_by_a_stuffed_zero_is_rejected() {
        // Six ones is a flag, so it cannot appear inside a frame body.
        let bits = [true; 6];
        let mut out = [false; 8];
        assert_eq!(destuff(&bits, &mut out), None);
    }

    #[test]
    fn fewer_than_five_ones_are_left_alone() {
        let bits = [true, true, false, true, true, true, true, false];
        let mut out = [false; 8];
        assert_eq!(destuff(&bits, &mut out), Some(8));
        assert_eq!(out, bits);
    }

    #[test]
    fn packing_is_most_significant_bit_first() {
        let bits = [true, false, false, false, false, false, false, true];
        let mut out = [0u8; 1];
        assert_eq!(pack(&bits, &mut out), 1);
        assert_eq!(out[0], 0x81);
    }
}
