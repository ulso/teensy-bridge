//! The 14-bit CRC that guards each message.
//!
//! "The CRC is calculated on the source-encoded message, zero-extended from
//! 77 to 82 bits" (Franke, Somerville and Taylor, QEX 2020). It sits in bits
//! 77 to 90 of the 91 that the LDPC code protects.

const POLYNOMIAL: u16 = 0x2757;
const WIDTH: u32 = 14;
const TOP: u16 = 1 << (WIDTH - 1);

/// CRC of the first `bits` bits of `data`, MSB first.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
pub fn compute(data: &[u8], bits: usize) -> u16 {
    let mut remainder: u16 = 0;
    for bit in 0..bits {
        if bit % 8 == 0 {
            remainder ^= (data[bit / 8] as u16) << (WIDTH - 8);
        }
        remainder = if remainder & TOP != 0 {
            (remainder << 1) ^ POLYNOMIAL
        } else {
            remainder << 1
        };
    }
    remainder & ((TOP << 1) - 1)
}

/// The CRC carried in a 91-bit block (12 bytes, MSB first).
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
pub fn extract(a91: &[u8; 12]) -> u16 {
    ((a91[9] as u16 & 0x07) << 11) | ((a91[10] as u16) << 3) | (a91[11] as u16 >> 5)
}

/// The CRC a 91-bit block should carry: computed over its 77 payload bits
/// zero-extended to 82.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
pub fn expected(a91: &[u8; 12]) -> u16 {
    let mut zeroed = *a91;
    zeroed[9] &= 0xF8;
    zeroed[10] = 0;
    zeroed[11] = 0;
    compute(&zeroed, 82)
}

/// Appends the CRC to a 77-bit payload. Used to build test codewords.
#[cfg(test)]
pub fn append(payload: &[u8; 10]) -> [u8; 12] {
    let mut a91 = [0u8; 12];
    a91[..10].copy_from_slice(payload);
    a91[9] &= 0xF8;
    let crc = compute(&a91, 82);
    a91[9] |= (crc >> 11) as u8;
    a91[10] = (crc >> 3) as u8;
    a91[11] = (crc << 5) as u8;
    a91
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_appended_crc_is_read_back_and_verifies() {
        let payload = [0x12, 0x34, 0x56, 0x78, 0x9a, 0xbc, 0xde, 0xf0, 0x11, 0x28];
        let a91 = append(&payload);
        assert_eq!(extract(&a91), expected(&a91));
        assert_ne!(extract(&a91), 0);
    }

    #[test]
    fn a_flipped_payload_bit_breaks_the_crc() {
        let payload = [0x12, 0x34, 0x56, 0x78, 0x9a, 0xbc, 0xde, 0xf0, 0x11, 0x28];
        let mut a91 = append(&payload);
        a91[3] ^= 0x10;
        assert_ne!(extract(&a91), expected(&a91));
    }
}
