//! Address arithmetic for the bridge link.

use core::net::Ipv4Addr;

/// Converts a prefix length into a dotted subnet mask.
///
/// # Panics
///
/// Never — `prefix_len` above 32 saturates to a full mask.
pub const fn prefix_to_mask(prefix_len: u8) -> Ipv4Addr {
    let bits: u32 = if prefix_len == 0 {
        0
    } else if prefix_len >= 32 {
        u32::MAX
    } else {
        u32::MAX << (32 - prefix_len as u32)
    };
    let [a, b, c, d] = bits.to_be_bytes();
    Ipv4Addr::new(a, b, c, d)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn prefix_lengths_convert_to_masks() {
        assert_eq!(prefix_to_mask(24), Ipv4Addr::new(255, 255, 255, 0));
        assert_eq!(prefix_to_mask(16), Ipv4Addr::new(255, 255, 0, 0));
        assert_eq!(prefix_to_mask(8), Ipv4Addr::new(255, 0, 0, 0));
        assert_eq!(prefix_to_mask(23), Ipv4Addr::new(255, 255, 254, 0));
    }

    #[test]
    fn edge_prefixes_do_not_shift_out_of_range() {
        // A shift of 32 on a u32 is undefined; both ends must be special-cased.
        assert_eq!(prefix_to_mask(0), Ipv4Addr::new(0, 0, 0, 0));
        assert_eq!(prefix_to_mask(32), Ipv4Addr::new(255, 255, 255, 255));
        assert_eq!(prefix_to_mask(255), Ipv4Addr::new(255, 255, 255, 255));
    }
}
