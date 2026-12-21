//! The LDPC(174,91) code: belief-propagation decoding, and encoding for tests.
//!
//! Soft input is a log-likelihood ratio per codeword bit, log(p(1) / p(0)),
//! so a positive value leans towards one. Each of the 83 parity checks covers
//! six or seven bits and each bit sits in exactly three checks, which is what
//! keeps the message arrays small: 174 x 3 towards the checks and 83 x 7 back.

use crate::tables::{MN, NM, NUM_ROWS};
use crate::{LDPC_M, LDPC_N};

/// Number of parity checks the hard decisions in `bits` fail.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
pub fn parity_errors(bits: &[u8; LDPC_N]) -> usize {
    let mut errors = 0;
    for (row, &used) in NM.iter().zip(NUM_ROWS.iter()) {
        let mut x = 0u8;
        for &n in &row[..used as usize] {
            x ^= bits[n as usize - 1];
        }
        if x != 0 {
            errors += 1;
        }
    }
    errors
}

/// Belief propagation over the code.
///
/// Writes the best hard decision into `bits` and returns how many parity
/// checks it still fails; zero means a valid codeword. Stops at the first
/// valid codeword, and gives up on an all-zero one, which no real message
/// produces and noise converges to readily.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
pub fn decode(llr: &[f32; LDPC_N], max_iterations: usize, bits: &mut [u8; LDPC_N]) -> usize {
    // Messages from each bit to its three checks, and from each check to its
    // (up to) seven bits.
    let mut to_bit = [[0.0f32; 3]; LDPC_N];
    let mut to_check = [[0.0f32; 7]; LDPC_M];
    let mut best = LDPC_M;

    for _ in 0..max_iterations {
        let mut ones = 0;
        for n in 0..LDPC_N {
            let sum = llr[n] + to_bit[n][0] + to_bit[n][1] + to_bit[n][2];
            bits[n] = (sum > 0.0) as u8;
            ones += bits[n] as usize;
        }
        if ones == 0 {
            break;
        }

        let errors = parity_errors(bits);
        if errors < best {
            best = errors;
            if errors == 0 {
                break;
            }
        }

        // Bits to checks: everything a bit knows except what that check told
        // it.
        for m in 0..LDPC_M {
            for (k, &n1) in NM[m][..NUM_ROWS[m] as usize].iter().enumerate() {
                let n = n1 as usize - 1;
                let mut t = llr[n];
                for (j, &m1) in MN[n].iter().enumerate() {
                    if m1 as usize - 1 != m {
                        t += to_bit[n][j];
                    }
                }
                to_check[m][k] = fast_tanh(-t / 2.0);
            }
        }

        // Checks to bits: the product over the other bits in the check.
        for n in 0..LDPC_N {
            for (j, &m1) in MN[n].iter().enumerate() {
                let m = m1 as usize - 1;
                let mut t = 1.0f32;
                for (k, &n1) in NM[m][..NUM_ROWS[m] as usize].iter().enumerate() {
                    if n1 as usize - 1 != n {
                        t *= to_check[m][k];
                    }
                }
                to_bit[n][j] = -2.0 * fast_atanh(t);
            }
        }
    }
    best
}

/// Padé approximant of tanh, clamped where it would overshoot.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn fast_tanh(x: f32) -> f32 {
    if x < -4.97 {
        return -1.0;
    }
    if x > 4.97 {
        return 1.0;
    }
    let x2 = x * x;
    let a = x * (945.0 + x2 * (105.0 + x2));
    let b = 945.0 + x2 * (420.0 + x2 * 15.0);
    a / b
}

/// Padé approximant of atanh.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn fast_atanh(x: f32) -> f32 {
    let x2 = x * x;
    let a = x * (945.0 + x2 * (-735.0 + x2 * 64.0));
    let b = 945.0 + x2 * (-1050.0 + x2 * 225.0);
    a / b
}

/// Systematic encoding: the 91 message bits followed by 83 parity bits.
/// Input and output are packed MSB first.
#[cfg(test)]
pub fn encode(a91: &[u8; 12]) -> [u8; 22] {
    use crate::tables::GENERATOR;
    use crate::LDPC_K;

    let mut codeword = [0u8; 22];
    codeword[..12].copy_from_slice(a91);
    for (i, row) in GENERATOR.iter().enumerate() {
        let parity = row
            .iter()
            .zip(a91.iter())
            .fold(0u32, |acc, (&g, &m)| acc ^ (g & m).count_ones())
            & 1;
        if parity != 0 {
            let bit = LDPC_K + i;
            codeword[bit / 8] |= 0x80 >> (bit % 8);
        }
    }
    codeword
}

#[cfg(test)]
pub fn unpack_bits(packed: &[u8; 22]) -> [u8; LDPC_N] {
    let mut bits = [0u8; LDPC_N];
    for (i, b) in bits.iter_mut().enumerate() {
        *b = (packed[i / 8] >> (7 - i % 8)) & 1;
    }
    bits
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::crc;

    fn codeword_for(payload: &[u8; 10]) -> [u8; LDPC_N] {
        unpack_bits(&encode(&crc::append(payload)))
    }

    #[test]
    fn every_bit_is_in_the_three_checks_that_mn_names() {
        // NM and MN are two views of one matrix; a transcription slip in
        // either shows up here.
        for (n, checks) in MN.iter().enumerate() {
            for &m1 in checks {
                let row = &NM[m1 as usize - 1];
                let used = NUM_ROWS[m1 as usize - 1] as usize;
                assert!(row[..used].contains(&(n as u8 + 1)), "bit {n} check {m1}");
            }
        }
        let edges: usize = NUM_ROWS.iter().map(|&r| r as usize).sum();
        assert_eq!(edges, LDPC_N * 3);
    }

    #[test]
    fn the_generator_produces_codewords_the_checks_accept() {
        // The generator and the parity checks come from different tables;
        // this ties them together.
        for seed in 0u32..20 {
            let mut payload = [0u8; 10];
            for (i, b) in payload.iter_mut().enumerate() {
                *b = (seed.wrapping_mul(2_654_435_761).rotate_left(i as u32 * 3) >> 8) as u8;
            }
            payload[9] &= 0xF8;
            assert_eq!(parity_errors(&codeword_for(&payload)), 0, "seed {seed}");
        }
    }

    #[test]
    fn belief_propagation_corrects_weak_and_wrong_bits() {
        let payload = [0xC4, 0x1F, 0x00, 0x7A, 0x93, 0x2B, 0x60, 0x11, 0xE5, 0x08];
        let truth = codeword_for(&payload);
        let mut llr = [0.0f32; LDPC_N];
        for n in 0..LDPC_N {
            llr[n] = if truth[n] == 1 { 2.0 } else { -2.0 };
        }
        // Eight bits flipped outright and twelve erased: about what the code
        // takes at this confidence. Twelve of each does not converge.
        for k in 0..12 {
            llr[k * 13 + 6] = 0.0;
        }
        for k in 0..8 {
            llr[k * 13 + 1] = -llr[k * 13 + 1];
        }
        let mut bits = [0u8; LDPC_N];
        assert_eq!(decode(&llr, 25, &mut bits), 0);
        assert_eq!(bits, truth);
    }
}

