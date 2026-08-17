//! A small deterministic PRNG.

/// An xorshift64 generator.
///
/// The mDNS responder uses randomness only to jitter response timing, so a
/// seeded xorshift is plenty and keeps the TRNG out of the async tasks.
pub struct SeedRng(u64);

impl SeedRng {
    /// Seeds the generator. A zero seed is corrected, because xorshift is
    /// stuck at zero forever.
    pub const fn new(seed: u64) -> Self {
        Self(seed | 1)
    }

    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }
}

/// `rand_core::Rng` is blanket-implemented for infallible `TryRng`, so this is
/// the only impl needed.
impl rand_core::TryRng for SeedRng {
    type Error = core::convert::Infallible;

    fn try_next_u32(&mut self) -> Result<u32, Self::Error> {
        Ok(self.next_u64() as u32)
    }

    fn try_next_u64(&mut self) -> Result<u64, Self::Error> {
        Ok(self.next_u64())
    }

    fn try_fill_bytes(&mut self, dst: &mut [u8]) -> Result<(), Self::Error> {
        let mut chunks = dst.chunks_exact_mut(8);
        for chunk in &mut chunks {
            chunk.copy_from_slice(&self.next_u64().to_le_bytes());
        }
        let tail = chunks.into_remainder();
        if !tail.is_empty() {
            let bytes = self.next_u64().to_le_bytes();
            tail.copy_from_slice(&bytes[..tail.len()]);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand_core::Rng;

    #[test]
    fn a_zero_seed_still_produces_output() {
        let mut rng = SeedRng::new(0);
        let first = rng.next_u64();
        assert_ne!(first, 0);
        assert_ne!(rng.next_u64(), first);
    }

    #[test]
    fn fill_bytes_covers_partial_tails() {
        let mut rng = SeedRng::new(0x1234_5678_9abc_def0);
        // A length that is not a multiple of 8 exercises the remainder path.
        let mut buf = [0u8; 13];
        rng.fill_bytes(&mut buf);
        assert!(buf.iter().any(|&b| b != 0), "buffer was left untouched");
        assert!(buf[8..].iter().any(|&b| b != 0), "tail was left untouched");
    }

    #[test]
    fn output_is_deterministic_for_a_seed() {
        let mut a = SeedRng::new(42);
        let mut b = SeedRng::new(42);
        for _ in 0..8 {
            assert_eq!(a.next_u64(), b.next_u64());
        }
    }
}
