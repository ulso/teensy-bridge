//! Register encoding for the Realtek RTL2832U.
//!
//! Everything the chip exposes goes through one vendor control request, with
//! the meaning packed into `wValue` and `wIndex`. The packing is fiddly and
//! silent when wrong -- a misplaced shift addresses a different register and
//! the chip simply behaves oddly rather than reporting anything -- so it lives
//! here as pure functions with tests rather than inline at the call sites.
//!
//! Encodings follow librtlsdr, which is the de-facto specification: Realtek
//! never published a datasheet for the USB register interface.
//!
//! This crate does no I/O. It describes requests; the caller performs them.

#![no_std]

pub mod r82xx;
pub mod rtl_tcp;

/// Register blocks, selected by the high byte of `wIndex`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Block {
    Demod = 0,
    Usb = 1,
    Sys = 2,
    Tuner = 3,
    Rom = 4,
    Ir = 5,
    /// The I2C repeater, through which the tuner is reached.
    I2c = 6,
}

/// A vendor control request, ready to be turned into a SETUP packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Request {
    pub request_type: u8,
    pub request: u8,
    pub value: u16,
    pub index: u16,
    pub length: u16,
}

/// Vendor request, device-to-host.
pub const CTRL_IN: u8 = 0xc0;
/// Vendor request, host-to-device.
pub const CTRL_OUT: u8 = 0x40;

/// The crystal on a stock dongle, in Hz. Also the tuner reference.
pub const XTAL_HZ: u32 = 28_800_000;

/// Bulk endpoint carrying samples.
pub const SAMPLE_ENDPOINT: u8 = 0x81;

/// Reads `len` bytes from a block register.
pub fn read(block: Block, addr: u16, len: u16) -> Request {
    Request {
        request_type: CTRL_IN,
        request: 0,
        value: addr,
        index: (block as u16) << 8,
        length: len,
    }
}

/// Writes `len` bytes to a block register.
///
/// The 0x10 in the index is the write bit; without it the chip services the
/// request as a read and the write is silently dropped.
pub fn write(block: Block, addr: u16, len: u16) -> Request {
    Request {
        request_type: CTRL_OUT,
        request: 0,
        value: addr,
        index: ((block as u16) << 8) | 0x10,
        length: len,
    }
}

/// Reads a demodulator register.
///
/// The demodulator is paged, and its addresses are shifted into the high byte
/// with 0x20 in the low byte -- a different layout from every other block.
pub fn demod_read(page: u8, addr: u16, len: u16) -> Request {
    Request {
        request_type: CTRL_IN,
        request: 0,
        value: (addr << 8) | 0x20,
        index: page as u16,
        length: len,
    }
}

/// Writes a demodulator register.
pub fn demod_write(page: u8, addr: u16, len: u16) -> Request {
    Request {
        request_type: CTRL_OUT,
        request: 0,
        value: (addr << 8) | 0x20,
        index: 0x10 | page as u16,
        length: len,
    }
}

/// A demodulator write is not complete until something is read back.
///
/// librtlsdr reads this register after every demodulator write. It is not
/// documented anywhere; without it writes intermittently fail to take effect,
/// which is the kind of bug that looks like bad hardware.
pub fn demod_write_flush() -> Request {
    demod_read(0x0a, 0x01, 1)
}

/// Encodes a register value into the bytes the control transfer carries.
///
/// Multi-byte values are big-endian here, unlike most of USB.
pub fn value_bytes(value: u16, len: u16) -> [u8; 2] {
    if len == 1 {
        [(value & 0xff) as u8, 0]
    } else {
        [(value >> 8) as u8, (value & 0xff) as u8]
    }
}

/// One step of an initialisation sequence.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Op {
    /// Write to a non-demodulator block.
    Block {
        block: Block,
        addr: u16,
        value: u16,
        len: u16,
    },
    /// Write to a paged demodulator register.
    Demod {
        page: u8,
        addr: u16,
        value: u16,
        len: u16,
    },
}

impl Op {
    const fn usb(addr: u16, value: u16, len: u16) -> Self {
        Op::Block {
            block: Block::Usb,
            addr,
            value,
            len,
        }
    }
    const fn sys(addr: u16, value: u16, len: u16) -> Self {
        Op::Block {
            block: Block::Sys,
            addr,
            value,
            len,
        }
    }
    const fn demod(page: u8, addr: u16, value: u16) -> Self {
        Op::Demod {
            page,
            addr,
            value,
            len: 1,
        }
    }

    /// The request that performs this step.
    pub fn request(self) -> Request {
        match self {
            Op::Block {
                block, addr, len, ..
            } => write(block, addr, len),
            Op::Demod {
                page, addr, len, ..
            } => demod_write(page, addr, len),
        }
    }

    pub fn value(self) -> u16 {
        match self {
            Op::Block { value, .. } | Op::Demod { value, .. } => value,
        }
    }

    pub fn len(self) -> u16 {
        match self {
            Op::Block { len, .. } | Op::Demod { len, .. } => len,
        }
    }
}

/// USB block registers.
pub mod usb_reg {
    pub const SYSCTL: u16 = 0x2000;
    pub const EPA_CTL: u16 = 0x2148;
    pub const EPA_MAXPKT: u16 = 0x2158;
}

/// System block registers.
pub mod sys_reg {
    pub const DEMOD_CTL: u16 = 0x3000;
    pub const GPO: u16 = 0x3001;
    pub const GPOE: u16 = 0x3003;
    pub const DEMOD_CTL_1: u16 = 0x300b;
}

/// Brings the USB interface and demodulator up.
///
/// Ordering matters and is not obvious: the USB endpoint is configured before
/// the demodulator is powered, and the demodulator is soft-reset both at the
/// start and again after the sample rate is set.
pub const BASEBAND_INIT: &[Op] = &[
    // USB interface.
    Op::usb(usb_reg::SYSCTL, 0x09, 1),
    Op::usb(usb_reg::EPA_MAXPKT, 0x0002, 2),
    Op::usb(usb_reg::EPA_CTL, 0x1002, 2),
    // Power on the demodulator.
    Op::sys(sys_reg::DEMOD_CTL_1, 0x22, 1),
    Op::sys(sys_reg::DEMOD_CTL, 0xe8, 1),
    // Soft reset (bit 3), then release.
    Op::demod(1, 0x01, 0x14),
    Op::demod(1, 0x01, 0x10),
    // No spectrum inversion, no adjacent channel rejection.
    Op::demod(1, 0x15, 0x00),
    Op::Demod {
        page: 1,
        addr: 0x16,
        value: 0x0000,
        len: 2,
    },
    // Clear the DDC shift and IF frequency registers.
    Op::demod(1, 0x16, 0x00),
    Op::demod(1, 0x17, 0x00),
    Op::demod(1, 0x18, 0x00),
    Op::demod(1, 0x19, 0x00),
    Op::demod(1, 0x1a, 0x00),
    Op::demod(1, 0x1b, 0x00),
    // FIR coefficients are written separately -- see `FIR_DEFAULT`.
    // SDR mode on, DAGC off.
    Op::demod(0, 0x19, 0x05),
    // Initialise the FSM state-holding registers.
    Op::demod(1, 0x93, 0xf0),
    Op::demod(1, 0x94, 0x0f),
    // Disable the AGC loops.
    Op::demod(1, 0x11, 0x00),
    Op::demod(1, 0x04, 0x00),
    // Disable the PID filter.
    Op::demod(0, 0x61, 0x60),
    // Default ADC I/Q datapath.
    Op::demod(0, 0x06, 0x80),
    // Zero-IF input, DC cancellation, I/Q compensation and estimation.
    //
    // The RTL-SDR Blog V4 overrides this: it feeds the demodulator at a low IF
    // rather than zero IF, and needs 0x1a here plus page 0 register 0x08 set
    // to 0x4d. See `V4_LOW_IF`.
    Op::demod(1, 0xb1, 0x1b),
    // No 4.096 MHz clock on TP_CK0.
    Op::demod(0, 0x0d, 0x83),
];

/// The RTL-SDR Blog V4's low-IF configuration, applied after [`BASEBAND_INIT`].
///
/// The V4 differs from a stock dongle in the analogue path: rather than
/// presenting the tuner output at zero IF, it uses a low IF, so the
/// demodulator has to be told to expect that. Applying the stock zero-IF
/// settings to a V4 yields a signal that looks plausible but is wrong.
pub const V4_LOW_IF: &[Op] = &[Op::demod(1, 0xb1, 0x1a), Op::demod(0, 0x08, 0x4d)];

/// Default FIR filter coefficients.
///
/// The first eight are 8-bit signed; the remaining eight are 12-bit signed and
/// are packed two-per-three-bytes by [`pack_fir`].
pub const FIR_DEFAULT: [i16; 16] = [
    -54, -36, -41, -40, -32, -14, 14, 53, 101, 156, 215, 273, 327, 372, 404, 421,
];

/// First demodulator register of the FIR coefficient block, on page 1.
pub const FIR_BASE: u16 = 0x1c;

/// Packs FIR coefficients into the 20 bytes the demodulator expects.
///
/// The first eight coefficients are one byte each. The last eight are 12 bits
/// each, packed two into three bytes: the high 8 bits of the first, then the
/// low 4 of the first with the high 4 of the second, then the low 8 of the
/// second.
///
/// Returns `None` if any coefficient is out of range for its field, which
/// would otherwise be written as a silently truncated value.
pub fn pack_fir(coeffs: &[i16; 16]) -> Option<[u8; 20]> {
    let mut out = [0u8; 20];

    for i in 0..8 {
        let v = coeffs[i];
        if !(-128..=127).contains(&v) {
            return None;
        }
        out[i] = v as u8;
    }

    for i in (0..8).step_by(2) {
        let v0 = coeffs[8 + i];
        let v1 = coeffs[8 + i + 1];
        if !(-2048..=2047).contains(&v0) || !(-2048..=2047).contains(&v1) {
            return None;
        }
        let base = 8 + i * 3 / 2;
        out[base] = (v0 >> 4) as u8;
        out[base + 1] = (((v0 << 4) & 0xf0) as u8) | (((v1 >> 8) & 0x0f) as u8);
        out[base + 2] = (v1 & 0xff) as u8;
    }

    Some(out)
}

/// Sample rates the resampler can actually be programmed for.
///
/// Note the gap. This is not a conservative margin: the ratio field is 28 bits
/// with the low two ignored, and around 450 kHz the ratio lands on exactly
/// 0x1000_0000, which masks to zero and cannot be encoded at all. librtlsdr
/// forbids the whole 300 kHz -- 900 kHz span for that reason, and so does this.
pub const RATE_RANGES: [core::ops::RangeInclusive<u32>; 2] =
    [225_001..=300_000, 900_001..=3_200_000];

/// Whether a sample rate can be programmed.
pub fn rate_is_valid(rate_hz: u32) -> bool {
    RATE_RANGES.iter().any(|r| r.contains(&rate_hz))
}

/// The resampler ratio for a sample rate, and the rate it achieves.
///
/// The demodulator resamples by a fixed-point ratio whose low two bits are
/// ignored. The achieved rate is returned rather than assumed: for every
/// integer rate in [`RATE_RANGES`] it happens to equal the requested one, but
/// that is a property worth checking rather than trusting, since a caller that
/// reports the wrong rate to an SDR application will have it mis-tune.
pub fn sample_rate_ratio(xtal_hz: u32, rate_hz: u32) -> Option<(u16, u16, u32)> {
    if !rate_is_valid(rate_hz) {
        return None;
    }

    let ratio = ((xtal_hz as u64) << 22) / rate_hz as u64;
    let ratio = (ratio as u32) & 0x0fff_fffc;

    // Bit 27 is replicated into bit 28. Rates below ~450 kHz need a 29-bit
    // ratio, and this is how the extra bit is recovered from a 28-bit field.
    let real_ratio = ratio | ((ratio & 0x0800_0000) << 1);
    if real_ratio == 0 {
        return None;
    }
    let real_rate = (((xtal_hz as u64) << 22) / real_ratio as u64) as u32;

    Some(((ratio >> 16) as u16, (ratio & 0xffff) as u16, real_rate))
}

/// Demodulator registers holding the resampler ratio, on page 1.
pub const RSAMP_RATIO_HIGH: u16 = 0x9f;
pub const RSAMP_RATIO_LOW: u16 = 0xa1;

/// The tuner sits behind an I2C repeater in the demodulator.
///
/// Enabling it makes the RTL2832U forward I2C block transfers onto the bus the
/// tuner is on. It must be turned off again afterwards: left on, it interferes
/// with the demodulator's own use of those registers.
pub fn i2c_repeater(on: bool) -> Op {
    Op::Demod {
        page: 1,
        addr: 0x01,
        value: if on { 0x18 } else { 0x10 },
        len: 1,
    }
}

/// I2C address of the R828D, as fitted to the RTL-SDR Blog V4.
///
/// Not 0x34: that is the R820T's address on a stock dongle, and probing the
/// wrong one simply reads nothing back.
pub const R828D_I2C_ADDR: u8 = 0x74;

/// Register holding the tuner's identity.
pub const TUNER_ID_REG: u8 = 0x00;

/// The identity byte as it appears **on the wire**, before un-reversing.
///
/// The R82xx returns register contents bit-reversed, so the true content of
/// register 0 is 0x96 and what arrives is 0x69. Detection compares the wire
/// value; anything interpreting register *contents* must apply [`bitrev`]
/// first. Mixing the two conventions reads a valid tuner as absent.
pub const R82XX_ID_WIRE: u8 = 0x69;

/// The same identity after un-reversing, i.e. the true register content.
pub const R82XX_ID: u8 = 0x96;

/// The R828D's own reference crystal, which is *not* the RTL2832U's 28.8 MHz.
pub const R828D_XTAL_HZ: u32 = 16_000_000;

/// Intermediate frequency the R82xx tuners present to the demodulator.
///
/// These tuners are not zero-IF: they were designed for DVB-T, where 3.57 MHz
/// is the 6 MHz-channel IF. The demodulator has to be told to expect it.
pub const R82XX_IF_HZ: u32 = 3_570_000;

/// Writes `len` bytes to a device on the tuner I2C bus.
pub fn i2c_write(addr: u8, len: u16) -> Request {
    write(Block::I2c, addr as u16, len)
}

/// Reads `len` bytes from a device on the tuner I2C bus.
pub fn i2c_read(addr: u8, len: u16) -> Request {
    read(Block::I2c, addr as u16, len)
}

/// Undoes the bit order of a byte read back from an R82xx.
///
/// The tuner returns its registers bit-reversed. It also has no random-access
/// read: a read always starts at register 0 and walks forward, so reading
/// register `n` means reading `n + 1` bytes and taking the last.
pub fn bitrev(byte: u8) -> u8 {
    byte.reverse_bits()
}

/// Demodulator registers that configure it for an R82xx tuner.
///
/// Zero-IF is switched off and only the in-phase ADC input is enabled, because
/// the tuner delivers a real low-IF signal rather than a complex baseband one.
/// Spectrum inversion is then enabled to undo the flip that mixing down from
/// the IF introduces.
///
/// This is not specific to the V4 -- it applies to any R820T or R828D.
pub fn r82xx_demod_setup(rtl_xtal_hz: u32) -> [Op; 6] {
    let [r19, r1a, r1b] = if_freq_registers(rtl_xtal_hz, R82XX_IF_HZ);
    [
        // Disable zero-IF mode.
        Op::Demod { page: 1, addr: 0xb1, value: 0x1a, len: 1 },
        // Only the in-phase ADC input.
        Op::Demod { page: 0, addr: 0x08, value: 0x4d, len: 1 },
        r19,
        r1a,
        r1b,
        // Enable spectrum inversion.
        Op::Demod { page: 1, addr: 0x15, value: 0x01, len: 1 },
    ]
}

/// The three demodulator registers holding the IF frequency.
///
/// The value is negated and stored as a 22-bit two's complement quantity: the
/// demodulator mixes *down* by this amount, so tuning to a positive IF means
/// programming a negative shift.
pub fn if_freq_registers(rtl_xtal_hz: u32, if_hz: u32) -> [Op; 3] {
    // Computed in 64 bits: `if_hz << 22` overflows 32 bits for any realistic
    // IF, which is why the C original does this in floating point.
    let magnitude = (((if_hz as u64) << 22) / rtl_xtal_hz as u64) as u32;
    let value = (magnitude.wrapping_neg()) & 0x003f_ffff;

    [
        Op::Demod { page: 1, addr: 0x19, value: ((value >> 16) & 0x3f) as u16, len: 1 },
        Op::Demod { page: 1, addr: 0x1a, value: ((value >> 8) & 0xff) as u16, len: 1 },
        Op::Demod { page: 1, addr: 0x1b, value: (value & 0xff) as u16, len: 1 },
    ]
}

/// Undoes the spectrum inversion the V4's upconverter introduces.
///
/// Samples are interleaved 8-bit I and Q in offset binary, with 128 as zero.
/// Mixing an HF signal *up* to reach the tuner flips the spectrum, and undoing
/// that means conjugating: negate Q, leave I alone.
///
/// Negation in offset binary is `256 - q`, which for `q == 0` falls outside the
/// range and is clamped. The common shortcut `!q` is a half-LSB off and leaves
/// a small DC offset on Q; the exact form costs one comparison per sample and
/// is used here instead.
///
/// `buf` must start on an I sample. A buffer starting mid-pair would negate I
/// instead of Q, which mirrors the spectrum rather than correcting it.
pub fn negate_q(buf: &mut [u8]) {
    for pair in buf.chunks_exact_mut(2) {
        pair[1] = (256u16 - pair[1] as u16).min(255) as u8;
    }
}

/// Resets the endpoint's FIFO, discarding whatever the chip buffered.
///
/// Needed before streaming: without it the first transfers deliver samples
/// captured before the current configuration, which decode as a burst of
/// nonsense.
pub const RESET_BUFFER: &[Op] = &[
    Op::usb(usb_reg::EPA_CTL, 0x1002, 2),
    Op::usb(usb_reg::EPA_CTL, 0x0000, 2),
];

#[cfg(test)]
mod tests {
    use super::*;

    // The expected values below are the encodings librtlsdr produces. They are
    // written out literally rather than recomputed, so a change to the packing
    // has to disagree with a known-good constant instead of with itself.

    #[test]
    fn block_reads_put_the_block_in_the_high_index_byte() {
        let r = read(Block::Usb, usb_reg::SYSCTL, 1);
        assert_eq!(r.request_type, CTRL_IN);
        assert_eq!(r.value, 0x2000);
        assert_eq!(r.index, 0x0100);
    }

    #[test]
    fn block_writes_set_the_write_bit() {
        // Without 0x10 the chip treats the request as a read and the write is
        // silently dropped -- no error, no effect.
        let r = write(Block::Usb, usb_reg::SYSCTL, 1);
        assert_eq!(r.request_type, CTRL_OUT);
        assert_eq!(r.index, 0x0110);

        assert_eq!(write(Block::Sys, sys_reg::DEMOD_CTL, 1).index, 0x0210);
        assert_eq!(write(Block::I2c, 0, 1).index, 0x0610);
    }

    #[test]
    fn demod_addresses_use_a_different_layout_from_every_other_block() {
        // Shifted into the high byte with 0x20 in the low byte, and the page
        // in the index rather than the block.
        let r = demod_write(1, 0x01, 1);
        assert_eq!(r.value, 0x0120);
        assert_eq!(r.index, 0x11);

        // Arguments are (page, addr): the flush reads page 0x0a, address 1.
        let r = demod_read(0x0a, 0x01, 1);
        assert_eq!(r.value, 0x0120);
        assert_eq!(r.index, 0x0a);
    }

    #[test]
    fn demod_write_flush_reads_the_register_librtlsdr_reads() {
        let r = demod_write_flush();
        assert_eq!(r.request_type, CTRL_IN);
        assert_eq!(r.value, 0x0120);
        assert_eq!(r.index, 0x0a);
        assert_eq!(r.length, 1);
    }

    #[test]
    fn register_values_are_big_endian() {
        // Opposite to the rest of USB, so worth pinning down.
        assert_eq!(value_bytes(0x1002, 2), [0x10, 0x02]);
        assert_eq!(value_bytes(0x09, 1)[0], 0x09);
    }

    #[test]
    fn fir_packing_matches_the_known_good_encoding() {
        let packed = pack_fir(&FIR_DEFAULT).expect("defaults are in range");

        // First eight are plain signed bytes.
        assert_eq!(packed[0], (-54i16) as u8);
        assert_eq!(packed[7], 53);

        // 101 and 156 pack into three bytes: 0x06, 0x50, 0x9c.
        assert_eq!(&packed[8..11], &[0x06, 0x50, 0x9c]);
        // 215 and 273: 0x0d, 0x71, 0x11.
        assert_eq!(&packed[11..14], &[0x0d, 0x71, 0x11]);
        assert_eq!(packed.len(), 20);
    }

    #[test]
    fn fir_packing_rejects_out_of_range_coefficients() {
        // Truncating silently would detune the filter rather than fail.
        let mut c = FIR_DEFAULT;
        c[0] = 200;
        assert!(pack_fir(&c).is_none());

        let mut c = FIR_DEFAULT;
        c[8] = 4000;
        assert!(pack_fir(&c).is_none());
    }

    #[test]
    fn sample_rate_ratio_for_2048000_matches_librtlsdr() {
        let (high, low, real) = sample_rate_ratio(XTAL_HZ, 2_048_000).unwrap();
        // (28_800_000 << 22) / 2_048_000 = 0x384_0000.
        assert_eq!(high, 0x0384);
        assert_eq!(low, 0x0000);
        assert_eq!(real, 2_048_000);
    }

    #[test]
    fn every_legal_rate_is_achieved_exactly() {
        // Swept rather than sampled: this is the claim the returned rate makes,
        // and an SDR application mis-tunes by whatever it gets wrong.
        for range in RATE_RANGES {
            for rate in range {
                let (_, _, real) = sample_rate_ratio(XTAL_HZ, rate)
                    .unwrap_or_else(|| panic!("{rate} is in a legal range"));
                assert_eq!(real, rate, "rate {rate}");
            }
        }
    }

    #[test]
    fn the_forbidden_gap_is_rejected() {
        // Not a conservative margin: at 450 kHz the ratio is exactly
        // 0x1000_0000, which masks to zero and cannot be encoded. Allowing the
        // gap would divide by zero or silently program a wrong rate.
        assert!(!rate_is_valid(450_000));
        assert!(sample_rate_ratio(XTAL_HZ, 450_000).is_none());
        assert!(sample_rate_ratio(XTAL_HZ, 600_000).is_none());

        // Boundaries: the ends of both ranges are legal, just outside is not.
        assert!(sample_rate_ratio(XTAL_HZ, 225_001).is_some());
        assert!(sample_rate_ratio(XTAL_HZ, 300_000).is_some());
        assert!(sample_rate_ratio(XTAL_HZ, 900_001).is_some());
        assert!(sample_rate_ratio(XTAL_HZ, 3_200_000).is_some());
        assert!(sample_rate_ratio(XTAL_HZ, 225_000).is_none());
        assert!(sample_rate_ratio(XTAL_HZ, 300_001).is_none());
        assert!(sample_rate_ratio(XTAL_HZ, 900_000).is_none());
        assert!(sample_rate_ratio(XTAL_HZ, 3_200_001).is_none());
    }

    #[test]
    fn ratio_low_two_bits_are_always_clear() {
        // The resampler ignores them; leaving them set would make the achieved
        // rate disagree with what was programmed.
        for rate in [250_000u32, 900_001, 1_024_000, 2_400_000, 3_200_000] {
            let (high, low, _) = sample_rate_ratio(XTAL_HZ, rate).unwrap();
            let ratio = ((high as u32) << 16) | low as u32;
            assert_eq!(ratio & 0x3, 0, "rate {rate}");
        }
    }

    #[test]
    fn baseband_init_starts_with_usb_then_powers_the_demodulator() {
        // Ordering is not incidental: the endpoint is configured before the
        // demodulator is powered.
        assert!(matches!(
            BASEBAND_INIT[0],
            Op::Block {
                block: Block::Usb,
                ..
            }
        ));
        let first_sys = BASEBAND_INIT
            .iter()
            .position(|op| matches!(op, Op::Block { block: Block::Sys, .. }))
            .unwrap();
        let first_demod = BASEBAND_INIT
            .iter()
            .position(|op| matches!(op, Op::Demod { .. }))
            .unwrap();
        assert!(first_sys < first_demod, "demodulator powered before use");
    }

    #[test]
    fn v4_overrides_the_zero_if_setting_from_the_stock_sequence() {
        // The V4 is low-IF. Leaving the stock value gives a signal that looks
        // plausible and is wrong, so the override must actually differ.
        let stock = BASEBAND_INIT
            .iter()
            .find_map(|op| match op {
                Op::Demod {
                    page: 1,
                    addr: 0xb1,
                    value,
                    ..
                } => Some(*value),
                _ => None,
            })
            .expect("stock sequence sets 0xb1");
        assert_eq!(stock, 0x1b);
        assert_eq!(V4_LOW_IF[0], Op::Demod { page: 1, addr: 0xb1, value: 0x1a, len: 1 });
        assert_ne!(stock, V4_LOW_IF[0].value());
    }

    #[test]
    fn the_repeater_is_a_demod_write_not_an_i2c_one() {
        // Turning the repeater on is itself a demodulator register write; only
        // traffic afterwards goes to the I2C block.
        let on = i2c_repeater(true);
        assert_eq!(on, Op::Demod { page: 1, addr: 0x01, value: 0x18, len: 1 });
        assert_eq!(
            i2c_repeater(false),
            Op::Demod { page: 1, addr: 0x01, value: 0x10, len: 1 }
        );
        // Off is the same value the baseband init leaves there.
        assert_eq!(i2c_repeater(false).value(), 0x10);
    }

    #[test]
    fn i2c_requests_address_the_i2c_block() {
        assert_eq!(i2c_write(R828D_I2C_ADDR, 2).index, 0x0610);
        assert_eq!(i2c_write(R828D_I2C_ADDR, 2).value, 0x74);
        assert_eq!(i2c_read(R828D_I2C_ADDR, 1).index, 0x0600);
    }

    #[test]
    fn the_two_identity_constants_are_the_same_byte_seen_differently() {
        // These are not two values to choose between: one is what arrives on
        // the wire, the other the register's true content. Comparing the wrong
        // one against a read reports a working tuner as missing.
        assert_eq!(bitrev(R82XX_ID_WIRE), R82XX_ID);
        assert_eq!(bitrev(R82XX_ID), R82XX_ID_WIRE);
    }

    #[test]
    fn bitrev_is_its_own_inverse() {
        // Tuner reads come back bit-reversed; applying it twice must be a
        // no-op or reads and writes disagree.
        for b in [0x00u8, 0x69, 0x96, 0xff, 0x01, 0x80] {
            assert_eq!(bitrev(bitrev(b)), b);
        }
        assert_eq!(bitrev(R82XX_ID_WIRE), R82XX_ID);
    }

    #[test]
    fn if_frequency_is_programmed_as_a_negative_shift() {
        // 3.57 MHz against a 28.8 MHz crystal. The demodulator mixes down, so
        // a positive IF is programmed as a negative number: 519918 negated,
        // kept to 22 bits.
        let [r19, r1a, r1b] = if_freq_registers(XTAL_HZ, R82XX_IF_HZ);
        assert_eq!(r19.value(), 0x38);
        assert_eq!(r1a.value(), 0x11);
        assert_eq!(r1b.value(), 0x12);
        assert_eq!(r19, Op::Demod { page: 1, addr: 0x19, value: 0x38, len: 1 });
    }

    #[test]
    fn if_frequency_math_does_not_overflow_32_bits() {
        // if_hz << 22 exceeds 32 bits for any realistic IF; a 32-bit
        // intermediate silently wraps and programs a wrong frequency.
        assert!((R82XX_IF_HZ as u64) << 22 > u32::MAX as u64);
        let [r19, _, _] = if_freq_registers(XTAL_HZ, R82XX_IF_HZ);
        assert!(r19.value() <= 0x3f, "top register is six bits");
    }

    #[test]
    fn zero_if_programs_a_zero_shift() {
        let [r19, r1a, r1b] = if_freq_registers(XTAL_HZ, 0);
        assert_eq!((r19.value(), r1a.value(), r1b.value()), (0, 0, 0));
    }

    #[test]
    fn r82xx_setup_disables_zero_if_that_baseband_init_enabled() {
        // BASEBAND_INIT leaves 0xb1 at 0x1b (zero-IF). An R82xx is low-IF, so
        // this must override it -- applying only the baseband sequence gives a
        // signal that looks plausible and is wrong.
        let setup = r82xx_demod_setup(XTAL_HZ);
        let b1 = setup
            .iter()
            .find_map(|op| match op {
                Op::Demod { page: 1, addr: 0xb1, value, .. } => Some(*value),
                _ => None,
            })
            .expect("setup sets 0xb1");
        assert_eq!(b1, 0x1a);
        assert_ne!(b1, 0x1b, "must differ from the baseband default");
    }

    #[test]
    fn negating_q_leaves_i_untouched() {
        let mut buf = [10u8, 200, 30, 40];
        negate_q(&mut buf);
        assert_eq!(buf[0], 10, "I unchanged");
        assert_eq!(buf[2], 30, "I unchanged");
        assert_eq!(buf[1], 56, "256 - 200");
        assert_eq!(buf[3], 216, "256 - 40");
    }

    #[test]
    fn negating_q_is_symmetric_about_the_zero_point() {
        // 128 is zero in offset binary, so it must be its own negation, and
        // values either side must swap.
        let mut buf = [0u8, 128, 0, 129, 0, 127];
        negate_q(&mut buf);
        assert_eq!(buf[1], 128, "zero negates to itself");
        assert_eq!(buf[3], 127);
        assert_eq!(buf[5], 129);
    }

    #[test]
    fn negating_q_twice_is_a_no_op_except_at_the_clamp() {
        for q in 1..=255u8 {
            let mut buf = [0u8, q];
            negate_q(&mut buf);
            negate_q(&mut buf);
            assert_eq!(buf[1], q, "q={q} did not round-trip");
        }
        // q == 0 has no representable negation and clamps, so it is the one
        // value that does not survive a round trip.
        let mut buf = [0u8, 0];
        negate_q(&mut buf);
        assert_eq!(buf[1], 255);
    }

    #[test]
    fn negating_q_ignores_a_trailing_odd_byte() {
        // A split transfer can leave half a pair; touching it would negate an
        // I sample.
        let mut buf = [10u8, 20, 30];
        negate_q(&mut buf);
        assert_eq!(buf[2], 30);
    }

    #[test]
    fn ops_round_trip_into_requests() {
        let op = Op::usb(usb_reg::EPA_CTL, 0x1002, 2);
        let r = op.request();
        assert_eq!(r.request_type, CTRL_OUT);
        assert_eq!(r.value, 0x2148);
        assert_eq!(r.index, 0x0110);
        assert_eq!(value_bytes(op.value(), op.len()), [0x10, 0x02]);
    }
}
