//! Rafael Micro R820T / R828D tuner.
//!
//! # Provenance
//!
//! The register values and the PLL algorithm here follow `rs-rtl` (MIT,
//! Copyright 2025 Xavier Olive), which in turn tracks librtlsdr (GPL-2.0). Most
//! of what follows is dictated by the silicon -- the divider arithmetic and
//! register encodings are what the part requires -- which is why independent
//! implementations converge on the same values.
//!
//! # Reading and writing
//!
//! The tuner is reached through the demodulator's I2C repeater. Two asymmetries
//! matter and are easy to get wrong:
//!
//! - Reads always begin at register 0 and walk forward. There is no
//!   random-access read, so reading register `n` means reading `n + 1` bytes.
//! - Read data arrives bit-reversed. Writes do not.
//!
//! Registers below 0x05 are read-only status; 0x05 through 0x1f are writeable
//! and are kept in a shadow copy here, because the read path is too awkward to
//! use for read-modify-write.

use crate::Op;

/// First writeable register.
pub const SHADOW_START: u8 = 0x05;
/// Number of writeable registers, 0x05 through 0x1f.
pub const NUM_REGS: usize = 27;

/// Crystal feeding the tuner on an RTL-SDR Blog V4.
///
/// Note this is the RTL2832U's 28.8 MHz crystal, *not* the 16 MHz that a
/// stock R828D uses. librtlsdr assigns 16 MHz to every R828D; on a V4 that is
/// wrong by a factor of 1.8 and every computed frequency comes out wrong.
pub const V4_XTAL_HZ: u32 = 28_800_000;
/// Crystal on a non-Blog R828D.
pub const STOCK_R828D_XTAL_HZ: u32 = 16_000_000;

/// VCO tuning range, in kHz.
pub const VCO_MIN_KHZ: u32 = 1_770_000;
pub const VCO_MAX_KHZ: u32 = VCO_MIN_KHZ * 2;

/// VCO power reference, which differs by part and also bounds `nint`.
pub const VCO_POWER_REF_R828D: u8 = 1;
pub const VCO_POWER_REF_R820T: u8 = 2;

/// Register values loaded at init, for 0x05 through 0x1f.
pub const REG_INIT: [u8; NUM_REGS] = [
    0x83, 0x32, 0x75, // 0x05..0x07
    0xc0, 0x40, 0xd6, 0x6c, // 0x08..0x0b
    0xf5, 0x63, 0x75, 0x68, // 0x0c..0x0f
    0x6c, 0x83, 0x80, 0x00, // 0x10..0x13
    0x0f, 0x00, 0xc0, 0x30, // 0x14..0x17
    0x48, 0xcc, 0x60, 0x00, // 0x18..0x1b
    0x54, 0xae, 0x4a, 0xc0, // 0x1c..0x1f
];

/// Tracking filter and RF mux settings for a band.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FreqRange {
    /// Lowest LO frequency, in MHz, this entry applies to.
    pub from_mhz: u32,
    /// Open-drain control, register 0x17 bit 3.
    pub open_d: u8,
    /// RF mux and poly mux, register 0x1a under mask 0xc3.
    pub rf_mux_ploy: u8,
    /// Tracking filter band, register 0x1b.
    pub tf_c: u8,
    /// Crystal capacitor selection, register 0x10 under mask 0x0b.
    pub xtal_cap: u8,
}

/// Band table, ascending. The applicable entry is the last one whose
/// `from_mhz` does not exceed the LO frequency.
pub const FREQ_RANGES: &[FreqRange] = &[
    FreqRange { from_mhz: 0, open_d: 0x08, rf_mux_ploy: 0x02, tf_c: 0xdf, xtal_cap: 0x00 },
    FreqRange { from_mhz: 50, open_d: 0x08, rf_mux_ploy: 0x02, tf_c: 0xbe, xtal_cap: 0x00 },
    FreqRange { from_mhz: 55, open_d: 0x08, rf_mux_ploy: 0x02, tf_c: 0x8b, xtal_cap: 0x00 },
    FreqRange { from_mhz: 60, open_d: 0x08, rf_mux_ploy: 0x02, tf_c: 0x7b, xtal_cap: 0x00 },
    FreqRange { from_mhz: 65, open_d: 0x08, rf_mux_ploy: 0x02, tf_c: 0x69, xtal_cap: 0x00 },
    FreqRange { from_mhz: 70, open_d: 0x08, rf_mux_ploy: 0x02, tf_c: 0x58, xtal_cap: 0x00 },
    FreqRange { from_mhz: 75, open_d: 0x00, rf_mux_ploy: 0x02, tf_c: 0x44, xtal_cap: 0x00 },
    FreqRange { from_mhz: 80, open_d: 0x00, rf_mux_ploy: 0x02, tf_c: 0x44, xtal_cap: 0x00 },
    FreqRange { from_mhz: 90, open_d: 0x00, rf_mux_ploy: 0x02, tf_c: 0x34, xtal_cap: 0x00 },
    FreqRange { from_mhz: 100, open_d: 0x00, rf_mux_ploy: 0x02, tf_c: 0x34, xtal_cap: 0x00 },
    FreqRange { from_mhz: 110, open_d: 0x00, rf_mux_ploy: 0x02, tf_c: 0x24, xtal_cap: 0x00 },
    FreqRange { from_mhz: 120, open_d: 0x00, rf_mux_ploy: 0x02, tf_c: 0x24, xtal_cap: 0x00 },
    FreqRange { from_mhz: 140, open_d: 0x00, rf_mux_ploy: 0x02, tf_c: 0x14, xtal_cap: 0x00 },
    FreqRange { from_mhz: 180, open_d: 0x00, rf_mux_ploy: 0x02, tf_c: 0x13, xtal_cap: 0x00 },
    FreqRange { from_mhz: 220, open_d: 0x00, rf_mux_ploy: 0x02, tf_c: 0x13, xtal_cap: 0x00 },
    FreqRange { from_mhz: 250, open_d: 0x00, rf_mux_ploy: 0x02, tf_c: 0x11, xtal_cap: 0x00 },
    FreqRange { from_mhz: 280, open_d: 0x00, rf_mux_ploy: 0x02, tf_c: 0x00, xtal_cap: 0x00 },
    FreqRange { from_mhz: 310, open_d: 0x00, rf_mux_ploy: 0x41, tf_c: 0x00, xtal_cap: 0x00 },
    FreqRange { from_mhz: 450, open_d: 0x00, rf_mux_ploy: 0x41, tf_c: 0x00, xtal_cap: 0x00 },
    FreqRange { from_mhz: 588, open_d: 0x00, rf_mux_ploy: 0x40, tf_c: 0x00, xtal_cap: 0x00 },
    FreqRange { from_mhz: 650, open_d: 0x00, rf_mux_ploy: 0x40, tf_c: 0x00, xtal_cap: 0x00 },
];

/// Selects the band entry for an LO frequency.
pub fn band_for(lo_hz: u32) -> &'static FreqRange {
    let mhz = lo_hz / 1_000_000;
    let mut chosen = &FREQ_RANGES[0];
    for range in FREQ_RANGES {
        if mhz >= range.from_mhz {
            chosen = range;
        }
    }
    chosen
}

/// The frequency the tuner is actually asked for, given a wanted RF frequency.
///
/// Below its crystal frequency the Blog V4 cannot tune directly, so it mixes
/// the input up by the crystal frequency first. Asking the tuner for the bare
/// HF frequency instead produces a PLL setting that locks but receives nothing.
///
/// The upconversion also inverts the spectrum, which the consumer must undo by
/// negating Q.
pub fn upconverted(rf_hz: u32, is_blog_v4: bool) -> (u32, bool) {
    if is_blog_v4 && rf_hz < V4_XTAL_HZ {
        (rf_hz + V4_XTAL_HZ, true)
    } else {
        (rf_hz, false)
    }
}

/// PLL register values for one frequency.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PllPlan {
    /// Mixer divider actually used.
    pub mix_div: u8,
    /// Divider code for register 0x10 bits [7:5], already adjusted for VCO
    /// fine tune.
    pub div_num: u8,
    /// Integer part of the divider.
    pub nint: u8,
    /// Fractional part, driving the sigma-delta modulator.
    pub sdm: u16,
    /// Value for register 0x14, encoding Ni and Si.
    pub reg14: u8,
}

impl PllPlan {
    /// Whether the sigma-delta modulator should be switched off.
    ///
    /// An exactly-integer divide needs no fractional part, and leaving the
    /// modulator running adds noise for nothing.
    pub fn sdm_disabled(&self) -> bool {
        self.sdm == 0
    }
}

/// Computes the PLL settings for an LO frequency.
///
/// `vco_fine_tune` comes from bits [5:4] of tuner register 0x04, read before
/// programming. Returns `None` if the frequency cannot be synthesised.
pub fn plan_pll(
    xtal_hz: u32,
    lo_hz: u32,
    vco_fine_tune: u8,
    vco_power_ref: u8,
) -> Option<PllPlan> {
    // Rounded to kHz, matching the reference: the band comparison is done in
    // kHz and truncating instead of rounding moves the boundary by up to 1 kHz.
    let freq_khz = (lo_hz + 500) / 1000;

    // Pick the smallest mixer divider that puts the VCO in range.
    let mut mix_div: u32 = 2;
    let mut div_num: u8 = 0;
    let mut found = false;
    while mix_div <= 64 {
        let vco_khz = freq_khz.saturating_mul(mix_div);
        if vco_khz >= VCO_MIN_KHZ && vco_khz < VCO_MAX_KHZ {
            let mut buf = mix_div;
            while buf > 2 {
                buf >>= 1;
                div_num += 1;
            }
            found = true;
            break;
        }
        mix_div <<= 1;
    }
    if !found {
        return None;
    }

    // Nudge the divider code by how the VCO is actually running.
    if vco_fine_tune > vco_power_ref {
        div_num = div_num.wrapping_sub(1);
    } else if vco_fine_tune < vco_power_ref {
        div_num = div_num.wrapping_add(1);
    }

    // 16.16 fixed point, rounded. Computed in 64 bits: `65536 * vco_freq`
    // overflows 32 bits for every frequency this part can tune.
    let vco_hz = lo_hz as u64 * mix_div as u64;
    let vco_div = (xtal_hz as u64 + 65536 * vco_hz) / (2 * xtal_hz as u64);
    let nint_wide = vco_div / 65536;
    let sdm = (vco_div % 65536) as u16;

    if vco_power_ref == 0 || nint_wide > (128 / vco_power_ref as u64) - 1 {
        return None;
    }
    let nint = nint_wide as u8;

    // nint = 4 * Ni + Si + 13, packed as Ni in the low six bits and Si above.
    let ni = nint.wrapping_sub(13) / 4;
    let si = nint.wrapping_sub(4 * ni).wrapping_sub(13);

    Some(PllPlan {
        mix_div: mix_div as u8,
        div_num,
        nint,
        sdm,
        reg14: ni.wrapping_add(si << 6),
    })
}

/// Bit in tuner register 0x02 that reports PLL lock.
///
/// Because reads start at register 0, checking it means reading three bytes
/// and looking at the third.
pub const PLL_LOCK_BIT: u8 = 0x40;

/// Longest I2C message the RTL2832U's repeater will carry, address byte
/// included.
///
/// Writing the whole initial register set in one transfer fails outright --
/// the demodulator does not split it, it just rejects it.
pub const MAX_I2C_MSG_LEN: usize = 8;

/// I2C address of the R828D.
pub const R828D_ADDR: u8 = crate::R828D_I2C_ADDR;

/// Enables the demodulator's I2C repeater around tuner traffic.
pub fn repeater(on: bool) -> Op {
    crate::i2c_repeater(on)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::R82XX_IF_HZ;

    /// LO for a wanted RF frequency: the tuner is asked for RF plus the IF.
    fn lo(rf: u32) -> u32 {
        rf + R82XX_IF_HZ
    }

    #[test]
    fn init_array_covers_every_writeable_register() {
        assert_eq!(REG_INIT.len(), NUM_REGS);
        assert_eq!(SHADOW_START as usize + NUM_REGS - 1, 0x1f);
    }

    // Vectors computed independently from the algorithm, not by running it.

    #[test]
    fn pll_plan_for_broadcast_fm() {
        let p = plan_pll(V4_XTAL_HZ, lo(100_000_000), 0, VCO_POWER_REF_R828D).unwrap();
        assert_eq!(p.mix_div, 32);
        assert_eq!(p.nint, 57);
        assert_eq!(p.sdm, 35317);
        assert_eq!(p.reg14, 11);
        assert!(!p.sdm_disabled());
    }

    #[test]
    fn pll_plan_for_433_and_868_and_1090() {
        let p = plan_pll(V4_XTAL_HZ, lo(433_920_000), 0, VCO_POWER_REF_R828D).unwrap();
        assert_eq!((p.mix_div, p.nint, p.sdm, p.reg14), (8, 60, 49971, 203));

        let p = plan_pll(V4_XTAL_HZ, lo(868_000_000), 0, VCO_POWER_REF_R828D).unwrap();
        assert_eq!((p.mix_div, p.nint, p.sdm, p.reg14), (4, 60, 34452, 203));

        // ADS-B, the highest of these and the smallest divider.
        let p = plan_pll(V4_XTAL_HZ, lo(1_090_000_000), 0, VCO_POWER_REF_R828D).unwrap();
        assert_eq!((p.mix_div, p.nint, p.sdm, p.reg14), (2, 37, 63647, 6));
    }

    #[test]
    fn si_is_encoded_in_the_high_bits_of_reg14() {
        // 433.92 MHz gives Ni=11, Si=3 -> 11 | (3 << 6) = 203. If Si were
        // dropped the PLL would be programmed 3 steps off and still lock.
        let p = plan_pll(V4_XTAL_HZ, lo(433_920_000), 0, VCO_POWER_REF_R828D).unwrap();
        assert_eq!(p.reg14 & 0x3f, 11, "Ni in the low six bits");
        assert_eq!(p.reg14 >> 6, 3, "Si above it");
    }

    #[test]
    fn vco_fine_tune_moves_the_divider_code_either_way() {
        let base = plan_pll(V4_XTAL_HZ, lo(100_000_000), 1, VCO_POWER_REF_R828D).unwrap();
        let high = plan_pll(V4_XTAL_HZ, lo(100_000_000), 2, VCO_POWER_REF_R828D).unwrap();
        let low = plan_pll(V4_XTAL_HZ, lo(100_000_000), 0, VCO_POWER_REF_R828D).unwrap();
        assert_eq!(high.div_num, base.div_num - 1);
        assert_eq!(low.div_num, base.div_num + 1);
        // The mixer divider itself is unaffected; only the code moves.
        assert_eq!(high.mix_div, base.mix_div);
    }

    #[test]
    fn the_vco_is_always_left_inside_its_range() {
        // The whole point of choosing mix_div. A frequency that lands outside
        // locks unreliably or not at all.
        for rf in (24_000_000u32..=1_700_000_000).step_by(7_000_000) {
            let f = lo(rf);
            if let Some(p) = plan_pll(V4_XTAL_HZ, f, 0, VCO_POWER_REF_R828D) {
                let vco_khz = ((f + 500) / 1000) as u64 * p.mix_div as u64;
                assert!(
                    vco_khz >= VCO_MIN_KHZ as u64 && vco_khz < VCO_MAX_KHZ as u64,
                    "rf {rf}: vco {vco_khz} kHz outside range"
                );
                assert!(p.mix_div.is_power_of_two());
            }
        }
    }

    #[test]
    fn frequencies_below_the_vco_range_are_refused() {
        // Even at mix_div 64 the VCO cannot reach; returning a plan anyway
        // would program a PLL that never locks.
        assert!(plan_pll(V4_XTAL_HZ, 1_000_000, 0, VCO_POWER_REF_R828D).is_none());
    }

    #[test]
    fn blog_v4_upconverts_only_below_its_crystal() {
        let (f, inverted) = upconverted(7_100_000, true);
        assert_eq!(f, 7_100_000 + V4_XTAL_HZ);
        assert!(inverted, "upconversion flips the spectrum");

        // At and above the crystal, straight through.
        let (f, inverted) = upconverted(V4_XTAL_HZ, true);
        assert_eq!(f, V4_XTAL_HZ);
        assert!(!inverted);

        // A stock dongle never upconverts.
        let (f, inverted) = upconverted(7_100_000, false);
        assert_eq!(f, 7_100_000);
        assert!(!inverted);
    }

    #[test]
    fn an_upconverted_hf_frequency_is_synthesisable() {
        // 40m amateur band. The bare 7.1 MHz is far below the VCO range and
        // would be refused; upconverted it tunes.
        assert!(plan_pll(V4_XTAL_HZ, lo(7_100_000), 0, VCO_POWER_REF_R828D).is_none());

        let (rf, _) = upconverted(7_100_000, true);
        let p = plan_pll(V4_XTAL_HZ, lo(rf), 0, VCO_POWER_REF_R828D).unwrap();
        assert_eq!((p.mix_div, p.nint, p.sdm, p.reg14), (64, 43, 56070, 135));
    }

    #[test]
    fn the_stock_crystal_gives_different_settings_from_the_v4_one() {
        // librtlsdr assigns 16 MHz to every R828D. On a V4 that is wrong, and
        // the resulting plan differs -- silently, since both lock.
        let v4 = plan_pll(V4_XTAL_HZ, lo(100_000_000), 0, VCO_POWER_REF_R828D).unwrap();
        let stock = plan_pll(STOCK_R828D_XTAL_HZ, lo(100_000_000), 0, VCO_POWER_REF_R828D);
        assert_ne!(Some(v4), stock);
    }

    #[test]
    fn band_selection_takes_the_last_entry_not_the_first_match() {
        // Ascending table: a naive "first entry at or above" picks the wrong
        // band everywhere except the boundaries.
        assert_eq!(band_for(0).from_mhz, 0);
        assert_eq!(band_for(103_570_000).from_mhz, 100);
        assert_eq!(band_for(99_000_000).from_mhz, 90);
        assert_eq!(band_for(2_000_000_000).from_mhz, 650);
        // Exactly on a boundary takes that band.
        assert_eq!(band_for(50_000_000).from_mhz, 50);
    }

    #[test]
    fn sdm_is_disabled_only_on_an_exact_divide() {
        let p = plan_pll(V4_XTAL_HZ, lo(100_000_000), 0, VCO_POWER_REF_R828D).unwrap();
        assert!(!p.sdm_disabled());
        // Construct the exact case directly rather than hunting for one.
        let exact = PllPlan { sdm: 0, ..p };
        assert!(exact.sdm_disabled());
    }
}
