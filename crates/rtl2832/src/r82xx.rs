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
/// The second value says whether the signal goes through the upconverter.
pub fn upconverted(rf_hz: u32, is_blog_v4: bool) -> (u32, bool) {
    if is_blog_v4 && rf_hz < V4_XTAL_HZ {
        (rf_hz + V4_XTAL_HZ, true)
    } else {
        (rf_hz, false)
    }
}

/// Whether the V4's upconverter flips the spectrum.
///
/// It does not: it adds the crystal frequency, and a sum keeps the order of
/// the frequencies. This was `true` until 21 Dec 2026, when the first test
/// on the air put 40 m upside down -- strong stations on the wrong side of
/// the centre and not one FT8 decode in nine slots.
pub const V4_UPCONVERTER_INVERTS: bool = false;

/// The R828D input a frequency reaches on a Blog V4, as register bits.
///
/// The V4 splits the antenna three ways and feeds each branch to its own
/// tuner input. Below the crystal frequency the signal goes through the
/// upconverter and arrives on cable input 2, which is off after
/// [`REG_INIT`]; there the air input is switched off so VHF and UHF from the
/// same antenna do not mix in. Everything else keeps the air input, which
/// is what ADS-B and AIS were verified on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct InputSelect {
    /// Register 0x05 bits under [`INPUT_MASK_05`]: bit 6 cable 1 on,
    /// bit 5 air input off.
    pub reg05: u8,
    /// Register 0x06 bits under [`INPUT_MASK_06`]: bit 3 cable 2 on.
    pub reg06: u8,
}

pub const INPUT_MASK_05: u8 = 0x60;
pub const INPUT_MASK_06: u8 = 0x08;

/// Which input `rf_hz` is received on; see [`InputSelect`].
pub fn v4_input(rf_hz: u32) -> InputSelect {
    if upconverted(rf_hz, true).1 {
        InputSelect { reg05: 0x20, reg06: 0x08 }
    } else {
        InputSelect { reg05: 0x00, reg06: 0x00 }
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

/// Incremental LNA gain at each index, in tenths of a dB.
///
/// Increments, not absolutes: index `n`'s gain is the sum of entries 1..=n.
/// The steps are markedly uneven -- 4.0 dB at index 3, 0.5 dB at index 13 --
/// which is why the distribution below walks the table rather than scaling.
pub const LNA_GAIN_STEPS: [i16; 16] = [0, 9, 13, 40, 38, 13, 31, 22, 26, 31, 26, 14, 19, 5, 35, 13];

/// Incremental mixer gain at each index, in tenths of a dB.
///
/// Note the final entry is negative: the last step loses gain.
pub const MIXER_GAIN_STEPS: [i16; 16] = [0, 5, 10, 10, 19, 9, 10, 25, 17, 10, 8, 16, 13, 6, 3, -8];

/// Gains the tuner can actually be set to, in tenths of a dB.
///
/// An SDR application asks for the list and then picks from it; offering a
/// value outside it means the application believes it is at a gain the
/// hardware never selected.
pub const SUPPORTED_GAINS: [i16; 29] = [
    0, 9, 14, 27, 37, 77, 87, 125, 144, 157, 166, 197, 207, 229, 254, 280, 297, 328, 338, 364,
    372, 386, 402, 421, 434, 439, 445, 480, 496,
];

/// LNA and mixer indices realising a requested gain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GainPlan {
    pub lna_index: u8,
    pub mix_index: u8,
    /// Gain actually reached, in tenths of a dB. Rarely equals the request.
    pub total_tenth_db: i16,
}

/// Highest gain the stepping actually reaches, in tenths of a dB.
pub const MAX_GAIN_TENTH_DB: i16 = 496;

/// Distributes a requested gain across the LNA and mixer stages.
///
/// The two stages are stepped alternately until the total reaches the request,
/// which is what the reference does. It is not an optimal split -- a search
/// would land closer -- but the gain tables were characterised against this
/// walk, so reproducing it is what makes the reported figure meaningful.
///
/// The request is first clamped to [`MAX_GAIN_TENTH_DB`]. The last mixer step
/// is *negative*, so an unclamped request beyond the maximum takes that step
/// and ends up at 488 -- less gain than asking for 496. Within the clamp the
/// result is monotonic in the request, which is what a caller sweeping gain
/// expects.
pub fn plan_gain(requested_tenth_db: i16) -> GainPlan {
    let requested_tenth_db = requested_tenth_db.min(MAX_GAIN_TENTH_DB);
    let mut total: i16 = 0;
    let mut lna_index: u8 = 0;
    let mut mix_index: u8 = 0;

    for _ in 0..15 {
        if total >= requested_tenth_db {
            break;
        }
        if (lna_index as usize) + 1 < LNA_GAIN_STEPS.len() {
            lna_index += 1;
            total += LNA_GAIN_STEPS[lna_index as usize];
        }
        if total >= requested_tenth_db {
            break;
        }
        if (mix_index as usize) + 1 < MIXER_GAIN_STEPS.len() {
            mix_index += 1;
            total += MIXER_GAIN_STEPS[mix_index as usize];
        }
    }

    GainPlan {
        lna_index,
        mix_index,
        total_tenth_db: total,
    }
}

/// VGA setting used in manual gain mode, 16.3 dB.
pub const VGA_MANUAL: u8 = 0x08;
/// VGA setting used in automatic gain mode, 26.5 dB.
pub const VGA_AUTO: u8 = 0x0b;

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
    fn gain_zero_selects_the_lowest_indices() {
        let p = plan_gain(0);
        assert_eq!((p.lna_index, p.mix_index, p.total_tenth_db), (0, 0, 0));
    }

    #[test]
    fn gain_is_monotonic_in_the_request() {
        // Swept at every tenth of a dB, not sampled: the one reversal in this
        // algorithm is a single step wide and a coarse sweep steps over it.
        let mut previous = -1;
        for request in 0..=(MAX_GAIN_TENTH_DB + 100) {
            let p = plan_gain(request);
            assert!(
                p.total_tenth_db >= previous,
                "request {request} gave {} after {previous}",
                p.total_tenth_db
            );
            previous = p.total_tenth_db;
        }
    }

    #[test]
    fn asking_beyond_the_maximum_does_not_reduce_gain() {
        // The final mixer step is negative. Unclamped, a request past the top
        // takes it and lands at 488 -- quieter than asking for 496, which is
        // the sort of thing that reads as a broken antenna.
        assert_eq!(plan_gain(MAX_GAIN_TENTH_DB).total_tenth_db, MAX_GAIN_TENTH_DB);
        assert_eq!(plan_gain(1000).total_tenth_db, MAX_GAIN_TENTH_DB);
        assert_eq!(plan_gain(i16::MAX).total_tenth_db, MAX_GAIN_TENTH_DB);
    }

    #[test]
    fn the_maximum_matches_the_advertised_gain_list() {
        assert_eq!(
            MAX_GAIN_TENTH_DB,
            *SUPPORTED_GAINS.last().unwrap(),
            "the top of the advertised list must be reachable"
        );
    }

    #[test]
    fn gain_reaches_the_request_when_it_can() {
        // The walk stops as soon as it meets or exceeds the request, so the
        // achieved gain is at least what was asked for, up to the maximum.
        for request in [50i16, 100, 200, 300, 400] {
            let p = plan_gain(request);
            assert!(
                p.total_tenth_db >= request,
                "request {request} reached only {}",
                p.total_tenth_db
            );
        }
    }

    #[test]
    fn gain_saturates_rather_than_running_off_the_tables() {
        let p = plan_gain(i16::MAX);
        assert!((p.lna_index as usize) < LNA_GAIN_STEPS.len());
        assert!((p.mix_index as usize) < MIXER_GAIN_STEPS.len());
    }

    #[test]
    fn the_supported_gain_list_is_sorted_and_starts_at_zero() {
        // An application picks from this list; unsorted or duplicated entries
        // make its own nearest-value search misbehave.
        assert_eq!(SUPPORTED_GAINS[0], 0);
        for pair in SUPPORTED_GAINS.windows(2) {
            assert!(pair[1] > pair[0], "not strictly ascending at {pair:?}");
        }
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
        let (f, via) = upconverted(7_100_000, true);
        assert_eq!(f, 7_100_000 + V4_XTAL_HZ);
        assert!(via);

        // At and above the crystal, straight through.
        let (f, via) = upconverted(V4_XTAL_HZ, true);
        assert_eq!(f, V4_XTAL_HZ);
        assert!(!via);

        // A stock dongle never upconverts.
        let (f, via) = upconverted(7_100_000, false);
        assert_eq!(f, 7_100_000);
        assert!(!via);
    }

    #[test]
    fn hf_is_taken_from_cable_2_and_the_rest_from_the_air_input() {
        let hf = v4_input(7_074_000);
        assert_eq!((hf.reg05, hf.reg06), (0x20, 0x08), "air off, cable 2 on");
        // Everything above the crystal is left as REG_INIT has it.
        for f in [V4_XTAL_HZ, 50_313_000, 162_000_000, 1_090_000_000] {
            let i = v4_input(f);
            assert_eq!(i.reg05, REG_INIT[0] & INPUT_MASK_05, "{f}");
            assert_eq!(i.reg06, REG_INIT[1] & INPUT_MASK_06, "{f}");
        }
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
