//! RTL2832U bring-up and sample streaming.
//!
//! Staged deliberately: this brings up the demodulator and starts the sample
//! stream *without* configuring the R828D tuner. The chip streams from its
//! bulk endpoint regardless -- the samples are noise rather than a signal, but
//! they arrive at the full rate. That makes throughput measurable before the
//! tuner driver exists, and separates "the transfer layer cannot keep up" from
//! "the tuner is programmed wrong", which are otherwise easy to confuse.
//!
//! Register encodings live in the `rtl2832` crate, where they are tested.

use embassy_time::{Duration, Instant};
use imxrt_usbh::{ControlPipe, Endpoint, Error, SetupPacket};
use rtl2832 as rtl;

/// Realtek's vendor ID; the RTL-SDR Blog V4 reports 0x2838.
pub const VENDOR_ID: u16 = 0x0bda;
pub const PRODUCT_IDS: [u16; 2] = [0x2832, 0x2838];

/// Sample rate to bring up at. 2.048 Msps is the rate the throughput target
/// is stated against: two bytes per sample, I and Q, so ~4 MB/s.
pub const SAMPLE_RATE: u32 = 2_048_000;

/// Frequencies exercised at bring-up, one per band the tracking filter
/// selects, plus an HF one that only works via the V4's upconverter.
///
/// PLL lock is an objective answer from the hardware, so this is a real test
/// of the divider arithmetic rather than a plausibility check.
const TUNE_CHECKS: &[u32] = &[
    7_100_000,     // 40 m, below the crystal -- upconverted
    100_000_000,   // broadcast FM
    433_920_000,   // ISM
    868_000_000,   // ISM
    1_090_000_000, // ADS-B
];

/// Where to leave the tuner after bring-up.
pub const DEFAULT_FREQ: u32 = 100_000_000;

/// What bring-up settled on, for the sample consumers that follow.
#[derive(Clone, Copy, Debug)]
pub struct SdrState {
    /// Whether samples need Q negation -- true only below 28.8 MHz.
    pub spectrum_inverted: bool,
}

/// The sample rate currently programmed, for anything that needs to label a
/// span without holding the tuner.
pub static CURRENT_RATE: core::sync::atomic::AtomicU32 =
    core::sync::atomic::AtomicU32::new(SAMPLE_RATE);

pub fn is_rtlsdr(vendor: u16, product: u16) -> bool {
    vendor == VENDOR_ID && PRODUCT_IDS.contains(&product)
}

/// Performs one vendor request against the chip.
async fn control(
    pipe: &mut ControlPipe<2>,
    ep: Endpoint,
    request: rtl::Request,
    data: &mut [u8],
) -> Result<usize, Error> {
    let setup = SetupPacket {
        request_type: request.request_type,
        request: request.request,
        value: request.value,
        index: request.index,
        length: request.length,
    };
    pipe.transfer(ep, setup, data).await
}

/// Applies one initialisation step.
///
/// Demodulator writes are followed by a read. librtlsdr does this after every
/// demodulator write and does not explain why; without it writes intermittently
/// fail to land, which presents as flaky hardware rather than as a bug.
async fn apply(pipe: &mut ControlPipe<2>, ep: Endpoint, op: rtl::Op) -> Result<(), Error> {
    let mut bytes = rtl::value_bytes(op.value(), op.len());
    control(pipe, ep, op.request(), &mut bytes[..op.len() as usize]).await?;

    if matches!(op, rtl::Op::Demod { .. }) {
        let mut flush = [0u8; 1];
        control(pipe, ep, rtl::demod_write_flush(), &mut flush).await?;
    }
    Ok(())
}

/// Reads one register from a device on the tuner I2C bus.
///
/// The repeater is switched on around the transfer and off again afterwards;
/// left on it interferes with the demodulator's own use of those registers.
///
/// The R82xx has no random-access read -- a read always begins at register 0
/// and walks forward -- so this reads `reg + 1` bytes and takes the last.
///
/// Returns the byte **as it arrived**. The R82xx sends register contents
/// bit-reversed, and un-reversing here would be wrong for identity checks,
/// which compare against the wire value. Callers that want the register's true
/// content apply `bitrev` themselves.
async fn read_tuner_reg(
    pipe: &mut ControlPipe<2>,
    ep: Endpoint,
    addr: u8,
    reg: u8,
) -> Result<u8, Error> {
    apply(pipe, ep, rtl::i2c_repeater(true)).await?;

    let mut out = [reg];
    let write = control(pipe, ep, rtl::i2c_write(addr, 1), &mut out).await;

    let count = reg as usize + 1;
    let mut buf = [0u8; 32];
    let read = if write.is_ok() {
        control(pipe, ep, rtl::i2c_read(addr, count as u16), &mut buf[..count]).await
    } else {
        Err(Error::TransferFailed)
    };

    // Turned off even if the transfer failed: leaving the repeater on would
    // break every demodulator write that follows.
    apply(pipe, ep, rtl::i2c_repeater(false)).await?;

    read?;
    Ok(buf[count - 1])
}

/// Identifies the tuner behind the demodulator.
///
/// A `None` here is not an error at this stage: the sample stream works
/// without a tuner, it just carries noise.
async fn detect_tuner(pipe: &mut ControlPipe<2>, ep: Endpoint) -> Option<u8> {
    match read_tuner_reg(pipe, ep, rtl::R828D_I2C_ADDR, rtl::TUNER_ID_REG).await {
        Ok(id) if id == rtl::R82XX_ID_WIRE => {
            defmt::info!("tuner: Rafael Micro R828D at I2C {=u8:#04x}", rtl::R828D_I2C_ADDR);
            Some(id)
        }
        Ok(id) => {
            defmt::warn!(
                "tuner: unexpected id {=u8:#04x} at I2C {=u8:#04x} (expected {=u8:#04x})",
                id,
                rtl::R828D_I2C_ADDR,
                rtl::R82XX_ID_WIRE
            );
            None
        }
        Err(e) => {
            defmt::warn!("tuner: probe failed: {}", e);
            None
        }
    }
}

/// Brings the demodulator up and starts the sample stream.
///
/// The tuner is deliberately not configured -- see the module note.
pub async fn start(
    pipe: &mut ControlPipe<2>,
    ep: Endpoint,
    stream: &mut crate::usb_host::BulkStream,
    device: Endpoint,
    max_packet_size: u16,
) -> Result<(SdrState, Option<Tuner>), Error> {
    defmt::info!("RTL2832U: initialising baseband");
    for op in rtl::BASEBAND_INIT {
        apply(pipe, ep, *op).await?;
    }

    // FIR coefficients go to consecutive demodulator registers on page 1.
    let fir = rtl::pack_fir(&rtl::FIR_DEFAULT).ok_or(Error::BufferTooSmall)?;
    for (i, byte) in fir.iter().enumerate() {
        apply(
            pipe,
            ep,
            rtl::Op::Demod {
                page: 1,
                addr: rtl::FIR_BASE + i as u16,
                value: *byte as u16,
                len: 1,
            },
        )
        .await?;
    }

    // Probe before the rate is set: the probe uses the I2C repeater, which
    // shares the demodulator register the rate path also touches.
    let mut tuner = None;
    if detect_tuner(pipe, ep).await.is_some() {
        // An R82xx delivers a real signal at a low IF, not complex baseband,
        // so the demodulator has to be reconfigured away from what
        // BASEBAND_INIT left it at.
        for op in rtl::r82xx_demod_setup(rtl::XTAL_HZ) {
            apply(pipe, ep, op).await?;
        }
        defmt::info!(
            "tuner: demodulator set for low IF at {=u32} Hz with spectrum inversion",
            rtl::R82XX_IF_HZ
        );

        let mut t = Tuner::new();
        t.init(pipe, ep).await?;
        t.set_gain_auto(pipe, ep).await?;
        tuner = Some(t);
    }

    // CURRENT_RATE already starts at SAMPLE_RATE, so the achieved rate this
    // returns is not needed here.
    set_sample_rate(pipe, ep, SAMPLE_RATE).await?;

    // Tune before streaming, so the first samples are already on frequency.
    if let Some(t) = tuner.as_mut() {
        for rf in TUNE_CHECKS {
            let _ = t.set_frequency(pipe, ep, *rf).await?;
        }
        // Exercise manual gain too, then leave the tuner somewhere useful.
        t.set_gain_manual(pipe, ep, 300).await?;
        t.set_gain_auto(pipe, ep).await?;
        t.set_frequency(pipe, ep, DEFAULT_FREQ).await?;
    }

    stream.start(device, rtl::SAMPLE_ENDPOINT & 0x0f, max_packet_size);
    defmt::info!("RTL2832U: streaming from endpoint 0x81");
    let state = SdrState {
        spectrum_inverted: tuner.as_ref().is_some_and(|t| t.spectrum_inverted()),
    };
    Ok((state, tuner))
}

/// Programs the resampler, returning the rate achieved.
///
/// The demodulator is soft-reset afterwards because the resampler latches its
/// ratio on reset, and the endpoint FIFO is flushed so the first samples out
/// are not ones captured under the previous rate.
pub async fn set_sample_rate(
    pipe: &mut ControlPipe<2>,
    ep: Endpoint,
    rate: u32,
) -> Result<u32, Error> {
    let (high, low, actual) =
        rtl::sample_rate_ratio(rtl::XTAL_HZ, rate).ok_or(Error::BufferTooSmall)?;

    for (addr, value) in [(rtl::RSAMP_RATIO_HIGH, high), (rtl::RSAMP_RATIO_LOW, low)] {
        apply(
            pipe,
            ep,
            rtl::Op::Demod {
                page: 1,
                addr,
                value,
                len: 2,
            },
        )
        .await?;
    }
    for value in [0x14u16, 0x10] {
        apply(
            pipe,
            ep,
            rtl::Op::Demod {
                page: 1,
                addr: 0x01,
                value,
                len: 1,
            },
        )
        .await?;
    }
    for op in rtl::RESET_BUFFER {
        apply(pipe, ep, *op).await?;
    }

    defmt::info!("RTL2832U: sample rate {=u32} Hz", actual);
    CURRENT_RATE.store(actual, core::sync::atomic::Ordering::Relaxed);
    Ok(actual)
}

/// Flushes the chip's endpoint FIFO.
///
/// Must be done before every capture, not just at init. Between sessions
/// nothing drains the dongle: it keeps sampling, its FIFO overflows, and it
/// stops sending until the FIFO is reset. The symptom is a second client that
/// receives a few seconds of samples and then silence, with the host ring full
/// and reporting no overruns -- because the fault is upstream of the ring.
pub async fn reset_buffer(pipe: &mut ControlPipe<2>, ep: Endpoint) -> Result<(), Error> {
    for op in rtl::RESET_BUFFER {
        apply(pipe, ep, *op).await?;
    }
    Ok(())
}

/// Reads one buffer of samples, correcting the spectrum if necessary.
///
/// Every consumer should read through here rather than touching the stream
/// directly: should a path ever flip the spectrum (see
/// [`r82xx::V4_UPCONVERTER_INVERTS`]), a consumer that forgets to undo it
/// gets a mirrored band that looks like a valid signal in the wrong place.
pub async fn read_samples(
    stream: &mut crate::usb_host::BulkStream,
    buf: &mut [u8],
    timeout: Duration,
    inverted: bool,
) -> Result<usize, Error> {
    let n = stream.read(buf, timeout).await?;
    // Timed after the await, so this measures the copy and correction work
    // rather than time spent waiting for the radio.
    let started = crate::cycles::now();
    if inverted && n > 0 {
        rtl::negate_q(&mut buf[..n]);
    }
    crate::cycles::SAMPLE_PATH.record(started);
    Ok(n)
}

/// Reads the stream for a fixed window and reports sustained throughput.
///
/// This is the measurement the SDR work has been waiting on: whether the
/// transfer layer can carry 2.048 Msps at all. It runs before any tuner code
/// so that a shortfall cannot be blamed on, or hidden by, the tuner.
pub async fn benchmark(
    stream: &mut crate::usb_host::BulkStream,
    window: Duration,
    rate: u32,
    inverted: bool,
) {
    let mut buf = [0u8; imxrt_usbh::SLOT_LEN];
    let mut bytes = 0u64;
    let mut empty = 0u32;

    let start = Instant::now();
    while start.elapsed() < window {
        match read_samples(stream, &mut buf, Duration::from_millis(50), inverted).await {
            Ok(0) => empty += 1,
            Ok(n) => bytes += n as u64,
            Err(e) => {
                defmt::error!("RTL2832U: stream failed after {=u64} bytes: {}", bytes, e);
                return;
            }
        }
    }

    let elapsed_ms = start.elapsed().as_millis().max(1);
    // Kilobytes per second, computed in integer arithmetic: bytes/ms is
    // already kB/s.
    let kb_per_s = bytes / elapsed_ms;
    // Two bytes per sample, I and Q.
    let target_kb_s = (rate as u64 * 2) / 1000;

    defmt::info!(
        "RTL2832U @ {=u32} Hz: {=u64} kB/s (need {=u64}) over {=u64} ms, {=u64} bytes, {=u32} empty polls, {=u32} overruns, margin {=u32}/10",
        rate,
        kb_per_s,
        target_kb_s,
        elapsed_ms,
        bytes,
        empty,
        stream.overruns(),
        stream.margin_tenths()
    );
    if kb_per_s >= target_kb_s {
        defmt::info!("RTL2832U @ {=u32} Hz: KEEPS UP", rate);
    } else {
        defmt::warn!(
            "RTL2832U @ {=u32} Hz: SHORT by {=u64} kB/s",
            rate,
            target_kb_s - kb_per_s
        );
    }
}

// ── R828D tuner ─────────────────────────────────────────────────────────────

use rtl2832::r82xx;

/// Drives the R828D behind the demodulator's I2C repeater.
///
/// Writeable registers are shadowed. The tuner's read path starts at register 0
/// and returns bit-reversed bytes, which makes read-modify-write through the
/// device impractical, so the authoritative copy is held here.
pub struct Tuner {
    shadow: [u8; r82xx::NUM_REGS],
    /// Whether the last tuning attempt achieved PLL lock.
    locked: bool,
    /// Whether the samples arrive with the spectrum flipped and need
    /// [`rtl::negate_q`] applied. Never, as long as
    /// [`r82xx::V4_UPCONVERTER_INVERTS`] is false.
    inverted: bool,
    /// The frequency last asked for, which is what a display should label --
    /// not the LO, which sits an IF above it.
    frequency_hz: u32,
}

impl Default for Tuner {
    fn default() -> Self {
        Self::new()
    }
}

impl Tuner {
    pub fn new() -> Self {
        Self {
            shadow: r82xx::REG_INIT,
            locked: false,
            inverted: false,
            frequency_hz: 0,
        }
    }

    /// Whether samples need Q negation to undo a flipped spectrum.
    pub fn spectrum_inverted(&self) -> bool {
        self.inverted
    }

    /// The frequency currently tuned, for labelling a display.
    pub fn frequency_hz(&self) -> u32 {
        self.frequency_hz
    }

    /// Hands gain control to the tuner's own AGC.
    pub async fn set_gain_auto(
        &mut self,
        pipe: &mut ControlPipe<2>,
        ep: Endpoint,
    ) -> Result<(), Error> {
        apply(pipe, ep, r82xx::repeater(true)).await?;
        let result = async {
            // LNA AGC on, mixer AGC on, VGA at its automatic-mode setting.
            self.write_mask(pipe, ep, 0x05, 0x00, 0x10).await?;
            self.write_mask(pipe, ep, 0x07, 0x10, 0x10).await?;
            self.write_mask(pipe, ep, 0x0c, r82xx::VGA_AUTO, 0x9f).await
        }
        .await;
        apply(pipe, ep, r82xx::repeater(false)).await?;
        result?;
        defmt::info!("tuner: gain automatic");
        Ok(())
    }

    /// Sets a fixed gain, returning the gain actually achieved.
    ///
    /// The returned value is what the stages add up to, which is generally not
    /// what was asked for -- the steps are uneven. Reporting the request back
    /// would misstate the receiver's sensitivity.
    pub async fn set_gain_manual(
        &mut self,
        pipe: &mut ControlPipe<2>,
        ep: Endpoint,
        tenth_db: i16,
    ) -> Result<i16, Error> {
        let plan = r82xx::plan_gain(tenth_db);

        apply(pipe, ep, r82xx::repeater(true)).await?;
        let result = async {
            // Both AGCs off, VGA fixed, then the two stage indices.
            self.write_mask(pipe, ep, 0x05, 0x10, 0x10).await?;
            self.write_mask(pipe, ep, 0x07, 0x00, 0x10).await?;
            self.write_mask(pipe, ep, 0x0c, r82xx::VGA_MANUAL, 0x9f).await?;
            self.write_mask(pipe, ep, 0x05, plan.lna_index, 0x0f).await?;
            self.write_mask(pipe, ep, 0x07, plan.mix_index, 0x0f).await
        }
        .await;
        apply(pipe, ep, r82xx::repeater(false)).await?;
        result?;

        defmt::info!(
            "tuner: gain manual, requested {=i16} -> {=i16} tenths dB (lna={=u8} mix={=u8})",
            tenth_db,
            plan.total_tenth_db,
            plan.lna_index,
            plan.mix_index
        );
        Ok(plan.total_tenth_db)
    }

    fn index(reg: u8) -> usize {
        (reg - r82xx::SHADOW_START) as usize
    }

    /// Writes one register, updating the shadow.
    ///
    /// The caller holds the repeater open: toggling it per register would add
    /// two control transfers to each of the thirty-odd writes a retune makes.
    async fn write_reg(
        &mut self,
        pipe: &mut ControlPipe<2>,
        ep: Endpoint,
        reg: u8,
        value: u8,
    ) -> Result<(), Error> {
        self.shadow[Self::index(reg)] = value;
        let mut data = [reg, value];
        control(pipe, ep, rtl::i2c_write(r82xx::R828D_ADDR, 2), &mut data).await?;
        Ok(())
    }

    /// Writes only the bits in `mask`, leaving the rest of the register alone.
    async fn write_mask(
        &mut self,
        pipe: &mut ControlPipe<2>,
        ep: Endpoint,
        reg: u8,
        value: u8,
        mask: u8,
    ) -> Result<(), Error> {
        let merged = (self.shadow[Self::index(reg)] & !mask) | (value & mask);
        self.write_reg(pipe, ep, reg, merged).await
    }

    /// Reads the first `count` registers, un-reversing them.
    ///
    /// These are register *contents*, so the bit order is undone here --
    /// unlike the identity probe, which compares the raw wire byte.
    async fn read_regs(
        &self,
        pipe: &mut ControlPipe<2>,
        ep: Endpoint,
        count: usize,
        out: &mut [u8],
    ) -> Result<(), Error> {
        control(
            pipe,
            ep,
            rtl::i2c_read(r82xx::R828D_ADDR, count as u16),
            &mut out[..count],
        )
        .await?;
        for byte in &mut out[..count] {
            *byte = rtl::bitrev(*byte);
        }
        Ok(())
    }

    /// Loads the initial register set.
    ///
    /// Written as one transfer starting at 0x05, as the part expects.
    pub async fn init(
        &mut self,
        pipe: &mut ControlPipe<2>,
        ep: Endpoint,
    ) -> Result<(), Error> {
        apply(pipe, ep, r82xx::repeater(true)).await?;

        self.shadow = r82xx::REG_INIT;

        // Chunked: the repeater carries at most MAX_I2C_MSG_LEN bytes
        // including the address byte, and rejects anything longer outright
        // rather than splitting it.
        const CHUNK: usize = r82xx::MAX_I2C_MSG_LEN - 1;
        let mut result = Ok(0);
        let mut pos = 0;
        while pos < r82xx::NUM_REGS {
            let len = CHUNK.min(r82xx::NUM_REGS - pos);
            let mut data = [0u8; r82xx::MAX_I2C_MSG_LEN];
            data[0] = r82xx::SHADOW_START + pos as u8;
            data[1..=len].copy_from_slice(&r82xx::REG_INIT[pos..pos + len]);
            result = control(
                pipe,
                ep,
                rtl::i2c_write(r82xx::R828D_ADDR, (len + 1) as u16),
                &mut data[..=len],
            )
            .await;
            if result.is_err() {
                break;
            }
            pos += len;
        }

        apply(pipe, ep, r82xx::repeater(false)).await?;
        result?;
        defmt::info!("tuner: loaded {=usize} initial registers", r82xx::NUM_REGS);
        Ok(())
    }

    /// Tunes to `rf_hz`, returning whether the PLL locked.
    ///
    /// A `false` here is a real failure: the tuner is not on frequency and the
    /// samples will be of whatever the VCO happened to settle at.
    pub async fn set_frequency(
        &mut self,
        pipe: &mut ControlPipe<2>,
        ep: Endpoint,
        rf_hz: u32,
    ) -> Result<bool, Error> {
        let (tuned_hz, via_upconverter) = r82xx::upconverted(rf_hz, true);
        self.inverted = via_upconverter && r82xx::V4_UPCONVERTER_INVERTS;
        self.frequency_hz = rf_hz;
        if via_upconverter {
            defmt::info!(
                "tuner: {=u32} Hz is below the crystal, upconverting to {=u32} Hz",
                rf_hz,
                tuned_hz
            );
        }
        // The tuner is asked for the RF frequency plus the IF it presents.
        let lo_hz = tuned_hz.saturating_add(rtl::R82XX_IF_HZ);

        apply(pipe, ep, r82xx::repeater(true)).await?;
        let result = async {
            let input = r82xx::v4_input(rf_hz);
            self.write_mask(pipe, ep, 0x05, input.reg05, r82xx::INPUT_MASK_05).await?;
            self.write_mask(pipe, ep, 0x06, input.reg06, r82xx::INPUT_MASK_06).await?;
            self.tune_inner(pipe, ep, lo_hz).await
        }
        .await;
        apply(pipe, ep, r82xx::repeater(false)).await?;
        result
    }

    async fn tune_inner(
        &mut self,
        pipe: &mut ControlPipe<2>,
        ep: Endpoint,
        lo_hz: u32,
    ) -> Result<bool, Error> {
        // RF mux and tracking filter for this band.
        let band = r82xx::band_for(lo_hz);
        self.write_mask(pipe, ep, 0x17, band.open_d, 0x08).await?;
        self.write_mask(pipe, ep, 0x1a, band.rf_mux_ploy, 0xc3).await?;
        self.write_mask(pipe, ep, 0x1b, band.tf_c, 0xff).await?;
        self.write_mask(pipe, ep, 0x10, band.xtal_cap, 0x0b).await?;
        self.write_mask(pipe, ep, 0x08, 0x00, 0x3f).await?;
        self.write_mask(pipe, ep, 0x09, 0x00, 0x3f).await?;

        // PLL preamble: no reference divide-by-two, coarse auto-tune, and a
        // starting VCO current.
        self.write_mask(pipe, ep, 0x10, 0x00, 0x10).await?;
        self.write_mask(pipe, ep, 0x1a, 0x00, 0x0c).await?;
        self.write_mask(pipe, ep, 0x12, 0x80, 0xe0).await?;

        // How the VCO is actually running feeds back into the divider code.
        let mut regs = [0u8; 8];
        self.read_regs(pipe, ep, 5, &mut regs).await?;
        let vco_fine_tune = (regs[4] & 0x30) >> 4;

        let plan = match r82xx::plan_pll(
            r82xx::V4_XTAL_HZ,
            lo_hz,
            vco_fine_tune,
            r82xx::VCO_POWER_REF_R828D,
        ) {
            Some(plan) => plan,
            None => {
                defmt::warn!("tuner: {=u32} Hz cannot be synthesised", lo_hz);
                self.locked = false;
                return Ok(false);
            }
        };

        self.write_mask(pipe, ep, 0x10, plan.div_num << 5, 0xe0).await?;
        self.write_mask(pipe, ep, 0x14, plan.reg14, 0xff).await?;
        // The modulator is switched off for an exact divide, where it would
        // only add noise.
        let sdm_bit = if plan.sdm_disabled() { 0x08 } else { 0x00 };
        self.write_mask(pipe, ep, 0x12, sdm_bit, 0x08).await?;
        self.write_mask(pipe, ep, 0x16, (plan.sdm >> 8) as u8, 0xff).await?;
        self.write_mask(pipe, ep, 0x15, (plan.sdm & 0xff) as u8, 0xff).await?;

        // Lock lives in register 0x02, which means reading three bytes from
        // zero. One retry at a higher VCO current, as the reference does.
        let mut locked = false;
        for attempt in 0..2 {
            self.read_regs(pipe, ep, 3, &mut regs).await?;
            if regs[2] & r82xx::PLL_LOCK_BIT != 0 {
                locked = true;
                break;
            }
            if attempt == 0 {
                self.write_mask(pipe, ep, 0x12, 0x60, 0xe0).await?;
            }
        }

        // Fine auto-tune either way.
        self.write_mask(pipe, ep, 0x1a, 0x08, 0x08).await?;

        self.locked = locked;
        defmt::info!(
            "tuner: LO {=u32} Hz | mix_div={=u8} nint={=u8} sdm={=u16} | PLL {}",
            lo_hz,
            plan.mix_div,
            plan.nint,
            plan.sdm,
            if locked { "LOCKED" } else { "NOT LOCKED" }
        );
        Ok(locked)
    }
}
