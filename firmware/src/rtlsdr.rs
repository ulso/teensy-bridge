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
use imxrt_usbh::{ControlPipe, Endpoint, Error, SetupPacket, StreamPipe};
use rtl2832 as rtl;

/// Realtek's vendor ID; the RTL-SDR Blog V4 reports 0x2838.
pub const VENDOR_ID: u16 = 0x0bda;
pub const PRODUCT_IDS: [u16; 2] = [0x2832, 0x2838];

/// Sample rate to bring up at. 2.048 Msps is the rate the throughput target
/// is stated against: two bytes per sample, I and Q, so ~4 MB/s.
pub const SAMPLE_RATE: u32 = 2_048_000;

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

/// Brings the demodulator up and starts the sample stream.
///
/// The tuner is deliberately not configured -- see the module note.
pub async fn start(
    pipe: &mut ControlPipe<2>,
    ep: Endpoint,
    stream: &mut StreamPipe<2>,
    device: Endpoint,
    max_packet_size: u16,
) -> Result<u32, Error> {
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

    let actual = set_sample_rate(pipe, ep, SAMPLE_RATE).await?;

    stream.start(device, rtl::SAMPLE_ENDPOINT & 0x0f, max_packet_size);
    defmt::info!("RTL2832U: streaming from endpoint 0x81");
    Ok(actual)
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
    Ok(actual)
}

/// Reads the stream for a fixed window and reports sustained throughput.
///
/// This is the measurement the SDR work has been waiting on: whether the
/// transfer layer can carry 2.048 Msps at all. It runs before any tuner code
/// so that a shortfall cannot be blamed on, or hidden by, the tuner.
pub async fn benchmark(stream: &mut StreamPipe<2>, window: Duration, rate: u32) {
    let mut buf = [0u8; imxrt_usbh::SLOT_LEN];
    let mut bytes = 0u64;
    let mut empty = 0u32;

    let start = Instant::now();
    while start.elapsed() < window {
        match stream.read(&mut buf, Duration::from_millis(50)).await {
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
