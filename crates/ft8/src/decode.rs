//! From waterfall to messages: sync search, soft bits, LDPC and CRC.

use core::marker::PhantomData;

use crate::message::{self, CallsignTable, Text};
use crate::monitor::{block_stride, num_bins, Monitor};
use crate::protocol::{Ft8, Protocol};
use crate::{crc, ldpc, FREQ_OSR, LDPC_K, LDPC_N, PAYLOAD_BYTES, TIME_OSR};

/// Candidates kept from the sync search, best first.
pub const MAX_CANDIDATES: usize = 140;

/// Sync score below which a position is not worth decoding, in 0.5 dB steps.
const MIN_SCORE: i16 = 10;

/// Belief-propagation iterations per candidate.
const LDPC_ITERATIONS: usize = 25;

/// Distinct messages kept per slot.
const MAX_DECODED: usize = 50;

/// A decoded message.
#[derive(Clone, Debug)]
pub struct Decoded {
    /// The message as text, e.g. `CQ SM0ABC JO89`.
    pub text: Text,
    /// Audio frequency of the lowest tone, in Hz.
    pub freq_hz: f32,
    /// Start of the message from the start of the collected audio, seconds.
    pub time_s: f32,
    /// A rough signal-to-noise estimate in dB, from the sync score.
    pub snr_db: f32,
    /// The raw 77 bits, MSB first.
    pub payload: [u8; PAYLOAD_BYTES],
}

#[derive(Clone, Copy, Default)]
struct Candidate {
    score: i16,
    time_offset: i16,
    freq_offset: i16,
    time_sub: u8,
    freq_sub: u8,
}

impl Candidate {
    const ZERO: Self = Self { score: 0, time_offset: 0, freq_offset: 0, time_sub: 0, freq_sub: 0 };

    /// Index of tone 0 of symbol 0 in the waterfall. Negative when the
    /// message started before the audio did.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    fn base<P: Protocol>(&self) -> isize {
        let t = self.time_offset as isize * TIME_OSR as isize + self.time_sub as isize;
        let f = t * FREQ_OSR as isize + self.freq_sub as isize;
        f * num_bins::<P>() as isize + self.freq_offset as isize
    }
}

/// Time offsets searched, in symbols: from ten before the audio starts to
/// twenty after.
///
/// A position may start before the audio or run past its end, as long as the
/// scoring only looks at what is there: missing a whole Costas array still
/// leaves every data symbol.
const TIME_OFFSETS: core::ops::Range<i16> = -10..20;

/// Rows of the sync search: one per time offset, sub-symbol step and sub-bin
/// step.
const SEARCH_ROWS: usize = TIME_OSR * FREQ_OSR * (TIME_OFFSETS.end - TIME_OFFSETS.start) as usize;

/// What one [`Decoder::step`] produced.
pub enum Step {
    /// Work was done and more remains.
    Working,
    /// A new message.
    Found(Decoded),
    /// The slot is finished.
    Done,
}

/// Decodes a collected slot a little at a time.
///
/// A whole slot is a fraction of a second of arithmetic on a desktop and
/// rather more on a microcontroller, where doing it in one call would keep
/// everything else waiting -- the radio's sample stream included. Each
/// [`step`](Decoder::step) does one row of the sync search or tries one
/// candidate, so a caller can interleave other work between them. Running
/// steps until [`Step::Done`] gives exactly what [`Monitor::decode`] gives.
///
/// About 1.6 KB, and every field may start as zero bytes.
pub struct Decoder<P: Protocol = Ft8> {
    /// During the search, a min-heap of the best candidates so far; after it,
    /// the same candidates sorted best first.
    heap: [Candidate; MAX_CANDIDATES],
    /// Candidates held in `heap`.
    count: usize,
    /// Search rows finished.
    row: usize,
    /// Next candidate to try once the search is over.
    next: usize,
    /// Payloads already reported, so a message found at two nearby
    /// positions is reported once.
    seen: [[u8; PAYLOAD_BYTES]; MAX_DECODED],
    seen_count: usize,
    _protocol: PhantomData<P>,
}

impl<P: Protocol> Decoder<P> {
    pub const fn new() -> Self {
        Self {
            heap: [Candidate::ZERO; MAX_CANDIDATES],
            count: 0,
            row: 0,
            next: 0,
            seen: [[0; PAYLOAD_BYTES]; MAX_DECODED],
            seen_count: 0,
            _protocol: PhantomData,
        }
    }

    /// Begins a new slot.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    pub fn start(&mut self) {
        self.count = 0;
        self.row = 0;
        self.next = 0;
        self.seen_count = 0;
    }

    /// Candidates the sync search kept, once it is over.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    pub fn candidates(&self) -> usize {
        self.count
    }

    /// Does one bounded piece of the decode.
    ///
    /// `mon` and `calls` must be the same throughout a slot, and `mon` must
    /// not change until this returns [`Step::Done`].
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    pub fn step(&mut self, mon: &Monitor<P>, calls: &mut CallsignTable) -> Step {
        if self.row < SEARCH_ROWS {
            self.search_row(mon);
            self.row += 1;
            if self.row == SEARCH_ROWS {
                sort(&mut self.heap[..self.count]);
            }
            return Step::Working;
        }

        if self.next >= self.count || self.seen_count == MAX_DECODED {
            return Step::Done;
        }
        let cand = self.heap[self.next];
        self.next += 1;

        let Some(payload) = decode_candidate(mon, &cand) else {
            return Step::Working;
        };
        if self.seen[..self.seen_count].contains(&payload) {
            return Step::Working;
        }
        let Some(text) = message::unpack(&payload, calls) else {
            return Step::Working;
        };
        self.seen[self.seen_count] = payload;
        self.seen_count += 1;

        let freq_bins = (P::MIN_BIN as f32) + cand.freq_offset as f32 + cand.freq_sub as f32 / FREQ_OSR as f32;
        let time_blocks = cand.time_offset as f32 + cand.time_sub as f32 / TIME_OSR as f32;
        Step::Found(Decoded {
            text,
            freq_hz: freq_bins / P::SYMBOL_PERIOD,
            // The transform for a sub-block ends where it does and spans two
            // symbols, so its window is centred one symbol after the symbol
            // it best matches: subtract that symbol.
            time_s: (time_blocks - 1.0) * P::SYMBOL_PERIOD,
            snr_db: cand.score as f32 * 0.5,
            payload,
        })
    }

    /// Scores every frequency at one time offset and sub-step, keeping the
    /// best positions.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    fn search_row(&mut self, mon: &Monitor<P>) {
        let per_sub = (TIME_OFFSETS.end - TIME_OFFSETS.start) as usize;
        let time_sub = (self.row / (FREQ_OSR * per_sub)) as u8;
        let freq_sub = ((self.row / per_sub) % FREQ_OSR) as u8;
        let time_offset = TIME_OFFSETS.start + (self.row % per_sub) as i16;

        let capacity = self.heap.len();
        for freq_offset in 0..(num_bins::<P>() - (P::TONES - 1)) as i16 {
            let mut cand = Candidate { score: 0, time_offset, freq_offset, time_sub, freq_sub };
            cand.score = sync_score(mon, &cand);
            if cand.score < MIN_SCORE {
                continue;
            }
            // A min-heap: the root is the weakest kept candidate.
            if self.count == capacity && cand.score > self.heap[0].score {
                self.count -= 1;
                self.heap[0] = self.heap[self.count];
                sift_down(&mut self.heap[..self.count]);
            }
            if self.count < capacity {
                self.heap[self.count] = cand;
                self.count += 1;
                sift_up(&mut self.heap[..self.count]);
            }
        }
    }
}

impl<P: Protocol> Default for Decoder<P> {
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    fn default() -> Self {
        Self::new()
    }
}

/// Decodes a whole slot in one call. See [`Decoder`] for doing it in pieces.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
pub fn decode<P: Protocol>(mon: &Monitor<P>, calls: &mut CallsignTable, mut found: impl FnMut(&Decoded)) -> usize {
    let mut decoder = Decoder::<P>::new();
    decoder.start();
    let mut count = 0;
    loop {
        match decoder.step(mon, calls) {
            Step::Working => {}
            Step::Found(message) => {
                found(&message);
                count += 1;
            }
            Step::Done => return count,
        }
    }
}

/// Magnitude at a waterfall index, in 0.5 dB steps.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn at<P: Protocol>(mon: &Monitor<P>, index: isize) -> i32 {
    mon.mag.as_ref()[index as usize] as i32
}

/// How well the sync groups stand out at a candidate position: the expected
/// tone against its neighbours in frequency and time, averaged.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn sync_score<P: Protocol>(mon: &Monitor<P>, cand: &Candidate) -> i16 {
    let base = cand.base::<P>();
    let stride = block_stride::<P>() as isize;
    let mut score = 0i32;
    let mut terms = 0i32;

    for (group, &start) in P::SYNC_AT.iter().enumerate() {
        for k in 0..P::SYNC_LEN {
            let tone = P::sync_tone(group, k) as usize;
            let block = start + k;
            let block_abs = cand.time_offset as isize + block as isize;
            if block_abs < 0 {
                continue;
            }
            if block_abs >= mon.num_blocks as isize {
                break;
            }
            let p = base + block as isize * stride + tone as isize;
            let expected = at(mon, p);

            if tone > 0 {
                score += expected - at(mon, p - 1);
                terms += 1;
            }
            if tone < P::TONES - 1 {
                score += expected - at(mon, p + 1);
                terms += 1;
            }
            if k > 0 && block_abs > 0 {
                score += expected - at(mon, p - stride);
                terms += 1;
            }
            if k + 1 < P::SYNC_LEN && block_abs + 1 < mon.num_blocks as isize {
                score += expected - at(mon, p + stride);
                terms += 1;
            }
        }
    }
    if terms > 0 {
        score /= terms;
    }
    score as i16
}

/// Heap sort of a min-heap: repeatedly move the weakest to the end, leaving
/// the strongest first.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn sort(heap: &mut [Candidate]) {
    let mut unsorted = heap.len();
    while unsorted > 1 {
        heap.swap(0, unsorted - 1);
        unsorted -= 1;
        sift_down(&mut heap[..unsorted]);
    }
}

#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn sift_down(heap: &mut [Candidate]) {
    let mut current = 0;
    loop {
        let left = 2 * current + 1;
        let right = left + 1;
        let mut smallest = current;
        if left < heap.len() && heap[left].score < heap[smallest].score {
            smallest = left;
        }
        if right < heap.len() && heap[right].score < heap[smallest].score {
            smallest = right;
        }
        if smallest == current {
            return;
        }
        heap.swap(smallest, current);
        current = smallest;
    }
}

#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn sift_up(heap: &mut [Candidate]) {
    let mut current = heap.len() - 1;
    while current > 0 {
        let parent = (current - 1) / 2;
        if heap[current].score >= heap[parent].score {
            return;
        }
        heap.swap(parent, current);
        current = parent;
    }
}

/// Soft bits, LDPC and CRC for one candidate.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn decode_candidate<P: Protocol>(mon: &Monitor<P>, cand: &Candidate) -> Option<[u8; PAYLOAD_BYTES]> {
    let mut llr = [0.0f32; LDPC_N];
    extract_likelihood(mon, cand, &mut llr);
    normalize(&mut llr);

    let mut bits = [0u8; LDPC_N];
    if ldpc::decode(&llr, LDPC_ITERATIONS, &mut bits) > 0 {
        return None;
    }

    let mut a91 = [0u8; 12];
    for (i, &b) in bits[..LDPC_K].iter().enumerate() {
        a91[i / 8] |= b << (7 - i % 8);
    }
    // The CRC covers the bits as sent, scrambled or not.
    if crc::extract(&a91) != crc::expected(&a91) {
        return None;
    }
    let mut payload = [0u8; PAYLOAD_BYTES];
    for (p, (a, x)) in payload.iter_mut().zip(a91.iter().zip(P::SCRAMBLE)) {
        *p = a ^ x;
    }
    payload[9] &= 0xF8;
    Some(payload)
}

/// Log-likelihoods of the 174 codeword bits, `BITS_PER_SYMBOL` per data
/// symbol. Symbols outside the collected audio contribute nothing.
///
/// A bit's likelihood is the strongest tone that would make it a one against
/// the strongest that would make it a zero.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn extract_likelihood<P: Protocol>(mon: &Monitor<P>, cand: &Candidate, llr: &mut [f32; LDPC_N]) {
    let base = cand.base::<P>();
    let bits = P::BITS_PER_SYMBOL;
    for k in 0..P::DATA_SYMBOLS {
        let symbol = P::data_symbol(k);
        let block = cand.time_offset as isize + symbol as isize;
        let out = &mut llr[bits * k..bits * k + bits];
        if block < 0 || block >= mon.num_blocks as isize {
            out.fill(0.0);
            continue;
        }
        let p = base + symbol as isize * block_stride::<P>() as isize;
        let mut s = [0.0f32; 8];
        for (j, v) in s[..P::TONES].iter_mut().enumerate() {
            *v = at(mon, p + P::GRAY[j] as isize) as f32 * 0.5 - 120.0;
        }
        for (b, o) in out.iter_mut().enumerate() {
            let shift = bits - 1 - b;
            let (mut one, mut zero) = (f32::MIN, f32::MIN);
            for (j, &v) in s[..P::TONES].iter().enumerate() {
                if (j >> shift) & 1 == 1 {
                    one = one.max(v);
                } else {
                    zero = zero.max(v);
                }
            }
            *o = one - zero;
        }
    }
}

/// Scales the log-likelihoods to a fixed variance, the experimentally found
/// operating point of the belief propagation.
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
fn normalize(llr: &mut [f32; LDPC_N]) {
    let n = LDPC_N as f32;
    let sum: f32 = llr.iter().sum();
    let sum2: f32 = llr.iter().map(|x| x * x).sum();
    let variance = (sum2 - sum * sum / n) / n;
    if variance <= 0.0 {
        return;
    }
    let factor = libm::sqrtf(24.0 / variance);
    for x in llr.iter_mut() {
        *x *= factor;
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::boxed::Box;
    use std::vec::Vec;

    use super::*;
    use crate::message::tests::{call28, grid, pack_std};
    use crate::protocol::Ft4;
    use crate::ldpc;

    /// The tones of a transmission, `None` for the ramps: sync groups where
    /// the protocol puts them, and the codeword in the gaps.
    fn tones<P: Protocol>(payload: &[u8; 10]) -> Vec<Option<u8>> {
        let mut scrambled = *payload;
        for (p, x) in scrambled.iter_mut().zip(P::SCRAMBLE) {
            *p ^= x;
        }
        scrambled[9] &= 0xF8;
        let bits = ldpc::unpack_bits(&ldpc::encode(&crc::append(&scrambled)));
        let mut tones = std::vec![None; P::SYMBOLS];
        for (group, &start) in P::SYNC_AT.iter().enumerate() {
            for k in 0..P::SYNC_LEN {
                tones[start + k] = Some(P::sync_tone(group, k));
            }
        }
        let b = P::BITS_PER_SYMBOL;
        for k in 0..P::DATA_SYMBOLS {
            let v = bits[b * k..b * k + b].iter().fold(0usize, |acc, &x| acc << 1 | x as usize);
            assert!(tones[P::data_symbol(k)].is_none());
            tones[P::data_symbol(k)] = Some(P::GRAY[v]);
        }
        tones
    }

    /// A slot of audio: the message as continuous-phase FSK starting at
    /// `start_s` on `freq_hz`, in white noise from a fixed-seed generator.
    fn synthesize<P: Protocol>(payload: &[u8; 10], freq_hz: f32, start_s: f32, amplitude: f32, noise: f32) -> Vec<f32> {
        let rate = P::sample_rate();
        let n = P::SLOT_MS as usize * P::RATE_NUM as usize / P::RATE_DEN as usize / 1000;
        let per_symbol = P::BLOCK_SAMPLES;
        let start = (start_s * rate) as usize;
        let tones = tones::<P>(payload);
        let mut seed = 0x1234_5678u32;
        let mut uniform = move || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 8) as f32 / (1u32 << 24) as f32 - 0.5
        };
        let mut phase = 0.0f32;
        let mut out = std::vec![0.0f32; n];
        for (i, s) in out.iter_mut().enumerate() {
            // Sum of four uniforms: near enough Gaussian, variance 1/3.
            *s = noise * (uniform() + uniform() + uniform() + uniform());
            if i >= start && i < start + P::SYMBOLS * per_symbol {
                let Some(tone) = tones[(i - start) / per_symbol] else { continue };
                // Wrapped, or f32 rounding of a large phase drifts the
                // frequency by several hertz over a slot.
                phase += 2.0 * core::f32::consts::PI * (freq_hz + tone as f32 / P::SYMBOL_PERIOD) / rate;
                phase %= 2.0 * core::f32::consts::PI;
                *s += amplitude * libm::sinf(phase);
            }
        }
        out
    }

    fn decode_audio<P: Protocol>(audio: &[f32]) -> Vec<Decoded> {
        let mut slot = Box::<Monitor<P>>::new_uninit();
        let mon = Monitor::init(&mut slot);
        mon.reset();
        // In uneven pieces, as audio arrives in practice.
        for chunk in audio.chunks(1000) {
            mon.push(chunk);
        }
        assert!(mon.is_full());
        let mut calls = CallsignTable::new();
        let mut found = Vec::new();
        mon.decode(&mut calls, |d| found.push(d.clone()));
        found
    }

    fn texts(found: &[Decoded]) -> Vec<std::string::String> {
        let mut texts: Vec<_> = found.iter().map(|d| std::string::String::from(d.text.as_str())).collect();
        texts.sort();
        texts
    }

    fn one_cq_decodes<P: Protocol>(freq_hz: f32, start_s: f32) {
        let payload = pack_std(2, call28("SM0ABC"), 0, grid("JO89"));
        let audio = synthesize::<P>(&payload, freq_hz, start_s, 0.1, 0.05);
        let found = decode_audio::<P>(&audio);
        assert_eq!(found.len(), 1, "{found:?}");
        let d = &found[0];
        assert_eq!(d.text.as_str(), "CQ SM0ABC JO89");
        assert_eq!(d.payload, payload);
        // Within one bin (half a tone spacing) and one half-symbol.
        let spacing = 1.0 / P::SYMBOL_PERIOD;
        assert!((d.freq_hz - freq_hz).abs() <= spacing / 2.0 + 0.1, "{}", d.freq_hz);
        assert!((d.time_s - start_s).abs() <= P::SYMBOL_PERIOD / 2.0 + 0.001, "{}", d.time_s);
    }

    /// Two messages in one slot, the second starting `late_s` in.
    fn overlapping_traffic_decodes<P: Protocol>(late_s: f32) {
        let a = pack_std(2, call28("SM0ABC"), 0, grid("JO89"));
        let b = pack_std(call28("G4ABC"), call28("F5XYZ"), 1, 32_400 + 35 - 12);
        let mut audio = synthesize::<P>(&a, 700.0, 0.3, 0.05, 0.05);
        let other = synthesize::<P>(&b, 2100.0, late_s, 0.05, 0.0);
        for (x, y) in audio.iter_mut().zip(other) {
            *x += y;
        }
        assert_eq!(texts(&decode_audio::<P>(&audio)), ["CQ SM0ABC JO89", "G4ABC F5XYZ R-12"]);
    }

    fn noise_decodes_nothing<P: Protocol>() {
        let payload = [0u8; 10];
        let audio = synthesize::<P>(&payload, 1000.0, 20.0, 0.0, 0.1);
        assert!(decode_audio::<P>(&audio).is_empty());
    }

    #[test]
    fn a_synthesized_ft8_cq_decodes_with_its_frequency_and_start() {
        one_cq_decodes::<Ft8>(1234.0, 0.5);
    }

    #[test]
    fn two_overlapping_ft8_messages_decode() {
        overlapping_traffic_decodes::<Ft8>(1.1);
    }

    #[test]
    fn noise_alone_decodes_no_ft8() {
        noise_decodes_nothing::<Ft8>();
    }

    #[test]
    fn a_synthesized_ft4_cq_decodes_with_its_frequency_and_start() {
        one_cq_decodes::<Ft4>(1234.0, 0.5);
    }

    #[test]
    fn ft4_decodes_across_the_band_and_off_its_nominal_start() {
        for (freq, start) in [(250.0, 0.5), (2900.0, 0.5), (1500.0, 0.1), (1500.0, 0.9)] {
            one_cq_decodes::<Ft4>(freq, start);
        }
    }

    #[test]
    fn two_overlapping_ft4_messages_decode() {
        overlapping_traffic_decodes::<Ft4>(0.7);
    }

    #[test]
    fn noise_alone_decodes_no_ft4() {
        noise_decodes_nothing::<Ft4>();
    }

    /// The tones ft8_lib's `ft4_encode` gives for this message, ramps as 0:
    /// a check on the scrambling, CRC, code and layout that does not lean on
    /// this crate's own encoder agreeing with its decoder.
    #[test]
    fn ft4_tones_match_ft8_lib() {
        const REFERENCE: &str = "001321033112330313103200000101033110230102230131213032303210313333223100223030333122133200022033012032010";
        let payload = pack_std(2, call28("SM0ABC"), 0, grid("JO89"));
        let ours: std::string::String =
            tones::<Ft4>(&payload).iter().map(|t| char::from(b'0' + t.unwrap_or(0))).collect();
        assert_eq!(ours, REFERENCE);
    }
}
