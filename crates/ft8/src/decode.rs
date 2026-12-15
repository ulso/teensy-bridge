//! From waterfall to messages: sync search, soft bits, LDPC and CRC.

use crate::message::{self, CallsignTable, Text};
use crate::monitor::{Monitor, BLOCK_STRIDE, FREQ_OSR, MIN_BIN, NUM_BINS, TIME_OSR};
use crate::{crc, ldpc, COSTAS, GRAY, LDPC_K, LDPC_N, PAYLOAD_BYTES, SYMBOL_PERIOD};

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
    fn base(&self) -> isize {
        let t = self.time_offset as isize * TIME_OSR as isize + self.time_sub as isize;
        let f = t * FREQ_OSR as isize + self.freq_sub as isize;
        f * NUM_BINS as isize + self.freq_offset as isize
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
pub struct Decoder {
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
}

impl Decoder {
    pub const fn new() -> Self {
        Self {
            heap: [Candidate::ZERO; MAX_CANDIDATES],
            count: 0,
            row: 0,
            next: 0,
            seen: [[0; PAYLOAD_BYTES]; MAX_DECODED],
            seen_count: 0,
        }
    }

    /// Begins a new slot.
    pub fn start(&mut self) {
        self.count = 0;
        self.row = 0;
        self.next = 0;
        self.seen_count = 0;
    }

    /// Candidates the sync search kept, once it is over.
    pub fn candidates(&self) -> usize {
        self.count
    }

    /// Does one bounded piece of the decode.
    ///
    /// `mon` and `calls` must be the same throughout a slot, and `mon` must
    /// not change until this returns [`Step::Done`].
    pub fn step(&mut self, mon: &Monitor, calls: &mut CallsignTable) -> Step {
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

        let freq_bins = (MIN_BIN as f32) + cand.freq_offset as f32 + cand.freq_sub as f32 / FREQ_OSR as f32;
        let time_blocks = cand.time_offset as f32 + cand.time_sub as f32 / TIME_OSR as f32;
        Step::Found(Decoded {
            text,
            freq_hz: freq_bins / SYMBOL_PERIOD,
            // The transform for a sub-block ends where it does and spans two
            // symbols, so its window is centred one symbol after the symbol
            // it best matches: subtract that symbol.
            time_s: (time_blocks - 1.0) * SYMBOL_PERIOD,
            snr_db: cand.score as f32 * 0.5,
            payload,
        })
    }

    /// Scores every frequency at one time offset and sub-step, keeping the
    /// best positions.
    fn search_row(&mut self, mon: &Monitor) {
        let per_sub = (TIME_OFFSETS.end - TIME_OFFSETS.start) as usize;
        let time_sub = (self.row / (FREQ_OSR * per_sub)) as u8;
        let freq_sub = ((self.row / per_sub) % FREQ_OSR) as u8;
        let time_offset = TIME_OFFSETS.start + (self.row % per_sub) as i16;

        let capacity = self.heap.len();
        for freq_offset in 0..(NUM_BINS - 7) as i16 {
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

impl Default for Decoder {
    fn default() -> Self {
        Self::new()
    }
}

/// Decodes a whole slot in one call. See [`Decoder`] for doing it in pieces.
pub fn decode(mon: &Monitor, calls: &mut CallsignTable, mut found: impl FnMut(&Decoded)) -> usize {
    let mut decoder = Decoder::new();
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
fn at(mon: &Monitor, index: isize) -> i32 {
    mon.mag[index as usize] as i32
}

/// How well the three Costas arrays stand out at a candidate position: the
/// expected tone against its neighbours in frequency and time, averaged.
fn sync_score(mon: &Monitor, cand: &Candidate) -> i16 {
    let base = cand.base();
    let stride = BLOCK_STRIDE as isize;
    let mut score = 0i32;
    let mut terms = 0i32;

    for group in 0..3 {
        for (k, &tone) in COSTAS.iter().enumerate() {
            let block = 36 * group + k;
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
            if tone < 7 {
                score += expected - at(mon, p + 1);
                terms += 1;
            }
            if k > 0 && block_abs > 0 {
                score += expected - at(mon, p - stride);
                terms += 1;
            }
            if k + 1 < COSTAS.len() && block_abs + 1 < mon.num_blocks as isize {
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
fn sort(heap: &mut [Candidate]) {
    let mut unsorted = heap.len();
    while unsorted > 1 {
        heap.swap(0, unsorted - 1);
        unsorted -= 1;
        sift_down(&mut heap[..unsorted]);
    }
}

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
fn decode_candidate(mon: &Monitor, cand: &Candidate) -> Option<[u8; PAYLOAD_BYTES]> {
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
    if crc::extract(&a91) != crc::expected(&a91) {
        return None;
    }
    let mut payload = [0u8; PAYLOAD_BYTES];
    payload.copy_from_slice(&a91[..PAYLOAD_BYTES]);
    payload[9] &= 0xF8;
    Some(payload)
}

/// Log-likelihoods of the 174 codeword bits, three per data symbol. Symbols
/// outside the collected audio contribute nothing.
fn extract_likelihood(mon: &Monitor, cand: &Candidate, llr: &mut [f32; LDPC_N]) {
    let base = cand.base();
    for k in 0..58 {
        // Skip the first Costas array, and the second after 29 symbols.
        let symbol = k + if k < 29 { 7 } else { 14 };
        let block = cand.time_offset as isize + symbol as isize;
        let out = &mut llr[3 * k..3 * k + 3];
        if block < 0 || block >= mon.num_blocks as isize {
            out.fill(0.0);
            continue;
        }
        let p = base + symbol as isize * BLOCK_STRIDE as isize;
        let mut s = [0.0f32; 8];
        for (j, v) in s.iter_mut().enumerate() {
            *v = at(mon, p + GRAY[j] as isize) as f32 * 0.5 - 120.0;
        }
        out[0] = max4(s[4], s[5], s[6], s[7]) - max4(s[0], s[1], s[2], s[3]);
        out[1] = max4(s[2], s[3], s[6], s[7]) - max4(s[0], s[1], s[4], s[5]);
        out[2] = max4(s[1], s[3], s[5], s[7]) - max4(s[0], s[2], s[4], s[6]);
    }
}

/// Scales the log-likelihoods to a fixed variance, the experimentally found
/// operating point of the belief propagation.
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

fn max4(a: f32, b: f32, c: f32, d: f32) -> f32 {
    a.max(b).max(c.max(d))
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::boxed::Box;

    use super::*;
    use crate::message::tests::{call28, grid, pack_std};
    use crate::{ldpc, SAMPLE_RATE};

    /// The 79 tones of a payload: Costas, 29 data symbols, Costas, 29 data
    /// symbols, Costas.
    fn tones(payload: &[u8; 10]) -> [u8; 79] {
        let bits = ldpc::unpack_bits(&ldpc::encode(&crc::append(payload)));
        let mut tones = [0u8; 79];
        let mut k = 0;
        for (i, t) in tones.iter_mut().enumerate() {
            *t = match i {
                0..=6 => COSTAS[i],
                36..=42 => COSTAS[i - 36],
                72..=78 => COSTAS[i - 72],
                _ => {
                    let v = bits[3 * k] << 2 | bits[3 * k + 1] << 1 | bits[3 * k + 2];
                    k += 1;
                    GRAY[v as usize]
                }
            };
        }
        tones
    }

    /// A slot of audio: the message as continuous-phase 8-FSK starting at
    /// `start_s` on `freq_hz`, in white noise from a fixed-seed generator.
    fn synthesize(payload: &[u8; 10], freq_hz: f32, start_s: f32, amplitude: f32, noise: f32) -> std::vec::Vec<f32> {
        let rate = SAMPLE_RATE as f32;
        let n = (15.0 * rate) as usize;
        let per_symbol = (SYMBOL_PERIOD * rate) as usize;
        let start = (start_s * rate) as usize;
        let tones = tones(payload);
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
            if i >= start && i < start + 79 * per_symbol {
                let tone = tones[(i - start) / per_symbol] as f32;
                // Wrapped, or f32 rounding of a large phase drifts the
                // frequency by several hertz over a slot.
                phase += 2.0 * core::f32::consts::PI * (freq_hz + tone / SYMBOL_PERIOD) / rate;
                phase %= 2.0 * core::f32::consts::PI;
                *s += amplitude * libm::sinf(phase);
            }
        }
        out
    }

    fn decode_audio(audio: &[f32]) -> std::vec::Vec<Decoded> {
        let mut slot = Box::<Monitor>::new_uninit();
        let mon = Monitor::init(&mut slot);
        mon.reset();
        // In uneven pieces, as audio arrives in practice.
        for chunk in audio.chunks(1000) {
            mon.push(chunk);
        }
        assert!(mon.is_full());
        let mut calls = CallsignTable::new();
        let mut found = std::vec::Vec::new();
        mon.decode(&mut calls, |d| found.push(d.clone()));
        found
    }

    #[test]
    fn a_synthesized_cq_decodes_with_its_frequency_and_start() {
        let payload = pack_std(2, call28("SM0ABC"), 0, grid("JO89"));
        let audio = synthesize(&payload, 1234.0, 0.5, 0.1, 0.05);
        let found = decode_audio(&audio);
        assert_eq!(found.len(), 1, "{found:?}");
        let d = &found[0];
        assert_eq!(d.text.as_str(), "CQ SM0ABC JO89");
        assert_eq!(d.payload, payload);
        // Within one bin (3.125 Hz) and one half-symbol (80 ms).
        assert!((d.freq_hz - 1234.0).abs() <= 3.2, "{}", d.freq_hz);
        assert!((d.time_s - 0.5).abs() <= 0.081, "{}", d.time_s);
    }

    #[test]
    fn two_overlapping_slots_of_traffic_decode() {
        let a = pack_std(2, call28("SM0ABC"), 0, grid("JO89"));
        let b = pack_std(call28("G4ABC"), call28("F5XYZ"), 1, 32_400 + 35 - 12);
        let mut audio = synthesize(&a, 700.0, 0.3, 0.05, 0.05);
        let other = synthesize(&b, 2100.0, 1.1, 0.05, 0.0);
        for (x, y) in audio.iter_mut().zip(other) {
            *x += y;
        }
        let mut texts: std::vec::Vec<_> = decode_audio(&audio).iter().map(|d| std::string::String::from(d.text.as_str())).collect();
        texts.sort();
        assert_eq!(texts, ["CQ SM0ABC JO89", "G4ABC F5XYZ R-12"]);
    }

    #[test]
    fn noise_alone_decodes_nothing() {
        let payload = [0u8; 10];
        let audio = synthesize(&payload, 1000.0, 20.0, 0.0, 0.1);
        assert!(decode_audio(&audio).is_empty());
    }
}
