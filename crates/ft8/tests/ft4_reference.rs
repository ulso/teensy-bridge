//! Decodes FT4 made by ft8_lib's own encoder, which is independent of this
//! crate's: its scrambling, CRC, code, tone layout and GFSK shaping.
//!
//! The signals are 7.5-second WAV files at 12 kHz from ft8_lib's `gen_ft8`
//! with `-ft4`, each with a `.txt` beside it holding the message. They are
//! not in this repository. The test looks for them in `$FT4_WAV_DIR` and
//! skips if it is not set. To make them:
//!
//! ```text
//! cc -O2 -DHAVE_STPCPY -I. demo/gen_ft8.c ft8/*.c common/*.c fft/*.c -lm -o gen_ft8
//! ./gen_ft8 "CQ SM0ABC JO89" ft4-1.wav 950 -ft4 && echo "CQ SM0ABC JO89" > ft4-1.txt
//! ```
//!
//! `gen_ft8` centres the transmission in the slot, 1.23 s in. A real one
//! starts half a second in, so the silence before it is trimmed to that.

use std::path::{Path, PathBuf};

use ft8::{CallsignTable, Ft4, Monitor};

fn read_wav_12k(path: &Path) -> Option<Vec<f32>> {
    let bytes = std::fs::read(path).ok()?;
    if bytes.get(0..4)? != b"RIFF" || bytes.get(8..12)? != b"WAVE" {
        return None;
    }
    let mut pos = 12;
    let mut ok = false;
    while pos + 8 <= bytes.len() {
        let id = &bytes[pos..pos + 4];
        let len = u32::from_le_bytes(bytes[pos + 4..pos + 8].try_into().ok()?) as usize;
        let body = bytes.get(pos + 8..pos + 8 + len)?;
        if id == b"fmt " {
            let rate = u32::from_le_bytes(body[4..8].try_into().ok()?);
            let bits = u16::from_le_bytes([body[14], body[15]]);
            ok = body[0] == 1 && body[2] == 1 && rate == 12_000 && bits == 16;
        } else if id == b"data" && ok {
            return Some(
                body.as_chunks::<2>().0.iter().map(|b| i16::from_le_bytes(*b) as f32 / 32768.0).collect(),
            );
        }
        pos += 8 + len + (len & 1);
    }
    None
}

/// 12 kHz to FT4's 32/3 kHz (8/9) with a Hann-windowed sinc, cut off at the
/// output's Nyquist.
fn resample(input: &[f32]) -> Vec<f32> {
    const HALF: isize = 32;
    let step = 9.0 / 8.0;
    let cutoff = 8.0 / 9.0;
    let out_len = (input.len() as f64 / step) as usize;
    (0..out_len)
        .map(|m| {
            let t = m as f64 * step;
            let centre = t.floor() as isize;
            let mut acc = 0.0f64;
            for k in centre - HALF + 1..=centre + HALF {
                if k < 0 || k as usize >= input.len() {
                    continue;
                }
                let x = (t - k as f64) * cutoff;
                let sinc = if x == 0.0 { 1.0 } else { (std::f64::consts::PI * x).sin() / (std::f64::consts::PI * x) };
                let w = 0.5 + 0.5 * (std::f64::consts::PI * (t - k as f64) / HALF as f64).cos();
                acc += input[k as usize] as f64 * sinc * w * cutoff;
            }
            acc as f32
        })
        .collect()
}

/// The signals, each trimmed to start half a second into a 7.5 s slot, at
/// 12 kHz, with the message expected.
fn signals() -> Option<Vec<(Vec<f32>, String)>> {
    let dir = PathBuf::from(std::env::var("FT4_WAV_DIR").ok()?);
    let mut paths: Vec<PathBuf> = std::fs::read_dir(&dir)
        .ok()?
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.extension().is_some_and(|x| x == "wav") && p.with_extension("txt").is_file())
        .collect();
    paths.sort();
    let mut out = Vec::new();
    for p in paths {
        let Some(mut s) = read_wav_12k(&p) else { continue };
        let first = s.iter().position(|x| *x != 0.0).unwrap_or(0);
        s.drain(..first.saturating_sub(6_000));
        s.resize(90_000, 0.0);
        let text = std::fs::read_to_string(p.with_extension("txt")).ok()?.trim().to_string();
        out.push((s, text));
    }
    Some(out)
}

fn decode(audio_12k: &[f32]) -> Vec<(String, f32, f32)> {
    let audio = resample(audio_12k);
    let mut slot = Box::<Monitor<Ft4>>::new_uninit();
    let mon = Monitor::init(&mut slot);
    mon.reset();
    mon.push(&audio);
    assert!(mon.is_full());
    let mut calls = CallsignTable::new();
    let mut got = Vec::new();
    mon.decode(&mut calls, |d| got.push((d.text.as_str().to_string(), d.freq_hz, d.time_s)));
    got
}

#[test]
fn ft8_lib_ft4_signals_decode() {
    let Some(signals) = signals() else {
        eprintln!("no FT4 signals: set FT4_WAV_DIR");
        return;
    };
    assert!(!signals.is_empty());
    for (audio, text) in &signals {
        let got = decode(audio);
        println!("{text:24} -> {got:?}");
        assert_eq!(got.len(), 1, "{text}: {got:?}");
        assert_eq!(&got[0].0, text);
        assert!((got[0].2 - 0.5).abs() < 0.05, "{text}: starts at {}", got[0].2);
    }
}

#[test]
fn ft8_lib_ft4_signals_decode_together_in_noise() {
    let Some(signals) = signals() else {
        eprintln!("no FT4 signals: set FT4_WAV_DIR");
        return;
    };
    let mut mix = vec![0.0f32; 90_000];
    let mut seed = 0x2468_ace0u32;
    for x in mix.iter_mut() {
        let mut g = 0.0;
        for _ in 0..4 {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            g += (seed >> 8) as f32 / (1u32 << 24) as f32 - 0.5;
        }
        *x = 0.3 * g;
    }
    // Each at a quarter of full scale, in noise of about the same power
    // over the whole 6 kHz: some 13 dB over the noise in a tone's bandwidth.
    for (audio, _) in &signals {
        for (m, a) in mix.iter_mut().zip(audio) {
            *m += 0.25 * a;
        }
    }
    let mut got: Vec<String> = decode(&mix).into_iter().map(|g| g.0).collect();
    got.sort();
    let mut want: Vec<String> = signals.iter().map(|s| s.1.clone()).collect();
    want.sort();
    assert_eq!(got, want);
}
