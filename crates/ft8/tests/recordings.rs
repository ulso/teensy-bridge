//! Decodes real off-air recordings and compares with what WSJT-X decoded.
//!
//! The recordings are ft8_lib's test set: 15-second WAV files at 12 kHz, each
//! with a `.txt` of WSJT-X's decodes beside it. They are not in this
//! repository. The test looks for them in `$FT8_WAV_DIR`, or in
//! `ft8_lib-ref/test/wav` next to the teensy-bridge checkout, and skips if
//! neither exists.
//!
//! WSJT-X is the stronger decoder by design (subtraction, multiple passes,
//! a priori information), so recall is a ratio to it, not a pass mark of 100%.
//! Run with `--nocapture` to see every miss.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

use ft8::{CallsignTable, Monitor, SAMPLE_RATE};

fn wav_dir() -> Option<PathBuf> {
    if let Ok(dir) = std::env::var("FT8_WAV_DIR") {
        return Some(PathBuf::from(dir));
    }
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../ft8_lib-ref/test/wav");
    dir.is_dir().then_some(dir)
}

/// 16-bit mono PCM, as floats in [-1, 1), with the sample rate.
fn read_wav(path: &Path) -> Option<(u32, Vec<f32>)> {
    let bytes = std::fs::read(path).ok()?;
    if bytes.get(0..4)? != b"RIFF" || bytes.get(8..12)? != b"WAVE" {
        return None;
    }
    let mut pos = 12;
    let mut format = None;
    while pos + 8 <= bytes.len() {
        let id = &bytes[pos..pos + 4];
        let len = u32::from_le_bytes(bytes[pos + 4..pos + 8].try_into().ok()?) as usize;
        let body = bytes.get(pos + 8..pos + 8 + len)?;
        if id == b"fmt " {
            let tag = u16::from_le_bytes([body[0], body[1]]);
            let channels = u16::from_le_bytes([body[2], body[3]]);
            let rate = u32::from_le_bytes(body[4..8].try_into().ok()?);
            let bits = u16::from_le_bytes([body[14], body[15]]);
            format = (tag == 1 && channels == 1 && bits == 16).then_some(rate);
        } else if id == b"data" {
            let rate = format?;
            let samples = body
                .as_chunks::<2>()
                .0
                .iter()
                .map(|b| i16::from_le_bytes(*b) as f32 / 32768.0)
                .collect();
            return Some((rate, samples));
        }
        pos += 8 + len + (len & 1);
    }
    None
}

/// Resamples 12 kHz to 12.8 kHz (16/15) with a Hann-windowed sinc. The
/// passband is all of the input's, which ends below the output's Nyquist.
fn resample_12k_to_12k8(input: &[f32]) -> Vec<f32> {
    const HALF: isize = 32;
    let step = 15.0 / 16.0;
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
                let x = t - k as f64;
                let sinc = if x == 0.0 { 1.0 } else { (std::f64::consts::PI * x).sin() / (std::f64::consts::PI * x) };
                let w = 0.5 + 0.5 * (std::f64::consts::PI * x / HALF as f64).cos();
                acc += input[k as usize] as f64 * sinc * w;
            }
            acc as f32
        })
        .collect()
}

/// The three fields ft8_lib's `run_tests.py` compares: the first three
/// tokens of the message, with any hashed call reduced to `<...>`.
fn key(tokens: &[&str]) -> String {
    tokens
        .iter()
        .take(3)
        .map(|t| if t.starts_with('<') && t.ends_with('>') { "<...>" } else { t })
        .collect::<Vec<_>>()
        .join(" ")
}

fn expected(txt: &Path) -> BTreeSet<String> {
    std::fs::read_to_string(txt)
        .unwrap_or_default()
        .lines()
        .filter(|l| !l.trim().is_empty())
        // "000000 -17 -0.6  309 ~  G4CUS SP4FCA +10": the message starts at
        // the sixth token.
        .map(|l| key(&l.split_whitespace().skip(5).collect::<Vec<_>>()))
        .collect()
}

#[test]
fn recordings_decode_like_wsjtx() {
    let Some(dir) = wav_dir() else {
        eprintln!("no recordings: set FT8_WAV_DIR or check out ft8_lib beside teensy-bridge");
        return;
    };

    let mut slot = Box::<Monitor>::new_uninit();

    // The top level and one level of subdirectories (`20m_busy`).
    let entries = |d: &Path| -> Vec<PathBuf> {
        std::fs::read_dir(d)
            .map(|r| r.filter_map(|e| e.ok().map(|e| e.path())).collect())
            .unwrap_or_default()
    };
    let mut paths: Vec<PathBuf> = entries(&dir)
        .into_iter()
        .flat_map(|p| if p.is_dir() { entries(&p) } else { vec![p] })
        .filter(|p| p.extension().is_some_and(|x| x == "wav") && p.with_extension("txt").is_file())
        .collect();
    paths.sort();

    let (mut total, mut missed, mut extra, mut files) = (0, 0, 0, 0);
    for path in &paths {
        let Some((rate, samples)) = read_wav(path) else { continue };
        if rate != 12_000 {
            continue;
        }
        let audio = resample_12k_to_12k8(&samples);
        assert_eq!(SAMPLE_RATE, 12_800);

        // A fresh monitor and call table per file: each is its own slot
        // and its own band.
        let mon = Monitor::init(&mut slot);
        mon.reset();
        mon.push(&audio);
        let mut calls = CallsignTable::new();
        let mut got = BTreeSet::new();
        mon.decode(&mut calls, |d| {
            got.insert(key(&d.text.as_str().split_whitespace().collect::<Vec<_>>()));
        });

        let want = expected(&path.with_extension("txt"));
        let miss: Vec<_> = want.difference(&got).collect();
        let more: Vec<_> = got.difference(&want).collect();
        println!(
            "{}: {}/{}  missed {:?}  extra {:?}",
            path.strip_prefix(&dir).unwrap_or(path).display(),
            want.len() - miss.len(),
            want.len(),
            miss,
            more
        );
        total += want.len();
        missed += miss.len();
        extra += more.len();
        files += 1;
    }

    let recall = 100.0 * (total - missed) as f64 / total as f64;
    println!("{files} files, {total} messages: recall {recall:.1}%, {extra} extra");
    assert!(files > 0);
    // Measured December 2026 at 72.4% with 26 extras over 60 files (1289
    // messages); the extras look like real stations WSJT-X did not print.
    // These bounds catch a regression, not noise in the last digit.
    assert!(recall >= 70.0, "recall fell to {recall:.1}%");
    assert!(extra * 100 <= total * 3, "{extra} extra decodes");
}
