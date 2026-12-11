// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn tone(n: usize, amp: f32, rate: f32) -> Vec<f32> {
    (0..n)
        .map(|i| amp * (2.0 * std::f32::consts::PI * 440.0 * i as f32 / rate).sin())
        .collect()
}

/// Speech-like: a tone whose level goes up and down 4 times a second.
fn syllables(n: usize, rate: f32) -> Vec<f32> {
    (0..n)
        .map(|i| {
            let t = i as f32 / rate;
            let env = 0.5 + 0.5 * (2.0 * std::f32::consts::PI * 4.0 * t).sin();
            0.3 * env * env * (2.0 * std::f32::consts::PI * 300.0 * t).sin()
        })
        .collect()
}

/// The signal of the C++ test: `sec` seconds of a speech-like tone (pitch
/// changes, 4 Hz level changes) at 8 kHz, plus a little noise. A steady
/// tone is not usable: after 2 s the floor rises to it (as in the C++).
fn audio(sec: f64, amp: f32, seed: &mut u32) -> Vec<f32> {
    use std::f64::consts::PI;
    (0..(sec * 8000.0) as usize)
        .map(|i| {
            let t = i as f64 / 8000.0;
            let env = 0.55 + 0.45 * (2.0 * PI * 4.0 * t).sin();
            let v = env
                * ((2.0 * PI * (180.0 + 40.0 * (2.0 * PI * 0.7 * t).sin()) * t).sin()
                    + 0.5 * (2.0 * PI * 1200.0 * t).sin());
            *seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let n = (*seed >> 8) as f32 / 8_388_608.0 - 1.0;
            amp * v as f32 + 0.0005 * n
        })
        .collect()
}

struct Feeder {
    s: VoiceSegmenter,
    now: i64,
    seed: u32,
    got: Vec<VoiceSegment>,
}

impl Feeder {
    fn new() -> Feeder {
        Feeder {
            s: VoiceSegmenter::new(8000, SegmenterOptions::default()),
            now: 1_000_000,
            seed: 1,
            got: Vec::new(),
        }
    }
    /// Blocks of 20 ms, as the C++ test.
    fn feed(&mut self, sec: f64, amp: f32) {
        let a = audio(sec, amp, &mut self.seed);
        for c in a.chunks(160) {
            self.now += 20;
            let got = &mut self.got;
            self.s.push(c, self.now, &mut |g| got.push(g));
        }
    }
}

#[test]
fn one_transmission() {
    let mut f = Feeder::new();
    f.feed(2.0, 0.0);
    assert!(
        f.got.is_empty() && !f.s.active(),
        "silence is no transmission"
    );
    f.feed(1.5, 0.3);
    assert!(f.s.active() && f.got.is_empty());
    f.feed(2.0, 0.0);
    assert_eq!(f.got.len(), 1);
    assert!(!f.s.active());
    let g = &f.got[0];
    let sec = g.pcm16k.len() as f64 / 16000.0;
    assert!(sec > 1.6 && sec < 2.6, "16 kHz length {sec}");
    assert!(g.dur_sec > 1.3 && g.dur_sec < 1.7, "voiced {}", g.dur_sec);
    let p = g.pcm16k.iter().map(|x| (x * x) as f64).sum::<f64>() / g.pcm16k.len() as f64;
    let db = 10.0 * (p + 1e-12).log10();
    assert!(db > -30.0 && db < -12.0, "normalised level {db}");
    let start = g.start_ms - 1_000_000;
    assert!(start > 1500 && start < 4500, "start {start}");
}

#[test]
fn clicks_pauses_and_long_ones() {
    let mut f = Feeder::new();
    f.feed(2.0, 0.0);
    f.feed(0.2, 0.3);
    f.feed(2.0, 0.0);
    assert!(f.got.is_empty(), "a click is dropped");
    f.feed(1.0, 0.3);
    f.feed(0.3, 0.0);
    f.feed(1.0, 0.3);
    f.feed(2.0, 0.0);
    assert_eq!(f.got.len(), 1, "a short pause does not split");
    f.got.clear();
    f.feed(40.0, 0.3);
    f.feed(2.0, 0.0);
    assert!(
        f.got.len() >= 2 && f.got[0].cut,
        "a long transmission is cut ({})",
        f.got.len()
    );
    assert!(!f.got.last().unwrap().cut);
}

#[test]
fn steady_hiss_becomes_the_floor() {
    let mut s = VoiceSegmenter::new(8000, SegmenterOptions::default());
    let mut r = 1u32;
    let hiss: Vec<f32> = (0..8000 * 30)
        .map(|_| {
            r = r.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            0.05 * ((r >> 8) as f32 / 8_388_608.0 - 1.0)
        })
        .collect();
    let mut segs = Vec::new();
    s.push(&hiss, 0, &mut |g| segs.push(g));
    assert!(!s.active());
    assert!(segs.len() <= 1, "{}", segs.len());
}

#[test]
fn music_judgement() {
    let o = SegmenterOptions {
        reject_music: true,
        ..Default::default()
    };
    let mut segs = Vec::new();
    let mut s = VoiceSegmenter::new(8000, o.clone());
    s.push(&tone(8000 * 4, 0.3, 8000.0), 0, &mut |g| segs.push(g));
    s.flush(0, &mut |g| segs.push(g));
    let mut s = VoiceSegmenter::new(8000, o);
    s.push(&syllables(8000 * 4, 8000.0), 0, &mut |g| segs.push(g));
    s.flush(0, &mut |g| segs.push(g));
    assert_eq!(segs.len(), 2);
    assert!(segs[0].music, "{:?}", (segs[0].syllabic, segs[0].std_db));
    assert!(!segs[1].music, "{:?}", (segs[1].syllabic, segs[1].std_db));
}

#[test]
fn resampler_keeps_a_tone() {
    let x = tone(48000, 0.5, 48000.0);
    let y = resample_mono(&x, 48000, 16000);
    assert_eq!(y.len(), 16000);
    let want = tone(16000, 0.5, 16000.0);
    let err = y[100..15900]
        .iter()
        .zip(&want[100..15900])
        .map(|(a, b)| (a - b).abs())
        .fold(0.0, f32::max);
    assert!(err < 0.01, "{err}");
    assert!(resample_mono(&[], 8000, 16000).is_empty());
}
