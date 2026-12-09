// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Voice segmentation (port of the C++ `transcribe/segmenter`): cuts a
//! stream of voice audio into transmissions for a speech engine. A
//! transmission starts when the level passes the gate (an absolute floor,
//! or the tracked noise floor plus a margin, whichever is higher), keeps a
//! pre-roll in front of it and a hang behind it, and ends when the level has
//! been under the gate for the hang time. The finished transmission is
//! brought to 16 kHz mono and a steady level (what speech engines want).

use std::collections::VecDeque;
use std::f64::consts::PI;

/// One transmission.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct VoiceSegment {
    /// Mono, 16 kHz, level-normalised, with the pre-roll and a short tail.
    pub pcm16k: Vec<f32>,
    /// Of the voiced part (pre-roll and hang not counted).
    pub dur_sec: f64,
    /// Mean level of the voiced part before normalising, dBFS.
    pub level_db: f32,
    /// Wall clock (ms since the Unix epoch) of the start of the voiced part.
    pub start_ms: i64,
    /// Ended because it reached the longest length.
    pub cut: bool,
    /// Judged to be music or a steady tone (only with `reject_music`).
    pub music: bool,
    pub syllabic: f32,
    pub std_db: f32,
}

/// The settings of the segmenter.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct SegmenterOptions {
    /// Block level that always counts as quiet.
    pub gate_db: f64,
    /// Above the tracked noise floor a block counts as voice.
    pub margin_db: f64,
    pub pre_roll_sec: f64,
    pub hang_sec: f64,
    /// Shorter voiced parts are clicks, not speech.
    pub min_sec: f64,
    /// Speech engines read 30 s at a time.
    pub max_sec: f64,
    /// Mark transmissions whose level has no speech rhythm.
    pub reject_music: bool,
    pub music_min_sec: f64,
}

impl Default for SegmenterOptions {
    fn default() -> Self {
        SegmenterOptions {
            gate_db: -52.0,
            margin_db: 9.0,
            pre_roll_sec: 0.35,
            hang_sec: 0.7,
            min_sec: 0.5,
            max_sec: 27.0,
            reject_music: false,
            music_min_sec: 1.5,
        }
    }
}

/// A windowed-sinc (Hann, 24 taps) resampler for a whole mono buffer.
pub fn resample_mono(x: &[f32], in_rate: u32, out_rate: u32) -> Vec<f32> {
    if x.is_empty() || in_rate == 0 || out_rate == 0 {
        return Vec::new();
    }
    if in_rate == out_rate {
        return x.to_vec();
    }
    let ratio = f64::from(in_rate) / f64::from(out_rate);
    let m = (x.len() as f64 / ratio) as usize;
    let fc = (f64::from(out_rate) / f64::from(in_rate)).min(1.0);
    const HALF: i64 = 12;
    let n = x.len() as i64;
    (0..m)
        .map(|k| {
            let pos = k as f64 * ratio;
            let c = pos.floor() as i64;
            let frac = pos - c as f64;
            let (mut acc, mut wsum) = (0.0, 0.0);
            for t in -HALF + 1..=HALF {
                let i = c + t;
                if i < 0 || i >= n {
                    continue;
                }
                let d = t as f64 - frac;
                let s = if d == 0.0 {
                    fc
                } else {
                    (PI * fc * d).sin() / (PI * d)
                };
                let w = 0.5 + 0.5 * (PI * d / HALF as f64).cos();
                acc += f64::from(x[i as usize]) * s * w;
                wsum += s * w;
            }
            if wsum > 1e-9 {
                (acc / wsum) as f32
            } else {
                0.0
            }
        })
        .collect()
}

/// Speech has a syllable rhythm: its level (20 ms blocks, dB) rises and
/// falls 2 to 8 times a second. Returns (syllabic, std_db): the share of the
/// level's variation (0.5..25 Hz) in 2..8 Hz, and the spread of the level.
pub fn speech_envelope_features(env_db: &[f32]) -> (f32, f32) {
    let n = env_db.len();
    if n < 16 {
        return (0.0, 0.0);
    }
    let mx = env_db.iter().fold(-200.0f64, |m, &v| m.max(f64::from(v)));
    let mut d: Vec<f64> = env_db
        .iter()
        .map(|&v| f64::from(v).max(mx - 40.0))
        .collect();
    let mean = d.iter().sum::<f64>() / n as f64;
    let mut var = 0.0;
    for v in &mut d {
        *v -= mean;
        var += *v * *v;
    }
    var /= n as f64;
    let std_db = var.sqrt() as f32;
    if var < 1e-9 {
        return (0.0, std_db);
    }
    let (mut band, mut all) = (0.0, 0.0);
    let mut f = 0.5;
    while f <= 25.0 {
        let (mut re, mut im) = (0.0, 0.0);
        for (i, v) in d.iter().enumerate() {
            let w = 0.5 - 0.5 * (2.0 * PI * i as f64 / (n - 1) as f64).cos();
            let ph = 2.0 * PI * f * i as f64 / 50.0;
            re += v * w * ph.cos();
            im -= v * w * ph.sin();
        }
        let pw = re * re + im * im;
        all += pw;
        if (2.0..=8.0).contains(&f) {
            band += pw;
        }
        f += 0.25;
    }
    (if all > 0.0 { (band / all) as f32 } else { 0.0 }, std_db)
}

/// A level that swings by 8 dB or more is speech whatever its rhythm; else
/// the syllable rhythm decides.
pub fn looks_like_speech(syllabic: f32, std_db: f32) -> bool {
    std_db >= 3.0 && (syllabic >= 0.25 || (std_db >= 8.0 && syllabic >= 0.10))
}

/// Cuts mono audio into transmissions.
#[derive(Debug, Clone)]
pub struct VoiceSegmenter {
    rate: u32,
    o: SegmenterOptions,
    blk: usize,
    part: Vec<f32>,
    pre: Vec<f32>,
    seg: Vec<f32>,
    active: bool,
    voiced_blocks: usize,
    quiet_run: usize,
    sum_pow: f64,
    floor_db: f64,
    recent: VecDeque<f32>,
    last_db: f32,
    start_ms: i64,
    env: Vec<f32>,
}

impl VoiceSegmenter {
    pub fn new(in_rate: u32, o: SegmenterOptions) -> VoiceSegmenter {
        let rate = in_rate.max(1000);
        let blk = (rate as usize / 50).max(8);
        VoiceSegmenter {
            rate,
            o,
            blk,
            part: Vec::with_capacity(blk),
            pre: Vec::new(),
            seg: Vec::new(),
            active: false,
            voiced_blocks: 0,
            quiet_run: 0,
            sum_pow: 0.0,
            floor_db: -80.0,
            recent: VecDeque::new(),
            last_db: -120.0,
            start_ms: 0,
            env: Vec::new(),
        }
    }

    pub fn rate(&self) -> u32 {
        self.rate
    }
    /// A transmission is going on now.
    pub fn active(&self) -> bool {
        self.active
    }
    pub fn level_db(&self) -> f32 {
        self.last_db
    }

    /// `x`: mono at the input rate; `wall_ms`: the wall clock at the end of
    /// `x`. `out` gets each transmission that ended.
    pub fn push(&mut self, x: &[f32], wall_ms: i64, out: &mut dyn FnMut(VoiceSegment)) {
        let mut i = 0;
        while i < x.len() {
            let take = (self.blk - self.part.len()).min(x.len() - i);
            self.part.extend(
                x[i..i + take]
                    .iter()
                    .map(|&v| if v.is_finite() { v } else { 0.0 }),
            );
            i += take;
            if self.part.len() == self.blk {
                let end_ms =
                    wall_ms - ((x.len() - i) as f64 * 1000.0 / f64::from(self.rate)) as i64;
                let b = std::mem::take(&mut self.part);
                self.block(&b, end_ms, out);
                self.part = b;
                self.part.clear();
            }
        }
    }

    /// The source went away: end what is going on.
    pub fn flush(&mut self, wall_ms: i64, out: &mut dyn FnMut(VoiceSegment)) {
        if self.active {
            self.quiet_run = self.quiet_run.max(1);
            self.finish(wall_ms, false, out);
        }
        self.part.clear();
        self.pre.clear();
    }

    fn block(&mut self, x: &[f32], end_ms: i64, out: &mut dyn FnMut(VoiceSegment)) {
        let n = x.len();
        let p = x.iter().map(|&v| f64::from(v) * f64::from(v)).sum::<f64>() / n as f64;
        let db = 10.0 * (p + 1e-12).log10();
        self.last_db = db as f32;
        // noise floor: follows a fall at once, a rise slowly
        if db < self.floor_db {
            self.floor_db = db;
        } else {
            self.floor_db += (db - self.floor_db) * if self.active { 0.0005 } else { 0.01 };
        }
        self.floor_db = self.floor_db.max(-80.0);
        // a steady hiss becomes the floor within 2 s (speech dips between words)
        self.recent.push_back(db as f32);
        if self.recent.len() > 100 {
            self.recent.pop_front();
        }
        if self.recent.len() >= 100 {
            let m = self.recent.iter().fold(f32::INFINITY, |a, &b| a.min(b));
            self.floor_db = self.floor_db.max(f64::from(m));
        }
        let voice = db > self.o.gate_db.max(self.floor_db + self.o.margin_db);
        let pre_max = (self.o.pre_roll_sec * f64::from(self.rate)) as usize;
        if !self.active {
            if voice {
                self.active = true;
                self.seg = std::mem::take(&mut self.pre);
                self.seg.extend_from_slice(x);
                self.voiced_blocks = 1;
                self.quiet_run = 0;
                self.sum_pow = p;
                self.env = vec![db as f32];
                self.start_ms = end_ms - (n as f64 * 1000.0 / f64::from(self.rate)) as i64;
            } else {
                self.pre.extend_from_slice(x);
                if self.pre.len() > pre_max {
                    let cut = self.pre.len() - pre_max;
                    self.pre.drain(..cut);
                }
            }
            return;
        }
        self.seg.extend_from_slice(x);
        if self.o.reject_music && self.env.len() < 4000 {
            self.env.push(db as f32);
        }
        if voice {
            self.voiced_blocks += 1;
            self.quiet_run = 0;
            self.sum_pow += p;
        } else {
            self.quiet_run += 1;
        }
        let block_sec = n as f64 / f64::from(self.rate);
        if self.quiet_run as f64 * block_sec >= self.o.hang_sec {
            self.finish(end_ms, false, out);
        } else if self.seg.len() as f64 / f64::from(self.rate) >= self.o.max_sec {
            self.finish(end_ms, true, out);
        }
    }

    fn finish(&mut self, end_ms: i64, cut: bool, out: &mut dyn FnMut(VoiceSegment)) {
        let block_sec = self.blk as f64 / f64::from(self.rate);
        let voiced = self.voiced_blocks as f64 * block_sec;
        self.active = false;
        if voiced >= self.o.min_sec {
            let mut s = VoiceSegment {
                dur_sec: voiced,
                level_db: (10.0 * (self.sum_pow / self.voiced_blocks as f64 + 1e-12).log10())
                    as f32,
                start_ms: self.start_ms,
                cut,
                ..Default::default()
            };
            if self.o.reject_music && voiced >= self.o.music_min_sec {
                let mut e = self.env.clone();
                if self.quiet_run < e.len() {
                    e.truncate(e.len() - self.quiet_run);
                }
                let (sy, sd) = speech_envelope_features(&e);
                s.syllabic = sy;
                s.std_db = sd;
                s.music = !looks_like_speech(sy, sd);
            }
            // drop most of the hang, keep a little tail
            let tail = (0.25 * f64::from(self.rate)) as usize;
            let quiet = self.quiet_run * self.blk;
            let mut len = self.seg.len();
            if quiet > tail {
                len -= len.min(quiet - tail);
            }
            s.pcm16k = resample_mono(&self.seg[..len], self.rate, 16000);
            // RMS of the voiced part to about -23 dBFS, gain 0.5..63
            let g = 10f64
                .powf((-23.0 - f64::from(s.level_db)) / 20.0)
                .clamp(0.5, 63.0) as f32;
            for v in &mut s.pcm16k {
                *v = (*v * g).clamp(-1.0, 1.0);
            }
            out(s);
        }
        self.seg.clear();
        self.pre.clear();
        self.env.clear();
        self.voiced_blocks = 0;
        self.quiet_run = 0;
        self.sum_pow = 0.0;
        if cut {
            // a transmission longer than the limit goes on as the next one
            self.active = true;
            self.voiced_blocks = 1;
            self.sum_pow = 1e-6;
            self.start_ms = end_ms;
        }
    }
}

#[cfg(test)]
mod tests {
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
}
