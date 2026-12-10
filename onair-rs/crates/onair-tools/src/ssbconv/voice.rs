// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Voice analysis of one demodulated SSB channel (port of `voice.cpp`):
//! 10 ms frame energies (voice activity with hang time, syllabic depth and
//! the 2.5 - 8 Hz modulation), pitch from the complex autocorrelation and the
//! audio spectrum (single lines, band share, tilt).

use super::Cf;
use super::dsp::{fft, hann};
use std::collections::VecDeque;
use std::f64::consts::PI;

/// Frames of history (8 s).
const HIST: usize = 800;

/// The speech features of a track.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct VoiceFeatures {
    /// p90 - p10 of the frame energies of the active frames, dB.
    pub depth_db: f32,
    /// Share of the envelope modulation at 2.5 - 8 Hz (syllables).
    pub mod_ratio: f32,
    /// Share of the active frames with a pitch.
    pub voiced: f32,
    /// Strongest spectral line over the next one, dB.
    pub tone_db: f32,
    /// Audio at 300-1100 Hz over 1900-2700 Hz, dB.
    pub tilt_db: f32,
    /// Share of the energy at 250 - 2900 Hz.
    pub band_frac: f32,
    pub pitch_hz: f32,
    pub active_frac: f32,
    /// 0 .. 1, speech-likeness.
    pub score: f32,
}

/// Voice activity of one window.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WindowVoice {
    pub active: bool,
    pub level: f32,
    pub active_share: f32,
}

impl Default for WindowVoice {
    fn default() -> Self {
        WindowVoice {
            active: false,
            level: -200.0,
            active_share: 0.0,
        }
    }
}

#[derive(Clone, Copy)]
struct Fr {
    db: f32,
    active: bool,
    /// -1: not measured, 0: not voiced.
    pitch: f32,
}

/// The voice analyser of one track.
#[derive(Default)]
pub struct VoiceAnalyzer {
    fr: VecDeque<Fr>,
    f: VoiceFeatures,
    tilt_now: f32,
    pitch_now: f32,
    hang: f64,
    m_neg: f64,
    m_pos: f64,
    s_lo: f64,
    s_hi: f64,
}

fn clamp01(v: f32) -> f32 {
    v.clamp(0.0, 1.0)
}

/// Pitch (Hz, 0 = not voiced) of one stretch.
fn pitch_of(x: &[Cf], rate: f64) -> f32 {
    let n = x.len();
    let lmin = (rate * 0.0025) as usize;
    let lmax = ((rate * 0.0140) as usize).min(n / 2);
    if lmax <= lmin + 2 {
        return 0.0;
    }
    let e: f64 = x.iter().map(|v| f64::from(v.norm_sqr())).sum();
    if e <= 0.0 {
        return 0.0;
    }
    let mut r = vec![0.0f32; lmax + 2];
    let (mut mean, mut best, mut bl) = (0.0f64, 0.0f32, 0usize);
    for l in lmin..=lmax {
        let mut acc = Cf::new(0.0, 0.0);
        for i in 0..n - l {
            acc += x[i] * x[i + l].conj();
        }
        let e2: f64 = x[l..].iter().map(|v| f64::from(v.norm_sqr())).sum();
        let v = (f64::from(acc.norm()) / (e * e2 + 1e-30).sqrt()) as f32;
        r[l] = v;
        mean += f64::from(v);
        if v > best {
            best = v;
            bl = l;
        }
    }
    mean /= (lmax - lmin + 1) as f64;
    if best < 0.38 || best / ((mean + 1e-9) as f32) < 1.55 {
        return 0.0;
    }
    // the first peak as high as the best (a multiple of the period
    // correlates a little less, half of it clearly less)
    for l in lmin + 1..lmax {
        if r[l] >= 0.93 * best && r[l] >= r[l - 1] && r[l] >= r[l + 1] {
            bl = l;
            break;
        }
    }
    (rate / bl as f64) as f32
}

/// The averaged power spectrum (256 points, Hann, half overlap).
fn spectrum(x: &[Cf], win: &[f32]) -> Option<Vec<f64>> {
    let n = win.len();
    let mut p = vec![0.0f64; n];
    let mut blocks = 0;
    let mut b = vec![Cf::new(0.0, 0.0); n];
    let mut s = 0;
    while s + n <= x.len() {
        for i in 0..n {
            b[i] = x[s + i] * win[i];
        }
        fft(&mut b);
        for i in 0..n {
            p[i] += f64::from(b[i].norm_sqr());
        }
        blocks += 1;
        s += n / 2;
    }
    (blocks > 0).then_some(p)
}

impl VoiceAnalyzer {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn features(&self) -> VoiceFeatures {
        self.f
    }

    pub fn tilt_now(&self) -> f32 {
        self.tilt_now
    }

    pub fn pitch_now(&self) -> f32 {
        self.pitch_now
    }

    /// The frames in the history (the features need about 2 s of it).
    pub fn frames(&self) -> usize {
        self.fr.len()
    }

    /// One window of baseband audio (the suppressed carrier at 0, the
    /// signal at 0 .. +3 kHz). `noise_db`: the noise power in the same units.
    /// `raw`: the same window before the sideband filter (the carrier and
    /// mirrored-sideband checks look at it).
    pub fn process(
        &mut self,
        x: &[Cf],
        rate: f64,
        noise_db: f64,
        raw: Option<&[Cf]>,
    ) -> WindowVoice {
        let mut wv = WindowVoice::default();
        let fl = (rate / 100.0).round() as usize;
        let n = x.len();
        if fl < 20 || n < fl * 5 {
            return wv;
        }
        let nf = n / fl;
        let (mut act, mut pw, mut pc) = (0usize, 0.0f64, 0usize);
        let mut pitches = Vec::new();
        for k in 0..nf {
            let e: f64 = x[k * fl..(k + 1) * fl]
                .iter()
                .map(|v| f64::from(v.norm_sqr()))
                .sum();
            let db = (10.0 * (e / fl as f64 + 1e-20).log10()) as f32;
            let a = f64::from(db) > noise_db + 6.0;
            let mut f = Fr {
                db,
                active: a,
                pitch: -1.0,
            };
            if a {
                act += 1;
                pw += 10f64.powf(f64::from(db) / 10.0);
                pc += 1;
                const W: usize = 256;
                if n >= W {
                    let c = k * fl + fl / 2;
                    let s0 = c.saturating_sub(W / 2).min(n - W);
                    f.pitch = pitch_of(&x[s0..s0 + W], rate);
                    if f.pitch > 0.0 {
                        pitches.push(f.pitch);
                    }
                }
            }
            self.fr.push_back(f);
            if self.fr.len() > HIST {
                self.fr.pop_front();
            }
        }
        // hang: voice stays on 0.35 s after the last active frame
        self.hang = if act > 0 {
            35.0
        } else {
            (self.hang - nf as f64).max(0.0)
        };
        wv.active_share = act as f32 / nf as f32;
        wv.active = wv.active_share >= 0.10 || self.hang > 0.0;
        wv.level = if pc > 0 {
            (10.0 * (pw / pc as f64).log10()) as f32
        } else {
            -200.0
        };
        self.pitch_now = if pitches.is_empty() {
            0.0
        } else {
            pitches.sort_by(f32::total_cmp);
            pitches[pitches.len() / 2]
        };

        const N: usize = 256;
        let win = hann(N);
        let (mut tone_db, mut band_frac, mut tilt, mut e_lo, mut e_hi) =
            (0.0f32, 0.0f32, 0.0f32, 0.0, 0.0);
        if let Some(p) = spectrum(x, &win) {
            let bin = rate / N as f64;
            let freq = |i: usize| if i < N / 2 { i as f64 } else { i as f64 - N as f64 } * bin;
            let (mut tot, mut inb, mut lo, mut hi) = (0.0, 0.0, 0.0, 0.0);
            for (i, &v) in p.iter().enumerate() {
                let f = freq(i);
                tot += v;
                if (250.0..=2900.0).contains(&f) {
                    inb += v;
                }
                if (300.0..=1100.0).contains(&f) {
                    lo += v;
                }
                if (1900.0..=2700.0).contains(&f) {
                    hi += v;
                }
            }
            band_frac = if tot > 0.0 { (inb / tot) as f32 } else { 0.0 };
            tilt = if lo > 0.0 && hi > 0.0 {
                (10.0 * (lo / hi).log10()) as f32
            } else {
                0.0
            };
            e_lo = lo;
            e_hi = hi;
            let r = raw.filter(|r| r.len() >= N).and_then(|r| spectrum(r, &win));
            let t = r.as_ref().unwrap_or(&p);
            let mi = (0..N).max_by(|&a, &b| t[a].total_cmp(&t[b])).unwrap_or(0);
            let second = (0..N)
                .filter(|&i| {
                    let d = i.abs_diff(mi);
                    d.min(N - d) >= 5
                })
                .map(|i| t[i])
                .fold(0.0, f64::max);
            tone_db = if second > 0.0 {
                (10.0 * (t[mi] / second).log10()) as f32
            } else {
                0.0
            };
            if let Some(r) = &r
                && wv.active_share >= 0.15
            {
                let (mut neg, mut pos) = (0.0, 0.0);
                for (i, &v) in r.iter().enumerate() {
                    let f = freq(i);
                    if (250.0..=800.0).contains(&f) {
                        pos += v;
                    }
                    if (-800.0..=-250.0).contains(&f) {
                        neg += v;
                    }
                }
                self.m_neg = 0.92 * self.m_neg + neg;
                self.m_pos = 0.92 * self.m_pos + pos;
            }
        }
        self.tilt_now = if wv.active_share >= 0.15 { tilt } else { 0.0 };
        self.f.tone_db = if self.f.tone_db == 0.0 {
            tone_db
        } else {
            0.7 * self.f.tone_db + 0.3 * tone_db
        };
        if wv.active_share >= 0.15 {
            self.s_lo = 0.92 * self.s_lo + e_lo;
            self.s_hi = 0.92 * self.s_hi + e_hi;
            self.f.tilt_db = if self.s_lo > 0.0 && self.s_hi > 0.0 {
                (10.0 * (self.s_lo / self.s_hi).log10()) as f32
            } else {
                0.0
            };
            self.f.band_frac = if self.f.band_frac == 0.0 {
                band_frac
            } else {
                0.8 * self.f.band_frac + 0.2 * band_frac
            };
        }
        self.recompute();
        wv
    }

    fn recompute(&mut self) {
        let f = &mut self.f;
        if self.fr.len() < 100 {
            f.score = 0.0;
            return;
        }
        let span = self.fr.len().min(300);
        let start = self.fr.len() - span;
        let (mut act, mut voiced) = (0usize, 0usize);
        let mut pit = Vec::new();
        let mut av = Vec::new();
        for fr in self.fr.range(start..) {
            if fr.active {
                act += 1;
                av.push(fr.db);
                if fr.pitch > 0.0 {
                    voiced += 1;
                    pit.push(fr.pitch);
                }
            }
        }
        // the depth among the active frames only: keyed data is flat while on
        f.depth_db = if av.len() >= 20 {
            av.sort_by(f32::total_cmp);
            let m = (av.len() - 1) as f64;
            av[(0.9 * m) as usize] - av[(0.1 * m) as usize]
        } else {
            0.0
        };
        f.active_frac = act as f32 / span as f32;
        f.voiced = if act > 0 {
            voiced as f32 / act as f32
        } else {
            0.0
        };
        if !pit.is_empty() {
            pit.sort_by(f32::total_cmp);
            f.pitch_hz = pit[pit.len() / 2];
        }
        // modulation: DFT of the dB envelope over the last 256 frames
        const M: usize = 256;
        if self.fr.len() >= M {
            let e: Vec<f64> = self
                .fr
                .range(self.fr.len() - M..)
                .map(|fr| f64::from(fr.db).max(-300.0))
                .collect();
            let mean = e.iter().sum::<f64>() / M as f64;
            let w: Vec<f64> = (0..M)
                .map(|i| (e[i] - mean) * (0.5 - 0.5 * (2.0 * PI * i as f64 / M as f64).cos()))
                .collect();
            let (mut p_syl, mut p_all) = (0.0, 0.0);
            for k in 1..=64usize {
                let (mut re, mut im) = (0.0, 0.0);
                for (i, a) in w.iter().enumerate() {
                    let ph = 2.0 * PI * (k * i) as f64 / M as f64;
                    re += a * ph.cos();
                    im += a * ph.sin();
                }
                let p = re * re + im * im;
                let fq = k as f64 * 100.0 / M as f64;
                if (0.4..=25.0).contains(&fq) {
                    p_all += p;
                    if (2.5..=8.0).contains(&fq) {
                        p_syl += p;
                    }
                }
            }
            f.mod_ratio = if p_all > 0.0 {
                (p_syl / p_all) as f32
            } else {
                0.0
            };
        }
        let s_depth = clamp01((f.depth_db - 3.0) / 5.0);
        let s_voiced = clamp01((f.voiced - 0.12) / 0.2);
        let s_mod = clamp01((f.mod_ratio - 0.18) / 0.15);
        let s_tone = 1.0 - clamp01((f.tone_db - 18.0) / 8.0);
        let s_band = clamp01((f.band_frac - 0.5) / 0.3);
        let s_tilt = clamp01((f.tilt_db - 2.0) / 4.0);
        let s_act = clamp01(f.active_frac / 0.15);
        f.score = s_depth.min(s_voiced).min(s_tone.min(s_band))
            * (0.55 + 0.25 * s_mod + 0.2 * s_tilt)
            * s_act;
        if self.m_pos > 0.0 && self.m_neg > 0.35 * self.m_pos {
            f.score *= 0.2; // the same audio on both sides of the carrier: AM or DSB
        }
        if f.tilt_db < -4.0 {
            f.score *= 0.2; // the wrong sideband: the band is mirrored
        }
    }
}
