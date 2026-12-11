// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Concealment of lost speech frames for [`crate::codec::CallVoice`].
//!
//! A digital voice network takes speech bursts away for its signalling, and a burst can fail its check. The codec
//! plug-ins have no "bad frame" input, so such a frame gave silence: a hole with a hard edge at each side, which
//! sounds like broken audio. Here the hole is filled from the audio that came before it: the last pitch period of
//! voiced audio is repeated and fades to silence in [`FADE_OUT_MS`]. The first speech after the hole fades in
//! ([`FADE_IN_MS`]). No coded frame is read: the work is on the decoded audio only.
//!
//! Audio that is not voiced (noise, a consonant) is not repeated: a repeated piece of noise is a buzz that was not
//! in the speech. The end of the repeated period is mixed with the audio in front of the period, so the repeat has
//! no step. With real TETRA speech and the codec plug-in, a lost frame of 30 or 60 ms that is filled this way has
//! about half the log-spectral distance to the true audio that silence has (11 to 12 dB against 20 to 21 dB).

/// The repeated audio reaches silence after this time.
const FADE_OUT_MS: usize = 60;
/// The speech after a hole fades in for this time.
const FADE_IN_MS: usize = 5;
/// The shortest and the longest pitch period that is looked for.
const MIN_LAG_US: usize = 2_500;
const MAX_LAG_MS: usize = 15;
/// Below this correlation the audio is not voiced: nothing is repeated.
const VOICED: f32 = 0.4;
/// Audio below this peak is silence: nothing is repeated.
const QUIET: f32 = 1e-4;

/// The state of the concealment of one call.
pub(crate) struct Concealer {
    rate: usize,
    /// The newest decoded audio, at most two of the longest pitch periods.
    hist: Vec<f32>,
    /// The pitch period that is repeated in the hole of now (empty: no hole, or nothing to repeat).
    cycle: Vec<f32>,
    /// Samples made in the hole of now.
    done: usize,
    /// True in a hole: the next speech fades in.
    hole: bool,
}

impl Concealer {
    pub fn new(rate: u32) -> Concealer {
        Concealer {
            rate: rate.max(1) as usize,
            hist: Vec::new(),
            cycle: Vec::new(),
            done: 0,
            hole: false,
        }
    }

    fn max_lag(&self) -> usize {
        self.rate * MAX_LAG_MS / 1000
    }

    /// Forgets the audio (a pause or the end of the call): a lost frame after this gives silence.
    pub fn reset(&mut self) {
        self.hist.clear();
        self.cycle.clear();
        self.done = 0;
        self.hole = false;
    }

    /// Decoded speech that goes to the output. After a hole its start fades in.
    pub fn speech(&mut self, pcm: &mut [f32]) {
        if self.hole {
            let n = (self.rate * FADE_IN_MS / 1000).min(pcm.len());
            for (i, v) in pcm.iter_mut().take(n).enumerate() {
                *v *= i as f32 / n as f32;
            }
            self.hole = false;
            self.cycle.clear();
            self.done = 0;
        }
        let keep = 2 * self.max_lag();
        if pcm.len() >= keep {
            self.hist.clear();
            self.hist.extend_from_slice(&pcm[pcm.len() - keep..]);
        } else {
            self.hist.extend_from_slice(pcm);
            let over = self.hist.len().saturating_sub(keep);
            self.hist.drain(..over);
        }
    }

    /// Adds `n` samples for a lost frame to `out`.
    pub fn fill(&mut self, out: &mut Vec<f32>, n: usize) {
        if !self.hole {
            self.hole = true;
            self.done = 0;
            self.cycle = self.pitch_cycle();
        }
        let fade = (self.rate * FADE_OUT_MS / 1000).max(1);
        for _ in 0..n {
            let v = if self.cycle.is_empty() || self.done >= fade {
                0.0
            } else {
                self.cycle[self.done % self.cycle.len()] * (1.0 - self.done as f32 / fade as f32)
            };
            out.push(v);
            self.done += 1;
        }
    }

    /// The last pitch period of the audio, or nothing when there is too little audio or it is silence.
    fn pitch_cycle(&self) -> Vec<f32> {
        let x = &self.hist;
        let lo = (self.rate * MIN_LAG_US / 1_000_000).max(1);
        let hi = self.max_lag().min(x.len() / 2);
        if hi <= lo || x.iter().all(|v| v.abs() < QUIET) {
            return Vec::new();
        }
        // the newest `hi` samples against the same window, `lag` samples earlier
        let w = &x[x.len() - hi..];
        let e0: f32 = w.iter().map(|v| v * v).sum();
        let mut best = (VOICED, 0);
        for lag in lo..=hi {
            let p = &x[x.len() - hi - lag..x.len() - lag];
            let c: f32 = w.iter().zip(p).map(|(a, b)| a * b).sum();
            let e: f32 = p.iter().map(|v| v * v).sum();
            let r = c / (e0 * e).sqrt().max(1e-12);
            if r > best.0 {
                best = (r, lag);
            }
        }
        let lag = best.1;
        let mut cycle = x[x.len() - lag..].to_vec();
        // the end of the period goes over into the audio in front of the period: the repeat has no step
        let q = lag / 4;
        let pre = &x[x.len() - lag - q..x.len() - lag];
        for (i, (c, p)) in cycle[lag - q..].iter_mut().zip(pre).enumerate() {
            let t = (i + 1) as f32 / (q + 1) as f32;
            *c = *c * (1.0 - t) + p * t;
        }
        cycle
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone(n: usize, hz: f32, at: usize) -> Vec<f32> {
        (at..at + n)
            .map(|i| 0.5 * (2.0 * std::f32::consts::PI * hz * i as f32 / 8000.0).sin())
            .collect()
    }

    #[test]
    fn a_hole_continues_the_tone_and_fades() {
        let mut c = Concealer::new(8000);
        let mut a = tone(480, 200.0, 0);
        c.speech(&mut a);
        let mut out = Vec::new();
        c.fill(&mut out, 480);
        c.fill(&mut out, 480);
        assert_eq!(out.len(), 960);
        // the start continues the 200 Hz tone (period 40 samples) without a step
        let want = tone(40, 200.0, 480);
        for (i, w) in want.iter().enumerate() {
            let g = 1.0 - i as f32 / 480.0;
            assert!((out[i] - w * g).abs() < 0.02, "{i}: {} {}", out[i], w * g);
        }
        // it gets quieter all the time, has no step and is silent after 60 ms
        let peak = |s: &[f32]| s.iter().fold(0f32, |m, v| m.max(v.abs()));
        assert!(peak(&out[0..80]) > peak(&out[200..280]));
        assert!(peak(&out[200..280]) > peak(&out[400..480]));
        assert!(out.windows(2).all(|w| (w[1] - w[0]).abs() < 0.09));
        assert!(out[480..].iter().all(|&v| v == 0.0));
        // the next speech fades in from zero, then is not changed
        let mut b = tone(480, 200.0, 7);
        let raw = b.clone();
        c.speech(&mut b);
        assert_eq!(b[0], 0.0);
        assert!(b[20].abs() < raw[20].abs());
        assert_eq!(b[40..], raw[40..]);
        // no hole now: speech is not changed
        let mut d = tone(480, 200.0, 0);
        c.speech(&mut d);
        assert_eq!(d, tone(480, 200.0, 0));
    }

    #[test]
    fn nothing_to_repeat_gives_silence() {
        let mut c = Concealer::new(8000);
        let mut out = Vec::new();
        c.fill(&mut out, 480);
        assert!(out.len() == 480 && out.iter().all(|&v| v == 0.0));
        // digital silence before the hole
        let mut z = vec![0.0; 480];
        c.speech(&mut z);
        out.clear();
        c.fill(&mut out, 480);
        assert!(out.iter().all(|&v| v == 0.0));
        // after a reset the audio is forgotten
        let mut a = tone(480, 300.0, 0);
        c.speech(&mut a);
        c.reset();
        out.clear();
        c.fill(&mut out, 480);
        assert!(out.iter().all(|&v| v == 0.0));
        // a rate at which the periods have no samples does not fail
        let mut c = Concealer::new(1);
        c.speech(&mut [0.5; 8]);
        out.clear();
        c.fill(&mut out, 4);
        assert_eq!(out, vec![0.0; 4]);
    }

    #[test]
    fn noise_is_not_repeated() {
        let mut c = Concealer::new(8000);
        let mut s = 0x2545_F491u32;
        let mut a: Vec<f32> = (0..480)
            .map(|_| {
                s ^= s << 13;
                s ^= s >> 17;
                s ^= s << 5;
                (s as f32 / u32::MAX as f32) - 0.5
            })
            .collect();
        c.speech(&mut a);
        let mut out = Vec::new();
        c.fill(&mut out, 960);
        // noise is not voiced: it is not repeated
        assert!(out.iter().all(|&v| v == 0.0));
    }
}
