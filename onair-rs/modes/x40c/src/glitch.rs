// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SDR stream glitch detector (port of `core/src/x40/x40_glitch.cpp`): what a flaky USB link, a driver or a gain loop does
//! to the samples. 1. Dropped or repeated samples: the phase of the strongest steady tone (20 dB over the noise per sample)
//! against a reference at its frequency; a step of the phase is n samples of the tone (n = step / (2 pi f / fs), known up to
//! whole turns). 2. Zero runs of 16 or more samples. 3. A block of 256 samples identical to the one before. 4. Level steps
//! of 1 dB or more in 1 ms blocks against the median of the last 50 ms, lasting 5 ms. Each is a row with its time.

use crate::common::*;
use onair_core::{Generator, ModeId, Receiver};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("glitch");
pub const RATE: f64 = 2_000_000.0;

const FFT: usize = 8192;
const BLOCK: usize = 256;

#[derive(Default)]
pub struct GlitchDec {
    fs: f64,
    n_in: u64,
    buf: Vec<C32>,
    have_tone: bool,
    tone_hz: f64,
    ph: f64,
    dph: f64,
    n_drop: u32,
    n_rep: u32,
    n_zero: u32,
    n_blk_rep: u32,
    n_step: u32,
    zero_run: u32,
    was_zero: bool,
    blk: Vec<C32>,
    prev_blk: Vec<C32>,
    have_blk: bool,
    p_acc: f64,
    n_p: usize,
    p_hist: VecDeque<f64>,
    pending: bool,
    pend_t: f64,
    pend_base: f64,
    pend_n: u32,
    pend_sum: f64,
    have: bool,
    acc: C32,
    n_track: u64,
    started: bool,
    lp_ph: f64,
    slope: f64,
    since_step: u64,
    pending_step: bool,
    step_delay: u32,
    step_t: f64,
    step_from: f64,
    step_slope: f64,
}

impl GlitchDec {
    pub fn new() -> Self {
        Self::default()
    }

    fn sample(&mut self, x: C32, out: &mut Sink) {
        self.have = true;
        let t = self.n_in as f64 / self.fs;
        self.n_in += 1;
        // zero runs
        if x.re == 0.0 && x.im == 0.0 {
            self.zero_run += 1;
            if self.zero_run == 16 && !self.was_zero {
                self.was_zero = true;
                self.n_zero += 1;
                out.row(
                    "Zero run",
                    format!("{:.4} s", t - 15.0 / self.fs),
                    "16 or more zero samples in a row",
                    -120.0,
                );
            }
        } else {
            if self.was_zero && self.zero_run >= 16 {
                out.bad();
            }
            self.zero_run = 0;
            self.was_zero = false;
        }
        // repeated blocks
        self.blk.push(x);
        if self.blk.len() == BLOCK {
            if self.have_blk
                && self.blk == self.prev_blk
                && self.blk.iter().any(|v| *v != C32::default())
            {
                self.n_blk_rep += 1;
                out.row(
                    "Repeated block",
                    format!("{:.4} s", t - BLOCK as f64 / self.fs),
                    format!("{BLOCK} samples identical to the block before"),
                    -120.0,
                );
            }
            std::mem::swap(&mut self.blk, &mut self.prev_blk);
            self.blk.clear();
            self.have_blk = true;
        }
        // level steps: 1 ms blocks against the median of the last 50
        self.p_acc += x.norm_sqr() as f64;
        self.n_p += 1;
        let bn = ((0.001 * self.fs) as usize).max(8);
        if self.n_p >= bn {
            let db = 10.0 * (self.p_acc / self.n_p as f64).max(1e-20).log10();
            self.p_acc = 0.0;
            self.n_p = 0;
            self.level_block(db, t, out);
        }
        // the tone
        if !self.have_tone {
            self.buf.push(x);
            if self.buf.len() == FFT {
                self.find_tone(out);
                self.buf.clear();
            }
            return;
        }
        self.track_tone(x, t, out);
    }

    fn level_block(&mut self, db: f64, t: f64, out: &mut Sink) {
        self.p_hist.push_back(db);
        if self.p_hist.len() > 50 {
            self.p_hist.pop_front();
        }
        if self.p_hist.len() < 30 {
            return;
        }
        let v: Vec<f64> = self
            .p_hist
            .iter()
            .take(self.p_hist.len() - 1)
            .copied()
            .collect();
        let med = median_f64(&v);
        if !self.pending {
            if (db - med).abs() >= 1.0 {
                self.pending = true;
                self.pend_t = t;
                self.pend_base = med;
                self.pend_n = 0;
                self.pend_sum = 0.0;
            }
        } else {
            self.pend_n += 1;
            self.pend_sum += db;
            if self.pend_n >= 5 {
                let m = self.pend_sum / self.pend_n as f64;
                if (m - self.pend_base).abs() >= 1.0 && (db - self.pend_base).abs() >= 1.0 {
                    self.n_step += 1;
                    out.row(
                        "Level step",
                        format!("{:+.1} dB", m - self.pend_base),
                        format!(
                            "at {:.4} s: from {:.1} to {:.1} dB (power in 1 ms blocks)",
                            self.pend_t, self.pend_base, m
                        ),
                        m as f32,
                    );
                    self.p_hist.clear();
                }
                self.pending = false;
            }
        }
    }

    fn find_tone(&mut self, out: &mut Sink) {
        let w = hann(FFT);
        let mut a: Vec<C32> = self.buf.iter().zip(&w).map(|(v, w)| v * w).collect();
        fftx(&mut a);
        let p: Vec<f32> = a.iter().map(|v| v.norm_sqr()).collect();
        let mut kp = 0;
        for k in 0..FFT {
            if p[k] > p[kp] {
                kp = k;
            }
        }
        let med = (median_f32(&p) as f64).max(1e-30);
        // the tone must be 20 dB over the noise per sample (the phase of every sample is judged)
        if (p[kp] as f64) / (med / 0.693) < 100.0 * FFT as f64 * 0.667 {
            return;
        }
        let mut bin = kp as f64
            + parabola(
                p[(kp + FFT - 1) % FFT] as f64,
                p[kp] as f64,
                p[(kp + 1) % FFT] as f64,
            );
        if bin > (FFT / 2) as f64 {
            bin -= FFT as f64;
        }
        self.tone_hz = bin * self.fs / FFT as f64;
        self.have_tone = true;
        self.ph = 0.0;
        self.dph = 2.0 * PI * self.tone_hz / self.fs;
        self.started = false;
        self.n_track = 0;
        self.acc = C32::default();
        // the samples of the window are replayed so that the tracker starts on them
        let b = std::mem::take(&mut self.buf);
        let n0 = self.n_in - b.len() as u64;
        for (i, &v) in b.iter().enumerate() {
            self.track_tone(v, (n0 + i as u64) as f64 / self.fs, out);
        }
        self.buf = b;
    }

    fn track_tone(&mut self, x: C32, t: f64, out: &mut Sink) {
        // the phase against a reference at the tone frequency, low-passed over about 33 samples; a drop is a step in it
        let rf = C32::new(self.ph.cos() as f32, -(self.ph.sin() as f32));
        self.ph = wrap_pi(self.ph + self.dph);
        self.acc = self.acc * 0.97 + x * rf * 0.03;
        self.n_track += 1;
        let phase = (self.acc.im as f64).atan2(self.acc.re as f64);
        if !self.started {
            if self.n_track > 1500 {
                self.started = true;
                self.lp_ph = phase;
                self.since_step = 0;
                self.slope = 0.0;
            }
            return;
        }
        // a slow follower for the tone's own drift: the step is the fast phase against it
        let d = wrap_pi(phase - self.lp_ph);
        self.since_step += 1;
        if !self.pending_step {
            self.lp_ph += self.slope + 0.01 * d;
            self.slope += 2.5e-5 * d;
        }
        if d.abs() > 0.06 && self.since_step > 1000 && !self.pending_step {
            // wait for the step to settle, then read its size against the slow phase
            self.step_delay = 0;
            self.pending_step = true;
            self.step_t = t;
            self.step_from = self.lp_ph;
            self.step_slope = self.slope;
        }
        if self.pending_step {
            self.step_delay += 1;
            if self.step_delay >= 200 {
                self.pending_step = false;
                self.since_step = 0;
                let jump = wrap_pi(
                    phase - (self.step_from + self.step_slope * (self.step_delay + 1) as f64),
                );
                let n = if self.dph.abs() > 1e-9 {
                    jump / self.dph
                } else {
                    0.0
                };
                let cnt = n.abs().round() as i64;
                if cnt >= 1 || jump.abs() > 0.5 {
                    if n > 0.0 {
                        self.n_drop += 1;
                        out.row(
                            "Dropped samples",
                            format!("{:.4} s", self.step_t),
                            format!(
                                "about {} sample(s) missing (phase step {:+.2} rad of a tone at {:+.1} Hz; known up to whole turns)",
                                cnt, jump, self.tone_hz
                            ),
                            0.0,
                        );
                    } else {
                        self.n_rep += 1;
                        out.row(
                            "Repeated samples",
                            format!("{:.4} s", self.step_t),
                            format!(
                                "about {} sample(s) repeated (phase step {:+.2} rad of a tone at {:+.1} Hz)",
                                cnt, jump, self.tone_hz
                            ),
                            0.0,
                        );
                    }
                    out.bad();
                }
                self.lp_ph = phase;
                self.slope = self.step_slope;
            }
        }
    }
}

impl Decoder for GlitchDec {
    fn configure(&mut self, fs: f64) -> bool {
        self.fs = fs;
        self.reset();
        fs > 0.0
    }
    fn reset(&mut self) {
        let fs = self.fs;
        *self = GlitchDec {
            fs,
            ..GlitchDec::default()
        };
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &v in x {
            self.sample(v, out);
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "waiting for data".into();
            return;
        }
        let el = self.n_in as f64 / self.fs;
        t.headline = format!(
            "{:.0} s: {} drops / {} repeats of samples, {} zero runs, {} repeated blocks, {} level steps",
            el, self.n_drop, self.n_rep, self.n_zero, self.n_blk_rep, self.n_step
        );
        t.fact(
            "watched tone",
            if self.have_tone {
                format!(
                    "{:+.1} Hz (a steady tone for the sample-drop test)",
                    self.tone_hz
                )
            } else {
                "none (a drop cannot be seen without a steady tone 20 dB over the noise)".into()
            },
        );
        t.fact("dropped samples", format!("{} events", self.n_drop));
        t.fact("repeated samples", format!("{} events", self.n_rep));
        t.fact(
            "zero runs",
            format!("{} events (16 or more zero samples in a row)", self.n_zero),
        );
        t.fact(
            "repeated blocks",
            format!(
                "{} events (a block of {BLOCK} samples identical to the one before)",
                self.n_blk_rep
            ),
        );
        t.fact(
            "level steps",
            format!(
                "{} events (1 dB or more, lasting 5 ms or more)",
                self.n_step
            ),
        );
        t.fact(
            "time",
            format!("{:.1} s observed, {:.3} Msps", el, self.fs / 1e6),
        );
    }
}

pub fn receiver_at(fs: f64) -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        fs,
        Box::new(GlitchDec::new()),
    ))
}

pub fn receiver() -> Box<dyn Receiver> {
    receiver_at(RATE)
}

/// What happens to the stream at a sample index.
#[derive(Clone, Copy, Debug)]
pub enum Glitch {
    /// n samples lost
    Drop(u64),
    /// n samples sent again
    Repeat(u64),
    /// n zero samples put in
    Zeros(u64),
    /// the last 256 samples (of the 256-sample grid) sent again
    Block,
    /// the gain changes by this many dB from here on
    Gain(f64),
}

/// A tone of amplitude 0.5 at `tone` Hz with noise `snr` dB under it (per sample), with glitches at sample indices.
pub fn glitch_gen(
    fs: f64,
    tone: f64,
    snr: f64,
    events: Vec<(u64, Glitch)>,
    seed: u64,
) -> Box<dyn Generator> {
    let mut r = Rng::new(seed);
    let sigma = (0.5 * 0.25 * 10f64.powf(-snr / 10.0)).sqrt();
    let mut src = 0u64; // index of the source sample
    let mut n = 0u64; // index of the output sample
    let mut gain = 1.0f32;
    let mut zeros = 0u64;
    let mut replay: VecDeque<C32> = VecDeque::new();
    let mut last: VecDeque<C32> = VecDeque::with_capacity(BLOCK);
    let mut ev = events;
    ev.sort_by_key(|e| e.0);
    let mut ei = 0usize;
    Box::new(FnGen {
        id: ID,
        f: move || {
            while ei < ev.len() && ev[ei].0 <= n && replay.is_empty() && zeros == 0 {
                match ev[ei].1 {
                    Glitch::Drop(k) => src += k,
                    Glitch::Repeat(k) => src = src.saturating_sub(k),
                    Glitch::Zeros(k) => zeros = k,
                    Glitch::Block => {
                        if n.is_multiple_of(BLOCK as u64) && last.len() == BLOCK {
                            replay.extend(last.iter().copied());
                        } else {
                            // wait for the grid
                            break;
                        }
                    }
                    Glitch::Gain(db) => gain *= 10f32.powf(db as f32 / 20.0),
                }
                ei += 1;
            }
            let v = if zeros > 0 {
                zeros -= 1;
                C32::default()
            } else if let Some(v) = replay.pop_front() {
                v
            } else {
                let ph = 2.0 * PI * tone * (src as f64 / fs);
                src += 1;
                (C32::new(0.5 * ph.cos() as f32, 0.5 * ph.sin() as f32) + r.cnoise(sigma)) * gain
            };
            n += 1;
            last.push_back(v);
            if last.len() > BLOCK {
                last.pop_front();
            }
            v
        },
    })
}

pub fn generator() -> Box<dyn Generator> {
    glitch_gen(
        RATE,
        25_000.0,
        35.0,
        vec![(150_000, Glitch::Drop(3)), (300_000, Glitch::Zeros(40))],
        1,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    const FS: f64 = 250_000.0;

    fn evs() -> Vec<(u64, Glitch)> {
        vec![
            (50_000, Glitch::Drop(3)),
            (100_000, Glitch::Repeat(2)),
            (150_000, Glitch::Zeros(40)),
            (200_000, Glitch::Block),
            (250_000, Glitch::Gain(3.0)),
            (300_000, Glitch::Drop(1)),
        ]
    }

    #[test]
    fn every_kind_of_glitch() {
        let mut g = glitch_gen(FS, 7_000.0, 30.0, evs(), 1);
        let o = run_gen(receiver_at(FS).as_mut(), g.as_mut(), 375_000, 4096);
        let ev = events(&o);
        let has = |k: &str, txt: &str| ev.iter().any(|e| e.starts_with(k) && e.contains(txt));
        assert!(
            has("Dropped samples 0.20", "about 3 sample(s) missing"),
            "{ev:?}"
        );
        assert!(
            has("Repeated samples 0.40", "about 2 sample(s) repeated"),
            "{ev:?}"
        );
        assert!(has("Zero run 0.6", ""), "{ev:?}");
        assert!(has("Repeated block 0.8", ""), "{ev:?}");
        assert!(has("Level step +3.0 dB", ""), "{ev:?}");
        assert!(
            has("Dropped samples 1.20", "about 1 sample(s) missing"),
            "{ev:?}"
        );
        // the zero run also breaks the tone: a step of -40 samples (or what it wraps to) is allowed; nothing else
        assert!(ev.len() <= 8, "{ev:?}");
        assert!((fact_num(&o, "watched tone") - 7000.0).abs() < 2.0);
    }

    #[test]
    fn clean_stream_and_noise() {
        let mut g = glitch_gen(FS, -12_000.0, 30.0, vec![], 2);
        let o = run_gen(
            receiver_at(FS).as_mut(),
            g.as_mut(),
            (FS * 4.0) as usize,
            4096,
        );
        assert!(o.text.is_empty(), "{:?}", o.text);
        let mut r = Rng::new(3);
        let mut g = FnGen {
            id: ID,
            f: move || r.cnoise(0.3),
        };
        let o = run_gen(receiver_at(FS).as_mut(), &mut g, (FS * 4.0) as usize, 4096);
        assert!(o.text.is_empty(), "{:?}", o.text);
        assert!(fact(&o, "watched tone").starts_with("none"));
    }

    #[test]
    fn blocks_and_robust() {
        let mut g = glitch_gen(FS, 5_000.0, 30.0, evs(), 4);
        let x = gen_samples(g.as_mut(), 350_000);
        let a = run(receiver_at(FS).as_mut(), &x, 1);
        let b = run(receiver_at(FS).as_mut(), &x, 37);
        let c = run(receiver_at(FS).as_mut(), &x, 4096);
        assert!(a.text.len() >= 5);
        assert_eq!(events(&a), events(&b));
        assert_eq!(events(&a), events(&c));
        robustness(receiver(), RATE);
    }
}
