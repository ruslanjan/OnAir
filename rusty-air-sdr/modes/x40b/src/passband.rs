// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Passband signal classifier (port of `core/src/x40/x40_passband.cpp`). Every signal in the 48 kHz around the tuned
//! frequency that stands 9 dB out of the noise is tracked in a 94 Hz, 10.7 ms spectrogram and, after 1.5 s, named by what
//! it does: unmodulated carrier, keyed CW, narrow data (PSK / FSK), SSB / voice-like, or a wideband steady signal. A class
//! must come out the same twice before it is logged. A guess from width and level behaviour; nothing is demodulated.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("passband");
pub const RATE: f64 = 48_000.0;

const WORK: f64 = 48_000.0;
const CUT: f64 = 22_000.0;
const NFFT: usize = 512;
const THR_DB: f32 = 9.0;
const GAP_FRAMES: i64 = 112;
const CLASS_FRAMES: i64 = 140;
/// Frames of history a track keeps (about 30 s).
const KEEP_FRAMES: usize = 2800;
const MAX_TRACKS: usize = 256;

#[derive(Default)]
struct Track {
    f: f64,
    first: i64,
    miss: i64,
    lvl: Vec<f32>,
    on: Vec<bool>,
    width: Vec<f32>,
    cen: Vec<f32>,
    acc: [f64; 17],
    pend: String,
    pend_n: u32,
    cls: String,
    logged: u32,
    f_sum: f64,
    f_n: u64,
    peak: f32,
}

impl Track {
    fn push(&mut self, lvl: f32, on: bool, width: f32, cen: f32) {
        self.lvl.push(lvl);
        self.on.push(on);
        self.width.push(width);
        self.cen.push(cen);
        if self.lvl.len() > KEEP_FRAMES + 500 {
            let d = self.lvl.len() - KEEP_FRAMES;
            self.lvl.drain(..d);
            self.on.drain(..d);
            self.width.drain(..d);
            self.cen.drain(..d);
        }
    }
}

struct Cl {
    lo: usize,
    hi: usize,
    pk: f32,
    pw: f64,
    ctr: f64,
}

#[derive(Default)]
pub struct PassDec {
    dec: Decimator,
    buf: Vec<C32>,
    win: Vec<f32>,
    rate: f64,
    frame: i64,
    seen: u32,
    have: bool,
    floor_db: f32,
    tracks: Vec<Track>,
    counts: [u32; 5],
}

/// The long-term spectrum around a signal holds two separate lines (the tones of an FSK signal), not one.
fn two_lines(acc: &[f64; 17]) -> bool {
    let mx = acc.iter().copied().fold(0.0, f64::max);
    if mx <= 0.0 {
        return false;
    }
    let peaks: Vec<usize> = (1..16)
        .filter(|&k| acc[k] >= acc[k - 1] && acc[k] >= acc[k + 1] && acc[k] > 0.3 * mx)
        .collect();
    for (i, &a) in peaks.iter().enumerate() {
        for &b in &peaks[i + 1..] {
            let dip = acc[a..=b].iter().copied().fold(f64::MAX, f64::min);
            if b - a >= 2 && dip < 0.5 * acc[a].min(acc[b]) {
                return true;
            }
        }
    }
    false
}

impl PassDec {
    pub fn new() -> Self {
        PassDec::default()
    }
    fn do_frame(&mut self, out: &mut Sink) {
        self.frame += 1;
        self.have = true;
        let mut a: Vec<C32> = self.buf.iter().zip(&self.win).map(|(v, w)| v * w).collect();
        fftx(&mut a);
        let p: Vec<f32> = (0..NFFT)
            .map(|k| a[(k + NFFT / 2) % NFFT].norm_sqr())
            .collect();
        let mut s = p.clone();
        s.sort_by(|a, b| a.total_cmp(b));
        let fl = (s[NFFT / 2] / 0.693).max(1e-20);
        self.floor_db = to_db(fl);
        let thr = fl * 10f32.powf(THR_DB / 10.0);
        let thr_low = fl * 10f32.powf(0.45);
        let mut cl: Vec<Cl> = Vec::new();
        let mut k = 1;
        while k < NFFT - 1 {
            if p[k] > thr {
                let (lo, mut hi) = (k, k);
                let mut pk = p[k];
                let mut pw = p[k] as f64;
                let mut wk = p[k] as f64 * k as f64;
                let mut j = k + 1;
                let mut gap = 0;
                while j < NFFT - 1 && gap <= 4 {
                    if p[j] > thr_low {
                        hi = j;
                        pk = pk.max(p[j]);
                        pw += p[j] as f64;
                        wk += p[j] as f64 * j as f64;
                        gap = 0;
                    } else {
                        gap += 1;
                    }
                    j += 1;
                }
                for q in lo..hi {
                    if !(p[q] > thr_low) {
                        pw += fl as f64;
                    }
                }
                let mut pi = lo;
                for q in lo..=hi {
                    if p[q] > p[pi] {
                        pi = q;
                    }
                }
                let w3 = p[pi - 1] as f64 + p[pi] as f64 + p[pi + 1] as f64;
                let ctr = if hi - lo < 8 {
                    (p[pi - 1] as f64 * (pi - 1) as f64
                        + p[pi] as f64 * pi as f64
                        + p[pi + 1] as f64 * (pi + 1) as f64)
                        / w3.max(1e-30)
                } else {
                    wk / pw.max(1e-30)
                };
                cl.push(Cl {
                    lo,
                    hi,
                    pk,
                    pw,
                    ctr,
                });
                k = hi + 1;
            } else {
                k += 1;
            }
        }
        let mut used = vec![false; cl.len()];
        let bin = self.rate / NFFT as f64;
        let half = (NFFT / 2) as f64;
        for t in self.tracks.iter_mut() {
            let mut best = None;
            let mut bd = 1e9;
            for (c, x) in cl.iter().enumerate() {
                if used[c] {
                    continue;
                }
                let cf = (x.ctr - half) * bin;
                let dist = (cf - t.f).abs();
                let lim = 3.0 * bin + 0.5 * (x.hi - x.lo + 1) as f64 * bin;
                if dist < lim && dist < bd {
                    bd = dist;
                    best = Some(c);
                }
            }
            if let Some(b) = best {
                used[b] = true;
                let c = &cl[b];
                let cf = (c.ctr - half) * bin;
                t.f += 0.3 * (cf - t.f);
                t.miss = 0;
                t.push(
                    to_db(c.pw as f32 / fl),
                    true,
                    ((c.hi - c.lo + 1) as f64 * bin) as f32,
                    cf as f32,
                );
                t.f_sum += cf;
                t.f_n += 1;
                let cb = (t.f_sum / t.f_n as f64 / bin + half).round() as i64;
                for d in -8i64..=8 {
                    let q = cb + d;
                    if q > 0 && q < NFFT as i64 - 1 {
                        t.acc[(d + 8) as usize] += p[q as usize] as f64;
                    }
                }
                t.peak = t.peak.max(to_db(c.pk / fl));
            } else {
                t.miss += 1;
                t.push(0.0, false, 0.0, 0.0);
            }
        }
        for (c, x) in cl.iter().enumerate() {
            if used[c] || self.tracks.len() >= MAX_TRACKS {
                continue;
            }
            let f = (x.ctr - half) * bin;
            let mut t = Track {
                first: self.frame,
                f,
                f_sum: f,
                f_n: 1,
                peak: to_db(x.pk / fl),
                ..Default::default()
            };
            let cb = x.ctr.round() as i64;
            for d in -8i64..=8 {
                let q = cb + d;
                if q > 0 && q < NFFT as i64 - 1 {
                    t.acc[(d + 8) as usize] += p[q as usize] as f64;
                }
            }
            t.push(
                to_db(x.pw as f32 / fl),
                true,
                ((x.hi - x.lo + 1) as f64 * bin) as f32,
                f as f32,
            );
            self.tracks.push(t);
        }
        let frame = self.frame;
        let rate = self.rate;
        let mut tracks = std::mem::take(&mut self.tracks);
        for t in tracks.iter_mut() {
            let age = frame - t.first + 1;
            if age >= CLASS_FRAMES && age % 20 == 0 {
                self.evaluate(t, rate, out);
            }
        }
        tracks.retain(|t| t.miss <= GAP_FRAMES);
        self.tracks = tracks;
    }
    fn evaluate(&mut self, t: &mut Track, rate: f64, out: &mut Sink) {
        let mut n = t.on.len();
        while n > 0 && !t.on[n - 1] {
            n -= 1;
        }
        let mut b0 = 0;
        while b0 + 8 <= n {
            if t.on[b0..b0 + 8].iter().filter(|v| **v).count() >= 6 {
                break;
            }
            b0 += 1;
        }
        if b0 + 8 > n || n - b0 < (CLASS_FRAMES as usize) * 8 / 10 {
            return;
        }
        let mut w = Vec::new();
        let mut l = Vec::new();
        let (mut runs, mut run_on) = (0i32, false);
        for i in b0..n {
            if t.on[i] {
                w.push(t.width[i]);
                l.push(t.lvl[i]);
                if !run_on {
                    runs += 1;
                    run_on = true;
                }
            } else {
                run_on = false;
            }
        }
        let present = w.len();
        if present < 60 {
            return;
        }
        w.sort_by(|a, b| a.total_cmp(b));
        let w_med = w[w.len() / 2];
        let m = l.iter().map(|v| *v as f64).sum::<f64>() / l.len() as f64;
        let sd = (l.iter().map(|v| (*v as f64 - m).powi(2)).sum::<f64>() / l.len() as f64).sqrt();
        let span = (n - b0) as f64;
        let duty = present as f64 / span;
        let (mut sw, mut sn) = (0.0, 0);
        for i in b0 + 1..n {
            if t.on[i] && t.on[i - 1] {
                sw += (t.lvl[i] - t.lvl[i - 1]).abs() as f64;
                sn += 1;
            }
        }
        let sw = if sn > 0 { sw / sn as f64 } else { 0.0 };
        let mx = t.acc.iter().copied().fold(0.0, f64::max);
        let w6 = t.acc.iter().filter(|v| **v > 0.25 * mx).count();
        let (cls, ci) = if w_med <= 700.0 && runs >= 5 && duty < 0.9 && duty > 0.1 {
            ("CW (keyed)", 1)
        } else if w_med <= 420.0 && w6 <= 4 && duty >= 0.9 && sd < 2.5 && !two_lines(&t.acc) {
            ("unmodulated carrier", 0)
        } else if w_med <= 450.0 {
            ("narrow data (PSK / FSK)", 2)
        } else if w_med <= 1500.0 {
            (
                if duty >= 0.85 && sd < 3.0 {
                    "narrow data (PSK / FSK)"
                } else {
                    "narrow signal, keyed or fading"
                },
                2,
            )
        } else if w_med <= 3800.0 {
            if sd > 2.5 || sw > 1.8 || duty < 0.9 {
                ("SSB / voice-like", 3)
            } else {
                ("steady 2 - 4 kHz signal (data or a carrier with tones)", 2)
            }
        } else {
            ("wideband steady signal (FM or high-rate data)", 4)
        };
        if cls == t.cls {
            t.pend.clear();
            t.pend_n = 0;
            return;
        }
        if cls != t.pend {
            t.pend = cls.into();
            t.pend_n = 1;
            return;
        }
        t.pend_n += 1;
        if t.pend_n < 2 {
            return;
        }
        t.pend.clear();
        t.pend_n = 0;
        if t.cls.is_empty() {
            self.seen += 1;
            self.counts[ci] += 1;
        }
        t.cls = cls.into();
        t.logged += 1;
        let f = if t.f_n > 0 {
            t.f_sum / t.f_n as f64
        } else {
            t.f
        };
        out.good(m as f32, f);
        out.row_with(
            "Signal",
            format!("{:+.2} kHz", f / 1000.0),
            format!(
                "{cls}: {w_med:.0} Hz wide, {m:.1} dB over the noise (peak bin {:.1} dB), on {:.0} % of {:.1} s, {} keyings, level swing {sd:.1} dB",
                t.peak,
                duty * 100.0,
                span * NFFT as f64 / rate,
                (runs - 1).max(0)
            ),
            m as f32,
            vec![
                ("class".into(), cls.into()),
                ("offset_hz".into(), format!("{f:.0}")),
                ("width_hz".into(), format!("{w_med:.0}")),
            ],
        );
    }
}

impl Decoder for PassDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.win = (0..NFFT)
            .map(|i| {
                (0.5 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / NFFT as f64).cos()) as f32
            })
            .collect();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.buf.clear();
        self.frame = 0;
        self.tracks.clear();
        self.have = false;
        self.floor_db = -100.0;
        self.seen = 0;
        self.counts = [0; 5];
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            self.buf.push(a);
            if self.buf.len() == NFFT {
                self.do_frame(out);
                self.buf.clear();
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "waiting for data".into();
            return;
        }
        let act = self
            .tracks
            .iter()
            .filter(|k| k.miss < 20 && k.logged > 0)
            .count();
        t.headline = format!("{act} signals now, {} named in all", self.seen);
        t.fact(
            "noise floor",
            format!("{:.1} dB (relative, per bin)", self.floor_db),
        );
        let c = &self.counts;
        t.fact(
            "signals named",
            format!(
                "{}: {} carrier, {} CW, {} narrow data, {} SSB / voice, {} wideband",
                self.seen, c[0], c[1], c[2], c[3], c[4]
            ),
        );
        t.fact(
            "resolution",
            format!(
                "{:.0} Hz bins, {:.1} ms frames, {:.0} kHz of passband",
                self.rate / NFFT as f64,
                1e3 * NFFT as f64 / self.rate,
                self.rate / 1e3
            ),
        );
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        RATE,
        Box::new(PassDec::new()),
    ))
}

mod generator;
pub use generator::*;

#[cfg(test)]
mod tests;
