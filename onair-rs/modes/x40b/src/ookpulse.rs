// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OOK / ASK pulse analyser (port of `core/src/x40/x40_ookpulse.cpp`; the job of the "analyse" mode of rtl_433). The
//! envelope in the 90 kHz around the tuned frequency is sliced with an adaptive threshold (between the noise floor and the
//! recent peak, with hysteresis) into pulses and gaps. A frame is a run of pulses whose gaps stay under 5 ms (and under 12
//! times the median pulse width) and needs 8 pulses. Pulse widths, gaps and periods are clustered (a new cluster where
//! sorted neighbours differ by 1.5 times) and the modulation is named: PWM (two pulse widths, one period: short = 0, long =
//! 1), PPM (one pulse width, two gaps: the gap is the bit), Manchester (half-bit units: 10 = 1, 01 = 0) or PCM / NRZ-like
//! (whole multiples of one unit). Per frame a row with the bits in binary and hex and the timings; repeats in a train are
//! counted. It names the pattern, not the product.

use crate::common::*;
use onair_core::{Generator, ModeId, Receiver};
use std::collections::VecDeque;

pub const ID: ModeId = ModeId("ook_pulse");
pub const RATE: f64 = 250_000.0;

const WORK: f64 = 200_000.0;
const CUT: f64 = 90_000.0;
const FRAME_GAP: f64 = 0.005;
const SPLIT: f64 = 1.5;
const MIN_PULSES: usize = 8;

#[derive(Clone, Copy, Default)]
struct Pulse {
    t0: f64,
    w: f64,
}

#[derive(Clone, Default)]
struct Res {
    ok: bool,
    modulation: String,
    bin: String,
    hex: String,
    timing: String,
    nbits: usize,
    pulses: usize,
    dur_ms: f64,
}

#[derive(Default)]
pub struct OokDec {
    dec: Decimator,
    rate: f64,
    t: f64,
    nf: f64,
    pk: f64,
    cur_start: f64,
    last_edge: f64,
    last_frame_end: f64,
    frames: u32,
    repeats: u32,
    since_nf: usize,
    skip: usize,
    sm: f32,
    high: bool,
    have: bool,
    recent: VecDeque<f32>,
    scatter: VecDeque<Vec<(f32, f32)>>,
    pulses: Vec<Pulse>,
    last_bits: String,
    res: Res,
}

fn median(v: &[f64]) -> f64 {
    let mut s = v.to_vec();
    s.sort_by(|a, b| a.total_cmp(b));
    s[s.len() / 2]
}

/// 1-D clusters of values: sorted, a new cluster where the ratio to the previous value exceeds SPLIT. (mean, count)
fn clusters(v: &[f64]) -> Vec<(f64, usize)> {
    let mut c = Vec::new();
    if v.is_empty() {
        return c;
    }
    let mut v = v.to_vec();
    v.sort_by(|a, b| a.total_cmp(b));
    let (mut sum, mut n, mut last) = (v[0], 1usize, v[0]);
    for &x in &v[1..] {
        if x > last * SPLIT {
            c.push((sum / n as f64, n));
            sum = 0.0;
            n = 0;
        }
        sum += x;
        n += 1;
        last = x;
    }
    c.push((sum / n as f64, n));
    c
}

/// Real timings sit in tight clusters; noise gives widths all over the place.
fn tight(v: &[f64], c: &[(f64, usize)]) -> bool {
    let mut v = v.to_vec();
    v.sort_by(|a, b| a.total_cmp(b));
    let mut i = 0;
    for cl in c {
        if i >= v.len() {
            break;
        }
        let lo = v[i];
        let e = v.len().min(i + cl.1);
        if v[e - 1] > 1.4 * lo {
            return false;
        }
        i = e;
    }
    true
}

fn hex_of(bin: &str) -> String {
    let b = bin.as_bytes();
    let mut h = String::new();
    for i in (0..b.len()).step_by(4) {
        let mut v = 0usize;
        for j in 0..4 {
            v = v * 2
                + if i + j < b.len() {
                    (b[i + j] - b'0') as usize
                } else {
                    0
                };
        }
        h.push(b"0123456789ABCDEF"[v] as char);
    }
    h
}

fn rep(s: &mut String, n: f64, c: char) {
    let k = n.round().clamp(0.0, 4096.0) as usize;
    for _ in 0..k {
        s.push(c);
    }
}

impl OokDec {
    pub fn new() -> Self {
        OokDec::default()
    }
    fn frame_timeout(&self) -> f64 {
        if self.pulses.len() < 4 {
            return FRAME_GAP;
        }
        let w: Vec<f64> = self.pulses.iter().map(|p| p.w).collect();
        FRAME_GAP.min(0.0012f64.max(12.0 * median(&w)))
    }
    fn sample(&mut self, e: f32, out: &mut Sink) {
        self.recent.push_back(e);
        if self.recent.len() > (0.5 * self.rate) as usize {
            self.recent.pop_front();
        }
        self.pk = (e as f64).max(self.pk * (1.0 - 4.0 / self.rate));
        self.since_nf += 1;
        if self.since_nf >= (0.01 * self.rate) as usize {
            self.since_nf = 0;
            let mut v: Vec<f32> = self.recent.iter().step_by(8).copied().collect();
            if v.len() > 50 {
                let k = v.len() / 10;
                v.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
                self.nf = v[k] as f64;
            }
        }
        self.have = true;
        let span = self.pk - self.nf;
        let sig = span > 6.0 * self.nf.max(1e-9) && span > 0.0;
        let thr_hi = self.nf + 0.45 * span;
        let thr_lo = self.nf + 0.35 * span;
        let now = self.t;
        let e = e as f64;
        if !self.high && sig && e > thr_hi {
            self.high = true;
            let gap = now - self.last_edge;
            if !self.pulses.is_empty() && gap > self.frame_timeout() {
                self.finish_frame(gap, out);
            }
            self.cur_start = now;
        } else if self.high && (e < thr_lo || !sig) {
            self.high = false;
            self.last_edge = now;
            let w = now - self.cur_start;
            if w > 16.0 / self.rate {
                if self.pulses.len() < 4096 {
                    self.pulses.push(Pulse {
                        t0: self.cur_start,
                        w,
                    });
                } else {
                    self.pulses.clear();
                }
            }
        }
        if !self.high && !self.pulses.is_empty() && now - self.last_edge > self.frame_timeout() {
            self.finish_frame(now - self.last_edge, out);
        }
    }
    fn finish_frame(&mut self, trail: f64, out: &mut Sink) {
        let p = std::mem::take(&mut self.pulses);
        self.frames += 1;
        if p.len() >= 4 {
            let sb = (0..p.len())
                .map(|i| {
                    let g = if i + 1 < p.len() {
                        p[i + 1].t0 - (p[i].t0 + p[i].w)
                    } else {
                        trail
                    };
                    ((p[i].w * 1e6) as f32, (g * 1e6) as f32)
                })
                .collect();
            self.scatter.push_back(sb);
            if self.scatter.len() > 64 {
                self.scatter.pop_front();
            }
        }
        if p.len() < MIN_PULSES {
            return;
        }
        let w: Vec<f64> = p.iter().map(|q| q.w).collect();
        let g: Vec<f64> = (0..p.len() - 1)
            .map(|i| p[i + 1].t0 - (p[i].t0 + p[i].w))
            .collect();
        let med_g = median(&g);
        // gaps over 6 times the median gap are sync gaps, not data
        let gd: Vec<f64> = g.iter().copied().filter(|&v| v < 6.0 * med_g).collect();
        let cw = clusters(&w);
        let cg = clusters(&gd);
        let per: Vec<f64> = (0..p.len() - 1)
            .filter(|&i| g[i] < 6.0 * med_g)
            .map(|i| p[i].w + g[i])
            .collect();
        let cp = clusters(&per);
        if !tight(&w, &cw) || !tight(&gd, &cg) || cg.is_empty() {
            return;
        }
        let pmax = per.iter().copied().fold(f64::MIN, f64::max);
        let pmin = per.iter().copied().fold(f64::MAX, f64::min);
        let periods_tight = !per.is_empty() && pmax < 1.25 * pmin;
        let mut r = Res {
            pulses: p.len(),
            dur_ms: (p[p.len() - 1].t0 + p[p.len() - 1].w - p[0].t0) * 1000.0,
            ..Default::default()
        };
        let us = |v: f64| v * 1e6;
        let mut bin = String::new();
        if cw.len() == 2 && periods_tight && cw[1].0 / cw[0].0 >= 1.8 {
            r.modulation = "PWM (pulse width, fixed bit period)".into();
            let thr = 0.5 * (cw[0].0 + cw[1].0);
            // a short pulse followed by a very long gap is the sync pulse of the next frame (PT2262 style)
            let last = p[p.len() - 1];
            let sync_last = trail >= 12.0 * last.w && last.w < thr;
            for i in 0..p.len() {
                if i + 1 < p.len() && g[i] >= 6.0 * med_g {
                    continue;
                }
                if sync_last && i + 1 == p.len() {
                    break;
                }
                bin.push(if p[i].w > thr { '1' } else { '0' });
            }
            r.timing = format!(
                "short pulse {:.0} us, long pulse {:.0} us, bit period {:.0} us",
                us(cw[0].0),
                us(cw[1].0),
                us(cp.first().map(|c| c.0).unwrap_or(0.0))
            );
        } else if cw.len() == 1 && cg.len() == 2 && cg[1].0 / cg[0].0 >= 1.8 {
            r.modulation = "PPM (pulse position, the gap is the bit)".into();
            let thr = 0.5 * (cg[0].0 + cg[1].0);
            for i in 0..p.len() - 1 {
                if g[i] >= 6.0 * med_g {
                    continue;
                }
                bin.push(if g[i] > thr { '1' } else { '0' });
            }
            r.timing = format!(
                "pulse {:.0} us, short gap {:.0} us, long gap {:.0} us",
                us(cw[0].0),
                us(cg[0].0),
                us(cg[1].0)
            );
        } else if cw.len() <= 2
            && cg.len() <= 2
            && (cw.len() == 1 || (cw[1].0 / cw[0].0 - 2.0).abs() < 0.35)
            && (cg.len() == 1 || (cg[1].0 / cg[0].0 - 2.0).abs() < 0.35)
            && (cw.len() == 2 || cg.len() == 2)
            && (cw[0].0 / cg[0].0 - 1.0).abs() < 0.35
        {
            let t = 0.5 * (cw[0].0 + cg[0].0);
            r.modulation = format!("Manchester (half-bit {:.0} us)", us(t));
            let mut half = String::new();
            for i in 0..p.len() {
                rep(&mut half, p[i].w / t, '1');
                if i + 1 < p.len() {
                    if g[i] >= 6.0 * med_g {
                        break;
                    }
                    rep(&mut half, g[i] / t, '0');
                }
            }
            let hb = half.as_bytes();
            let mut i = 0;
            while i + 1 < hb.len() {
                if hb[i] == hb[i + 1] {
                    break;
                }
                bin.push(if hb[i] == b'1' { '1' } else { '0' });
                i += 2;
            }
            r.timing = format!(
                "half-bit {:.0} us, bit rate {:.0} bit/s",
                us(t),
                1.0 / (2.0 * t)
            );
        } else {
            // PCM / NRZ-like: every width a whole multiple of the smallest
            let mut all = w.clone();
            all.extend_from_slice(&gd);
            let mut s = all.clone();
            s.sort_by(|a, b| a.total_cmp(b));
            let t = s[s.len() / 10];
            let err = all
                .iter()
                .map(|v| {
                    let q = v / t;
                    (q - q.round()).abs()
                })
                .sum::<f64>()
                / all.len() as f64;
            if t < 20e-6 || err > 0.22 {
                return;
            }
            r.modulation = format!("PCM / NRZ-like (unit {:.0} us)", us(t));
            for i in 0..p.len() {
                rep(&mut bin, (p[i].w / t).max(1.0), '1');
                if i + 1 < p.len() {
                    if g[i] >= 6.0 * med_g {
                        break;
                    }
                    rep(&mut bin, (g[i] / t).max(1.0), '0');
                }
            }
            r.timing = format!(
                "unit {:.0} us ({:.0} baud if one unit is a bit)",
                us(t),
                1.0 / t
            );
        }
        if bin.len() < 6 {
            return;
        }
        r.nbits = bin.len();
        let head = &bin[..bin.len().min(96)];
        r.bin = if bin.len() > 96 {
            format!("{head}...")
        } else {
            bin.clone()
        };
        r.hex = hex_of(head);
        r.ok = true;
        if bin == self.last_bits && self.t - self.last_frame_end < 0.5 {
            self.repeats += 1;
        } else {
            self.repeats = 1;
        }
        self.last_bits = bin;
        self.last_frame_end = self.t;
        out.good(0.0, 0.0);
        let short = r.modulation.split(' ').next().unwrap_or("").to_owned();
        out.row_with(
            "Frame",
            format!("{short} {} bits", r.nbits),
            format!(
                "{} (hex {}); {}; {} pulses in {:.1} ms",
                r.bin, r.hex, r.timing, r.pulses, r.dur_ms
            ),
            self.pk as f32,
            vec![
                ("modulation".into(), r.modulation.clone()),
                ("bits".into(), r.bin.clone()),
                ("hex".into(), r.hex.clone()),
                ("timing".into(), r.timing.clone()),
            ],
        );
        self.res = r;
    }
}

impl Decoder for OokDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT.min(0.45 * fs / d as f64)) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.nf = 0.0;
        self.pk = 0.0;
        self.high = false;
        self.pulses.clear();
        self.last_edge = 0.0;
        self.t = 0.0;
        self.frames = 0;
        self.have = false;
        self.recent.clear();
        self.skip = (0.1 * self.rate) as usize;
        self.last_bits.clear();
        self.repeats = 0;
        self.res = Res::default();
        self.last_frame_end = -1e9;
        self.since_nf = 0;
        self.sm = 0.0;
        self.scatter.clear();
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            if self.skip > 0 {
                self.skip -= 1;
                continue;
            }
            self.t += 1.0 / self.rate;
            self.sm += (a.norm() - self.sm) * 0.4;
            self.sample(self.sm, out);
        }
    }
    fn fill(&self, t: &mut Tel) {
        if let Some(sb) = self.scatter.back() {
            t.plots.push(Plot {
                title: "Pulses of the last burst".into(),
                x: "pulse us".into(),
                y: "gap after us".into(),
                pts: sb.iter().map(|&(a, b)| (a as f64, b as f64)).collect(),
            });
        }
        if !self.have {
            t.headline = "waiting for data".into();
            return;
        }
        if !self.res.ok {
            t.headline = if self.frames > 0 {
                format!(
                    "{} frames seen, none with a recognised pattern yet",
                    self.frames
                )
            } else {
                "no OOK frame yet".into()
            };
            return;
        }
        let r = &self.res;
        t.headline = format!(
            "{}, {} bits: {}, repeated {} time(s)",
            r.modulation, r.nbits, r.hex, self.repeats
        );
        t.fact("modulation", r.modulation.clone());
        t.fact("bits", format!("{}: {} (hex {})", r.nbits, r.bin, r.hex));
        t.fact("timing", r.timing.clone());
        t.fact(
            "frame",
            format!("{} pulses, {:.1} ms long", r.pulses, r.dur_ms),
        );
        t.fact(
            "repeats of this frame",
            format!("{} in the last train", self.repeats),
        );
        t.fact("frames seen", self.frames.to_string());
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Decoder, RATE, Box::new(OokDec::new())))
}

/// Level segments (seconds, high?).
pub type Segs = Vec<(f64, bool)>;

fn jit(r: &mut Rng, j: f64) -> f64 {
    1.0 + j * (2.0 * r.uniform() - 1.0)
}

/// PT2262-style PWM: 0 = 1T high 3T low, 1 = 3T high 1T low, then the sync pulse 1T high 31T low.
pub fn pwm(bits: &str, t: f64, j: f64, seed: u64) -> Segs {
    let mut r = Rng::new(seed);
    let mut s = Vec::new();
    for b in bits.chars() {
        let (h, l) = if b == '0' { (1.0, 3.0) } else { (3.0, 1.0) };
        s.push((h * t * jit(&mut r, j), true));
        s.push((l * t * jit(&mut r, j), false));
    }
    s.push((t * jit(&mut r, j), true));
    s.push((31.0 * t * jit(&mut r, j), false));
    s
}

/// PPM: pulses of `pw`, the gap is the bit.
pub fn ppm(bits: &str, pw: f64, g0: f64, g1: f64, j: f64, seed: u64) -> Segs {
    let mut r = Rng::new(seed);
    let mut s = vec![(pw * jit(&mut r, j), true)];
    for b in bits.chars() {
        s.push((if b == '0' { g0 } else { g1 } * jit(&mut r, j), false));
        s.push((pw * jit(&mut r, j), true));
    }
    s.push((20e-3, false));
    s
}

/// Manchester: 1 = high-low, 0 = low-high half bits.
pub fn manchester(bits: &str, th: f64, j: f64, seed: u64) -> Segs {
    let mut r = Rng::new(seed);
    let half: Vec<bool> = bits
        .chars()
        .flat_map(|b| {
            if b == '1' {
                [true, false]
            } else {
                [false, true]
            }
        })
        .collect();
    let mut s = Vec::new();
    let mut i = 0;
    while i < half.len() {
        let mut k = i;
        while k < half.len() && half[k] == half[i] {
            k += 1;
        }
        s.push(((k - i) as f64 * th * jit(&mut r, j), half[i]));
        i = k;
    }
    s.push((20e-3, false));
    s
}

pub fn repeat(f: &Segs, n: usize, gap: f64) -> Segs {
    let mut s = Vec::new();
    for _ in 0..n {
        s.extend_from_slice(f);
        s.push((gap, false));
    }
    s
}

/// Render segments starting at `start` s, carrier at `lo` Hz, total `seconds`, noise sigma per quadrature.
pub fn render(
    segs: &Segs,
    fs: f64,
    seconds: f64,
    start: f64,
    lo: f64,
    sigma: f64,
    seed: u64,
) -> Vec<C32> {
    let n = (fs * seconds) as usize;
    let mut x = vec![C32::default(); n];
    let mut t = start;
    let mut fm = FmMod::default();
    let mut lvl = vec![false; n];
    for &(d, h) in segs {
        let a = ((t * fs) as usize).min(n);
        let b = (((t + d) * fs) as usize).min(n);
        for v in &mut lvl[a..b] {
            *v = h;
        }
        t += d;
    }
    let mut r = Rng::new(seed);
    for i in 0..n {
        let c = fm.step(lo, fs);
        x[i] = if lvl[i] { c } else { C32::default() } + r.cnoise(sigma);
    }
    x
}

pub fn generator() -> Box<dyn Generator> {
    let f = repeat(&pwm("101100101001110010100110", 350e-6, 0.0, 3), 4, 0.0);
    let x = render(&f, RATE, 0.4, 0.2, 0.0, 0.0, 1);
    Box::new(LoopGen::new(ID, x, 0.05, 2))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    const PWM: &str = "101100101001110010100110";
    const PPM: &str = "1100101001101011";
    const MAN: &str = "10110010111000101101";

    /// Noise sigma per quadrature for a carrier-to-noise ratio in 100 kHz.
    fn sigma(cnr: f64) -> f64 {
        (10f64.powf(-cnr / 10.0) * RATE / 100_000.0 / 2.0).sqrt()
    }

    fn frames(o: &onair_core::RxOutput) -> Vec<(String, String)> {
        o.decodes
            .iter()
            .map(|d| {
                let f = |k: &str| {
                    d.fields
                        .iter()
                        .find(|x| x.0 == k)
                        .map(|x| x.1.clone())
                        .unwrap_or_default()
                };
                (f("id"), f("bits"))
            })
            .collect()
    }

    #[test]
    fn pwm_ppm_manchester() {
        for lo in [0.0, 12_000.0, -30_000.0] {
            for j in [0.0, 0.03] {
                let s = render(
                    &repeat(&pwm(PWM, 350e-6, j, 3), 4, 0.0),
                    RATE,
                    0.7,
                    0.2,
                    lo,
                    sigma(25.0),
                    1,
                );
                let mut rx = receiver();
                let o = run(rx.as_mut(), &s, 4096);
                let f = frames(&o);
                assert!(f.len() >= 3, "PWM {lo} {j}: {f:?}");
                for (id, b) in &f {
                    assert!(id.starts_with("PWM 24 bits"), "{id}");
                    assert_eq!(b, PWM);
                }
                assert!(fact_num(&o, "repeats of this frame") >= 3.0);
                let tm = fact(&o, "timing");
                assert!(
                    tm.contains("short pulse 3") || tm.contains("short pulse 4"),
                    "{tm}"
                );

                let s = render(
                    &repeat(&ppm(PPM, 300e-6, 500e-6, 1000e-6, j, 4), 3, 0.015),
                    RATE,
                    0.7,
                    0.2,
                    lo,
                    sigma(25.0),
                    2,
                );
                let f = frames(&run(receiver().as_mut(), &s, 4096));
                assert!(f.len() >= 2, "PPM {f:?}");
                for (id, b) in &f {
                    assert!(id.starts_with("PPM"), "{id}");
                    assert_eq!(b, PPM);
                }

                let s = render(
                    &repeat(&manchester(MAN, 250e-6, j, 5), 3, 0.015),
                    RATE,
                    0.7,
                    0.2,
                    lo,
                    sigma(25.0),
                    3,
                );
                let f = frames(&run(receiver().as_mut(), &s, 4096));
                assert!(f.len() >= 2, "Manchester {f:?}");
                for (id, b) in &f {
                    assert!(id.starts_with("Manchester"), "{id}");
                    assert!(b.starts_with(&MAN[..MAN.len() - 1]), "{b}");
                }
            }
        }
    }

    #[test]
    fn noise_threshold_and_false_frames() {
        // 15 dB carrier to noise in 100 kHz still gives the PWM frames right
        let s = render(
            &repeat(&pwm(PWM, 350e-6, 0.0, 3), 4, 0.0),
            RATE,
            0.7,
            0.2,
            0.0,
            sigma(15.0),
            7,
        );
        let f = frames(&run(receiver().as_mut(), &s, 4096));
        assert!(
            f.iter().filter(|x| x.1 == PWM).count() >= 3 && f.iter().all(|x| x.1 == PWM),
            "{f:?}"
        );
        let mut z = vec![C32::default(); (RATE * 5.0) as usize];
        add_noise(&mut z, 0.7, 4);
        assert!(run(receiver().as_mut(), &z, 4096).decodes.is_empty());
        let c = render(&vec![(100.0, true)], RATE, 4.0, 0.0, 5000.0, sigma(30.0), 5);
        assert!(run(receiver().as_mut(), &c, 4096).decodes.is_empty());
    }

    #[test]
    fn blocks_and_robust() {
        let mut g = generator();
        let x = gen_samples(g.as_mut(), (RATE * 0.9) as usize);
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        let c = run(receiver().as_mut(), &x, 4096);
        assert!(a.decodes.len() >= 3);
        let s = |o: &onair_core::RxOutput| {
            o.decodes
                .iter()
                .map(|d| d.summary.clone())
                .collect::<Vec<_>>()
        };
        assert_eq!(s(&a), s(&b));
        assert_eq!(s(&a), s(&c));
        robustness(receiver(), RATE);
    }
}
