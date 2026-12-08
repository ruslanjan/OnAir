// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GNSS interference detector (port of `core/src/x40/x40_gnssjam.cpp`): once a second 65536 samples of a navigation band are
//! read: a Welch spectrum gives the interference-to-noise ratio, how much of the band is raised and the width of the strongest
//! line; the instantaneous frequency gives the sawtooth of a chirp jammer (range, period, rate). Classes: clean, continuous
//! tone, narrowband, swept tone (chirp jammer), wideband noise-like. Detects and describes; it does not locate.

use crate::common::*;
use onair_core::{Generator, ModeId, Receiver};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("gnss_jam");
pub const RATE: f64 = 4_000_000.0;

const N: usize = 2048;
const BLOCK: usize = 65536;
const REPORT_SEC: f64 = 1.0;

#[derive(Default)]
pub struct JamDec {
    buf: Vec<C32>,
    wl: Vec<f32>,
    rate: f64,
    next_at: f64,
    n: u64,
    collecting: bool,
    have: bool,
    cls: String,
    cand: String,
    cnt: i32,
    seconds: i32,
    events: i32,
    base: f64,
    inr_db: f32,
    frac_up: f32,
    span_hz: f64,
    period_us: f64,
    freq_hz: f64,
    width_hz: f64,
    rated: f64,
}

impl JamDec {
    pub fn new() -> Self {
        JamDec {
            cls: "clean".into(),
            ..JamDec::default()
        }
    }

    fn analyse(&mut self, out: &mut Sink) {
        self.have = true;
        self.seconds += 1;
        let mut psd = vec![0f64; N];
        let mut a = vec![C32::default(); N];
        let mut segs = 0;
        let mut o = 0;
        while o + N <= self.buf.len() {
            for i in 0..N {
                a[i] = self.buf[o + i] * self.wl[i];
            }
            fftx(&mut a);
            for k in 0..N {
                psd[k] += a[k].norm_sqr() as f64;
            }
            segs += 1;
            o += N / 2;
        }
        for v in psd.iter_mut() {
            *v /= segs as f64;
        }
        let mut s = psd.clone();
        s.sort_by(|a, b| a.total_cmp(b));
        let sd = 1.0 / (0.55 * segs as f64).sqrt();
        let floor_p = (s[N / 5] / (1.0 - 0.84 * sd)).max(1e-30);
        let total: f64 = psd.iter().sum();
        let noise_total = floor_p * N as f64;
        let inr = 10.0 * (total / noise_total - 1.0).max(1e-6).log10();
        if self.base <= 0.0 || noise_total < self.base {
            self.base = noise_total;
        } else {
            self.base *= 1.0023;
        }
        let rise = 10.0 * (noise_total / self.base).log10();
        let up6 = psd.iter().filter(|v| **v > floor_p * 2.5).count();
        self.frac_up = up6 as f32 / N as f32;
        let mut pk = 0;
        for k in 1..N {
            if psd[k] > psd[pk] {
                pk = k;
            }
        }
        let (mut lo, mut hi) = (pk, pk);
        while lo > 0 && psd[lo - 1] > 0.25 * psd[pk] && pk - lo < 200 {
            lo -= 1;
        }
        while hi < N - 1 && psd[hi + 1] > 0.25 * psd[pk] && hi - pk < 200 {
            hi += 1;
        }
        let bin = self.rate / N as f64;
        let kc = if pk < N / 2 {
            pk as f64
        } else {
            pk as f64 - N as f64
        };
        let pk_over = 10.0 * (psd[pk] / floor_p).max(1e-9).log10();
        let floor_up = rise > 3.0 && self.frac_up < 0.5;
        let mut cls = "clean";
        let (mut span, mut period, mut center, width, mut rate) =
            (0f64, 0f64, kc * bin, (hi - lo + 1) as f64 * bin, 0f64);
        let mut wide_inr = 0.0;
        if inr > 3.0 || pk_over > 15.0 || floor_up {
            let tone = pk_over > 15.0 && (hi - lo + 1) <= 5 && self.frac_up < 0.05;
            if tone {
                cls = "continuous tone";
            } else if let Some((sp, pe, ce)) = self.sweep() {
                (span, period, center) = (sp, pe, ce);
                cls = "swept tone (chirp jammer)";
                rate = span / (period * 1e-6);
            } else if floor_up {
                cls = "wideband noise-like interference";
                wide_inr = 10.0 * (10f64.powf(rise / 10.0) - 1.0).max(1e-6).log10();
            } else if self.frac_up > 0.6 {
                cls = "wideband noise-like interference";
            } else if width < 0.1 * self.rate {
                cls = "narrowband interference";
            } else {
                cls = "wideband noise-like interference";
            }
        }
        self.inr_db = (if cls == "wideband noise-like interference" && wide_inr > 0.0 {
            wide_inr
        } else {
            inr
        })
        .max(0.0) as f32;
        self.span_hz = span;
        self.period_us = period;
        self.freq_hz = center;
        self.width_hz = width;
        self.rated = rate;
        if cls != "clean" {
            self.events += 1;
        }
        if cls == self.cls {
            self.cnt = 0;
            self.cand.clear();
            if cls != "clean" {
                out.good(self.inr_db, 0.0);
            }
            return;
        }
        if self.cand == cls {
            self.cnt += 1;
        } else {
            self.cand = cls.into();
            self.cnt = 1;
        }
        if self.cnt >= 2 {
            self.cls = cls.into();
            self.cnt = 0;
            self.cand.clear();
            if cls == "clean" {
                out.row("State", "clean", "the interference has stopped", -120.0);
            } else {
                out.good(self.inr_db, 0.0);
                let text = match cls {
                    "continuous tone" => format!(
                        "a tone at {:+.3} MHz from the centre, {:.1} dB over the noise",
                        center / 1e6,
                        self.inr_db
                    ),
                    "narrowband interference" => format!(
                        "{:.0} kHz wide at {:+.3} MHz from the centre, {:.1} dB over the noise",
                        width / 1e3,
                        center / 1e6,
                        self.inr_db
                    ),
                    "swept tone (chirp jammer)" => format!(
                        "sweeping {:.2} MHz around {:+.2} MHz every {:.1} us ({:.2} MHz per us), {:.1} dB over the noise",
                        span / 1e6,
                        center / 1e6,
                        period,
                        rate / 1e12,
                        self.inr_db
                    ),
                    _ => format!(
                        "raises {:.0} % of the band, {:.1} dB over the noise",
                        self.frac_up * 100.0,
                        self.inr_db
                    ),
                };
                out.row("Interference", cls, text, self.inr_db);
            }
        }
    }

    /// The instantaneous frequency of the block: its sawtooth period and range (span Hz, period us, centre Hz).
    fn sweep(&self) -> Option<(f64, f64, f64)> {
        let nb = self.buf.len();
        if nb < 64 {
            return None;
        }
        let k = self.rate / (2.0 * PI);
        let f: Vec<f32> = (1..nb)
            .map(|i| {
                let d = self.buf[i] * self.buf[i - 1].conj();
                (d.im.atan2(d.re) as f64 * k) as f32
            })
            .collect();
        let mut m = vec![0f32; f.len()];
        for i in 1..f.len() - 1 {
            let (a, b, c) = (f[i - 1], f[i], f[i + 1]);
            m[i] = a.min(b).max(a.max(b).min(c));
        }
        m[0] = f[0];
        let last = f.len() - 1;
        m[last] = f[last];
        let mu = m.iter().map(|v| *v as f64).sum::<f64>() / m.len() as f64;
        // the autocorrelation by FFT (exact; the C++ summed every second product past lag 64)
        let len = (2 * m.len()).next_power_of_two();
        let mut x = vec![C32::default(); len];
        for (i, v) in m.iter().enumerate() {
            x[i] = C32::new((*v as f64 - mu) as f32, 0.0);
        }
        fftx(&mut x);
        for v in x.iter_mut() {
            *v = C32::new(v.norm_sqr(), 0.0);
        }
        // inverse by conjugation (the spectrum is real)
        fftx(&mut x);
        let lmax = 8192.min(m.len() / 4);
        let r0 = x[0].re as f64;
        if !(r0 > 0.0) {
            return None;
        }
        let r: Vec<f64> = (0..=lmax).map(|l| x[l].re as f64 / r0).collect();
        let mut l0 = 1;
        while l0 < lmax && r[l0] > 0.0 {
            l0 += 1;
        }
        if l0 + 4 >= lmax {
            return None;
        }
        let (mut bl, mut best) = (l0, -1f64);
        for l in l0..=lmax {
            if r[l] > best {
                best = r[l];
                bl = l;
            }
        }
        if best < 0.3 {
            return None;
        }
        for l in l0 + 1..bl {
            if r[l] >= 0.85 * best && r[l] >= r[l - 1] && r[l] >= r[l + 1] {
                bl = l;
                break;
            }
        }
        let mut sorted = m.clone();
        sorted.sort_by(|a, b| a.total_cmp(b));
        let p5 = sorted[sorted.len() / 20] as f64;
        let p95 = sorted[sorted.len() * 19 / 20] as f64;
        let span = (p95 - p5) / 0.9;
        let center = (p95 + p5) / 2.0;
        let period = bl as f64 / self.rate * 1e6;
        if span > 0.15 * self.rate && span > 0.5e6 {
            Some((span, period, center))
        } else {
            None
        }
    }
}

impl Decoder for JamDec {
    fn configure(&mut self, fs: f64) -> bool {
        self.rate = fs;
        self.wl = (0..N)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / N as f64).cos()) as f32)
            .collect();
        self.reset();
        fs >= 1.0e6
    }
    fn reset(&mut self) {
        self.buf.clear();
        self.base = 0.0;
        self.n = 0;
        self.collecting = false;
        self.next_at = 0.2;
        self.have = false;
        self.cls = "clean".into();
        self.cand.clear();
        self.cnt = 0;
        self.inr_db = 0.0;
        self.seconds = 0;
        self.events = 0;
        self.frac_up = 0.0;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &v in x {
            self.n += 1;
            if self.collecting {
                self.buf.push(v);
                if self.buf.len() >= BLOCK {
                    self.analyse(out);
                    self.buf.clear();
                    self.collecting = false;
                    self.next_at =
                        self.n as f64 / self.rate + REPORT_SEC - BLOCK as f64 / self.rate;
                }
            } else if self.n as f64 / self.rate >= self.next_at {
                self.collecting = true;
                self.buf.push(v);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "waiting for data".into();
            return;
        }
        t.headline = if self.cls == "clean" {
            "no interference".into()
        } else {
            format!("{}, {:.0} dB over the noise", self.cls, self.inr_db)
        };
        t.fact("state", self.cls.clone());
        t.fact(
            "interference over the noise",
            format!("{:.1} dB", self.inr_db),
        );
        t.fact(
            "band raised",
            format!(
                "{:.0} % of the band is more than 6 dB over the floor",
                self.frac_up * 100.0
            ),
        );
        if self.cls == "continuous tone" || self.cls == "narrowband interference" {
            t.fact(
                "strongest line",
                format!(
                    "{:+.3} MHz from the centre, width {:.1} kHz",
                    self.freq_hz / 1e6,
                    self.width_hz / 1e3
                ),
            );
        }
        if self.cls.starts_with("swept") {
            t.fact(
                "sweep range",
                format!(
                    "{:.2} MHz ({:+.2} to {:+.2} MHz from the centre)",
                    self.span_hz / 1e6,
                    (self.freq_hz - self.span_hz / 2.0) / 1e6,
                    (self.freq_hz + self.span_hz / 2.0) / 1e6
                ),
            );
            t.fact(
                "sweep period",
                format!(
                    "{:.1} us ({:.0} kHz repetition)",
                    self.period_us,
                    1e3 / self.period_us.max(1e-9)
                ),
            );
            t.fact("sweep rate", format!("{:.2} MHz per us", self.rated / 1e12));
        }
        t.fact(
            "interference seconds",
            format!("{} of {}", self.events, self.seconds),
        );
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Measure, RATE, Box::new(JamDec::new())))
}

/// Kinds of interference for the test signal.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum JamKind {
    None,
    Cw,
    Narrow,
    Chirp,
    Wide,
}

/// Noise (sigma 1 per quadrature) and one interferer `jam_db` over the noise power.
pub struct JamGen {
    pub kind: JamKind,
    pub jam_db: f64,
    pub center: f64,
    pub bw: f64,
    pub period: f64,
    pub span: f64,
    pub from: f64,
    pub to: f64,
    fs: f64,
    i: u64,
    phase: f64,
    rng: Rng,
    tf: Vec<C32>,
    tp: Vec<C32>,
    rot: C32,
    rot_ph: C32,
}

impl JamGen {
    pub fn new(kind: JamKind, jam_db: f64, fs: f64, seed: u64) -> Self {
        JamGen {
            kind,
            jam_db,
            center: 0.0,
            bw: 150e3,
            period: 12e-6,
            span: 2.8e6,
            from: 0.0,
            to: 1e9,
            fs,
            i: 0,
            phase: 0.0,
            rng: Rng::new(seed),
            tf: Vec::new(),
            tp: Vec::new(),
            rot: C32::new(1.0, 0.0),
            rot_ph: C32::new(1.0, 0.0),
        }
    }
    pub fn sample(&mut self) -> C32 {
        if self.i == 0 {
            // phasors that rotate by the tone's step each sample (renormalised now and then)
            for k in 0..48 {
                let f = self.center + self.bw * ((k as f64 * 0.618_033_988_7 + 0.13) % 1.0 - 0.5);
                let w = 2.0 * PI * f / self.fs;
                self.tf.push(C32::new(w.cos() as f32, w.sin() as f32));
                let p = self.rng.gauss() * PI;
                self.tp.push(C32::new(p.cos() as f32, p.sin() as f32));
            }
            let w = 2.0 * PI * self.center / self.fs;
            self.rot = C32::new(w.cos() as f32, w.sin() as f32);
        }
        if self.i.is_multiple_of(4096) {
            for p in self.tp.iter_mut() {
                *p /= p.norm();
            }
            self.rot_ph /= self.rot_ph.norm();
        }
        let t = self.i as f64 / self.fs;
        self.i += 1;
        let a = (2.0 * 10f64.powf(self.jam_db / 10.0)).sqrt();
        let mut v = self.rng.cnoise(1.0);
        if t >= self.from && t < self.to {
            match self.kind {
                JamKind::Cw => {
                    v += self.rot_ph * a as f32;
                }
                JamKind::Narrow => {
                    let mut s = C32::default();
                    for (f, p) in self.tf.iter().zip(self.tp.iter_mut()) {
                        s += *p;
                        *p *= f;
                    }
                    v += s * (a / (self.tf.len() as f64).sqrt()) as f32;
                }
                JamKind::Chirp => {
                    let fr = (t % self.period) / self.period;
                    let fi = self.center - self.span / 2.0 + self.span * fr;
                    self.phase = (self.phase + 2.0 * PI * fi / self.fs).rem_euclid(2.0 * PI);
                    v += C32::new((a * self.phase.cos()) as f32, (a * self.phase.sin()) as f32);
                }
                JamKind::Wide => {
                    let g = 10f64.powf(self.jam_db / 10.0).sqrt();
                    v += self.rng.cnoise(g);
                }
                JamKind::None => {}
            }
        }
        self.rot_ph *= self.rot;
        v
    }
}

pub fn generator() -> Box<dyn Generator> {
    let mut g = JamGen::new(JamKind::Chirp, 15.0, RATE, 3);
    g.center = 0.3e6;
    Box::new(FnGen {
        id: ID,
        f: move || g.sample(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn go(mut g: JamGen, sec: f64) -> onair_core::RxOutput {
        let x: Vec<C32> = (0..(RATE * sec) as usize).map(|_| g.sample()).collect();
        run(receiver().as_mut(), &x, 16384)
    }

    #[test]
    fn classes() {
        assert_eq!(
            fact(&go(JamGen::new(JamKind::None, 0.0, RATE, 1), 3.5), "state"),
            "clean"
        );
        for db in [30.0, 8.0] {
            let mut g = JamGen::new(JamKind::Cw, db - 8.0, RATE, 2);
            g.center = -0.9e6;
            let o = go(g, 3.5);
            assert_eq!(fact(&o, "state"), "continuous tone", "cw {db}");
            assert!((fact_num(&o, "strongest line") + 0.9).abs() < 0.01);
            let mut g = JamGen::new(JamKind::Narrow, db, RATE, 3);
            g.center = 0.5e6;
            assert_eq!(
                fact(&go(g, 3.5), "state"),
                "narrowband interference",
                "narrow {db}"
            );
            let mut g = JamGen::new(JamKind::Chirp, db, RATE, 4);
            g.center = 0.3e6;
            g.span = 0.7 * 2.8e6;
            let o = go(g, 3.5);
            assert!(
                fact(&o, "state").starts_with("swept"),
                "chirp {db}: {}",
                fact(&o, "state")
            );
            let sr = fact_num(&o, "sweep range");
            assert!((sr - 1.96).abs() < 0.2 * 1.96, "{sr}");
            let sp = fact_num(&o, "sweep period");
            assert!((sp - 12.0).abs() < 1.0, "{sp}");
            let mut g = JamGen::new(JamKind::Wide, db, RATE, 5);
            g.from = 2.0;
            assert_eq!(
                fact(&go(g, 5.5), "state"),
                "wideband noise-like interference",
                "wide {db}"
            );
        }
    }

    #[test]
    fn start_stop_blocks_noise() {
        let mut g = JamGen::new(JamKind::Chirp, 20.0, RATE, 6);
        g.from = 3.0;
        g.to = 7.0;
        let x: Vec<C32> = (0..(RATE * 11.0) as usize).map(|_| g.sample()).collect();
        let a = run(receiver().as_mut(), &x, 16384);
        let ev = events(&a);
        assert_eq!(ev.len(), 2, "{ev:?}");
        assert!(ev[0].starts_with("Interference") && ev[1].starts_with("State"));
        let b = run(receiver().as_mut(), &x, 37);
        assert_eq!(events(&b), ev);
        let o = go(JamGen::new(JamKind::None, 0.0, RATE, 100), 12.0);
        assert!(o.text.is_empty());
        robustness(receiver(), RATE);
    }
}
