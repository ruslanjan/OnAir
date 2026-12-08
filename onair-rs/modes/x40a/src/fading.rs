// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Fading analyser for one steady carrier within 2.8 kHz of the tuned frequency (port of `core/src/x40/x40_fading.cpp`):
//! the carrier is followed, shifted to 0 Hz and low-passed at 220 Hz; over the last 60 s (first reading after 30 s) the level
//! distribution, the scintillation index S4, the Rician K-factor (moment method), the fade rate and fade length at -10 dB
//! and the Doppler spread are measured. Fades deeper than 20 dB or longer than 0.5 s are logged.

use crate::common::*;
use onair_core::{Generator, ModeId, Receiver};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("fading");
pub const RATE: f64 = 16_000.0;

const WORK: f64 = 16_000.0;
const CUT: f64 = 3_000.0;
const SEARCH_HZ: f64 = 2_800.0;
const ENV_CUT: f64 = 220.0;
const WIN_SEC: f64 = 60.0;
const MIN_SEC: f64 = 30.0;
const EVAL_SEC: f64 = 5.0;

#[derive(Clone, Default)]
struct Res {
    ok: bool,
    s4: f64,
    k: f64,
    kdb: f64,
    p1: f64,
    p10: f64,
    p50: f64,
    p90: f64,
    p99: f64,
    lcr: f64,
    afd: f64,
    dopp: f64,
}

#[derive(Default)]
pub struct FadingDec {
    dec1: Decimator,
    dec2: Decimator,
    r1: f64,
    r2: f64,
    fc: f64,
    ph: f64,
    t: f64,
    last_eval: f64,
    last_row: f64,
    fade_min: f64,
    fade_start: f64,
    mean_p: f64,
    n1: usize,
    skip: usize,
    n_env: usize,
    cn0: f32,
    win: Vec<f32>,
    buf: Vec<C32>,
    z: VecDeque<C32>,
    have_fc: bool,
    have: bool,
    lost: bool,
    fade_on: bool,
    res: Res,
}

impl FadingDec {
    pub fn new() -> Self {
        FadingDec::default()
    }

    fn track(&mut self, out: &mut Sink) {
        self.have = true;
        let n1 = self.n1;
        let mut a: Vec<C32> = self.buf.iter().zip(&self.win).map(|(v, w)| v * w).collect();
        fftx(&mut a);
        let bh = self.r1 / n1 as f64;
        let hw = (SEARCH_HZ / bh) as i64;
        let n = n1 as i64;
        let p: Vec<f32> = a.iter().map(|v| v.norm_sqr()).collect();
        let (mut kp, mut pk) = (0usize, 0f32);
        for d in -hw..=hw {
            let k = ((d + n) % n) as usize;
            if p[k] > pk {
                pk = p[k];
                kp = k;
            }
        }
        let mut nb = Vec::new();
        let cw = (CUT / bh) as i64;
        for d in -cw..=cw {
            let k = ((d + n) % n) as usize;
            let dist = ((k as i64 - kp as i64 + n / 2) % n + n) % n - n / 2;
            if dist.abs() > 400 {
                nb.push(p[k]);
            }
        }
        if nb.is_empty() {
            return;
        }
        let mid = nb.len() / 2;
        nb.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
        let noise = (nb[mid] as f64).max(1e-30) / 0.693;
        let sw = (250.0 / bh) as i64;
        let mut pw = 0f64;
        for d in -sw..=sw {
            pw += p[((kp as i64 + d + n) % n) as usize] as f64;
        }
        let present = pw > 30.0 * noise * (2 * sw + 1) as f64 * 0.1 && pk as f64 > 20.0 * noise;
        if !present {
            if !self.lost {
                self.lost = true;
                self.res = Res::default();
                self.z.clear();
                out.row("Carrier", "lost", "no carrier in the window", -120.0);
            }
            out.energy();
            return;
        }
        let (mut sf, mut sp) = (0f64, 0f64);
        for d in -sw..=sw {
            let q = p[((kp as i64 + d + n) % n) as usize] as f64;
            sf += q * d as f64 * bh;
            sp += q;
        }
        let fnew = if kp > n1 / 2 {
            (kp as f64 - n1 as f64) * bh
        } else {
            kp as f64 * bh
        } + sf / sp.max(1e-30);
        self.fc = if self.have_fc {
            0.5 * self.fc + 0.5 * fnew
        } else {
            fnew
        };
        self.have_fc = true;
        self.cn0 = (10.0
            * (pw / noise / (2 * sw + 1) as f64 * 1.5 * self.r1 / n1 as f64 * (2 * sw + 1) as f64)
                .max(1e-9)
                .log10()) as f32;
        if self.lost {
            self.lost = false;
            out.row(
                "Carrier",
                "found",
                format!("{:+.1} Hz from the tuned frequency", self.fc),
                self.cn0,
            );
        }
        out.good(self.cn0, self.fc);
    }

    fn envelope(&mut self, e: C32, out: &mut Sink) {
        if self.n_env < (3.0 * self.r2) as usize {
            self.n_env += 1;
            return;
        }
        self.z.push_back(e);
        if self.z.len() > (WIN_SEC * self.r2) as usize {
            self.z.pop_front();
        }
        if self.res.ok {
            let lv = 10.0 * (e.norm_sqr() as f64 / self.mean_p + 1e-12).log10();
            let tt = self.t;
            if !self.fade_on && lv < -10.0 {
                self.fade_on = true;
                self.fade_min = lv;
                self.fade_start = tt;
            } else if self.fade_on {
                self.fade_min = self.fade_min.min(lv);
                if lv > -8.0 {
                    self.fade_on = false;
                    let d = tt - self.fade_start;
                    if self.fade_min < -20.0 || d > 0.5 {
                        out.row(
                            "Fade",
                            format!("{:.0} dB", self.fade_min),
                            format!(
                                "{:.0} ms below -10 dB, deepest {:.1} dB under the mean power",
                                d * 1000.0,
                                self.fade_min
                            ),
                            lv as f32,
                        );
                    }
                }
            }
        }
        if self.t - self.last_eval >= EVAL_SEC && self.z.len() >= (MIN_SEC * self.r2) as usize {
            self.last_eval = self.t;
            self.evaluate(out);
        }
    }

    fn evaluate(&mut self, out: &mut Sink) {
        let z: Vec<C32> = self.z.iter().copied().collect();
        let nn = z.len();
        let pp: Vec<f32> = z.iter().map(|v| v.norm_sqr()).collect();
        let mp = pp.iter().map(|v| *v as f64).sum::<f64>() / nn as f64;
        if !(mp > 0.0) {
            return;
        }
        self.mean_p = mp;
        let m2 = pp.iter().map(|v| (*v as f64 - mp).powi(2)).sum::<f64>() / nn as f64;
        let mut r = Res::default();
        let g = m2 / (mp * mp);
        r.s4 = g.max(0.0).sqrt();
        r.k = if g >= 1.0 {
            0.0
        } else if g < 1e-4 {
            1e4
        } else {
            ((1.0 - g) + (1.0 - g).sqrt()) / g
        };
        r.kdb = if r.k > 0.0 { 10.0 * r.k.log10() } else { -99.0 };
        let mut s = pp.clone();
        s.sort_by(|a, b| a.total_cmp(b));
        let q =
            |f: f64| 10.0 * (s[(nn - 1).min((f * nn as f64) as usize)] as f64 / mp + 1e-12).log10();
        r.p1 = q(0.01);
        r.p10 = q(0.10);
        r.p50 = q(0.50);
        r.p90 = q(0.90);
        r.p99 = q(0.99);
        let thr = (0.1 * mp) as f32;
        let (mut cross, mut below) = (0u64, 0u64);
        let mut lo = pp[0] < thr;
        for &v in &pp[1..] {
            let b = v < thr;
            if b {
                below += 1;
            }
            if b && !lo {
                cross += 1;
            }
            lo = b;
        }
        let tt = nn as f64 / self.r2;
        r.lcr = cross as f64 / tt;
        r.afd = if cross > 0 {
            (below as f64 / self.r2) / cross as f64
        } else {
            0.0
        };
        const L: usize = 2048;
        let mut ps = vec![0f64; L];
        let mut ns = 0;
        let mut w = vec![C32::default(); L];
        let mut o = 0;
        while o + L <= nn {
            for i in 0..L {
                w[i] = z[o + i] * (0.5 - 0.5 * (2.0 * PI * i as f64 / L as f64).cos()) as f32;
            }
            fftx(&mut w);
            for k in 0..L {
                ps[k] += w[k].norm_sqr() as f64;
            }
            ns += 1;
            o += L / 2;
        }
        let (mut sw, mut sf, mut sff) = (0f64, 0f64, 0f64);
        let bh = self.r2 / L as f64;
        for k in 0..L {
            let f = if k < L / 2 {
                k as f64
            } else {
                k as f64 - L as f64
            } * bh;
            if f.abs() > ENV_CUT * 0.9 {
                continue;
            }
            sw += ps[k];
            sf += ps[k] * f;
            sff += ps[k] * f * f;
        }
        if sw > 0.0 && ns > 0 {
            let mean = sf / sw;
            r.dopp = (sff / sw - mean * mean).max(0.0).sqrt();
        }
        r.ok = true;
        if self.t - self.last_row >= 30.0 || self.last_row < 0.0 {
            self.last_row = self.t;
            out.row(
                "Fading",
                format!("K {:.1} dB", if r.kdb > 40.0 { 40.0 } else { r.kdb }),
                format!(
                    "10 % of the time below {:.1} dB, fade rate {:.2} per s, fade length {:.0} ms, Doppler spread {:.1} Hz RMS",
                    r.p10,
                    r.lcr,
                    r.afd * 1000.0,
                    r.dopp
                ),
                self.cn0,
            );
        }
        self.res = r;
    }
}

impl Decoder for FadingDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec1.configure(fs, d, CUT) {
            return false;
        }
        self.r1 = self.dec1.out_rate();
        self.n1 = 1;
        while (self.n1 * 2) as f64 <= self.r1 {
            self.n1 *= 2;
        }
        let n1 = self.n1;
        self.win = (0..n1)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / n1 as f64).cos()) as f32)
            .collect();
        let d2 = ((self.r1 / 1000.0).floor() as usize).max(1);
        if !self.dec2.configure(self.r1, d2, ENV_CUT) {
            return false;
        }
        self.r2 = self.dec2.out_rate();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec1.reset();
        self.dec2.reset();
        self.buf.clear();
        self.z.clear();
        self.fc = 0.0;
        self.have_fc = false;
        self.ph = 0.0;
        self.t = 0.0;
        self.skip = (0.2 * self.r1) as usize;
        self.n_env = 0;
        self.fade_on = false;
        self.last_eval = -1e9;
        self.last_row = -1.0;
        self.have = false;
        self.res = Res::default();
        self.lost = true;
        self.cn0 = 0.0;
        self.mean_p = 1.0;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec1.push(s) else { continue };
            self.t += 1.0 / self.r1;
            if self.skip > 0 {
                self.skip -= 1;
                continue;
            }
            self.buf.push(a);
            if self.buf.len() >= self.n1 {
                self.track(out);
                self.buf.clear();
            }
            if !self.have_fc {
                continue;
            }
            self.ph -= 2.0 * PI * self.fc / self.r1;
            self.ph = (self.ph + PI).rem_euclid(2.0 * PI) - PI;
            let m = a * C32::new(self.ph.cos() as f32, self.ph.sin() as f32);
            if let Some(e) = self.dec2.push(m) {
                self.envelope(e, out);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "waiting for data".into();
            return;
        }
        if self.lost {
            t.headline = "no carrier in +-2.8 kHz of the tuned frequency".into();
            return;
        }
        let r = &self.res;
        if !r.ok {
            t.headline = format!(
                "collecting: {:.0} of {:.0} s",
                (self.z.len() as f64 / self.r2).min(MIN_SEC),
                MIN_SEC
            );
            return;
        }
        t.headline = format!(
            "{}, 10 % of the time below {:.1} dB, fade rate {:.2} per s, Doppler spread {:.1} Hz",
            if r.kdb >= 39.9 {
                "steady carrier".to_owned()
            } else {
                format!("K {:.1} dB", r.kdb)
            },
            r.p10,
            r.lcr,
            r.dopp
        );
        t.fact(
            "Rician K-factor",
            if r.kdb >= 39.9 {
                "above 40 dB (no fading to speak of)".to_owned()
            } else if r.k <= 0.0 {
                "0 (Rayleigh: no steady component)".to_owned()
            } else {
                format!("{:.1} dB (K = {:.2})", r.kdb, r.k)
            },
        );
        t.fact(
            "level against the mean power",
            format!(
                "1 %: {:.1}, 10 %: {:.1}, 50 %: {:.1}, 90 %: {:.1}, 99 %: {:.1} dB",
                r.p1, r.p10, r.p50, r.p90, r.p99
            ),
        );
        t.fact(
            "scintillation index S4",
            format!(
                "{:.3} (square root of var(P) / mean(P)^2; 0 steady, 1 Rayleigh)",
                r.s4
            ),
        );
        t.fact(
            "fade depth",
            format!("{:.1} dB (median to 1 %)", r.p50 - r.p1),
        );
        t.fact("fade rate at -10 dB", format!("{:.2} per second", r.lcr));
        t.fact(
            "average fade length at -10 dB",
            if r.lcr > 0.0 {
                format!("{:.0} ms", r.afd * 1000.0)
            } else {
                "-".into()
            },
        );
        t.fact("Doppler spread", format!("{:.1} Hz RMS", r.dopp));
        t.fact("carrier to noise density", format!("{:.1} dB-Hz", self.cn0));
        t.fact(
            "window",
            format!(
                "{:.0} s, envelope at {:.0} Hz",
                (self.z.len() as f64 / self.r2).min(WIN_SEC),
                self.r2
            ),
        );
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        RATE,
        Box::new(FadingDec::new()),
    ))
}

/// A Rician fading channel (sum of sinusoids, maximum Doppler fd, K factor) on a carrier at `lo` Hz with drift.
pub struct FadingChan {
    fs: f64,
    k: f64,
    lo: f64,
    drift: f64,
    noise: f64,
    ph: Vec<C32>,
    rot: Vec<C32>,
    ph0: f64,
    i: u64,
    rng: Rng,
    pub off: Option<(f64, f64)>,
}

impl FadingChan {
    pub fn new(fs: f64, fd: f64, k: f64, lo: f64, drift: f64, noise_power: f64) -> Self {
        const NS: usize = 48;
        let mut ph = Vec::new();
        let mut rot = Vec::new();
        for n in 0..NS {
            let nf = n as f64;
            let a = 2.0 * PI * (nf + 0.37) / NS as f64 + 0.7 * (1.3 * nf).sin();
            let p = 2.0 * PI * (7.9 * nf + 1.0).sin().abs();
            ph.push(C32::new(p.cos() as f32, p.sin() as f32));
            let w = 2.0 * PI * fd * a.cos() / fs;
            rot.push(C32::new(w.cos() as f32, w.sin() as f32));
        }
        FadingChan {
            fs,
            k,
            lo,
            drift,
            noise: noise_power,
            ph,
            rot,
            ph0: 0.0,
            i: 0,
            rng: Rng::new(7),
            off: None,
        }
    }
    pub fn sample(&mut self) -> C32 {
        let t = self.i as f64 / self.fs;
        let ns = self.ph.len() as f64;
        let los = (self.k / (self.k + 1.0)).sqrt() as f32;
        let sc = (1.0 / (self.k + 1.0) / ns).sqrt() as f32;
        let mut s = C32::default();
        for (p, r) in self.ph.iter_mut().zip(&self.rot) {
            *p *= r;
            s += *p;
        }
        if self.i & 1023 == 0 {
            for p in self.ph.iter_mut() {
                *p /= p.norm();
            }
        }
        self.i += 1;
        self.ph0 =
            (self.ph0 + 2.0 * PI * (self.lo + self.drift * t) / self.fs).rem_euclid(2.0 * PI);
        let car = C32::new(self.ph0.cos() as f32, self.ph0.sin() as f32);
        let on = self.off.is_none_or(|(a, b)| t < a || t >= b);
        let sg = (self.noise / 2.0).sqrt();
        (if on {
            (s * sc + los) * car
        } else {
            C32::default()
        }) + self.rng.cnoise(sg)
    }
    pub fn take(&mut self, sec: f64) -> Vec<C32> {
        (0..(sec * self.fs) as usize)
            .map(|_| self.sample())
            .collect()
    }
}

pub fn generator() -> Box<dyn Generator> {
    let mut c = FadingChan::new(RATE, 5.0, 3.0, 300.0, 0.0, 1e-3);
    Box::new(FnGen {
        id: ID,
        f: move || c.sample(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    #[test]
    fn rayleigh_against_theory() {
        for fd in [5.0, 50.0] {
            let x = FadingChan::new(RATE, fd, 0.0, 800.0, 3.0, 1e-4).take(65.0);
            let o = run(receiver().as_mut(), &x, 4096);
            let lcr = fact_num(&o, "fade rate at -10 dB");
            assert!(
                (lcr - 0.717 * fd).abs() < 0.3 * 0.717 * fd,
                "fd {fd}: lcr {lcr}"
            );
            let afd = fact_num(&o, "average fade length at -10 dB") / 1000.0;
            assert!(
                (afd - 0.1328 / fd).abs() < 0.35 * 0.1328 / fd,
                "fd {fd}: afd {afd}"
            );
            let dopp = fact_num(&o, "Doppler spread");
            let want = fd / 2f64.sqrt();
            assert!((dopp - want).abs() < 0.3 * want, "fd {fd}: dopp {dopp}");
            let k = fact(&o, "Rician K-factor");
            assert!(k.starts_with("0 (Rayleigh") || k.starts_with('-'), "{k}");
            let s4 = fact_num(&o, "scintillation index S4");
            assert!((s4 - 1.0).abs() < 0.12, "S4 {s4}");
        }
    }

    #[test]
    fn rician_k_and_clean() {
        for kdb in [10.0, 3.0] {
            let k = 10f64.powf(kdb / 10.0);
            // carrier to noise 40 dB in 1 kHz
            let x = FadingChan::new(RATE, 8.0, k, -1700.0, 2.0, 1e-4 * RATE / 1000.0).take(50.0);
            let o = run(receiver().as_mut(), &x, 4096);
            let rd = fact_num(&o, "Rician K-factor");
            assert!((rd - kdb).abs() < 2.0, "K {kdb}: {rd}");
        }
        let x = FadingChan::new(RATE, 5.0, 1e6, 400.0, 0.0, 1e-4).take(42.0);
        let o = run(receiver().as_mut(), &x, 4096);
        assert!(fact(&o, "Rician K-factor").starts_with("above 40 dB"));
    }

    #[test]
    fn lost_found_noise_blocks() {
        let mut c = FadingChan::new(RATE, 5.0, 3.0, 0.0, 0.0, 1e-4);
        c.off = Some((20.0, 30.0));
        let x = c.take(45.0);
        let o = run(receiver().as_mut(), &x, 4096);
        let n = o.text.iter().filter(|t| t.text.contains("Carrier")).count();
        assert!(n >= 3, "{:?}", o.text);
        let b = run(receiver().as_mut(), &x, 37);
        assert_eq!(events(&o), events(&b));
        let mut z = vec![C32::default(); (RATE * 40.0) as usize];
        add_noise(&mut z, 0.7, 5);
        assert!(run(receiver().as_mut(), &z, 4096).text.is_empty());
        robustness(receiver(), RATE);
    }
}
