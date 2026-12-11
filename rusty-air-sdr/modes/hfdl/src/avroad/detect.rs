// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OFDM systems by their cyclic prefix (LDACS, AeroMACS, C-V2X): the last Ncp samples of each symbol repeat Nfft samples
//! earlier. The metric folded over one symbol period peaks once when the numerology fits; its phase gives the carrier offset.
//! The envelope folded over the frame period tells bursts from a continuous signal. Structure only: nothing is decoded.

use super::{Dec, Facts, Sink};
use crate::util::{Noise, db};
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

/// The numerology of a system.
#[derive(Clone, Copy, Debug)]
pub struct Numerology {
    pub name: &'static str,
    pub rate: f64,
    pub nfft: usize,
    pub ncp: usize,
    pub frame_sec: f64,
}

pub const LDACS: Numerology = Numerology {
    name: "LDACS",
    rate: 625_000.0,
    nfft: 64,
    ncp: 11,
    frame_sec: 240e-3,
};
pub const AEROMACS: Numerology = Numerology {
    name: "AeroMACS",
    rate: 5_600_000.0,
    nfft: 512,
    ncp: 64,
    frame_sec: 5e-3,
};
pub const CV2X: Numerology = Numerology {
    name: "C-V2X",
    rate: 15_360_000.0,
    nfft: 1024,
    ncp: 72,
    frame_sec: 1e-3,
};

const ENV_BINS: usize = 200;
const ENV_SUB: u32 = 64;
const DETECT: f32 = 2.2;
const MIN_CORR: f32 = 0.05;

pub struct OfdmDetect {
    nu: Numerology,
    cv2x: bool,
    sym: usize,
    line: Vec<Complex32>,
    w: usize,
    sum: Complex32,
    sp: f32,
    n: i64,
    fold: Vec<f32>,
    fold_pw: Vec<f32>,
    fold_c: Vec<Complex32>,
    fold_n: i64,
    fold_p: f32,
    env: Vec<f32>,
    env_acc: f32,
    env_sub: u32,
    env_n: u64,
    env_count: u64,
    last_hit: i64,
    detected: bool,
    corr: f32,
    cfo: f64,
    peak_bin: usize,
    hits: u64,
    frame: String,
}

impl OfdmDetect {
    pub fn new(nu: Numerology) -> OfdmDetect {
        let sym = nu.nfft + nu.ncp;
        OfdmDetect {
            nu,
            cv2x: nu.name == "C-V2X",
            sym,
            line: vec![Complex32::default(); nu.nfft + nu.ncp + 2],
            w: 0,
            sum: Complex32::default(),
            sp: 0.0,
            n: 0,
            fold: vec![0.0; sym],
            fold_pw: vec![0.0; sym],
            fold_c: vec![Complex32::default(); sym],
            fold_n: 0,
            fold_p: 0.0,
            env: vec![0.0; ENV_BINS],
            env_acc: 0.0,
            env_sub: 0,
            env_n: 0,
            env_count: 0,
            last_hit: 0,
            detected: false,
            corr: 0.0,
            cfo: 0.0,
            peak_bin: 0,
            hits: 0,
            frame: String::new(),
        }
    }

    fn evaluate(&mut self, s: &mut Sink) {
        let sym = self.sym;
        let ncp = self.nu.ncp as i64;
        let (mut peak, mut at) = (0.0f32, 0usize);
        for (i, &v) in self.fold.iter().enumerate() {
            if v > peak {
                peak = v;
                at = i;
            }
        }
        let (mut others, mut no) = (0.0f32, 0);
        for i in 0..sym {
            let d = (i as i64 - at as i64).abs();
            if d > ncp && d < sym as i64 - ncp {
                others += self.fold[i];
                no += 1;
            }
        }
        others /= no.max(1) as f32;
        let ratio = peak / others.max(1e-12);
        let was = self.detected;
        self.corr = peak * sym as f32 / self.fold_p.max(1e-9);
        let alive = self.fold_p / self.fold_n.max(1) as f32 > 1e-7; // silence: the running sums hold only rounding noise
        let pmin = self.fold_pw.iter().copied().fold(f32::MAX, f32::min);
        let psum: f32 = self.fold_pw.iter().sum();
        // less than a few symbols of signal in this window (an edge of a burst) folds unevenly and proves nothing
        let even = pmin > 0.3 * psum / sym as f32;
        let hit = alive && even && ratio > DETECT && self.corr > MIN_CORR;
        if hit {
            self.last_hit = self.n;
        }
        self.detected = hit || (was && self.n - self.last_hit < (self.nu.rate * 2.0) as i64);
        if hit {
            self.peak_bin = at;
            self.hits += 1;
            self.cfo =
                self.fold_c[at].arg() as f64 / (2.0 * PI * self.nu.nfft as f64 / self.nu.rate);
            s.good(db(ratio as f64), self.cfo);
            if !was {
                s.row(
                    "Structure",
                    self.nu.name,
                    &format!(
                        "OFDM symbol {:.1} us, prefix {:.1} us, {:.0} samples/s",
                        sym as f64 / self.nu.rate * 1e6,
                        self.nu.ncp as f64 / self.nu.rate * 1e6,
                        self.nu.rate
                    ),
                    db(ratio as f64),
                    None,
                );
            }
        } else if alive && ratio > 1.3 {
            s.energy();
        }
        // the envelope folded over the frame period
        let emax = self.env.iter().copied().fold(0.0f32, f32::max);
        let esum: f32 = self.env.iter().sum();
        self.frame.clear();
        if self.env_n > 2000 && esum > 0.0 {
            let mean = esum / ENV_BINS as f32;
            let on = self.env.iter().filter(|&&e| e > mean * 0.5).count();
            let ms = self.nu.frame_sec * 1e3;
            self.frame = if emax > 1.6 * mean && on < ENV_BINS * 8 / 10 {
                format!(
                    "bursts: on for {:.0}% of each {ms:.1} ms frame",
                    100.0 * on as f64 / ENV_BINS as f64
                )
            } else {
                format!("continuous over each {ms:.1} ms frame")
            };
        }
        self.fold.fill(0.0);
        self.fold_pw.fill(0.0);
        self.fold_c.fill(Complex32::default());
        self.fold_n = 0;
        self.fold_p = 0.0;
    }
}

impl Dec for OfdmDetect {
    fn feed(&mut self, x: &[Complex32], s: &mut Sink) {
        let (nf, cp) = (self.nu.nfft, self.nu.ncp);
        let l = self.line.len();
        let eval_at = (0.05 * self.nu.rate) as i64;
        for &v in x {
            // x[t] x*[t-N] summed over the last cp samples, updated one sample at a time
            let now = v * self.line[(self.w + l - nf) % l].conj();
            let a = self.line[(self.w + l - cp) % l];
            let old = a * self.line[(self.w + 2 * l - cp - nf) % l].conj();
            self.sum += now - old;
            self.sp += v.norm_sqr() - a.norm_sqr();
            self.line[self.w] = v;
            self.w = (self.w + 1) % l;
            let bin = (self.n % self.sym as i64) as usize;
            self.fold[bin] += self.sum.norm();
            self.fold_c[bin] += self.sum;
            self.fold_p += self.sp.max(0.0);
            self.fold_pw[bin] += v.norm_sqr();
            self.n += 1;
            self.fold_n += 1;
            if self.fold_n == eval_at {
                // the running sums drift with rounding: start them again from the delay line now and then
                self.evaluate(s);
                self.resum();
            }
            self.env_acc += v.norm_sqr();
            self.env_sub += 1;
            if self.env_sub == ENV_SUB {
                let eb =
                    ((self.env_count as f64 * ENV_SUB as f64 / self.nu.rate / self.nu.frame_sec
                        * ENV_BINS as f64) as u64
                        % ENV_BINS as u64) as usize;
                self.env[eb] += self.env_acc;
                self.env_acc = 0.0;
                self.env_sub = 0;
                self.env_count += 1;
                self.env_n += 1;
            }
        }
    }
    fn reset(&mut self) {
        *self = OfdmDetect::new(self.nu);
    }
    fn fill(&self, t: &mut Facts) {
        let r = self.nu.rate;
        t.headline = if self.detected {
            format!(
                "{}: symbol {:.1} us, CP {:.1} us",
                self.nu.name,
                self.sym as f64 / r * 1e6,
                self.nu.ncp as f64 / r * 1e6
            )
        } else {
            format!("searching for {} structure", self.nu.name)
        };
        t.fact(
            "symbol timing",
            format!("sample {} of {}", self.peak_bin, self.sym),
        );
        t.fact("prefix correlation", format!("{:.2}", self.corr));
        t.fact(
            "carrier offset",
            if self.detected {
                format!("{:.0} Hz", self.cfo)
            } else {
                "-".into()
            },
        );
        t.fact(
            "frame structure",
            if self.frame.is_empty() {
                "-".to_owned()
            } else {
                self.frame.clone()
            },
        );
        t.fact(
            "content",
            if self.cv2x {
                "structure only: the safety messages themselves (PSCCH / PSSCH turbo decode) are not read"
            } else {
                "structure only: not decoded"
            },
        );
    }
}

impl OfdmDetect {
    fn resum(&mut self) {
        let (nf, cp, l) = (self.nu.nfft, self.nu.ncp, self.line.len());
        let mut sum = Complex32::default();
        let mut sp = 0.0f32;
        for k in 1..=cp {
            let a = self.line[(self.w + l - k) % l];
            sum += a * self.line[(self.w + 2 * l - k - nf) % l].conj();
            sp += a.norm_sqr();
        }
        self.sum = sum;
        self.sp = sp;
    }
}

/// CP-OFDM with random QPSK at the numerology's rate; bursts when `frame_sec` > 0 (on for `duty` of each frame).
pub fn ofdm_signal(
    nu: &Numerology,
    n: usize,
    frame_sec: f64,
    duty: f64,
    cfo: f64,
    seed: u64,
) -> Vec<Complex32> {
    let mut r = Noise::new(seed);
    let mut x = Vec::with_capacity(n + nu.nfft + nu.ncp);
    let mut sym = vec![Complex32::default(); nu.nfft];
    while x.len() < n {
        // a band-limited sequence has the same CP property as an inverse DFT of the used carriers
        for s in sym.iter_mut() {
            let k = (r.next_u64() >> 62) as f32;
            *s = Complex32::from_polar(1.0, std::f32::consts::PI * (k * 2.0 + 1.0) / 4.0);
        }
        x.extend_from_slice(&sym[nu.nfft - nu.ncp..]);
        x.extend_from_slice(&sym);
    }
    x.truncate(n);
    if frame_sec > 0.0 {
        for (i, v) in x.iter_mut().enumerate() {
            let p = (i as f64 / nu.rate) % frame_sec / frame_sec;
            if p > duty {
                *v = Complex32::default();
            }
        }
    }
    let mut ph = 0.0;
    crate::util::mix(&mut x, cfo, nu.rate, &mut ph);
    x
}
