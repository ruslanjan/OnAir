// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The generator: a scene of signals in the passband.

use super::*;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum PbKind {
    Carrier,
    Cw,
    Rtty,
    Ssb,
    Wide,
}

/// A test signal: kind, offset Hz, level in dB over the noise in one 94 Hz bin, on from / to s.
#[derive(Clone, Copy)]
pub struct PbSig {
    pub kind: PbKind,
    pub freq: f64,
    pub db: f64,
    pub from: f64,
    pub to: f64,
}

impl PbSig {
    pub fn new(kind: PbKind, freq: f64, db: f64) -> Self {
        PbSig {
            kind,
            freq,
            db,
            from: 0.0,
            to: 1e9,
        }
    }
}

pub(super) const CW_PAT: &str = "-.-. --.- / -.-. --.- / -.. .";

pub(super) fn cw_on(t: f64) -> bool {
    let slot = (t / 0.08) as i64;
    let len = |c: char| match c {
        '.' | ' ' => 2,
        _ => 4,
    };
    let total: i64 = CW_PAT.chars().map(len).sum();
    let mut u = slot % total;
    for c in CW_PAT.chars() {
        let l = len(c);
        if u < l {
            return (c == '.' && u < 1) || (c == '-' && u < 3);
        }
        u -= l;
    }
    false
}

/// Render signals over noise of sigma 1 per quadrature at `fs`.
pub fn scene(sigs: &[PbSig], fs: f64, seconds: f64, seed: u64) -> Vec<C32> {
    let mut rn = Rng::new(seed);
    let mut mt = Rng::new(seed + 7);
    struct Bank {
        z: Vec<C32>,
        w: Vec<C32>,
        amp: f64,
        env: f64,
        env_t: f64,
        cw_e: f64,
    }
    let mut banks: Vec<Bank> = sigs
        .iter()
        .map(|g| {
            let p = 10f64.powf(g.db / 10.0) * (2.0 * 94.0 / 48_000.0);
            let fr: Vec<f64> = match g.kind {
                PbKind::Carrier | PbKind::Cw => vec![0.0],
                PbKind::Rtty => vec![-212.5, 212.5],
                PbKind::Ssb => (0..40)
                    .map(|i| 350.0 + 60.0 * i as f64)
                    .filter(|q| *q < 2700.0)
                    .collect(),
                PbKind::Wide => (0..=128)
                    .map(|i| -5800.0 + 90.0 * i as f64)
                    .filter(|q| *q <= 5800.0)
                    .collect(),
            };
            let amp = (p / if g.kind == PbKind::Rtty {
                1.0
            } else {
                fr.len() as f64
            })
            .sqrt();
            let mut z = Vec::new();
            let mut w = Vec::new();
            for q in &fr {
                let ph = mt.uniform() * std::f64::consts::TAU;
                z.push(C32::new(ph.cos() as f32, ph.sin() as f32));
                let ww = 2.0 * std::f64::consts::PI * (g.freq + q) / fs;
                w.push(C32::new(ww.cos() as f32, ww.sin() as f32));
            }
            Bank {
                z,
                w,
                amp,
                env: 1.0,
                env_t: 0.0,
                cw_e: 0.0,
            }
        })
        .collect();
    let n = (fs * seconds) as usize;
    let mut x = Vec::with_capacity(n);
    for i in 0..n {
        let t = i as f64 / fs;
        let mut v = rn.cnoise(1.0);
        if i & 0x3FFF == 0 {
            for b in banks.iter_mut() {
                for z in b.z.iter_mut() {
                    *z /= z.norm();
                }
            }
        }
        for (s, g) in sigs.iter().enumerate() {
            let b = &mut banks[s];
            if t < g.from || t >= g.to {
                for k in 0..b.z.len() {
                    b.z[k] *= b.w[k];
                }
                continue;
            }
            let e = match g.kind {
                PbKind::Cw => {
                    let on = if cw_on(t - g.from) { 1.0 } else { 0.0 };
                    b.cw_e += 0.2 * (on - b.cw_e);
                    b.cw_e
                }
                PbKind::Ssb => {
                    while t >= b.env_t {
                        let talk = mt.uniform() > 0.25;
                        b.env = if talk {
                            0.15 + 0.85 * mt.uniform()
                        } else {
                            0.0
                        };
                        b.env_t = t + 0.08 + 0.27 * mt.uniform();
                    }
                    b.env
                }
                PbKind::Rtty => {
                    let bit = (t * 45.45) as u64;
                    let mark = (bit.wrapping_mul(2_654_435_761) >> 7) & 1 == 1;
                    for k in 0..b.z.len() {
                        b.z[k] *= b.w[k];
                        if (k == 1) == mark {
                            v += b.z[k] * b.amp as f32;
                        }
                    }
                    continue;
                }
                _ => 1.0,
            };
            let mut a = C32::default();
            for k in 0..b.z.len() {
                b.z[k] *= b.w[k];
                a += b.z[k];
            }
            v += a * (b.amp * e) as f32;
        }
        x.push(v);
    }
    x
}

pub fn generator() -> Box<dyn Generator> {
    let x = scene(
        &[
            PbSig::new(PbKind::Carrier, 10_000.0, 25.0),
            PbSig::new(PbKind::Cw, -6000.0, 25.0),
            PbSig::new(PbKind::Ssb, -3000.0, 40.0),
        ],
        RATE,
        20.0,
        1,
    );
    Box::new(LoopGen::new(ID, x, 0.0, 1))
}
