// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The generator: analogue and digital STL links.

use super::*;

// ---- generator: an FM link, composite stereo or mono, 75 us pre-emphasis ----

#[derive(Clone, Copy)]
pub struct Link {
    pub dev: f64,
    pub stereo: bool,
    pub rds: bool,
    pub left: f64,
    pub right: f64,
    pub offset: f64,
    pub cnr_db: f64,
    pub seed: u64,
}

impl Default for Link {
    fn default() -> Self {
        Link {
            dev: 60_000.0,
            stereo: true,
            rds: true,
            left: 0.8,
            right: 0.8,
            offset: 0.0,
            cnr_db: 99.0,
            seed: 1,
        }
    }
}

/// `secs` of the link at `fs`: L a 1 kHz tone, R a 1 kHz tone (amplitudes as given, before pre-emphasis), C/N in 200 kHz.
pub fn link_signal(l: &Link, fs: f64, secs: f64) -> Vec<C32> {
    let tau = 75e-6;
    let w = 2.0 * PI * 1000.0;
    let pre = (1.0 + (w * tau).powi(2)).sqrt();
    let pre_ph = (w * tau).atan();
    let mut r = Rng::new(l.seed);
    let (mut rds_sign, mut next_flip) = (1.0, 0.0);
    let mut m = FmMod::default();
    let mut x: Vec<C32> = (0..(secs * fs) as usize)
        .map(|i| {
            let t = i as f64 / fs;
            let a = pre * (w * t + pre_ph).sin();
            let (lv, rv) = (l.left * a, l.right * a);
            let mut mpx = if l.stereo {
                let tp = 2.0 * PI * 19_000.0 * t;
                l.dev
                    * (0.9 * ((lv + rv) / 2.0 + (lv - rv) / 2.0 * (2.0 * tp).sin())
                        + 0.1 * tp.sin())
            } else {
                l.dev * (lv + rv) / 2.0
            };
            if l.rds {
                if t >= next_flip {
                    rds_sign = if r.bit() == 1 { 1.0 } else { -1.0 };
                    next_flip = t + 1.0 / 1187.5;
                }
                mpx += 2000.0 * rds_sign * (2.0 * PI * 57_000.0 * t).sin();
            }
            m.step(mpx + l.offset, fs)
        })
        .collect();
    if l.cnr_db < 99.0 {
        let p = 10f64.powf(-l.cnr_db / 10.0) * fs / 200_000.0;
        let mut r = Rng::new(l.seed + 100);
        for v in x.iter_mut() {
            *v += r.cnoise((p / 2.0).sqrt());
        }
    }
    x
}

/// Band-limited Gaussian noise of unit power `width` wide over a white floor `over_db` below its density (a digital link).
pub fn digital(fs: f64, secs: f64, width: f64, over_db: f64, seed: u64) -> Vec<C32> {
    let l = 127usize;
    let fc = width / 2.0 / fs;
    let mut h: Vec<f32> = (0..l)
        .map(|i| {
            let m = i as f64 - (l - 1) as f64 / 2.0;
            let s = if m == 0.0 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * m).sin() / (PI * m)
            };
            (s * (0.5 - 0.5 * (2.0 * PI * i as f64 / (l - 1) as f64).cos())) as f32
        })
        .collect();
    let sum: f32 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= sum);
    let n = (secs * fs) as usize;
    let mut r = Rng::new(seed);
    let w: Vec<C32> = (0..n + l).map(|_| r.cnoise(1.0)).collect();
    let mut x: Vec<C32> = (0..n)
        .map(|i| w[i..i + l].iter().zip(&h).map(|(a, b)| *a * *b).sum())
        .collect();
    let p = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / n.max(1) as f64;
    let g = (1.0 / p.max(1e-30)).sqrt() as f32;
    x.iter_mut().for_each(|v| *v *= g);
    let noise_p = fs / width * 10f64.powf(-over_db / 10.0);
    let mut r = Rng::new(seed + 100);
    for v in x.iter_mut() {
        *v += r.cnoise((noise_p / 2.0).sqrt());
    }
    x
}

pub fn generator() -> Box<dyn Generator> {
    let l = Link {
        left: 0.8,
        right: 0.3,
        ..Link::default()
    };
    Box::new(LoopGen::new(ID, link_signal(&l, RATE, 2.0), 0.003, 5))
}
