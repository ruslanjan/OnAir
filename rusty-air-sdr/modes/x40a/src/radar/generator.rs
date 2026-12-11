// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The generator: radar pulse trains with a rotating antenna.

use super::*;

/// A pulse train plan.
#[derive(Clone)]
pub struct RadarPlan {
    pub pri: Vec<f64>,
    pub jitter: f64,
    pub pw: f64,
    pub offset_hz: f64,
    pub scan_sec: f64,
    pub lobe_sec: f64,
    pub side_db: f64,
    pub noise_sigma: f64,
    pub snr_db: f64,
}

impl Default for RadarPlan {
    fn default() -> Self {
        RadarPlan {
            pri: vec![1e-3],
            jitter: 0.0,
            pw: 1e-6,
            offset_hz: 0.0,
            scan_sec: 0.0,
            lobe_sec: 0.012,
            side_db: -40.0,
            noise_sigma: 1.0,
            snr_db: 25.0,
        }
    }
}

/// Streams a pulse train with noise.
pub struct RadarGen {
    pub(super) plan: RadarPlan,
    pub(super) fs: f64,
    pub(super) i: u64,
    pub(super) next_t: f64,
    pub(super) k: usize,
    pub(super) cur: Option<(f64, f64)>,
    pub(super) rng: Rng,
    pub(super) jr: Rng,
}

impl RadarGen {
    pub fn new(plan: RadarPlan, fs: f64, seed: u64) -> Self {
        RadarGen {
            plan,
            fs,
            i: 0,
            next_t: 0.05,
            k: 0,
            cur: None,
            rng: Rng::new(seed),
            jr: Rng::new(seed + 100),
        }
    }
    pub fn sample(&mut self) -> C32 {
        let t = self.i as f64 / self.fs;
        self.i += 1;
        let p = &self.plan;
        if t >= self.next_t {
            let a0 = p.noise_sigma * 10f64.powf(p.snr_db / 20.0);
            let mut amp = a0;
            if p.scan_sec > 0.0 {
                let ph = self.next_t % p.scan_sec - p.scan_sec / 2.0;
                amp = a0
                    * (10f64.powf(p.side_db / 20.0))
                        .max((-0.5 * ph * ph / (p.lobe_sec * p.lobe_sec)).exp());
            }
            self.cur = Some((self.next_t, amp));
            let pri = p.pri[self.k % p.pri.len()];
            self.k += 1;
            self.next_t += pri * (1.0 + p.jitter * self.jr.gauss() * 0.5);
        }
        let mut v = self.rng.cnoise(p.noise_sigma);
        if let Some((t0, amp)) = self.cur {
            let tt = t - t0;
            if tt > p.pw + 2.0 / self.fs {
                self.cur = None;
            } else if tt >= 0.0 {
                let edge = (tt.min(p.pw - tt) * self.fs / 1.5).min(1.0);
                let g = (0.5 + edge).clamp(0.0, 1.0);
                let ph = 2.0 * PI * p.offset_hz * tt;
                v += C32::new((amp * g * ph.cos()) as f32, (amp * g * ph.sin()) as f32);
            }
        }
        v
    }
}

pub fn generator() -> Box<dyn Generator> {
    let plan = RadarPlan {
        pri: vec![1.1e-3],
        pw: 3e-6,
        offset_hz: 150e3,
        scan_sec: 2.4,
        lobe_sec: 0.02,
        noise_sigma: 0.05,
        ..RadarPlan::default()
    };
    let mut g = RadarGen::new(plan, RATE, 4);
    Box::new(FnGen {
        id: ID,
        f: move || g.sample(),
    })
}
