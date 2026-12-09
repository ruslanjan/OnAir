// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl PulseTimer {
    pub fn new(rate: f64) -> PulseTimer {
        let r = |x: f64| (x * rate).round().max(0.0) as usize;
        let w = r(10e-6).max(2);
        let mut p = PulseTimer {
            rate,
            thr_db: 12.0,
            w,
            b: r(1e-3).max(16),
            hold: r(100e-6).max(2),
            pre: (w + r(20e-6)).max(4),
            max_len: r(5e-3).max(64),
            win: Vec::new(),
            wpos: 0,
            wsum: 0.0,
            block_sum: 0.0,
            block_n: 0,
            since_median: 0,
            blocks: VecDeque::new(),
            floor_lin: 0.0,
            floor_ok: false,
            n: 0,
            too_long: 0,
            hist: VecDeque::new(),
            active: false,
            ev: Vec::new(),
            ev_start: 0,
            below: 0,
        };
        p.reset();
        p
    }
    pub fn reset(&mut self) {
        self.win = vec![0.0; self.w];
        self.wpos = 0;
        self.wsum = 0.0;
        self.block_sum = 0.0;
        self.block_n = 0;
        self.since_median = 0;
        self.blocks.clear();
        self.floor_lin = 0.0;
        self.floor_ok = false;
        self.n = 0;
        self.too_long = 0;
        self.hist.clear();
        self.active = false;
        self.ev.clear();
        self.ev_start = 0;
        self.below = 0;
    }
    pub fn set_threshold_db(&mut self, db: f64) {
        self.thr_db = db;
    }
    pub fn threshold_db(&self) -> f64 {
        self.thr_db
    }
    pub fn floor_db(&self) -> f64 {
        if self.floor_ok && self.floor_lin > 0.0 {
            10.0 * self.floor_lin.log10()
        } else {
            -200.0
        }
    }
    pub fn floor_valid(&self) -> bool {
        self.floor_ok
    }
    pub fn samples(&self) -> u64 {
        self.n
    }
    pub fn too_long(&self) -> u64 {
        self.too_long
    }

    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<Pulse>) {
        if self.rate <= 0.0 {
            return;
        }
        let on = 10f64.powf(self.thr_db / 10.0);
        let off = on * 0.5;
        for &v in x {
            let v = crate::util::clean(v);
            let p = v.norm_sqr();
            self.wsum += (p - self.win[self.wpos]) as f64;
            self.win[self.wpos] = p;
            self.wpos = (self.wpos + 1) % self.w;
            let ps = (self.wsum / self.w as f64).max(0.0);
            self.block_sum += p as f64;
            self.block_n += 1;
            if self.block_n >= self.b {
                self.blocks
                    .push_back((self.block_sum / self.b as f64) as f32);
                self.block_sum = 0.0;
                self.block_n = 0;
                if self.blocks.len() > 2000 {
                    self.blocks.pop_front();
                }
                self.since_median += 1;
                if self.since_median >= 100 || (!self.floor_ok && self.blocks.len() >= 300) {
                    self.since_median = 0;
                    let m = crate::util::median_f32(self.blocks.make_contiguous());
                    self.floor_lin = (m as f64).max(1e-12);
                    self.floor_ok = self.blocks.len() >= 300;
                    self.wsum = self.win.iter().map(|&f| f as f64).sum();
                }
            }
            if self.active {
                self.ev.push(v);
                if ps < off * self.floor_lin {
                    self.below += 1;
                    if self.below >= self.hold {
                        self.finish(out);
                        self.active = false;
                    }
                } else {
                    self.below = 0;
                }
                if self.active && self.ev.len() > self.max_len + self.pre + self.hold {
                    self.too_long += 1;
                    self.active = false;
                    self.ev.clear();
                }
            } else if self.floor_ok && ps > on * self.floor_lin {
                self.active = true;
                self.below = 0;
                self.ev.clear();
                self.ev.extend(self.hist.iter().copied());
                self.ev.push(v);
                self.ev_start = self.n - self.hist.len() as u64;
            }
            if !self.active {
                self.hist.push_back(v);
                if self.hist.len() > self.pre {
                    self.hist.pop_front();
                }
            } else if !self.hist.is_empty() {
                self.hist.clear();
            }
            self.n += 1;
        }
    }

    pub(super) fn finish(&mut self, out: &mut Vec<Pulse>) {
        let m = self.ev.len();
        if m < 4 {
            self.ev.clear();
            return;
        }
        let ev = &self.ev;
        let a: Vec<f64> = (0..m)
            .map(|k| {
                let mut s = ev[k].norm_sqr() as f64;
                let mut c = 1.0;
                if k > 0 {
                    s += ev[k - 1].norm_sqr() as f64;
                    c += 1.0;
                }
                if k + 1 < m {
                    s += ev[k + 1].norm_sqr() as f64;
                    c += 1.0;
                }
                (s / c).sqrt()
            })
            .collect();
        let mut kp = 0;
        for k in 1..m {
            if a[k] > a[kp] {
                kp = k;
            }
        }
        let ap = a[kp];
        // last crossing of level before the peak, interpolated; (position, slope)
        let edge = |level: f64| -> (f64, f64) {
            let mut k = kp;
            while k > 0 && a[k - 1] >= level {
                k -= 1;
            }
            if k == 0 {
                return (0.0, 0.0);
            }
            let d = a[k] - a[k - 1];
            let frac = if d > 0.0 { (level - a[k - 1]) / d } else { 0.5 };
            ((k - 1) as f64 + frac, d)
        };
        let (e50, slope) = edge(0.5 * ap);
        let (e10, _) = edge(0.1 * ap);
        let (e90, _) = edge(0.9 * ap);
        let (mut lo, mut hi) = (kp, kp);
        while lo > 0 && a[lo - 1] >= 0.5 * ap {
            lo -= 1;
        }
        while hi + 1 < m && a[hi + 1] >= 0.5 * ap {
            hi += 1;
        }
        let mut f = Cd::new(0.0, 0.0);
        for k in lo..hi {
            if k + 1 < m {
                let x1 = Cd::new(ev[k + 1].re as f64, ev[k + 1].im as f64);
                let x0 = Cd::new(ev[k].re as f64, ev[k].im as f64);
                f += x1 * x0.conj();
            }
        }
        let sa = (self.floor_lin.max(1e-30) / 2.0).sqrt() / 1.5f64.sqrt();
        let sl = slope.abs().max(1e-12);
        out.push(Pulse {
            sample_s: (self.ev_start as f64 + e50) / self.rate,
            sigma_s: (sa / sl).clamp(0.02, 5.0) / self.rate,
            peak_db: (10.0 * ((ap * ap).max(1e-30) / self.floor_lin.max(1e-30)).log10()) as f32,
            amp: ap as f32,
            width_us: ((hi - lo + 1) as f64 / self.rate * 1e6) as f32,
            rise_us: ((e90 - e10).max(0.0) / self.rate * 1e6) as f32,
            freq_hz: (f.arg() * self.rate / (2.0 * PI)) as f32,
        });
        self.ev.clear();
    }
}

// ---------------------------------------------------------------------------------------------- common view
/// A reference transmitter that every station receives (a VLF / LF MSK station).
#[derive(Clone, Debug, Default)]
pub struct RefTx {
    pub id: i32,
    pub name: String,
    pub freq_hz: f64,
    pub baud: f64,
    pub lat: f64,
    pub lon: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct RefObs {
    pub ref_id: i32,
    /// A symbol boundary, sample time (the one nearest the middle of the block).
    pub sample_s: f64,
    pub sigma_s: f64,
    pub snr_db: f32,
    pub freq_err_hz: f64,
}

/// MSK symbol timing from the two spectral lines of the squared signal (+-baud/2), refined decision-directed.
/// One observation per block.
#[derive(Clone, Debug, Default)]
pub struct MskRefTimer {
    pub(super) rate: f64,
    pub(super) off: f64,
    pub(super) baud: f64,
    pub(super) block_s: f64,
    pub(super) id: i32,
    pub(super) d: usize,
    pub(super) sub_n: usize,
    pub(super) subs_per_block: usize,
    pub(super) ph: f64,
    pub(super) dph: f64,
    pub(super) acc: Cd,
    pub(super) acc_n: usize,
    pub(super) n_dec: u64,
    pub(super) fs2: f64,
    pub(super) ap: Cd,
    pub(super) am: Cd,
    pub(super) pz: f64,
    pub(super) sub_fill: usize,
    pub(super) sub_d: Vec<Cd>,
    pub(super) sub_p: Vec<Cd>,
    pub(super) sub_t: Vec<f64>,
    pub(super) yb: Vec<Cd>,
    pub(super) tb: Vec<f64>,
    pub(super) hist: VecDeque<f64>,
    pub(super) eps: f64,
    pub(super) n_obs: i32,
    pub(super) n_blocks: i32,
    pub(super) f_err: f64,
    pub(super) locked: bool,
    pub(super) last_sigma: f64,
    pub(super) last_snr: f32,
}
