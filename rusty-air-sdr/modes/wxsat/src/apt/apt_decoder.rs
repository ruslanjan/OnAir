// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl AptDecoder {
    pub fn new(rate: f64) -> Self {
        let mean = SYNC_PAT.iter().map(|&v| v as f64).sum::<f64>() / SYNC as f64;
        let mut sync_t = [0f32; SYNC];
        for (t, &p) in sync_t.iter_mut().zip(&SYNC_PAT) {
            *t = (p as f64 - mean) as f32;
        }
        let box_n = ((rate / 2400.0).round() as usize).max(1);
        AptDecoder {
            dphase: 2.0 * PI * 2400.0 / rate,
            phase: 0.0,
            take: 0.0,
            ratio: rate / 4160.0,
            ring: vec![Complex32::new(0.0, 0.0); box_n],
            rpos: 0,
            box_sum: Complex32::new(0.0, 0.0),
            env: Vec::new(),
            sync_t,
            last_env: 0.0,
            lock: false,
            misses: 0,
            line_idx: 0,
            consumed: 0,
            expect: 0,
            lines: 0,
            low: 0.0,
            high: 1.0,
            level: 0.0,
            noise_filter: true,
            noise_var: -1.0,
            noise_rob: -1.0,
        }
    }

    pub(super) fn corr(&self, at: usize) -> f32 {
        let s = &self.env[at..at + SYNC];
        let mean = s.iter().map(|&v| v as f64).sum::<f64>() / SYNC as f64;
        let (mut dot, mut e, mut t2) = (0.0, 0.0, 0.0);
        for (i, &v) in s.iter().enumerate() {
            let v = v as f64 - mean;
            dot += v * self.sync_t[i] as f64;
            e += v * v;
            t2 += (self.sync_t[i] as f64).powi(2);
        }
        if e > 0.0 {
            (dot / (e * t2).sqrt()) as f32
        } else {
            0.0
        }
    }

    pub(super) fn emit(&mut self, at: usize, out: &mut Vec<(usize, Vec<u8>)>) {
        let (mut hi, mut lo, mut nh, mut nl) = (0f32, 0f32, 0, 0);
        for i in 0..SYNC {
            let v = self.env[at + i];
            if self.sync_t[i] > 0.0 {
                hi += v;
                nh += 1;
            } else {
                lo += v;
                nl += 1;
            }
        }
        hi /= nh.max(1) as f32;
        lo /= nl.max(1) as f32;
        let a = if self.lines < 4 { 0.5 } else { 0.1 };
        self.low += a * (lo - self.low);
        self.high += a * (hi - self.high);
        let range = (self.high - self.low).max(1e-6);
        let mut line: Vec<f32> = self.env[at..at + LINE].to_vec();
        if self.noise_filter {
            let sp: Vec<f32> = line[SYNC + 8..86 - 8].to_vec();
            let k = sp.len() as f64;
            let s1: f64 = sp.iter().map(|&v| v as f64).sum();
            let s2: f64 = sp.iter().map(|&v| (v as f64) * (v as f64)).sum();
            let var = ((s2 - s1 * s1 / k) / (k - 1.0)).max(0.0);
            self.noise_var = if self.noise_var < 0.0 {
                var
            } else {
                self.noise_var + 0.1 * (var - self.noise_var)
            };
            let med = median(&sp);
            let dv: Vec<f32> = sp.iter().map(|&v| (v - med).abs()).collect();
            let r = 1.4826 * median(&dv) as f64;
            self.noise_rob = if self.noise_rob < 0.0 {
                r * r
            } else {
                self.noise_rob + 0.1 * (r * r - self.noise_rob)
            };
            const R: i32 = 3;
            for seg0 in [86usize, 1126] {
                let lim = (4.0 * self.noise_rob.max(0.0).sqrt()) as f32;
                let mut c = [0f32; 909];
                for i in 0..909i32 {
                    let mut w5 = [0f32; 5];
                    for d in -2..=2 {
                        w5[(d + 2) as usize] = line[seg0 + (i + d).clamp(0, 908) as usize];
                    }
                    w5.sort_by(f32::total_cmp);
                    let v = line[seg0 + i as usize];
                    c[i as usize] = if (v - w5[2]).abs() > lim { w5[2] } else { v };
                }
                line[seg0..seg0 + 909].copy_from_slice(&c);
                let mut f = [0f32; 909];
                for i in 0..909i32 {
                    let (mut a1, mut a2) = (0.0f64, 0.0f64);
                    for d in -R..=R {
                        let v = line[seg0 + (i + d).clamp(0, 908) as usize] as f64;
                        a1 += v;
                        a2 += v * v;
                    }
                    let n = (2 * R + 1) as f64;
                    let mu = a1 / n;
                    let lv = (a2 / n - mu * mu).max(0.0);
                    let g = if lv > 1e-12 {
                        (lv - self.noise_var).max(0.0) / lv
                    } else {
                        0.0
                    };
                    f[i as usize] = (mu + g * (line[seg0 + i as usize] as f64 - mu)) as f32;
                }
                line[seg0..seg0 + 909].copy_from_slice(&f);
            }
        }
        let px: Vec<u8> = line
            .iter()
            .map(|&v| {
                let p = ((v - self.low) / range * 255.0).round();
                if p.is_finite() {
                    p.clamp(0.0, 255.0) as u8
                } else {
                    0
                }
            })
            .collect();
        self.lines += 1;
        out.push((self.line_idx, px));
        self.line_idx += 1;
    }

    pub(super) fn process(&mut self, out: &mut Vec<(usize, Vec<u8>)>) {
        loop {
            if self.lock {
                let base = self.expect - self.consumed;
                if base < 0 {
                    self.expect = self.consumed;
                    continue;
                }
                let base = base as usize;
                if base + LINE + 16 + SYNC > self.env.len() {
                    return;
                }
                let (mut best, mut bv) = (base, -2f32);
                for d in -6i64..=6 {
                    let at = base as i64 + d;
                    if at < 0 {
                        continue;
                    }
                    let c = self.corr(at as usize);
                    if c > bv {
                        bv = c;
                        best = at as usize;
                    }
                }
                if bv < 0.35 {
                    self.misses += 1;
                    if self.misses > 12 {
                        self.lock = false;
                        continue;
                    }
                    best = base;
                } else {
                    self.misses = 0;
                }
                self.emit(best, out);
                self.expect = self.consumed + (best + LINE) as i64;
                let cut = (best + LINE).saturating_sub(8);
                self.env.drain(..cut);
                self.consumed += cut as i64;
            } else {
                if self.env.len() < SEARCH * 2 + SYNC {
                    return;
                }
                let (mut best_at, mut bv) = (None, 0.45f32);
                for at in 0..SEARCH {
                    let c = self.corr(at);
                    if c > bv {
                        bv = c;
                        best_at = Some(at);
                    }
                }
                match best_at {
                    None => {
                        self.env.drain(..LINE);
                        self.consumed += LINE as i64;
                    }
                    Some(at) => {
                        self.lock = true;
                        self.misses = 0;
                        self.expect = self.consumed + at as i64;
                    }
                }
            }
        }
    }

    /// Audio samples (1.0 = full deviation); finished lines into `out`.
    pub fn push(&mut self, x: &[f32], out: &mut Vec<(usize, Vec<u8>)>) {
        for &xi in x {
            let xi = if xi.is_finite() {
                xi.clamp(-10.0, 10.0)
            } else {
                0.0
            };
            let (s, c) = self.phase.sin_cos();
            let m = Complex32::new(xi * c as f32, -xi * s as f32);
            self.phase += self.dphase;
            if self.phase > 2.0 * PI {
                self.phase -= 2.0 * PI;
            }
            self.box_sum += m - self.ring[self.rpos];
            self.ring[self.rpos] = m;
            self.rpos = (self.rpos + 1) % self.ring.len();
            let v = self.box_sum.norm() * 2.0 / self.ring.len() as f32;
            self.level += 0.002 * (v - self.level);
            self.take += 1.0;
            if self.take >= self.ratio {
                self.take -= self.ratio;
                let f = self.take as f32;
                self.env
                    .push(self.last_env + (1.0 - f) * (v - self.last_env));
                if self.env.len() >= SEARCH * 3 {
                    self.process(out);
                }
            }
            self.last_env = v;
        }
    }
}

pub(super) fn median(v: &[f32]) -> f32 {
    let mut s = v.to_vec();
    s.sort_by(f32::total_cmp);
    s.get(s.len() / 2).copied().unwrap_or(0.0)
}
