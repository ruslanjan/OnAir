// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl AtscGen {
    pub fn new(mode: ModeId, rate: f64, ch: Channel) -> Self {
        let fs2 = 2.0 * SYMBOL_RATE;
        let rate = if rate.is_finite() {
            rate.clamp(1e6, fs2)
        } else {
            SYMBOL_RATE
        };
        let mut pulse = vec![0f32; 4 * SHAPE_HALF + 2];
        for (i, v) in pulse.iter_mut().enumerate() {
            let n = i as f64 - 2.0 * SHAPE_HALF as f64;
            let w = (0.5 * PI * n / (2.0 * SHAPE_HALF as f64 + 2.0)).cos();
            *v = (rrc_value(n / fs2) * w * w) as f32;
        }
        let h = SHAPE_HALF as i64;
        let shape = [0usize, 1].map(|p| {
            (0..2 * h + 1)
                .map(|i| pulse[(2 * (h - i) + p as i64 + 2 * h) as usize])
                .collect::<Vec<f32>>()
        });
        let fc = (0.46 * rate / fs2).min(0.46);
        let mut sinc = vec![0f32; RS_PH * 2 * RS_J];
        for p in 0..RS_PH {
            let mu = p as f64 / RS_PH as f64;
            let mut sum = 0.0;
            let row = &mut sinc[p * 2 * RS_J..(p + 1) * 2 * RS_J];
            for (jj, r) in row.iter_mut().enumerate() {
                let x = jj as f64 - (RS_J as f64 - 1.0) - mu;
                let s = if x == 0.0 {
                    2.0 * fc
                } else {
                    (2.0 * PI * fc * x).sin() / (PI * x)
                };
                let w = 0.5 + 0.5 * (PI * x / (RS_J as f64 + 0.5)).cos();
                let v = s * w;
                *r = v as f32;
                sum += v;
            }
            for r in row.iter_mut() {
                *r /= sum as f32;
            }
        }
        let max_pre = ch.echoes.iter().map(|e| -e.delay_us).fold(0.0f64, f64::max);
        let pre_s = (max_pre * 1e-6 * fs2).round() as i64;
        let mut paths = vec![(pre_s.max(0) as usize, Complex32::new(1.0, 0.0))];
        for e in &ch.echoes {
            let d = pre_s + (e.delay_us * 1e-6 * fs2).round() as i64;
            let a = 10f64.powf(e.gain_db / 20.0) as f32;
            let ph = e.phase_deg.to_radians() as f32;
            if (0..4000).contains(&d) && a.is_finite() {
                paths.push((d as usize, Complex32::from_polar(a, ph)));
            }
        }
        AtscGen {
            mode,
            rate,
            noise: Noise::new(ch.seed),
            ch,
            ts: AtscTs::new(),
            enc: FieldEncoder::new(),
            fields: 0,
            shape,
            syms: Vec::new(),
            syms_base: 0,
            next_k: 0,
            hi: vec![Complex32::new(0.0, 0.0); RS_J],
            hi_base: -(RS_J as i64),
            echo_hist: vec![Complex32::new(0.0, 0.0); 4096],
            paths,
            cfo_phase: 0.0,
            noise_sigma: -1.0,
            sinc,
            out_pos: 0.0,
            log: None,
        }
    }

    /// Keep a copy of every transport packet sent (for tests).
    pub fn set_log(&mut self, on: bool) {
        self.log = if on { Some(Vec::new()) } else { None };
    }

    /// The packets sent since the last call (with `set_log`).
    pub fn take_log(&mut self) -> Vec<[u8; TS_PACKET]> {
        self.log.as_mut().map(std::mem::take).unwrap_or_default()
    }

    pub fn rate(&self) -> f64 {
        self.rate
    }

    /// One field: its symbols, shaped to 2 samples per symbol, through the channel, into `hi`.
    pub(super) fn make_field(&mut self) {
        let mut ts = vec![0u8; DATA_SEGS * TS_BYTES];
        for p in 0..DATA_SEGS {
            let pk = self.ts.next_packet();
            if let Some(l) = self.log.as_mut() {
                l.push(pk);
            }
            ts[p * TS_BYTES..(p + 1) * TS_BYTES].copy_from_slice(&pk);
        }
        let mut sym = vec![0u8; FIELD_SYMS];
        self.enc.encode(&ts, self.fields & 1 == 1, &mut sym);
        self.fields += 1;
        // the symbols, signed by (-j)^m: real for even m, imaginary for odd m
        let keep = 2 * SHAPE_HALF + 2;
        let used = (self.next_k - self.syms_base) as usize;
        if used > keep {
            let drop = used - keep;
            self.syms.drain(..drop);
            self.syms_base += drop as u64;
        }
        let start = self.syms_base + self.syms.len() as u64;
        for (i, &s) in sym.iter().enumerate() {
            let m = start + i as u64;
            let sign = [1.0f32, -1.0, -1.0, 1.0][(m % 4) as usize];
            self.syms.push((level_of(s) + PILOT) * sign);
        }
        // shaping: X[2k + p] = sum_m c_m r[2 (k - m) + p], real part from even m, imaginary from odd m
        let end = self.syms_base + self.syms.len() as u64;
        let h = SHAPE_HALF as u64;
        let mut x = Vec::with_capacity(2 * FIELD_SYMS);
        let n = 2 * SHAPE_HALF + 1;
        while self.next_k + h < end {
            let k = self.next_k;
            if k < h + self.syms_base {
                // the very start: no symbols before the first
                self.next_k += 1;
                x.push(Complex32::new(0.0, 0.0));
                x.push(Complex32::new(0.0, 0.0));
                continue;
            }
            let c = &self.syms[(k - h - self.syms_base) as usize..][..n];
            for p in 0..2 {
                let w = &self.shape[p];
                let mut acc = [0f32; 2];
                for (i, (cv, wv)) in c.iter().zip(w.iter()).enumerate() {
                    acc[i & 1] += cv * wv;
                }
                // the symbols at even i have the parity of k - h
                let (even, odd) = if (k - h) & 1 == 0 {
                    (acc[0], acc[1])
                } else {
                    (acc[1], acc[0])
                };
                x.push(Complex32::new(even, odd));
            }
            self.next_k += 1;
        }
        self.channel(x);
    }

    pub(super) fn channel(&mut self, x: Vec<Complex32>) {
        let fs2 = 2.0 * SYMBOL_RATE;
        let n = x.len();
        let mut y = if self.paths.len() == 1 && self.paths[0].0 == 0 {
            x
        } else {
            let hl = self.echo_hist.len();
            let mut ext = std::mem::take(&mut self.echo_hist);
            ext.extend_from_slice(&x);
            let mut y = vec![Complex32::new(0.0, 0.0); n];
            for (i, v) in y.iter_mut().enumerate() {
                let p = i + hl;
                for &(d, g) in &self.paths {
                    *v += ext[p - d] * g;
                }
            }
            self.echo_hist = ext[ext.len() - hl..].to_vec();
            y
        };
        if self.ch.cfo_hz != 0.0 {
            let dph = 2.0 * PI * self.ch.cfo_hz / fs2;
            for v in y.iter_mut() {
                *v *= Complex32::from_polar(1.0, self.cfo_phase as f32);
                self.cfo_phase = (self.cfo_phase + dph) % (2.0 * PI);
            }
        }
        if self.ch.snr_db < 90.0 {
            if self.noise_sigma < 0.0 {
                let pw = y.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / n.max(1) as f64;
                let pdata = pw * 21.0 / (21.0 + (PILOT * PILOT) as f64);
                let n0 = pdata / 10f64.powf(self.ch.snr_db / 10.0) / (SYMBOL_RATE / 2.0);
                self.noise_sigma = (n0 * fs2 / 2.0).sqrt();
            }
            let s = self.noise_sigma;
            for v in y.iter_mut() {
                *v += Complex32::new(
                    (self.noise.gauss() * s) as f32,
                    (self.noise.gauss() * s) as f32,
                );
            }
        }
        self.hi.extend(y);
    }
}
