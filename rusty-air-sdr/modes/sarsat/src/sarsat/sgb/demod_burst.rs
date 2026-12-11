// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// 250 bit message = 202 information bits + 48 bit BCH(250,202) (up to 6 errors), bits numbered from 1. Odd bits go through the I
// channel, even bits through the Q channel; each channel bit is 256 chips of a PRN sequence (inverted for a 1), 38 400 chips/s,
// O-QPSK (Q half a chip later). The preamble is 25 channel bits of 0 on both channels. The rotating field (bits 155-202) is only
// identified (bits 155-158).

use super::*;

/// One burst (1 s, O-QPSK with rectangular chips) at `rate`, unit power. `chip_ppm`: chip rate error.
pub fn burst_samples(
    bits: &[u8],
    rate: f64,
    carrier_hz: f64,
    self_test: bool,
    chip_ppm: f64,
) -> Vec<Complex32> {
    let pi = prn(false, self_test);
    let pq = prn(true, self_test);
    let chip_rate = CHIP_RATE * (1.0 + chip_ppm * 1e-6);
    let n = (rate * (CHIPS as f64 / CHIP_RATE)).round() as usize + (rate * 0.002) as usize;
    let chip_val = |p: &[u8], pos: f64, parity: usize| -> f64 {
        if pos < 0.0 {
            return 0.0;
        }
        let c = pos as usize;
        if c >= CHIPS {
            return 0.0;
        }
        let sym = c / 256;
        let bit = if sym >= 25 {
            bits.get(2 * (sym - 25) + parity).map_or(0, |b| b & 1)
        } else {
            0
        };
        1.0 - 2.0 * (p[c] ^ bit) as f64
    };
    let w = 2.0 * PI * carrier_hz / rate;
    let mut ph = 0.0f64;
    let amp = std::f64::consts::FRAC_1_SQRT_2;
    (0..n)
        .map(|i| {
            let cp = i as f64 / rate * chip_rate;
            let a = chip_val(&pi, cp, 0);
            let b = chip_val(&pq, cp - 0.5, 1);
            let (s, c) = ph.sin_cos();
            ph += w;
            if ph > PI {
                ph -= 2.0 * PI;
            } else if ph < -PI {
                ph += 2.0 * PI;
            }
            Complex32::new(
                (amp * (a * c - b * s)) as f32,
                (amp * (a * s + b * c)) as f32,
            )
        })
        .collect()
}

/// x holds a burst whose start lies near sample `start` (+- a few samples), at FS. Some when the BCH check passes.
pub fn demod_burst(x: &[Complex32], start: usize, cfo_hz: f64) -> Option<SgbHit> {
    let len = BURST_SAMPLES + 16;
    if start + len > x.len() {
        return None;
    }
    for self_test in [false, true] {
        let pr = &PRNS[self_test as usize];
        let pre = &pr.pre;
        let mut y = vec![Cd::new(0.0, 0.0); len];
        let mut f = cfo_hz;
        let build = |y: &mut Vec<Cd>, st: i64, f: f64| {
            let stp = Cd::from_polar(1.0, -2.0 * PI * f / FS);
            let mut lo = Cd::new(1.0, 0.0);
            for (n, v) in y.iter_mut().enumerate() {
                let idx = st + n as i64;
                *v = if idx >= 0 && (idx as usize) < x.len() {
                    let s = x[idx as usize];
                    Cd::new(s.re as f64, s.im as f64)
                } else {
                    Cd::new(0.0, 0.0)
                } * lo;
                lo *= stp;
                if n & 1023 == 1023 {
                    lo /= lo.norm();
                }
            }
        };
        let mut st = start as i64;
        build(&mut y, st, f);
        const BLK: usize = 80;
        const NB: usize = PRE_SAMPLES / BLK;
        let blocks = |y: &[Cd]| -> Vec<Cd> {
            (0..NB)
                .map(|b| (b * BLK..(b + 1) * BLK).map(|n| y[n] * pre[n].conj()).sum())
                .collect()
        };
        // timing: the shift of -3..+3 samples with the most preamble energy (non-coherent over blocks)
        {
            let mut best = -1.0;
            let mut bs = 0i64;
            for sh in -3i64..=3 {
                let mut e = 0.0;
                for b in (0..NB).step_by(2) {
                    let mut a = Cd::new(0.0, 0.0);
                    for n in b * BLK..(b + 1) * BLK {
                        let k = n as i64 + sh;
                        if k >= 0 && (k as usize) < len {
                            a += y[k as usize] * pre[n].conj();
                        }
                    }
                    e += a.norm();
                }
                if e > best {
                    best = e;
                    bs = sh;
                }
            }
            if bs != 0 {
                st += bs;
                build(&mut y, st, f);
            }
        }
        // carrier: block sums, lags 1, 8, 40 blocks
        for lag in [1usize, 8, 40] {
            let z = blocks(&y);
            let mut acc = Cd::new(0.0, 0.0);
            for b in 0..NB - lag {
                acc += z[b + lag] * z[b].conj();
            }
            let d = acc.arg() / (2.0 * PI * (lag * BLK) as f64 / FS);
            f += d;
            let stp = Cd::from_polar(1.0, -2.0 * PI * d / FS);
            let mut lo = Cd::new(1.0, 0.0);
            for (n, v) in y.iter_mut().enumerate() {
                *v *= lo;
                lo *= stp;
                if n & 1023 == 1023 {
                    lo /= lo.norm();
                }
            }
        }
        let z = blocks(&y);
        let mut phi = z[..24].iter().sum::<Cd>().arg();
        let mut p = vec![Cd::new(0.0, 0.0); len + 1];
        for n in 0..len {
            p[n + 1] = p[n] + y[n];
        }
        let win = |at: f64| -> Cd {
            let i0 = at.round() as i64;
            if i0 < 0 || (i0 as usize + SPS) > len {
                return Cd::new(0.0, 0.0);
            }
            p[i0 as usize + SPS] - p[i0 as usize]
        };
        let (mut pos, mut omega) = (0.0f64, 0.0f64);
        let spc = SPS as f64 / (1.0 + f / 406.05e6);
        let (kp, ki, gt) = (0.1011, 0.00539, 0.1);
        let mut zi = vec![0.0f64; SYMS];
        let mut zq = vec![0.0f64; SYMS];
        let mut pre_ok = 0;
        for j in 0..SYMS {
            let mut a = [Cd::new(0.0, 0.0); 6];
            for k in 0..CHIPS_PER_SYM {
                let c = j * CHIPS_PER_SYM + k;
                let rot = Cd::from_polar(1.0, -(phi + omega * k as f64 / CHIPS_PER_SYM as f64));
                let ai = pos + k as f64 * spc;
                let aq = ai + spc * 0.5;
                let (si, sq) = (pr.i[c], pr.q[c]);
                a[0] += win(ai) * rot * si;
                a[1] += win(ai - 1.0) * rot * si;
                a[2] += win(ai + 1.0) * rot * si;
                a[3] += win(aq) * rot * sq;
                a[4] += win(aq - 1.0) * rot * sq;
                a[5] += win(aq + 1.0) * rot * sq;
            }
            let (vi, vq) = (a[0].re, a[3].im);
            zi[j] = vi;
            zq[j] = vq;
            let (mut di, mut dq) = (vi.signum(), vq.signum());
            if j < SYMS - 125 {
                di = 1.0;
                dq = 1.0;
                if vi > 0.0 && vq > 0.0 {
                    pre_ok += 1;
                }
            }
            let mag = (vi * vi + vq * vq).sqrt() + 1e-30;
            let e = (vq * di - vi * dq) / (mag * 2f64.sqrt());
            phi += omega + kp * e;
            omega += ki * e;
            let early = a[1].re.abs() + a[4].im.abs();
            let late = a[2].re.abs() + a[5].im.abs();
            pos += CHIPS_PER_SYM as f64 * spc + 4.0 * gt * (late - early) / (early + late + 1e-30);
        }
        if pre_ok < 20 {
            continue;
        }
        let mut bits = vec![0u8; MSG_BITS];
        for m in 0..125 {
            bits[2 * m] = (zi[25 + m] < 0.0) as u8;
            bits[2 * m + 1] = (zq[25 + m] < 0.0) as u8;
        }
        let received = bits.clone();
        let Some(fixed) = correct(&mut bits) else {
            continue;
        };
        let Some(mut b) = decode(&bits) else { continue };
        b.corrected = fixed as i32;
        b.rx_hex = bits_hex(&received, 0, MSG_BITS);
        b.fixed_bits = (0..MSG_BITS)
            .filter(|&i| bits[i] != received[i])
            .map(|i| i as i32 + 1)
            .collect();
        let (mut m1, mut m2) = (0.0, 0.0);
        for m in 0..125 {
            let (a, c) = (zi[25 + m].abs(), zq[25 + m].abs());
            m1 += a + c;
            m2 += a * a + c * c;
        }
        m1 /= 250.0;
        m2 /= 250.0;
        let var = (m2 - m1 * m1).max(1e-12 * m1 * m1);
        b.self_test = b.self_test || self_test;
        return Some(SgbHit {
            b,
            cfo_hz: f,
            snr_db: (10.0 * (m1 * m1 / (2.0 * var)).max(1e-6).log10()) as f32,
        });
    }
    None
}

impl Default for SgbDetector {
    fn default() -> Self {
        Self::new()
    }
}

impl SgbDetector {
    pub fn new() -> Self {
        SgbDetector {
            ring: vec![Complex32::default(); RING],
            total: 0,
            last_check: 0,
            fft: None,
            templ: Vec::new(),
            hits: Vec::new(),
            done: Vec::new(),
            candidates: 0,
        }
    }
    pub fn reset(&mut self) {
        self.total = 0;
        self.last_check = 0;
        self.hits.clear();
        self.done.clear();
        self.candidates = 0;
    }
    pub fn take(&mut self) -> Vec<SgbHit> {
        std::mem::take(&mut self.hits)
    }
    pub fn push(&mut self, x: Complex32) {
        self.ring[(self.total % RING as u64) as usize] = x;
        self.total += 1;
        if self.total >= RING as u64 && self.total - self.last_check >= STEP {
            self.last_check = self.total;
            self.check();
        }
    }
    pub(super) fn check(&mut self) {
        if self.fft.is_none() {
            let mut f = FftBox::new(RING);
            for st in [false, true] {
                let pre = &PRNS[st as usize].pre;
                let mut dc = Cd::new(0.0, 0.0);
                for n in 2..PRE_SAMPLES {
                    dc += pre[n] * pre[n - 2].conj();
                }
                dc /= (PRE_SAMPLES - 2) as f64;
                let mut t = vec![Complex32::default(); RING];
                for n in 2..PRE_SAMPLES {
                    let v = pre[n] * pre[n - 2].conj() - dc;
                    t[n] = Complex32::new(v.re as f32, v.im as f32);
                }
                f.forward(&mut t);
                self.templ.push(t);
            }
            self.fft = Some(f);
        }
        let Some(fft) = self.fft.as_mut() else { return };
        let base = self.total - RING as u64;
        let x: Vec<Complex32> = (0..RING)
            .map(|i| self.ring[((base + i as u64) % RING as u64) as usize])
            .collect();
        let mut dr = vec![Complex32::default(); RING];
        for n in 2..RING {
            dr[n] = x[n] * x[n - 2].conj();
        }
        fft.forward(&mut dr);
        for test in 0..2 {
            let mut c: Vec<Complex32> = dr
                .iter()
                .zip(&self.templ[test])
                .map(|(a, b)| a * b.conj())
                .collect();
            fft.inverse(&mut c);
            let valid = RING - PRE_SAMPLES;
            let mut p: Vec<f32> = c[..valid].iter().map(|v| v.norm_sqr()).collect();
            let mean = p.iter().map(|&v| v as f64).sum::<f64>() / valid as f64;
            if !(mean > 1e-12) || !mean.is_finite() {
                continue;
            }
            for _ in 0..3 {
                let (pk, pm) =
                    p.iter().enumerate().fold(
                        (0usize, 0f32),
                        |a, (k, &v)| if v > a.1 { (k, v) } else { a },
                    );
                if (pm as f64) < 22.0 * mean {
                    break;
                }
                for v in &mut p[pk.saturating_sub(2048)..(pk + 2048).min(valid)] {
                    *v = 0.0;
                }
                self.candidates += 1;
                let start_abs = (base + pk as u64) as f64;
                if self.done.iter().any(|d| (d - start_abs).abs() < 40_000.0) {
                    continue;
                }
                if pk + BURST_SAMPLES + 32 > RING {
                    continue; // not complete yet: a later look finds it
                }
                let cfo = (c[pk].im as f64).atan2(c[pk].re as f64) * FS / (4.0 * PI);
                if let Some(h) = demod_burst(&x, pk, cfo) {
                    self.hits.push(h);
                    self.done.push(start_abs);
                    if self.done.len() > 16 {
                        self.done.remove(0);
                    }
                }
            }
        }
    }
}
