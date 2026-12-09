// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Demod {
    pub const ALL: [Demod; 8] = [
        Demod::Auto,
        Demod::Ook,
        Demod::Fsk2,
        Demod::Fsk4,
        Demod::Psk2,
        Demod::Psk4,
        Demod::Fm,
        Demod::Am,
    ];
    pub fn name(self) -> &'static str {
        match self {
            Demod::Auto => "Auto",
            Demod::Ook => "OOK/ASK",
            Demod::Fsk2 => "2FSK/GFSK",
            Demod::Fsk4 => "4FSK",
            Demod::Psk2 => "BPSK",
            Demod::Psk4 => "QPSK",
            Demod::Fm => "FM",
            Demod::Am => "AM",
        }
    }
}

/// One signal out of a wide capture: mix `offset_hz` to zero, low-pass to
/// about `bandwidth_hz` and decimate (three moving averages). The new rate
/// is at least 4 times the bandwidth (and at least 40 kHz) when the capture
/// allows it.
pub fn channelise(iq: &[Cf], fs: f64, offset_hz: f64, bandwidth_hz: f64) -> (Vec<Cf>, f64) {
    if iq.is_empty() || !(fs > 0.0) {
        return (Vec::new(), fs);
    }
    let target = (4.0 * bandwidth_hz.max(1.0)).max(40_000.0);
    let d = ((fs / target).floor() as usize).max(1);
    let mut x = crate::util::mix(iq, fs, -offset_hz);
    if d > 1 {
        for _ in 0..3 {
            let mut acc = Complex64::new(0.0, 0.0);
            let mut y = Vec::with_capacity(x.len());
            for i in 0..x.len() {
                acc += c64(x[i]);
                if i >= d {
                    acc -= c64(x[i - d]);
                }
                y.push(Cf::new(
                    (acc.re / d as f64) as f32,
                    (acc.im / d as f64) as f32,
                ));
            }
            x = y;
        }
        x = x.iter().skip(d).step_by(d).copied().collect();
    }
    (x, fs / d as f64)
}

impl Default for BurstParams {
    fn default() -> Self {
        BurstParams {
            min_gap_sec: 0.004,
            min_len_sec: 0.0005,
            threshold: 0.30,
        }
    }
}

pub(crate) fn pctf(v: &[f32], p: f64) -> f32 {
    if v.is_empty() {
        return 0.0;
    }
    let mut v: Vec<f32> = v
        .iter()
        .map(|x| if x.is_finite() { *x } else { 0.0 })
        .collect();
    let k = ((p * (v.len() - 1) as f64) as usize).min(v.len() - 1);
    v.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
    v[k]
}

pub fn find_bursts(iq: &[Cf], fs: f64, p: &BurstParams) -> Vec<Burst> {
    let mut out = Vec::new();
    let n = iq.len();
    if n < 16 || !(fs > 0.0) {
        return out;
    }
    let w = ((fs * 0.0001) as usize).max(1);
    let mut env = vec![0f32; n];
    let mut acc = 0.0f64;
    for i in 0..n {
        acc += iq[i].norm() as f64;
        if i >= w {
            acc -= iq[i - w].norm() as f64;
        }
        env[i] = (acc / (i + 1).min(w) as f64) as f32;
    }
    let step = (n / 200_000).max(1);
    let sub: Vec<f32> = env.iter().step_by(step).copied().collect();
    let noise = pctf(&sub, 0.30);
    let high = pctf(&sub, 0.995);
    if !(high > noise * 1.6) {
        return out; // nothing stands out of the noise
    }
    let thr = noise + p.threshold as f32 * (high - noise);
    let gap = (p.min_gap_sec * fs) as usize;
    let min_len = (p.min_len_sec * fs) as usize;
    let (mut inb, mut st, mut last) = (false, 0usize, 0usize);
    for (i, e) in env.iter().enumerate() {
        if *e >= thr {
            if !inb {
                inb = true;
                st = i;
            }
            last = i;
        } else if inb && i - last > gap {
            inb = false;
            if last + 1 - st >= min_len {
                out.push(Burst {
                    start: if st > w { st - w / 2 } else { st },
                    end: n.min(last + 1 - w / 2),
                });
            }
        }
    }
    if inb && last + 1 - st >= min_len {
        out.push(Burst {
            start: st,
            end: last + 1,
        });
    }
    out
}

impl Soft {
    pub fn two_channels(&self) -> bool {
        !self.b.is_empty()
    }
}

fn midrange(v: &[f32]) -> f32 {
    if v.is_empty() {
        return 0.0;
    }
    0.5 * (pctf(v, 0.05) + pctf(v, 0.95))
}

fn rot(x: Cf, ph: f64) -> Cf {
    let r = Complex64::from_polar(1.0, ph);
    let z = c64(x) * r;
    Cf::new(z.re as f32, z.im as f32)
}

pub fn demodulate(x: &[Cf], d: Demod, fs: f64) -> Soft {
    let mut s = Soft::default();
    let n = x.len();
    if n < 4 {
        return s;
    }
    match d {
        Demod::Ook | Demod::Am | Demod::Auto => {
            s.a = x.iter().map(|v| v.norm()).collect();
            if d == Demod::Am {
                let m = s.a.iter().map(|v| *v as f64).sum::<f64>() / n as f64;
                for v in s.a.iter_mut() {
                    *v -= m as f32;
                }
            }
        }
        Demod::Fm | Demod::Fsk2 | Demod::Fsk4 => {
            // the mean frequency out, then a low-pass sized from the deviation
            let mut y = x.to_vec();
            if d != Demod::Fm {
                let mut acc = Complex64::new(0.0, 0.0);
                for i in 1..n {
                    acc += c64(x[i]) * c64(x[i - 1]).conj();
                }
                let w0 = acc.arg();
                for (i, v) in y.iter_mut().enumerate() {
                    *v = rot(x[i], -w0 * i as f64);
                }
                let z: Vec<f32> = (4..n)
                    .map(|i| ((y[i] * y[i - 4].conj()).arg() as f64 * fs / (2.0 * PI * 4.0)) as f32)
                    .collect();
                let dev = (0.5 * (pctf(&z, 0.95) - pctf(&z, 0.05)) as f64).max(300.0);
                let m = ((0.443 * fs / (3.0 * dev)).round() as i64).clamp(1, 64) as usize;
                if m > 1 {
                    let h = m / 2;
                    let mut sum = Complex64::new(0.0, 0.0);
                    for t in 0..m {
                        sum += c64(y[if t > h { (t - h).min(n - 1) } else { 0 }]);
                    }
                    let mut f = Vec::with_capacity(n);
                    for i in 0..n {
                        f.push(Cf::new(
                            (sum.re / m as f64) as f32,
                            (sum.im / m as f64) as f32,
                        ));
                        let add = i + m - h;
                        let sub = i.saturating_sub(h);
                        sum += c64(y[add.min(n - 1)]) - c64(y[sub]);
                    }
                    y = f;
                }
            }
            let mut f = vec![0f32; n];
            for i in 1..n {
                f[i] = ((y[i] * y[i - 1].conj()).arg() as f64 * fs / (2.0 * PI)) as f32;
            }
            f[0] = f[1];
            let mid = midrange(&f);
            for v in f.iter_mut() {
                *v -= mid;
            }
            s.a = (0..n)
                .map(|i| {
                    let p0 = f[i.saturating_sub(1)];
                    let p2 = f[(i + 1).min(n - 1)];
                    0.25 * p0 + 0.5 * f[i] + 0.25 * p2
                })
                .collect();
        }
        Demod::Psk2 | Demod::Psk4 => {
            let m = if d == Demod::Psk2 { 2 } else { 4 };
            let powm = |z: Complex64| {
                let mut p = Complex64::new(1.0, 0.0);
                for _ in 0..m {
                    p *= z;
                }
                p
            };
            // the carrier from the m-th power: the modulation vanishes, the offset stays
            let mut acc = Complex64::new(0.0, 0.0);
            for i in 1..n {
                let a = powm(c64(x[i]));
                let b = powm(c64(x[i - 1]));
                let (na, nb) = (a.norm(), b.norm());
                if na > 0.0 && nb > 0.0 {
                    acc += (a / na) * (b / nb).conj();
                }
            }
            let w = acc.arg() / m as f64;
            let z: Vec<Cf> = (0..n).map(|i| rot(x[i], -w * i as f64)).collect();
            let mut sum = Complex64::new(0.0, 0.0);
            for v in &z {
                sum += powm(c64(*v)) / (v.norm() as f64 + 1e-9);
            }
            let mut ph = sum.arg() / m as f64;
            if m == 4 {
                ph -= PI / 4.0; // the four points on the diagonals: I and Q are separate bits
            }
            let mut freq = 0.0;
            let alpha = 0.03;
            let beta = alpha * alpha / 4.0;
            s.a = vec![0.0; n];
            if m == 4 {
                s.b = vec![0.0; n];
            }
            for i in 0..n {
                let r = rot(z[i], -ph);
                let (re, im) = (r.re as f64, r.im as f64);
                s.a[i] = re as f32;
                if m == 4 {
                    s.b[i] = im as f32;
                }
                let mag2 = re * re + im * im + 1e-12;
                let sg = |v: f64| if v > 0.0 { 1.0 } else { -1.0 };
                let mut err = if m == 2 {
                    re * im / mag2
                } else {
                    (sg(re) * im - sg(im) * re) / mag2.sqrt()
                };
                if !err.is_finite() {
                    err = 0.0;
                }
                let err = err.clamp(-1.0, 1.0);
                freq += beta * err;
                ph += freq + alpha * err;
            }
        }
    }
    s
}
