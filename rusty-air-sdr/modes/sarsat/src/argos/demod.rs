// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The PTT-A2 burst demodulator (port of `demodCore` / `demodUplinkBurst` of `core/src/argos/argos_rx.cpp`).
//!
//! The burst at 32 kHz has its carrier near 0 Hz. Each bit is two half-bit vector sums; the angle between them is +2.2 rad for a 1
//! and -2.2 rad for a 0 whatever the carrier phase. The first bit is where the bare carrier ends and the +-2.2 rad steps begin; the
//! timing and the bit rate are searched for the best fit of both. Where the power gate cannot see the burst, the line detector's
//! start is used and the message length is the one of the 8 whose bits fit best.

use super::proto::{BIT_RATE, MAX_BITS, MIN_BITS, PHASE_DEV_RAD, nearest_a2_length};
use rusty_air_sdr_core::Complex32;

type Cd = num_complex::Complex<f64>;

pub const FS: f64 = 32_000.0;

#[derive(Clone, Debug, Default)]
pub struct DemodResult {
    /// 1 A2 decoded, 2 carrier and modulation but not A2 Manchester.
    pub kind: i32,
    pub carrier_ms: f32,
    pub quality: f32,
    pub bits: Vec<u8>,
}

fn closeness(a: f64) -> f64 {
    (a.abs() - 2.0 * PHASE_DEV_RAD).cos()
}

struct Halves {
    p: Vec<Cd>,
    n: usize,
}

impl Halves {
    fn step(&self, b0: f64, spb: f64) -> Option<f64> {
        let b1 = b0 + spb;
        if b0 < 0.0 || b1 > self.n as f64 {
            return None;
        }
        let i0 = b0.round() as usize;
        let im = (b0 + spb * 0.5).round() as usize;
        let i1 = (b1.round() as usize).min(self.n);
        let h1 = self.p[im] - self.p[i0];
        let h2 = self.p[i1] - self.p[im];
        let c = h1 * h2.conj();
        Some(if h1.norm() * h2.norm() > 1e-18 {
            c.arg()
        } else {
            0.0
        })
    }
}

fn demod_core(x: &[Complex32], hint_start: Option<usize>, force_low: bool) -> (bool, DemodResult) {
    let mut out = DemodResult::default();
    let n = x.len();
    if n < (FS * 0.3) as usize {
        return (false, out);
    }
    let mut p = vec![Cd::new(0.0, 0.0); n + 1];
    for i in 0..n {
        let v = x[i];
        let v = if v.re.is_finite() && v.im.is_finite() {
            Cd::new(v.re as f64, v.im as f64)
        } else {
            Cd::new(0.0, 0.0)
        };
        p[i + 1] = p[i] + v;
    }
    let h = Halves { p, n };
    // the burst's extent from its power: 1 ms windows summed coherently, 4 windows averaged
    const W: usize = 32;
    let env0: Vec<f64> = (0..n / W)
        .map(|k| (h.p[(k + 1) * W] - h.p[k * W]).norm_sqr() / W as f64)
        .collect();
    let env: Vec<f64> = (0..env0.len())
        .map(|k| {
            let lo = k.saturating_sub(1);
            let hi = (k + 2).min(env0.len() - 1);
            env0[lo..=hi].iter().sum::<f64>() / (hi - lo + 1) as f64
        })
        .collect();
    if env.is_empty() {
        return (false, out);
    }
    let mut srt = env.clone();
    srt.sort_by(|a, b| a.total_cmp(b));
    let rf = srt[srt.len() * 7 / 10];
    let floor_p = srt[srt.len() / 20] / 0.37;
    let mut low_snr = false;
    let start: f64;
    let mut end = n as f64;
    if force_low || rf < 4.0 * floor_p {
        let Some(hs) = hint_start else {
            return (false, out);
        };
        low_snr = true;
        start = hs as f64;
    } else {
        let gate = floor_p + 0.3 * (rf - floor_p);
        let mut s0 = 0;
        let mut s1 = env.len();
        while s0 < env.len() && env[s0] < gate {
            s0 += 1;
        }
        while s1 > s0 && env[s1 - 1] < gate {
            s1 -= 1;
        }
        if s1 <= s0 + 10 {
            return (false, out);
        }
        start = (s0 * W) as f64;
        end = (s1 * W) as f64;
    }
    // the carrier section: 2.5 ms sums keep their size while the carrier is bare
    {
        const B: usize = 80;
        let mut a = Vec::new();
        let mut i = start as usize;
        while i + B <= end as usize && i + B <= n {
            a.push((h.p[i + B] - h.p[i]).norm());
            i += B;
        }
        if a.len() >= 24 {
            let mut first = a[2..20].to_vec();
            first.sort_by(|x, y| x.total_cmp(y));
            let r = first[first.len() / 2];
            let mut k = 20;
            while k + 2 < a.len()
                && !(a[k] < 0.65 * r && a[k + 1] < 0.65 * r && a[k + 2] < 0.65 * r)
            {
                k += 1;
            }
            out.carrier_ms = (k as f64 * B as f64 / FS * 1000.0) as f32;
        }
    }
    let mut best_s = -1e9;
    let mut best_t = 0.0;
    let mut best_spb = FS / BIT_RATE;
    for r in [-0.005, -0.0025, 0.0, 0.0025, 0.005] {
        let spb = FS / BIT_RATE * (1.0 + r);
        let lo = (spb * 12.0).max(start + 0.09 * FS);
        let hi = (end - 30.0 * spb).min(start + 0.26 * FS);
        let mut t0 = lo;
        while t0 <= hi {
            let mut sc = 0.0;
            let mut ok = true;
            for k in 0..24 {
                match h.step(t0 + k as f64 * spb, spb) {
                    Some(a) => sc += closeness(a),
                    None => {
                        ok = false;
                        break;
                    }
                }
            }
            for k in 1..=12 {
                if !ok {
                    break;
                }
                match h.step(t0 - k as f64 * spb, spb) {
                    Some(a) => sc -= closeness(a),
                    None => ok = false,
                }
            }
            if ok && sc > best_s {
                best_s = sc;
                best_t = t0;
                best_spb = spb;
            }
            t0 += 1.0;
        }
    }
    if best_s <= -1e8 {
        out.kind = if out.carrier_ms >= 100.0 { 2 } else { 0 };
        return (false, out);
    }
    // the bit rate over the whole message
    {
        let avail = ((end - best_t) / best_spb) as i64 - 1;
        let nb = if low_snr {
            avail.min((MIN_BITS + 32) as i64)
        } else {
            avail
        };
        if nb > 24 {
            let (mut bs, mut bt, mut bp) = (-1e9, best_t, best_spb);
            for ri in -12..=12 {
                let spb = FS / BIT_RATE * (1.0 + 0.0005 * ri as f64);
                for dti in -8..=8 {
                    let dt = dti as f64 * 0.5;
                    let mut sc = 0.0;
                    let mut ok = true;
                    for k in 0..nb {
                        match h.step(best_t + dt + k as f64 * spb, spb) {
                            Some(a) => sc += closeness(a),
                            None => {
                                ok = false;
                                break;
                            }
                        }
                    }
                    if ok && sc > bs {
                        bs = sc;
                        bt = best_t + dt;
                        bp = spb;
                    }
                }
            }
            best_t = bt;
            best_spb = bp;
        }
    }
    if low_snr {
        let mut all = Vec::new();
        let mut cs = Vec::new();
        let mut b0 = best_t;
        while b0 + best_spb <= n as f64 {
            let Some(a) = h.step(b0, best_spb) else { break };
            all.push((a > 0.0) as u8);
            cs.push(closeness(a));
            b0 += best_spb;
        }
        let (mut run, mut best_run, mut q_sum, mut q_best) = (0.0, -1e9, 0.0, 0.0);
        let mut l = 0;
        for (k, &c) in cs.iter().enumerate() {
            run += c - 0.75;
            q_sum += c;
            let cnt = k + 1;
            if (MIN_BITS..=MAX_BITS).contains(&cnt)
                && (cnt - MIN_BITS).is_multiple_of(32)
                && run > best_run
            {
                best_run = run;
                l = cnt;
                q_best = q_sum / cnt as f64;
            }
        }
        if l == 0 || q_best < 0.72 {
            return (false, out);
        }
        all.truncate(l);
        out.kind = 1;
        out.carrier_ms = ((best_t - start) / FS * 1000.0) as f32;
        out.quality = q_best as f32;
        out.bits = all;
        return (true, out);
    }
    let mut bits = Vec::new();
    let mut q = 0.0;
    let mut b0 = best_t;
    while b0 + best_spb <= end + 0.3 * best_spb {
        let Some(a) = h.step(b0, best_spb) else { break };
        bits.push((a > 0.0) as u8);
        q += closeness(a);
        b0 += best_spb;
    }
    out.quality = if bits.is_empty() {
        0.0
    } else {
        (q / bits.len() as f64) as f32
    };
    let carrier_ms = (best_t - start) / FS * 1000.0;
    let l = nearest_a2_length(bits.len(), 3);
    if out.quality >= 0.5 && (120.0..=210.0).contains(&carrier_ms) && l > 0 {
        // the power gate may have ended the burst a bit early: read the last bits past it rather than padding
        while bits.len() < l {
            let Some(a) = h.step(b0, best_spb) else { break };
            bits.push((a > 0.0) as u8);
            b0 += best_spb;
        }
        bits.resize(l, 0);
        out.kind = 1;
        out.carrier_ms = carrier_ms as f32;
        out.bits = bits;
        return (true, out);
    }
    out.kind = if out.carrier_ms >= 100.0 { 2 } else { 0 };
    (false, out)
}

/// Demodulates a burst at FS with its carrier near 0 Hz. `hint_start`: where the line detector saw it start.
pub fn demod_uplink_burst(x: &[Complex32], hint_start: Option<usize>) -> (bool, DemodResult) {
    let (ok, r) = demod_core(x, hint_start, false);
    if ok {
        return (true, r);
    }
    if hint_start.is_some() {
        let (ok2, r2) = demod_core(x, hint_start, true);
        if ok2 {
            return (true, r2);
        }
    }
    (false, r)
}
