// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The streaming receiver of the beacon slice.

use super::*;

enum Attempt {
    Wait,
    Found,
    Dropped,
}

/// Streaming receiver of the slice at `offset_hz` (4500 Hz plus a carrier hypothesis). Decisions happen at fixed matched-filter sample counts,
/// so the result does not depend on the block size.
pub struct SliceRx {
    d: usize,
    sps_d: usize,
    h: Vec<f64>,
    c: usize,
    phase: f64,
    dphi: f64,
    xb: Vec<Complex32>,
    xb_base: u64,
    n_in: u64,
    next_m: u64,
    mf: Vec<Complex32>,
    /// Absolute index of mf[0].
    mf_base: u64,
    since: u64,
    gate: u64,
    mf_cap: usize,
    /// Decoded frames: fields, text, info bits, input sample index of the frame start.
    pub ready: VecDeque<(BeaconFields, String, Vec<u8>, u64)>,
}

impl SliceRx {
    pub fn new(rate: f64, offset_hz: f64) -> Self {
        let sps = ((rate / SYM_RATE).round() as usize).max(1);
        let d = (1..=(sps / 16).max(1))
            .rev()
            .find(|d| sps.is_multiple_of(*d))
            .unwrap_or(1);
        let sps_d = sps / d;
        let h = slice_rrc(sps);
        let c = (h.len() - 1) / 2;
        SliceRx {
            d,
            sps_d,
            c,
            h,
            phase: 0.0,
            dphi: 2.0 * PI * offset_hz / rate,
            xb: Vec::new(),
            xb_base: 0,
            n_in: 0,
            next_m: 0,
            mf: Vec::new(),
            mf_base: 0,
            since: 1 << 30,
            gate: (0.25 * rate / d as f64) as u64,
            mf_cap: (SYNC_LEN + 4 * (HEADER_BITS + 8 * MAX_TEXT + 32 + K) + 400) * (sps / d),
            ready: VecDeque::new(),
        }
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        for v in x {
            let v = if v.re.is_finite() && v.im.is_finite() && v.norm_sqr() < 1e12 {
                *v
            } else {
                Complex32::new(0.0, 0.0)
            };
            self.xb
                .push(v * Complex32::new(self.phase.cos() as f32, -self.phase.sin() as f32));
            self.phase += self.dphi;
            if self.phase > 2.0 * PI {
                self.phase -= 2.0 * PI;
            }
            self.n_in += 1;
            while self.next_m * self.d as u64 + (self.c as u64) < self.n_in {
                let n0 = self.next_m as i64 * self.d as i64 - self.c as i64;
                let (mut ar, mut ai) = (0f64, 0f64);
                for (i, t) in self.h.iter().enumerate() {
                    let a = n0 + i as i64;
                    if a < 0 {
                        continue;
                    }
                    if let Some(v) = self.xb.get((a as u64 - self.xb_base) as usize) {
                        ar += f64::from(v.re) * t;
                        ai += f64::from(v.im) * t;
                    }
                }
                self.mf.push(Complex32::new(ar as f32, ai as f32));
                self.next_m += 1;
                self.since += 1;
                // attempts at fixed points of the matched-filter stream
                while self.since >= self.gate {
                    match self.attempt() {
                        Attempt::Wait => self.since = 0,
                        Attempt::Found | Attempt::Dropped => {}
                    }
                }
            }
            let keep = (self.next_m * self.d as u64).saturating_sub(self.c as u64);
            if keep > self.xb_base + 8192 {
                self.xb.drain(..(keep - self.xb_base) as usize);
                self.xb_base = keep;
            }
            if self.mf.len() > self.mf_cap + 8192 {
                let k = self.mf.len() - self.mf_cap;
                self.drop_mf(k);
            }
        }
    }

    fn drop_mf(&mut self, k: usize) {
        let k = k.min(self.mf.len());
        self.mf.drain(..k);
        self.mf_base += k as u64;
    }

    fn attempt(&mut self) -> Attempt {
        let n = self.mf.len();
        let sd = self.sps_d;
        if n < (SYNC_LEN + 4 * (HEADER_BITS + K - 1) + 8) * sd {
            return Attempt::Wait;
        }
        let mf: Vec<Complex64> = self
            .mf
            .iter()
            .map(|v| Complex64::new(f64::from(v.re), f64::from(v.im)))
            .collect();
        let mut e = vec![0f64; n + 1];
        for i in 0..n {
            e[i + 1] = e[i] + mf[i].norm_sqr();
        }
        let last = n - SYNC_LEN * sd;
        let (mut best_metric, mut best_kind, mut best_m) = (-1f64, 0usize, 0usize);
        for kind in 0..2 {
            let w = sync_word(kind == 1);
            let (mut pk, mut pm0) = (-1f64, 0usize);
            for m in 0..=last {
                let mut acc = Complex64::new(0.0, 0.0);
                for (i, wi) in w.iter().enumerate() {
                    acc += mf[m + i * sd] * *wi;
                }
                let a2 = acc.norm_sqr();
                if a2 > pk {
                    pk = a2;
                    pm0 = m;
                }
            }
            let en = (e[pm0 + SYNC_LEN * sd] - e[pm0] + 1e-30).sqrt();
            let metric = pk.sqrt() / en;
            if metric > best_metric {
                best_metric = metric;
                best_kind = kind;
                best_m = pm0;
            }
        }
        let ws = sync_word(best_kind == 1);
        let avail = (n - 1 - best_m) / sd + 1;
        let n_avail = avail.saturating_sub(SYNC_LEN);
        let (mut c1, mut c2) = (Complex64::new(0.0, 0.0), Complex64::new(0.0, 0.0));
        for (i, wi) in ws.iter().enumerate() {
            let v = mf[best_m + i * sd] * *wi;
            if i < SYNC_LEN / 2 {
                c1 += v;
            } else {
                c2 += v;
            }
        }
        let df_est = (c2 * c1.conj()).arg() / (2.0 * PI * ((SYNC_LEN / 2) as f64 / SYM_RATE));
        // Not in the C++ (whose voice receiver hands over a locked carrier): the carrier hypotheses here are 25 Hz apart, and a header-only frame
        // needs the carrier to a fraction of a hertz. The squared symbols (BPSK, so the data drops out) over the frame give it, in two steps.
        let span = (SYNC_LEN + n_avail.min(4 * (HEADER_BITS + K - 1))).min(avail);
        let sq_est = |df0: f64, lag: usize| -> f64 {
            let z: Vec<Complex64> = (0..span)
                .map(|i| {
                    let v = mf[best_m + i * sd]
                        * Complex64::from_polar(1.0, -2.0 * PI * df0 * i as f64 / SYM_RATE);
                    v * v
                })
                .collect();
            let s: Complex64 = (0..span.saturating_sub(lag))
                .map(|i| z[i + lag] * z[i].conj())
                .sum();
            df0 + s.arg() / (2.0 * 2.0 * PI * lag as f64 / SYM_RATE)
        };
        let df_sq = sq_est(sq_est(df_est, 16), 64);
        let cand = [
            0.0,
            df_est,
            df_sq,
            df_est + 1.0,
            df_est - 1.0,
            df_est + 2.0,
            df_est - 2.0,
            df_est + 3.5,
            df_est - 3.5,
            df_est + 5.0,
            df_est - 5.0,
        ];
        let passes = if best_kind == 1 { 2 } else { 1 };
        for pass in 0..passes {
            for &df0 in &cand {
                let mut df = df0;
                let rot = |df: f64, i: usize| {
                    Complex64::from_polar(1.0, -2.0 * PI * df * i as f64 / SYM_RATE)
                };
                let stat = |df: f64| {
                    let acc: Complex64 = ws
                        .iter()
                        .enumerate()
                        .map(|(i, wi)| mf[best_m + i * sd] * rot(df, i) * *wi)
                        .sum();
                    Complex64::from_polar(1.0, -acc.arg())
                };
                let mut ph = stat(df);
                let soft_at = |df: f64, ph: Complex64, i: usize| -> f32 {
                    mf.get(best_m + (SYNC_LEN + i) * sd)
                        .map_or(0.0, |v| (v * rot(df, SYNC_LEN + i) * ph).re as f32)
                };
                let mut refined = false;
                if pass == 1 && n_avail >= 4 * HEADER_BITS + 80 {
                    let rh: Vec<f32> = (0..4 * (HEADER_BITS + 40))
                        .map(|i| soft_at(df, ph, i))
                        .collect();
                    let hb = viterbi(&rh, HEADER_BITS + 40, HEADER_BITS + 40);
                    let mut pp = HDR_FIELD_BITS;
                    if u64::from(crc16_bits(&hb[..HDR_FIELD_BITS])) == get(&hb, &mut pp, 16) {
                        let coded = conv_encode(&hb[..HEADER_BITS]);
                        let m = SYNC_LEN + 4 * HEADER_BITS;
                        let z: Vec<Complex64> = (0..m)
                            .map(|i| {
                                let sym = if i < SYNC_LEN {
                                    ws[i]
                                } else {
                                    1.0 - 2.0 * f64::from(coded[i - SYNC_LEN])
                                };
                                mf[best_m + i * sd] * rot(df, i) * sym
                            })
                            .collect();
                        const L: usize = 128;
                        let s: Complex64 = (0..m - L).map(|i| z[i + L] * z[i].conj()).sum();
                        df += s.arg() / (2.0 * PI * L as f64 / SYM_RATE);
                        ph = stat(df);
                        refined = true;
                    }
                }
                if pass == 1 && !refined {
                    continue;
                }
                let mut n_info = HEADER_BITS;
                if best_kind == 1 {
                    let probe = HEADER_BITS + 40;
                    if n_avail < 4 * probe {
                        return Attempt::Wait;
                    }
                    let r: Vec<f32> = (0..4 * probe).map(|i| soft_at(df, ph, i)).collect();
                    let pb = viterbi(&r, probe, probe);
                    let tn = pb[146..154]
                        .iter()
                        .fold(0usize, |a, &b| (a << 1) | usize::from(b));
                    if tn > MAX_TEXT {
                        continue;
                    }
                    n_info = HEADER_BITS + if tn > 0 { 8 * tn + 32 } else { 0 };
                }
                let steps = n_info + K - 1;
                let need = 4 * steps;
                if n_avail < need {
                    return Attempt::Wait;
                }
                let r: Vec<f32> = (0..need).map(|i| soft_at(df, ph, i)).collect();
                let bits = viterbi(&r, steps, n_info);
                if let Some((f, t)) = decode_bits(&bits) {
                    if self.ready.len() < 16 {
                        let at = (self.mf_base + best_m as u64) * self.d as u64;
                        self.ready.push_back((f, t, bits, at));
                    }
                    self.drop_mf(best_m + (SYNC_LEN + need) * sd);
                    return Attempt::Found;
                }
            }
        }
        self.drop_mf(best_m + SYNC_LEN * sd);
        Attempt::Dropped
    }
}
