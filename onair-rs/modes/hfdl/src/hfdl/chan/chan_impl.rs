// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// One HFDL channel (C++ `hfdl_rx.cpp`): mixed to 0 Hz, a third-order CIC to 28.8 kHz, a 3.4 kHz low-pass to
// 7200 Hz (4 samples a symbol), the root raised cosine matched filter (roll-off 0.35). Then the preamble search over
// A1 + A2 with nine trial frequency offsets in 8-symbol chunks, the fine frequency (+-250 Hz) and timing, the rate from
// M1, and the burst decoded three ways until the PDU's check sequences come out right: a decision feedback equaliser
// (12 + 12 feed-forward taps half a symbol apart, 6 feedback taps, normalised LMS), a gain and phase tracker alone, and
// known symbols only (gain from the probes, interpolated, with a timing drift fit) for weak signals.

use super::*;

/// Root raised cosine at t symbols.
pub fn rrc(t: f64, a: f64) -> f64 {
    if t.abs() < 1e-9 {
        return 1.0 - a + 4.0 * a / PI;
    }
    if (t.abs() - 1.0 / (4.0 * a)).abs() < 1e-9 {
        return a / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * a)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * a)).cos());
    }
    let num = (PI * t * (1.0 - a)).sin() + 4.0 * a * t * (PI * t * (1.0 + a)).cos();
    num / (PI * t * (1.0 - (4.0 * a * t).powi(2)))
}

/// Catmull-Rom cubic through x at a fractional index (0 outside).
pub fn cubic_at(x: &[C], pos: f64) -> C {
    let i = pos.floor() as i64;
    let f = (pos - i as f64) as f32;
    let at = |k: i64| {
        if k >= 0 && (k as usize) < x.len() {
            x[k as usize]
        } else {
            C::default()
        }
    };
    let (a, b, c, d) = (at(i - 1), at(i), at(i + 1), at(i + 2));
    let c1 = (c - a) * 0.5;
    let c2 = a - b * 2.5 + c * 2.0 - d * 0.5;
    let c3 = (d - a) * 0.5 + (b - c) * 1.5;
    ((c3 * f + c2) * f + c1) * f + b
}

pub(super) fn corr_at(y: &[C], f: f64, k0: usize, k1: usize) -> C {
    let r = C::from_polar(1.0, (-2.0 * PI * f / BAUD) as f32);
    let mut ph = C::from_polar(1.0, (-2.0 * PI * f * k0 as f64 / BAUD) as f32);
    let mut acc = C::default();
    for v in &y[k0..k1] {
        acc += v * ph;
        ph *= r;
    }
    acc
}

impl Chan {
    /// A channel at `dial` Hz; `off_hz` is where its carrier (dial + 1440 Hz) lies in the input.
    pub fn new(dial: f64, off_hz: f64, gs_id: i32) -> Chan {
        Chan {
            dial,
            off_hz,
            gs_id,
            ph: Complex64::new(1.0, 0.0),
            rot: Complex64::from_polar(1.0, -2.0 * PI * off_hz / IN_RATE),
            ph_n: 0,
            i: [Complex64::default(); 3],
            c: [Complex64::default(); 3],
            dcnt: 0,
            fh: vec![C::default(); LP.len()],
            fpos: 0,
            mcnt: 0,
            mh: vec![C::default(); MF.len()],
            mpos: 0,
            x: Vec::new(),
            xa: Vec::new(),
            x_base: 0,
            search_at: 0,
            wait_until: 0,
            noise_pow: 0.0,
            blk_pow: 0.0,
            blk_n: 0,
            info: ChanInfo::default(),
        }
    }

    /// Samples at `IN_RATE`; returns the bursts found.
    pub fn feed(&mut self, xs: &[C], t_base: f64, out: &mut Vec<Burst>) {
        for &v in xs {
            self.push(v);
        }
        self.process(t_base, out);
    }

    pub(super) fn push(&mut self, v: C) {
        let y = Complex64::new(v.re as f64, v.im as f64) * self.ph;
        self.ph *= self.rot;
        self.ph_n += 1;
        if self.ph_n >= 4096 {
            self.ph /= self.ph.norm();
            self.ph_n = 0;
        }
        self.i[0] += y;
        self.i[1] += self.i[0];
        self.i[2] += self.i[1];
        self.dcnt += 1;
        if self.dcnt < CIC_D {
            return;
        }
        self.dcnt = 0;
        let d1 = self.i[2] - self.c[0];
        self.c[0] = self.i[2];
        let d2 = d1 - self.c[1];
        self.c[1] = d1;
        let d3 = d2 - self.c[2];
        self.c[2] = d2;
        let z = d3 / (CIC_D * CIC_D * CIC_D) as f64;
        self.fh[self.fpos] = C::new(z.re as f32, z.im as f32);
        self.fpos = (self.fpos + 1) % self.fh.len();
        self.mcnt += 1;
        if self.mcnt < FIR_DEC {
            return;
        }
        self.mcnt = 0;
        let t = self.fh.len();
        let p0 = self.fpos;
        let mut acc = C::default();
        for i in 0..t {
            acc += self.fh[(p0 + i) % t] * LP[i];
        }
        self.sym_sample(acc);
    }

    pub(super) fn sym_sample(&mut self, v: C) {
        self.mh[self.mpos] = v;
        self.mpos = (self.mpos + 1) % self.mh.len();
        let t = self.mh.len();
        let mut acc = C::default();
        for i in 0..t {
            acc += self.mh[(self.mpos + i) % t] * MF[i];
        }
        self.x.push(acc);
        self.xa.push(acc.norm());
        self.blk_pow += acc.norm_sqr() as f64;
        self.blk_n += 1;
        if self.blk_n >= 1800 {
            let p = self.blk_pow / self.blk_n as f64;
            if self.noise_pow <= 0.0 {
                self.noise_pow = p;
            } else if p < self.noise_pow * 2.0 {
                self.noise_pow += 0.1 * (p - self.noise_pow);
            } else {
                self.noise_pow *= 1.01;
            }
            self.blk_pow = 0.0;
            self.blk_n = 0;
            self.info.noise_db = (10.0 * (self.noise_pow + 1e-20).log10()) as f32;
        }
    }

    /// Signal seconds of the newest matched-filter sample.
    pub fn time_sec(&self) -> f64 {
        (self.x_base + self.x.len() as i64) as f64 / FS
    }

    pub(super) fn coarse(&self, s: i64) -> f64 {
        let i0 = s - self.x_base;
        if i0 < 0 || i0 as usize + (SEARCH_SYMS - 1) * SPS >= self.x.len() {
            return 0.0;
        }
        let p = &self.x[i0 as usize..];
        let pa = &self.xa[i0 as usize..];
        let sum_a: f64 = (0..SEARCH_SYMS).map(|q| pa[q * SPS] as f64).sum();
        if sum_a <= 1e-6 * SEARCH_SYMS as f64 {
            return 0.0;
        }
        let mut best = 0f64;
        for r in COARSE.iter() {
            let mut sum = 0f64;
            let mut k0 = 0;
            while k0 < SEARCH_SYMS {
                let k1 = (k0 + CHUNK).min(SEARCH_SYMS);
                let mut a = C::default();
                for q in k0..k1 {
                    a += p[q * SPS] * r[q];
                }
                sum += a.norm() as f64;
                k0 = k1;
            }
            best = best.max(sum);
        }
        best / sum_a
    }

    pub(super) fn ref_products(&self, t0: f64, n: usize, y: &mut Vec<C>) {
        let pre = preamble(0);
        y.clear();
        for q in 0..n {
            let pos = t0 + (q * SPS) as f64 - self.x_base as f64;
            y.push(cubic_at(&self.x, pos) * pre[q] as f32);
        }
    }

    pub(super) fn process(&mut self, t_base: f64, out: &mut Vec<Burst>) {
        let end = self.x_base + self.x.len() as i64;
        let span = (SEARCH_SYMS * SPS + 16) as i64;
        let thr = if self.off_hz.abs() < NEAR_DC_HZ {
            COARSE_THR_NEAR_DC
        } else {
            COARSE_THR
        };
        if self.search_at < self.x_base {
            self.search_at = self.x_base;
        }
        if end >= self.wait_until {
            while self.search_at + span + ((PRE_LEN + 8) * SPS) as i64 + 12 < end {
                let s = self.search_at;
                let m = self.coarse(s);
                if m < thr {
                    self.search_at += 2;
                    continue;
                }
                let mut best = s;
                let mut bm = m;
                for q in s - 2..=s + 10 {
                    if q < self.x_base {
                        continue;
                    }
                    let v = self.coarse(q);
                    if v > bm {
                        bm = v;
                        best = q;
                    }
                }
                match self.burst(best, end, t_base) {
                    None => break,
                    Some(b) => {
                        if let Some(b) = b {
                            out.push(b);
                        }
                    }
                }
                if self.search_at <= s {
                    self.search_at = s + (SPS * 4) as i64;
                }
            }
        }
        // keep what the search and a burst still need
        let keep = self.search_at - 64;
        if keep - self.x_base > KEEP {
            let d = (keep - self.x_base) as usize;
            self.x.drain(..d);
            self.xa.drain(..d);
            self.x_base = keep;
        }
        // a burst never longer than ~1800 symbols x 4: bound the buffer if the search fell behind (it does not; a guard)
        let cap = 400_000;
        if self.x.len() > cap {
            let d = self.x.len() - cap;
            self.x.drain(..d);
            self.xa.drain(..d);
            self.x_base += d as i64;
            self.search_at = self.search_at.max(self.x_base);
        }
    }

    /// `None`: more samples needed. `Some(None)`: no burst here, the search moved on. `Some(Some(b))`: a burst.
    pub(super) fn burst(&mut self, s0: i64, end: i64, t_base: f64) -> Option<Option<Burst>> {
        let mut y = Vec::with_capacity(SEARCH_SYMS);
        self.ref_products(s0 as f64, SEARCH_SYMS, &mut y);
        // coherent frequency search on A1 + A2
        let steps = (2.0 * MAX_CFO / 1.5).round() as usize + 1;
        let mut mags = Vec::with_capacity(steps);
        let (mut bf, mut bv) = (0.0, -1.0);
        for i in 0..steps {
            let f = -MAX_CFO + 1.5 * i as f64;
            let v = corr_at(&y, f, 0, SEARCH_SYMS).norm() as f64;
            mags.push(v);
            if v > bv {
                bv = v;
                bf = f;
            }
        }
        let i = ((bf + MAX_CFO) / 1.5).round() as usize;
        if i > 0 && i + 1 < mags.len() {
            let (a, b, c) = (mags[i - 1], mags[i], mags[i + 1]);
            let den = a - 2.0 * b + c;
            if den < 0.0 {
                bf += 1.5 * 0.5 * (a - c) / den;
            }
        }
        // timing
        let mut tv = [0f64; 5];
        for d in 0..5 {
            self.ref_products((s0 + d as i64 - 2) as f64, SEARCH_SYMS, &mut y);
            tv[d] = corr_at(&y, bf, 0, SEARCH_SYMS).norm() as f64;
        }
        let mut bd = 2;
        for d in 0..5 {
            if tv[d] > tv[bd] {
                bd = d;
            }
        }
        let mut tau = bd as f64 - 2.0;
        if bd > 0 && bd < 4 {
            let den = tv[bd - 1] - 2.0 * tv[bd] + tv[bd + 1];
            if den < 0.0 {
                tau += 0.5 * (tv[bd - 1] - tv[bd + 1]) / den;
            }
        }
        let t0 = s0 as f64 + tau;
        self.ref_products(t0, SEARCH_SYMS, &mut y);
        let c1 = corr_at(&y, bf, 0, A_LEN);
        let c2 = corr_at(&y, bf, A_LEN, SEARCH_SYMS);
        let df = (c2 * c1.conj()).arg() as f64 * BAUD / (2.0 * PI * A_LEN as f64);
        if df.abs() < 6.0 {
            bf += df;
        }
        let call = corr_at(&y, bf, 0, SEARCH_SYMS);
        let h = call / SEARCH_SYMS as f32;
        let se: f64 = y.iter().map(|v| v.norm_sqr() as f64).sum();
        if (call.norm_sqr() as f64) < 0.3 * SEARCH_SYMS as f64 * se || h.norm_sqr() < 1e-12 {
            self.search_at = self.search_at.max(s0) + 2;
            return Some(None);
        }
        // M1
        let sym = |i: usize, x: &[C], xb: i64| {
            cubic_at(x, t0 + (i * SPS) as f64 - xb as f64)
                * C::from_polar(1.0, (-2.0 * PI * bf * i as f64 / BAUD) as f32)
        };
        let ms: Vec<C> = (0..M1_LEN)
            .map(|j| sym(SEARCH_SYMS + j, &self.x, self.x_base) * h.conj())
            .collect();
        let (mut m1, mut bs) = (0usize, -1e30f64);
        for sc in 0..8 {
            let sum: f64 = (0..M1_LEN)
                .map(|j| {
                    let s = if phy::m_bit(sc as i32, j as i32) != 0 {
                        -1.0
                    } else {
                        1.0
                    };
                    s * ms[j].re as f64
                })
                .sum();
            if sum > bs {
                bs = sum;
                m1 = sc;
            }
        }
        let me: f64 = ms.iter().map(|v| v.norm_sqr() as f64).sum();
        let score = bs / (M1_LEN as f64 * me + 1e-30).sqrt();
        if score < 0.3 {
            self.search_at = (self.search_at + 2).max(s0 + (SEARCH_SYMS * SPS) as i64);
            return Some(None);
        }
        let nsym = phy::burst_syms(m1 as i32) as usize;
        let need = t0.ceil() as i64 + ((nsym + KL + 8) * SPS) as i64;
        if need >= end {
            self.wait_until = need + 1;
            return None;
        }
        self.info.bursts += 1;
        // half-symbol samples, derotated
        let nu = 2 * nsym + 4 * KL + 4;
        let uoff = 2 * KL + 2;
        let take = |si: f64, x: &[C], xb: i64| {
            cubic_at(x, t0 + si * SPS as f64 - xb as f64)
                * C::from_polar(1.0, (-2.0 * PI * bf * si / BAUD) as f32)
        };
        let mut u: Vec<C> = (0..nu)
            .map(|m| take((m as f64 - uoff as f64) / 2.0, &self.x, self.x_base))
            .collect();
        let pw: f64 = (0..PRE_LEN)
            .map(|i| u[uoff + 2 * i].norm_sqr() as f64)
            .sum::<f64>()
            / PRE_LEN as f64;
        let r = phy::rate(m1 as i32);
        let bps = r.bits_per_sym as usize;
        let blocks = r.blocks as usize;
        let pre = preamble(m1);
        let scr = scrambler(blocks * DATA_LEN);
        let ncoded = phy::coded_bits(m1 as i32) as usize;
        let mut ok = false;
        let mut pdu = Vec::new();
        let mut sig2 = 1.0f64;
        for mode in 0..3 {
            let mut data = vec![C::default(); blocks * DATA_LEN];
            let mut probe_err = vec![1.0f64; blocks + 1];
            if mode == 2 {
                sig2 = known_only(
                    &mut u,
                    uoff,
                    t0,
                    bf,
                    &self.x,
                    self.x_base,
                    m1,
                    &mut data,
                    &mut probe_err,
                    &scr,
                );
            } else {
                sig2 = equalise(
                    &u,
                    uoff,
                    h,
                    mode == 0,
                    bps,
                    blocks,
                    pre,
                    &scr,
                    &mut data,
                    &mut probe_err,
                );
            }
            let mut soft = vec![0f32; ncoded];
            for s in 0..data.len() {
                let blk = s / DATA_LEN;
                let e = (0.5 * (probe_err[blk] + probe_err[blk + 1])).max(1e-4);
                soft_bits(
                    bps,
                    data[s],
                    (1.0 / e) as f32,
                    &mut soft[s * bps..s * bps + bps],
                );
            }
            pdu = decode_soft(m1, &soft);
            let mut msgs = vec![onair_hfdl::parse::Msg::default(); 2];
            if onair_hfdl::parse::parse_pdu(&pdu, &mut msgs).is_some() {
                ok = true;
                break;
            }
        }
        let t_start = t_base + t0 / FS - PREKEY as f64 / BAUD;
        let snr = (-10.0 * sig2.log10()) as f32;
        let lvl = (10.0 * (pw + 1e-20).log10()) as f32;
        self.info.level_db = lvl;
        self.info.snr_db = snr;
        self.info.cfo_hz = bf as f32;
        if ok {
            self.search_at = t0 as i64 + ((nsym - 40) * SPS) as i64;
            self.info.good += 1;
            self.info.last_bps = r.bps;
        } else {
            self.info.bad += 1;
            self.search_at = s0 + (SEARCH_SYMS * SPS) as i64;
        }
        Some(Some(Burst {
            m1,
            pdu,
            ok,
            t_start,
            snr_db: snr,
            level_db: lvl,
            cfo_hz: bf,
        }))
    }
}
