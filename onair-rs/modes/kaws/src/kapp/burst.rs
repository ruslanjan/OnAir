// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAPP burst receiver, ported from `core/src/kapp/kapp_rx.cpp` (at 4 samples per symbol instead of 8).
//!
//! Matched RRC filter -> preamble search (each Zadoff-Chu half correlated on its own, so a carrier offset does not move the peak; beyond the +-315 Hz
//! one half tolerates, blocks of 8 symbols whose powers are added find it up to +-5 kHz) -> timing by interpolation -> carrier offset from the two
//! halves -> header (4 repeats combined, Viterbi, CRC-16, a few trial offsets) -> fine offset, phase, gain and SNR from the 942 known symbols ->
//! pilot tracking of the residual frequency, phase and gain -> per block soft demapping, LDPC, CRC-16.

use super::frame::{
    self, BLOCK_N, HDR_CODED, HDR_INFO, HDR_SYMS, PILOT_GROUP, PILOT_PERIOD, PRE_SYMS, SPS,
    SYM_RATE, ZC_LEN,
};
use num_complex::{Complex32, Complex64};
use onair_mode_kaal::kris::{self, Demapper};
use std::f64::consts::PI;

type Cd = Complex64;

#[derive(Clone, Debug, Default)]
pub struct RxBurst {
    pub callsign: String,
    pub profile: usize,
    pub seq: u32,
    pub flags: u32,
    pub n_blocks: usize,
    pub block_ok: Vec<bool>,
    pub payload: Vec<u8>,
    pub snr_db: f32,
    pub cfo_hz: f32,
    pub symbols: Vec<Complex32>,
}

impl RxBurst {
    pub fn is_ack(&self) -> bool {
        self.flags & frame::FLAG_ACK != 0
    }
    pub fn blocks_ok(&self) -> usize {
        self.block_ok.iter().filter(|&&b| b).count()
    }
}

#[derive(Clone, Debug, Default)]
pub struct Stats {
    pub detections: u64,
    pub header_ok: u64,
    pub header_fail: u64,
    pub bursts: u64,
    pub blocks_ok: u64,
    pub blocks_bad: u64,
}

const DETECT_TH: f32 = 0.16;
const BLK: usize = 8;
const NBLK: usize = PRE_SYMS / BLK; // 31
const HALF_BLK: usize = ZC_LEN / BLK; // 15
/// Longest wait for a payload (a 1 s burst) plus margin, in samples: beyond it the buffer is not allowed to grow.
const MAX_BUF: usize = (1.3 * frame::RATE) as usize;

pub struct BurstRx {
    taps: Vec<f32>,
    zc: [Vec<Complex32>; 2],
    zc_e: [f64; 2],
    raw: Vec<Complex32>,
    mf: Vec<Complex32>,
    cs: Vec<f64>,
    scan: usize,
    have_peak: bool,
    peak: usize,
    frac: f64,
    wh: f64,
    need_mf: usize,
    pub stats: Stats,
}

impl Default for BurstRx {
    fn default() -> Self {
        Self::new()
    }
}

impl BurstRx {
    pub fn new() -> Self {
        let taps: Vec<f32> = frame::rrc_shape().iter().map(|v| v / SPS as f32).collect();
        let zc = [kris::zadoff_chu(41, ZC_LEN), kris::zadoff_chu(86, ZC_LEN)];
        let e = |z: &Vec<Complex32>| z.iter().map(|v| f64::from(v.norm_sqr())).sum::<f64>();
        let zc_e = [e(&zc[0]), e(&zc[1])];
        BurstRx {
            taps,
            zc,
            zc_e,
            raw: Vec::new(),
            mf: Vec::new(),
            cs: Vec::new(),
            scan: 0,
            have_peak: false,
            peak: 0,
            frac: 0.0,
            wh: 0.0,
            need_mf: 0,
            stats: Stats::default(),
        }
    }

    pub fn reset(&mut self) {
        *self = BurstRx::new();
    }

    /// Samples at frame::RATE; decoded bursts are appended to `out`.
    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<RxBurst>) {
        self.raw.extend(x.iter().map(|v| {
            if v.re.is_finite() && v.im.is_finite() {
                *v
            } else {
                Complex32::new(0.0, 0.0)
            }
        }));
        self.extend_filter();
        loop {
            if !self.have_peak && !self.scan_for_peak() {
                break;
            }
            if self.mf.len() < self.need_mf {
                if self.raw.len() > MAX_BUF + self.scan {
                    // never complete: give the peak up
                    self.have_peak = false;
                    self.scan = self.peak + 10;
                    continue;
                }
                break;
            }
            if let Some(b) = self.decode_at_peak() {
                out.push(b);
            }
            if !self.have_peak {
                self.trim();
            }
        }
        self.trim();
    }

    fn extend_filter(&mut self) {
        let l = self.taps.len();
        let c = (l - 1) / 2;
        if self.raw.len() <= c {
            return;
        }
        let target = self.raw.len() - c;
        let n0 = self.mf.len();
        if target <= n0 {
            return;
        }
        self.mf.reserve(target - n0);
        self.cs.reserve(target - n0);
        for n in n0..target {
            let lo = (n + c).saturating_sub(l - 1);
            let hi = n + c;
            let mut acc = Complex32::new(0.0, 0.0);
            for i in lo..=hi {
                acc += self.raw[i] * self.taps[n + c - i];
            }
            self.mf.push(acc);
            let p = f64::from(acc.norm_sqr());
            let prev = if n >= SPS { self.cs[n - SPS] } else { 0.0 };
            self.cs.push(p + prev);
        }
    }

    fn strided_energy(&self, n: usize, count: usize) -> f64 {
        let last = n + SPS * (count - 1);
        self.cs[last] - if n >= SPS { self.cs[n - SPS] } else { 0.0 }
    }

    fn corr_half(&self, n: usize, half: usize) -> f32 {
        let z = &self.zc[half];
        let base = n + SPS * ZC_LEN * half;
        let mut acc = Complex32::new(0.0, 0.0);
        for (k, r) in z.iter().enumerate() {
            acc += self.mf[base + SPS * k] * r.conj();
        }
        let e = self.strided_energy(base, ZC_LEN);
        if e < 1e-12 {
            return 0.0;
        }
        (f64::from(acc.norm_sqr()) / (e * self.zc_e[half])) as f32
    }

    fn metric_at(&self, n: usize) -> f32 {
        self.corr_half(n, 0) + self.corr_half(n, 1)
    }

    fn block_sums(&self, n: usize) -> Option<[Cd; NBLK]> {
        let pre = frame::preamble();
        if n + SPS * (NBLK * BLK) >= self.mf.len() {
            return None;
        }
        let mut b = [Cd::new(0.0, 0.0); NBLK];
        for (j, bj) in b.iter_mut().enumerate() {
            for i in 0..BLK {
                let k = j * BLK + i;
                *bj += c64(self.mf[n + SPS * k]) * c64(pre[k]).conj();
            }
        }
        Some(b)
    }

    fn block_metric_half(&self, n: usize) -> f64 {
        let pre = frame::preamble();
        let mut sum = 0.0;
        for j in 0..HALF_BLK {
            let mut acc = Cd::new(0.0, 0.0);
            for i in 0..BLK {
                let k = j * BLK + i;
                acc += c64(self.mf[n + SPS * k]) * c64(pre[k]).conj();
            }
            sum += acc.norm_sqr();
        }
        let e = self.strided_energy(n, HALF_BLK * BLK);
        if e < 1e-12 { 0.0 } else { sum / e }
    }

    fn block_metric_full(&self, n: usize) -> f64 {
        let Some(b) = self.block_sums(n) else {
            return 0.0;
        };
        let sum: f64 = b.iter().map(|v| v.norm_sqr()).sum();
        let e = self.strided_energy(n, NBLK * BLK);
        if e < 1e-12 { 0.0 } else { sum / e }
    }

    fn block_omega(&self, n: usize) -> f64 {
        let Some(b) = self.block_sums(n) else {
            return 0.0;
        };
        let mut acc = Cd::new(0.0, 0.0);
        for j in 0..NBLK - 1 {
            acc += b[j + 1] * b[j].conj();
        }
        acc.arg() / BLK as f64
    }

    fn coh_metric(&self, n: usize, wh: f64) -> f64 {
        let pre = frame::preamble();
        if n + SPS * PRE_SYMS >= self.mf.len() {
            return 0.0;
        }
        let mut acc = Cd::new(0.0, 0.0);
        for (k, p) in pre.iter().enumerate() {
            acc += c64(self.mf[n + SPS * k]) * c64(*p).conj() * Cd::from_polar(1.0, -wh * k as f64);
        }
        let e = self.strided_energy(n, PRE_SYMS);
        if e < 1e-12 {
            0.0
        } else {
            acc.norm_sqr() / (e * PRE_SYMS as f64)
        }
    }

    fn refine_peak(&mut self, coarse: usize) {
        let search = |wh: f64| -> (usize, f64) {
            let mut best = coarse;
            let mut bv = -1.0;
            let r = (SPS / 2) as i64;
            for d in -r..=r {
                let k = coarse as i64 + d;
                if k < SPS as i64 {
                    continue;
                }
                let v = self.coh_metric(k as usize, wh);
                if v > bv {
                    bv = v;
                    best = k as usize;
                }
            }
            (best, bv)
        };
        let (b0, v0) = search(0.0);
        let wh_blk = self.block_omega(coarse);
        let (b1, v1) = search(wh_blk);
        let (mut best, mut wh) = (b0, 0.0);
        if v1 > 1.5 * v0 {
            best = b1;
            wh = self.block_omega(b1);
        }
        let mut fr = 0.0;
        if best > SPS {
            let (mm, m0, mp) = (
                self.coh_metric(best - 1, wh),
                self.coh_metric(best, wh),
                self.coh_metric(best + 1, wh),
            );
            let d = mm - 2.0 * m0 + mp;
            if d < 0.0 {
                fr = (0.5 * (mm - mp) / d).clamp(-0.5, 0.5);
            }
        }
        self.peak = best;
        self.frac = fr;
        self.wh = wh;
    }

    fn scan_for_peak(&mut self) -> bool {
        let need = SPS * (2 * ZC_LEN - 1) + 6 * SPS;
        let mut n = self.scan;
        while n + need < self.mf.len() {
            let mut found = false;
            let mut best = n;
            let a = self.corr_half(n, 0);
            if a > 0.4 * DETECT_TH && a + self.corr_half(n, 1) > DETECT_TH {
                found = true;
                let mut bm = self.metric_at(n);
                for k in n + 1..=n + 3 * SPS {
                    let m = self.metric_at(k);
                    if m > bm {
                        bm = m;
                        best = k;
                    }
                }
            } else if n & 1 == 0
                && self.block_metric_half(n) > 2.2
                && self.block_metric_full(n) > 2.4
            {
                found = true;
                let mut bm = 0.0;
                for k in n..=n + 3 * SPS {
                    let m = self.block_metric_full(k);
                    if m > bm {
                        bm = m;
                        best = k;
                    }
                }
            }
            if found {
                self.refine_peak(best);
                self.have_peak = true;
                self.need_mf = self.peak + SPS * (PRE_SYMS + HDR_SYMS + 4) + SPS;
                self.scan = self.peak;
                self.stats.detections += 1;
                return true;
            }
            n += 1;
        }
        self.scan = n;
        false
    }

    /// Cubic Lagrange interpolation of the matched-filter output.
    fn sym_at(&self, pos: f64) -> Complex32 {
        if !pos.is_finite() {
            return Complex32::new(0.0, 0.0);
        }
        let i = pos.floor() as i64;
        let t = pos - i as f64;
        let get = |k: i64| -> Complex32 {
            if k < 0 || k as usize >= self.mf.len() {
                Complex32::new(0.0, 0.0)
            } else {
                self.mf[k as usize]
            }
        };
        let cm1 = (-t * (t - 1.0) * (t - 2.0) / 6.0) as f32;
        let c0 = ((t + 1.0) * (t - 1.0) * (t - 2.0) / 2.0) as f32;
        let c1 = (-(t + 1.0) * t * (t - 2.0) / 2.0) as f32;
        let c2 = ((t + 1.0) * t * (t - 1.0) / 6.0) as f32;
        get(i - 1) * cm1 + get(i) * c0 + get(i + 1) * c1 + get(i + 2) * c2
    }

    fn trim(&mut self) {
        let l = self.taps.len();
        let keep = self.scan.saturating_sub(2 * l);
        if keep < 65536 || self.have_peak {
            return;
        }
        let keep = keep.min(self.mf.len());
        self.raw.drain(..keep);
        self.mf.drain(..keep);
        self.cs.drain(..keep);
        self.scan -= keep;
    }

    fn decode_at_peak(&mut self) -> Option<RxBurst> {
        let step = SPS as f64;
        let pos0 = self.peak as f64 + self.frac;
        let kn = PRE_SYMS + HDR_SYMS;
        let kc = (kn / 2) as f64;
        let wh = self.wh;
        let at = |s: &Self, k: usize| -> Cd {
            c64(s.sym_at(pos0 + step * k as f64))
                * Cd::from_polar(1.0, -wh * (k as f64 - ZC_LEN as f64))
        };
        let r: Vec<Cd> = (0..kn).map(|k| at(self, k)).collect();
        let pre: Vec<Cd> = frame::preamble().iter().map(|&v| c64(v)).collect();
        let (mut s1, mut s2) = (Cd::new(0.0, 0.0), Cd::new(0.0, 0.0));
        for k in 0..ZC_LEN {
            s1 += r[k] * pre[k].conj();
        }
        for k in ZC_LEN..PRE_SYMS {
            s2 += r[k] * pre[k].conj();
        }
        let omega0 = (s2 * s1.conj()).arg() / ZC_LEN as f64;
        let d_om = 2.0 * PI * 10.0 / SYM_RATE;
        let mut hdr = None;
        let mut omega = omega0;
        for t in [0, 1, -1, 2, -2, 3, -3] {
            let om = omega0 + f64::from(t) * d_om;
            let mut acc = Cd::new(0.0, 0.0);
            for k in 0..PRE_SYMS {
                acc += r[k] * pre[k].conj() * Cd::from_polar(1.0, -om * (k as f64 - ZC_LEN as f64));
            }
            let a = acc.norm() / PRE_SYMS as f64;
            if a.is_nan() || a < 1e-9 {
                continue;
            }
            let ph = acc.arg();
            let mut nv = 0.0;
            for k in 0..PRE_SYMS {
                let y = r[k] * Cd::from_polar(1.0, -om * (k as f64 - ZC_LEN as f64) - ph);
                nv += (y - pre[k] * a).norm_sqr();
            }
            nv /= PRE_SYMS as f64;
            let n0 = (nv / (a * a)).max(1e-3);
            let mut comb = vec![0f32; HDR_CODED];
            for i in 0..HDR_SYMS {
                let k = PRE_SYMS + i;
                let y = r[k] * Cd::from_polar(1.0, -om * (k as f64 - ZC_LEN as f64) - ph);
                comb[i % HDR_CODED] += (4.0 * (y.re / a) / n0) as f32;
            }
            let bits = kris::viterbi(0, &comb, true);
            if bits.len() < HDR_INFO {
                continue;
            }
            if let Some(h) = frame::parse_header_bits(&bits)
                && frame::header_plausible(&h)
            {
                hdr = Some(h);
                omega = om;
                break;
            }
        }
        let Some(hdr) = hdr else {
            self.stats.header_fail += 1;
            self.have_peak = false;
            self.scan = self.peak + 10;
            return None;
        };
        let p = frame::profile(hdr.profile)?;
        let nb = hdr.blocks;
        let spb = p.symbols_per_block();
        let ptot = p.payload_symbols(nb);
        let last_pos = pos0 + step * (kn + ptot + 2) as f64;
        self.need_mf = last_pos as usize + 4;
        if self.mf.len() < self.need_mf {
            return None; // wait for the payload; the header work is repeated then
        }
        self.stats.header_ok += 1;
        let mut known = pre.clone();
        known.extend(frame::header_symbols(&hdr).iter().map(|&v| c64(v)));
        let power = |om: f64| -> f64 {
            let mut acc = Cd::new(0.0, 0.0);
            let mut ph = Cd::new(1.0, 0.0);
            let rot = Cd::from_polar(1.0, -om);
            for k in 0..kn {
                acc += r[k] * known[k].conj() * ph;
                ph *= rot;
            }
            acc.norm_sqr()
        };
        {
            let d_step = 2.0 * PI / SYM_RATE;
            const J: i32 = 24;
            let pw: Vec<f64> = (-J..=J)
                .map(|j| power(omega + f64::from(j) * d_step))
                .collect();
            let mut bj = 0i32;
            for j in -J..=J {
                if pw[(j + J) as usize] > pw[(bj + J) as usize] {
                    bj = j;
                }
            }
            let mut off = 0.0;
            if bj > -J && bj < J {
                let (ym, y0, yp) = (
                    pw[(bj - 1 + J) as usize],
                    pw[(bj + J) as usize],
                    pw[(bj + 1 + J) as usize],
                );
                let d = ym - 2.0 * y0 + yp;
                if d < 0.0 {
                    off = (0.5 * (ym - yp) / d).clamp(-0.5, 0.5);
                }
            }
            omega += (f64::from(bj) + off) * d_step;
        }
        let mut a = Cd::new(0.0, 0.0);
        for k in 0..kn {
            a += r[k] * known[k].conj() * Cd::from_polar(1.0, -omega * (k as f64 - kc));
        }
        a /= kn as f64;
        let mut nv = 0.0;
        for k in 0..kn {
            let y = r[k] * Cd::from_polar(1.0, -omega * (k as f64 - kc));
            nv += (y - a * known[k]).norm_sqr();
        }
        nv /= kn as f64;
        let a2 = a.norm_sqr().max(1e-12);
        let snr = 10.0 * (a2 / nv.max(1e-12)).log10();
        let n0 = (nv / a2).max(2e-4);
        let rp: Vec<Cd> = (0..ptot)
            .map(|i| {
                let k = kn + i;
                at(self, k) * Cd::from_polar(1.0, -omega * (k as f64 - kc)) / a
            })
            .collect();
        // pilots: global residual frequency, then a sliding mean for phase and gain
        let np = (ptot + 1) / PILOT_PERIOD;
        let mut theta = 0.0;
        let mut g = vec![Cd::new(1.0, 0.0); np.max(1)];
        if np > 0 {
            let q: Vec<Cd> = (0..np)
                .map(|j| rp[PILOT_PERIOD * j + PILOT_GROUP])
                .collect();
            if np >= 8 {
                let sstep = (0.001f64).min(0.25 * 2.0 * PI / np as f64);
                let m = (0.02 / sstep).ceil() as i64;
                let mut best = -1.0;
                for mi in -m..=m {
                    let th = mi as f64 * sstep;
                    let mut acc = Cd::new(0.0, 0.0);
                    let mut ph = Cd::new(1.0, 0.0);
                    let rot = Cd::from_polar(1.0, -th);
                    for v in &q {
                        acc += v * ph;
                        ph *= rot;
                    }
                    if acc.norm_sqr() > best {
                        best = acc.norm_sqr();
                        theta = th;
                    }
                }
            }
            let mut pref = vec![Cd::new(0.0, 0.0); np + 1];
            for j in 0..np {
                pref[j + 1] = pref[j] + q[j] * Cd::from_polar(1.0, -theta * j as f64);
            }
            let kk = match p.bits_per_sym() {
                1 | 2 => 48,
                4 => 16,
                6 => 8,
                _ => 5,
            };
            for (j, gj_out) in g.iter_mut().enumerate().take(np) {
                let lo = j.saturating_sub(kk);
                let hi = np.min(j + kk + 1);
                let mut gj = (pref[hi] - pref[lo]) / (hi - lo) as f64;
                if gj.norm() < 1e-3 {
                    gj = Cd::new(1.0, 0.0);
                }
                *gj_out = gj;
            }
        }
        let mut ds = Vec::with_capacity(p.data_symbols(nb));
        for (i, v) in rp.iter().enumerate() {
            if i % PILOT_PERIOD == PILOT_GROUP {
                continue;
            }
            let pp = (i as f64 - PILOT_GROUP as f64) / PILOT_PERIOD as f64;
            let mut gg = Cd::new(1.0, 0.0);
            if np > 0 {
                gg = if pp <= 0.0 {
                    g[0]
                } else if pp >= (np - 1) as f64 {
                    g[np - 1]
                } else {
                    let j = pp.floor() as usize;
                    let f = pp - j as f64;
                    g[j] * (1.0 - f) + g[j + 1] * f
                };
            }
            let e = v * Cd::from_polar(1.0, -theta * pp) / gg;
            ds.push(Complex32::new(e.re as f32, e.im as f32));
        }
        let mut out = RxBurst {
            callsign: hdr.callsign.clone(),
            profile: hdr.profile,
            seq: hdr.seq,
            flags: hdr.flags,
            n_blocks: nb,
            snr_db: snr as f32,
            cfo_hz: ((omega + wh) * SYM_RATE / (2.0 * PI)) as f32,
            ..RxBurst::default()
        };
        let stride = (ds.len() / 400).max(1);
        out.symbols = ds.iter().step_by(stride).take(400).copied().collect();
        out.block_ok = vec![false; nb];
        out.payload = vec![0u8; nb * p.payload_bytes];
        let k = p.info_bits();
        let dm = Demapper::new(p.modulation);
        let mut llr = Vec::new();
        let mut info = vec![0u8; k];
        for b in 0..nb {
            if (b + 1) * spb > ds.len() {
                break;
            }
            dm.demap(&ds[b * spb..(b + 1) * spb], n0 as f32, &mut llr);
            for (l, s) in llr.iter_mut().zip(frame::scrambler(b, BLOCK_N)) {
                if s != 0 {
                    *l = -*l;
                }
            }
            info.fill(0);
            kris::ldpc_decode(BLOCK_N, p.rate, &llr[..BLOCK_N], &mut info, 50);
            let bytes = kris::pack_bits(&info[..p.payload_bytes * 8]);
            let rx_crc = info[p.payload_bytes * 8..p.payload_bytes * 8 + 16]
                .iter()
                .fold(0u16, |c, &b| (c << 1) | u16::from(b & 1));
            if kris::crc16(&bytes) == rx_crc {
                out.block_ok[b] = true;
                out.payload[b * p.payload_bytes..(b + 1) * p.payload_bytes].copy_from_slice(&bytes);
                self.stats.blocks_ok += 1;
            } else {
                self.stats.blocks_bad += 1;
            }
        }
        self.stats.bursts += 1;
        self.scan =
            (self.raw.len()).min((pos0 + step * (kn + ptot + frame::RAMP) as f64) as usize + 1);
        self.have_peak = false;
        Some(out)
    }
}

fn c64(v: Complex32) -> Cd {
    Cd::new(f64::from(v.re), f64::from(v.im))
}
