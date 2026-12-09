// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAVB frame receiver, ported from `core/src/kavb/kavb_rx.cpp`. Input at 4 samples per symbol; carrier offsets within about +-0.025
//! symbol rates. Per frame: matched filter and a two-half preamble correlation (timing, coarse offset); the header tried on a grid of residual
//! frequencies (CRC-16 decides); a maximum-likelihood linear phase fit on the preamble and pilots; removal of the V-sweep (known from the sweep
//! index) before a second matched filter pass; a symbol-domain residual sweep cancellation; soft demapping, deinterleaving, LDPC and CRC-16 per
//! block; when a block fails, the residual sweep against the re-encoded output and a 7-tap decision-directed equaliser, each kept only if more
//! blocks pass.

use super::phy::*;
use crate::kris::{self, Demapper};
use num_complex::{Complex32, Complex64};
use std::f64::consts::TAU;
use std::sync::OnceLock;

const HALF: usize = RRC_SPAN * SPS / 2;
const DETECT_TH: f64 = 0.40;
/// Samples kept at most (a frame of profile A is under 40 000 samples).
const MAX_BUF: usize = 1 << 20;

#[derive(Clone, Debug, Default)]
pub struct RxBlock {
    pub ok: bool,
    pub bytes: Vec<u8>,
}

#[derive(Clone, Debug)]
pub struct RxFrame {
    pub hdr: FrameHeader,
    pub prof: Profile,
    pub blocks: Vec<RxBlock>,
    pub all_ok: bool,
    pub esn0_db: f64,
    pub cfo_hz: f64,
    pub eq_passes: usize,
    pub data_syms: Vec<Complex32>,
}

fn cexpj(a: f64) -> Complex32 {
    Complex32::new(a.cos() as f32, a.sin() as f32)
}

fn interp(m: &[Complex32], x: f64) -> Complex32 {
    if !x.is_finite() {
        return Complex32::new(0.0, 0.0);
    }
    let i = x.floor() as i64;
    if i < 1 || i + 2 >= m.len() as i64 {
        return Complex32::new(0.0, 0.0);
    }
    let mu = (x - i as f64) as f32;
    let i = i as usize;
    let cm1 = -mu * (mu - 1.0) * (mu - 2.0) / 6.0;
    let c0 = (mu + 1.0) * (mu - 1.0) * (mu - 2.0) / 2.0;
    let c1 = -(mu + 1.0) * mu * (mu - 2.0) / 2.0;
    let c2 = (mu + 1.0) * mu * (mu - 1.0) / 6.0;
    m[i - 1] * cm1 + m[i] * c0 + m[i + 1] * c1 + m[i + 2] * c2
}

fn mf_taps() -> &'static [f32] {
    static T: OnceLock<Vec<f32>> = OnceLock::new();
    T.get_or_init(|| rrc().iter().map(|v| v / (SPS as f32).sqrt()).collect())
}

fn filter_range(x: &[Complex32], y: &mut [Complex32], from: usize, to: usize) {
    let h = mf_taps();
    let len = x.len();
    for n in from..to.min(y.len()) {
        let mut acc = Complex32::new(0.0, 0.0);
        let i0 = HALF.saturating_sub(n);
        let i1 = h.len().min(len + HALF - n);
        for i in i0..i1 {
            acc += x[n + i - HALF] * h[i];
        }
        y[n] = acc;
    }
}

struct Fit {
    a: f64,
    phi0: f64,
    w: f64,
    res: f64,
}

impl Fit {
    fn gain(&self, k: usize) -> Complex32 {
        cexpj(self.phi0 + self.w * k as f64) * self.a as f32
    }
}

fn pilot_fit(s: &[Complex32], p: &Profile) -> Fit {
    let zc = preamble();
    let rm = region_map(p.data_syms);
    let base = PREAMBLE_SYMS + HEADER_CODED_BITS;
    let mut v: Vec<Complex64> = Vec::with_capacity(PREAMBLE_SYMS + rm.pilot.len());
    let mut pos: Vec<f64> = Vec::with_capacity(v.capacity());
    for k in 0..PREAMBLE_SYMS {
        let t = s[k] * zc[k].conj();
        v.push(Complex64::new(f64::from(t.re), f64::from(t.im)));
        pos.push(k as f64);
    }
    for (i, &j) in rm.pilot.iter().enumerate() {
        let t = s.get(base + j).copied().unwrap_or_default() * pilot_value(i);
        v.push(Complex64::new(f64::from(t.re), f64::from(t.im)));
        pos.push((base + j) as f64);
    }
    let mut dacc = Complex64::new(0.0, 0.0);
    for i in PREAMBLE_SYMS..v.len() - 1 {
        if pos[i + 1] - pos[i] == 16.0 {
            dacc += v[i + 1] * v[i].conj();
        }
    }
    let wc = dacc.arg() / 16.0;
    const STEP: f64 = 0.00025;
    const NSTEPS: i64 = 120;
    let nv = v.len();
    let mut a: Vec<Complex64> = (0..nv)
        .map(|t| v[t] * Complex64::from_polar(1.0, -(wc - NSTEPS as f64 * STEP) * pos[t]))
        .collect();
    let st: Vec<Complex64> = (0..nv)
        .map(|t| Complex64::from_polar(1.0, -STEP * pos[t]))
        .collect();
    let mut mets = vec![0f64; (2 * NSTEPS + 1) as usize];
    let (mut best_m, mut best_w, mut bi) = (-1.0, wc, 0usize);
    for i in -NSTEPS..=NSTEPS {
        let mut acc = Complex64::new(0.0, 0.0);
        for t in 0..nv {
            acc += a[t];
            a[t] *= st[t];
        }
        let m = acc.norm();
        let idx = (i + NSTEPS) as usize;
        mets[idx] = m;
        if m > best_m {
            best_m = m;
            best_w = wc + i as f64 * STEP;
            bi = idx;
        }
    }
    if bi > 0 && bi < mets.len() - 1 {
        let (m0, m1, m2) = (mets[bi - 1], mets[bi], mets[bi + 1]);
        let den = m0 - 2.0 * m1 + m2;
        if den < -1e-12 {
            best_w += STEP * 0.5 * (m0 - m2) / den;
        }
    }
    let acc: Complex64 = (0..nv)
        .map(|t| v[t] * Complex64::from_polar(1.0, -best_w * pos[t]))
        .sum();
    let mut f = Fit {
        a: (acc.norm() / nv as f64).max(1e-6),
        phi0: acc.arg(),
        w: best_w,
        res: 0.0,
    };
    let mut res = 0.0;
    for t in 0..nv {
        let g = f.gain(pos[t] as usize);
        res += (v[t] - Complex64::new(f64::from(g.re), f64::from(g.im))).norm_sqr();
    }
    f.res = res / nv as f64;
    f
}

fn solve(mut a: Vec<Complex64>, mut b: Vec<Complex64>, n: usize) -> Option<Vec<Complex64>> {
    for c in 0..n {
        let mut piv = c;
        for r in c + 1..n {
            if a[r * n + c].norm() > a[piv * n + c].norm() {
                piv = r;
            }
        }
        if a[piv * n + c].norm() < 1e-12 {
            return None;
        }
        if piv != c {
            for k in 0..n {
                a.swap(c * n + k, piv * n + k);
            }
            b.swap(c, piv);
        }
        for r in c + 1..n {
            let m = a[r * n + c] / a[c * n + c];
            for k in c..n {
                let v = a[c * n + k];
                a[r * n + k] -= m * v;
            }
            let v = b[c];
            b[r] -= m * v;
        }
    }
    let mut x = vec![Complex64::new(0.0, 0.0); n];
    for r in (0..n).rev() {
        let mut acc = b[r];
        for k in r + 1..n {
            acc -= a[r * n + k] * x[k];
        }
        x[r] = acc / a[r * n + r];
    }
    Some(x)
}

enum St {
    NeedMore,
    Reject,
    Ok(Box<RxFrame>, f64),
}

pub struct FrameRx {
    expected_sym_rate: f64,
    buf: Vec<Complex32>,
    mf: Vec<Complex32>,
    mf_done: usize,
    scan: usize,
    pub header_rejects: u64,
}

impl FrameRx {
    /// `expected_sym_rate` > 0: frames of another symbol rate are ignored.
    pub fn new(expected_sym_rate: f64) -> Self {
        FrameRx {
            expected_sym_rate,
            buf: Vec::new(),
            mf: Vec::new(),
            mf_done: 0,
            scan: 0,
            header_rejects: 0,
        }
    }

    fn compute_mf(&mut self) {
        let len = self.buf.len();
        self.mf.resize(len, Complex32::new(0.0, 0.0));
        let to = self.mf_done.max(len.saturating_sub(HALF));
        filter_range(&self.buf, &mut self.mf, self.mf_done, to);
        self.mf_done = to;
    }

    fn metric_at(&self, n: usize) -> (f64, Complex32, Complex32) {
        let zc = preamble();
        let (mut c1, mut c2) = (Complex32::new(0.0, 0.0), Complex32::new(0.0, 0.0));
        let mut e = 0f64;
        for (k, z) in zc.iter().enumerate() {
            let y = self.mf[n + k * SPS];
            e += f64::from(y.norm_sqr());
            if k < PREAMBLE_SYMS / 2 {
                c1 += y * z.conj();
            } else {
                c2 += y * z.conj();
            }
        }
        if e.is_nan() || e <= 1e-20 || !e.is_finite() {
            return (0.0, c1, c2);
        }
        let s = f64::from(c1.norm()) + f64::from(c2.norm());
        (s * s / (PREAMBLE_SYMS as f64 * e), c1, c2)
    }

    pub fn push(&mut self, iq: &[Complex32], out: &mut Vec<RxFrame>) {
        self.buf.extend(iq.iter().map(|v| {
            if v.re.is_finite() && v.im.is_finite() && v.norm_sqr() < 1e12 {
                *v
            } else {
                Complex32::new(0.0, 0.0)
            }
        }));
        self.compute_mf();
        let pre_span = PREAMBLE_SYMS * SPS;
        loop {
            let last = self.mf_done.saturating_sub(pre_span + 16);
            let mut n0 = self.scan;
            let mut found = false;
            while n0 < last {
                if self.metric_at(n0).0 >= DETECT_TH {
                    found = true;
                    break;
                }
                n0 += 1;
            }
            if !found {
                self.scan = self.scan.max(last);
                break;
            }
            let (mut best, mut bm) = (n0, 0.0);
            for q in n0..=n0 + 8 {
                let m = self.metric_at(q).0;
                if m > bm {
                    bm = m;
                    best = q;
                }
            }
            let (m0, c1, c2) = self.metric_at(best);
            let mm = if best > 0 {
                self.metric_at(best - 1).0
            } else {
                0.0
            };
            let mp = self.metric_at(best + 1).0;
            let den = mm - 2.0 * m0 + mp;
            let dl = if den < -1e-9 {
                (0.5 * (mm - mp) / den).clamp(-0.5, 0.5)
            } else {
                0.0
            };
            let t0 = best as f64 + dl;
            let f0 = f64::from((c2 * c1.conj()).arg()) / (TAU * (PREAMBLE_SYMS / 2) as f64);
            match self.try_frame(t0, f0) {
                St::NeedMore => {
                    self.scan = n0;
                    break;
                }
                St::Reject => {
                    self.header_rejects += 1;
                    self.scan = best + 16;
                }
                St::Ok(f, end) => {
                    out.push(*f);
                    self.scan = self.scan.max((end as usize).saturating_sub(16));
                }
            }
        }
        // drop what is behind; never keep more than MAX_BUF (a frame that never completes)
        let mut drop = self.scan.saturating_sub(400);
        if self.buf.len() > MAX_BUF {
            drop = drop.max(self.buf.len() - MAX_BUF / 2);
        }
        let drop = drop.min(self.mf_done);
        if drop > 0 {
            self.buf.drain(..drop);
            self.mf.drain(..drop);
            self.mf_done -= drop;
            self.scan = self.scan.saturating_sub(drop);
        }
    }

    fn try_frame(&self, mut t0: f64, f0: f64) -> St {
        let mf_end = self.mf_done as f64;
        let hdr_end = PREAMBLE_SYMS + HEADER_CODED_BITS;
        if t0 + (SPS * (hdr_end + 1)) as f64 + 4.0 >= mf_end {
            return St::NeedMore;
        }
        let zc = preamble();
        let s: Vec<Complex32> = (0..hdr_end)
            .map(|k| interp(&self.mf, t0 + (k * SPS) as f64) * cexpj(-TAU * f0 * k as f64))
            .collect();
        let pre: Complex32 = (0..PREAMBLE_SYMS).map(|k| s[k] * zc[k].conj()).sum();
        let a0 = pre.norm() / PREAMBLE_SYMS as f32;
        if a0.is_nan() || a0 < 1e-9 {
            return St::Reject;
        }
        let rot = pre.conj() / pre.norm() / a0;
        let z: Vec<Complex32> = (0..HEADER_CODED_BITS)
            .map(|k| s[PREAMBLE_SYMS + k] * rot)
            .collect();
        let mut hdr = None;
        let mut wr = 0.0;
        const W_STEP: f64 = 0.008;
        for gi in 0..26i32 {
            let idx = (gi + 1) / 2 * if gi % 2 == 1 { 1 } else { -1 };
            let w = f64::from(idx) * W_STEP;
            let zz: Vec<Complex32> = (0..HEADER_CODED_BITS)
                .map(|k| {
                    z[k] * cexpj(
                        -w * ((PREAMBLE_SYMS + k) as f64 - (PREAMBLE_SYMS - 1) as f64 / 2.0),
                    )
                })
                .collect();
            let acc2: Complex32 = zz.iter().map(|v| v * v).sum();
            let th = f64::from(acc2.arg()) / 2.0;
            let r = cexpj(-th);
            let hl: Vec<f32> = zz.iter().map(|v| 4.0 * (v * r).re).collect();
            let hb = kris::viterbi(0, &hl, true);
            if hb.len() == HEADER_INFO_BITS
                && let Some(h) = parse_header(&hb)
            {
                hdr = Some(h);
                wr = w;
                break;
            }
        }
        let Some(hdr) = hdr else { return St::Reject };
        let p = Profile::new(hdr.profile, hdr.robust);
        if self.expected_sym_rate > 0.0 && (p.sym_rate - self.expected_sym_rate).abs() > 1.0 {
            return St::Reject;
        }
        if hdr.sweep_idx >= p.sweep_frames {
            return St::Reject;
        }
        let f = p.frame_syms;
        if t0 + (SPS * (f + 1)) as f64 + 8.0 >= mf_end {
            return St::NeedMore;
        }
        let f1 = f0 + wr / TAU;
        let mut sy = vec![Complex32::new(0.0, 0.0); f];
        // the sampling instant that maximises the amplitude of the preamble + pilot fit (the sweep pulls the preamble peak)
        let refine = |sy: &mut Vec<Complex32>, sample: &dyn Fn(f64, &mut Vec<Complex32>)| -> f64 {
            let mut a = [0f64; 9];
            let mut bi = 0;
            for g in 0..9 {
                sample((g as f64 - 4.0) * 0.1, sy);
                a[g] = pilot_fit(sy, &p).a;
                if a[g] > a[bi] {
                    bi = g;
                }
            }
            let mut d = (bi as f64 - 4.0) * 0.1;
            if bi > 0 && bi < 8 {
                let den = a[bi - 1] - 2.0 * a[bi] + a[bi + 1];
                if den < -1e-12 {
                    d += 0.1 * 0.5 * (a[bi - 1] - a[bi + 1]) / den;
                }
            }
            sample(d, sy);
            d
        };
        let mf = &self.mf;
        let t0c = t0;
        t0 += refine(&mut sy, &|dl, sy| {
            for (k, v) in sy.iter_mut().enumerate() {
                *v = interp(mf, t0c + dl + (k * SPS) as f64) * cexpj(-TAU * f1 * k as f64);
            }
        });
        let mut fit = pilot_fit(&sy, &p);
        let mut f2 = f1 + fit.w / TAU;
        // V-sweep removal on the carrier-corrected raw samples, then a second matched filter pass
        {
            let sa = t0.floor() as i64 - 28;
            let seg_len = f * SPS + 60;
            let off = t0 - sa as f64;
            let seg0: Vec<Complex32> = (0..seg_len)
                .map(|i| {
                    let g = sa + i as i64;
                    if g < 0 || g >= self.buf.len() as i64 {
                        return Complex32::new(0.0, 0.0);
                    }
                    let tau = (i as f64 - off) / SPS as f64;
                    self.buf[g as usize] * cexpj(-TAU * f2 * tau)
                })
                .collect();
            let mut seg = seg0;
            let period = (p.sweep_frames * f) as f64;
            let i0 = off.ceil() as usize;
            let i1 = (i0 + f * SPS).min(seg_len);
            let mut ch = vec![Complex32::new(0.0, 0.0); seg_len];
            let fill = |ch: &mut Vec<Complex32>, d: f64| {
                for (i, c) in ch.iter_mut().enumerate().take(i1).skip(i0) {
                    *c = chirp_unit(
                        (hdr.sweep_idx * f) as f64 + (i as f64 - off - d) / SPS as f64,
                        period,
                    );
                }
            };
            let mut vals = Vec::with_capacity(9);
            let (mut best_d, mut best_v) = (0.0, -1.0);
            for gi in -4..=4 {
                fill(&mut ch, f64::from(gi) * 0.1);
                let acc: Complex32 = (i0..i1).map(|i| seg[i] * ch[i].conj()).sum();
                let v = f64::from(acc.norm());
                vals.push(v);
                if v > best_v {
                    best_v = v;
                    best_d = f64::from(gi) * 0.1;
                }
            }
            let bi = ((best_d / 0.1).round() as i64 + 4) as usize;
            if bi > 0 && bi < 8 {
                let den = vals[bi - 1] - 2.0 * vals[bi] + vals[bi + 1];
                if den < -1e-12 {
                    best_d += 0.1 * 0.5 * (vals[bi - 1] - vals[bi + 1]) / den;
                }
            }
            fill(&mut ch, best_d);
            if i1 > i0 {
                let num: Complex32 = (i0..i1).map(|i| seg[i] * ch[i].conj()).sum();
                let c = num / (i1 - i0) as f32;
                for i in i0..i1 {
                    seg[i] -= c * ch[i];
                }
            }
            let mut sm = vec![Complex32::new(0.0, 0.0); seg_len];
            filter_range(&seg, &mut sm, HALF, seg_len - HALF);
            refine(&mut sy, &|dl, sy| {
                for (k, v) in sy.iter_mut().enumerate() {
                    *v = interp(&sm, off + dl + (k * SPS) as f64);
                }
            });
            fit = pilot_fit(&sy, &p);
            f2 += fit.w / TAU;
        }
        // one-tap equaliser, the residual sweep, decode
        let mut zall: Vec<Complex32> = (0..f).map(|k| sy[k] / fit.gain(k)).collect();
        let mut nv = (fit.res / (fit.a * fit.a)).max(1e-3);
        let rm = region_map(p.data_syms);
        let base = hdr_end;
        let k_info = kris::ldpc_k(BLOCK_N, p.rate).unwrap_or(0);
        let mut info_bits = vec![vec![0u8; k_info]; BLOCKS_PER_FRAME];
        let dm = Demapper::new(p.modulation);
        let decode_all =
            |zz: &[Complex32], var: f64, info_bits: &mut Vec<Vec<u8>>| -> (usize, Vec<RxBlock>) {
                let d: Vec<Complex32> = rm.data.iter().map(|&j| zz[base + j]).collect();
                let mut llr_tx = Vec::new();
                dm.demap(&d, var as f32, &mut llr_tx);
                let mut llr = vec![0f32; FRAME_CODED_BITS];
                if llr_tx.len() >= FRAME_CODED_BITS {
                    deinterleave_llr(&llr_tx, &mut llr);
                }
                let mut ok = 0;
                let mut blocks = Vec::with_capacity(BLOCKS_PER_FRAME);
                for (b, info) in info_bits.iter_mut().enumerate() {
                    let iters = kris::ldpc_decode(
                        BLOCK_N,
                        p.rate,
                        &llr[b * BLOCK_N..(b + 1) * BLOCK_N],
                        info,
                        50,
                    );
                    let bytes = kris::pack_bits(info);
                    let pb = p.block_payload_bytes;
                    let good = iters >= 0
                        && bytes.len() >= pb + 2
                        && kris::crc16(&bytes[..pb])
                            == u16::from_be_bytes([bytes[pb], bytes[pb + 1]]);
                    ok += usize::from(good);
                    blocks.push(RxBlock {
                        ok: good,
                        bytes: bytes[..pb.min(bytes.len())].to_vec(),
                    });
                }
                (ok, blocks)
            };
        let hs = header_symbols(&hdr);
        let known = |d: &mut Vec<Complex32>| {
            d[..PREAMBLE_SYMS].copy_from_slice(zc);
            d[PREAMBLE_SYMS..hdr_end].copy_from_slice(&hs);
            for (i, &j) in rm.pilot.iter().enumerate() {
                d[base + j] = Complex32::new(pilot_value(i), 0.0);
            }
        };
        let period = (p.sweep_frames * f) as f64;
        let ch_u: Vec<Complex32> = (0..f)
            .map(|k| chirp_unit((hdr.sweep_idx * f + k) as f64, period))
            .collect();
        // residual sweep cancellation against hard decisions, before the first decode
        for _ in 0..2 {
            let mut d = vec![Complex32::new(0.0, 0.0); f];
            known(&mut d);
            let dd: Vec<Complex32> = rm.data.iter().map(|&j| zall[base + j]).collect();
            let mut llr = Vec::new();
            dm.demap(&dd, nv as f32, &mut llr);
            let bits: Vec<u8> = llr.iter().map(|&v| u8::from(v < 0.0)).collect();
            let hard = kris::qam_map(&bits, p.modulation);
            for (i, &j) in rm.data.iter().enumerate() {
                d[base + j] = hard.get(i).copied().unwrap_or_default();
            }
            for q in 0..2 {
                let (qa, qb) = (f * q / 2, f * (q + 1) / 2);
                let num: Complex32 = (qa..qb).map(|k| (zall[k] - d[k]) * ch_u[k].conj()).sum();
                let c = num / (qb - qa) as f32;
                for k in qa..qb {
                    zall[k] -= c * ch_u[k];
                }
            }
        }
        let pr: f64 = rm
            .pilot
            .iter()
            .enumerate()
            .map(|(i, &j)| {
                f64::from((zall[base + j] - Complex32::new(pilot_value(i), 0.0)).norm_sqr())
            })
            .sum();
        nv = (pr / rm.pilot.len() as f64).max(1e-3);
        let (mut ok_count, mut blocks) = decode_all(&zall, nv, &mut info_bits);
        let mut eq_passes = 0;
        let build_targets = |info_bits: &[Vec<u8>]| -> Vec<Complex32> {
            let mut d = vec![Complex32::new(0.0, 0.0); f];
            known(&mut d);
            let mut code = vec![0u8; FRAME_CODED_BITS];
            for (b, info) in info_bits.iter().enumerate() {
                kris::ldpc_encode(
                    BLOCK_N,
                    p.rate,
                    info,
                    &mut code[b * BLOCK_N..(b + 1) * BLOCK_N],
                );
            }
            let m = kris::qam_map(&interleave_scramble(&code), p.modulation);
            for (i, &j) in rm.data.iter().enumerate() {
                d[base + j] = m.get(i).copied().unwrap_or_default();
            }
            d
        };
        // residual sweep in the symbol domain against the decoder's re-encoded output
        if ok_count < BLOCKS_PER_FRAME {
            let d = build_targets(&info_bits);
            let mut zn = zall.clone();
            for q in 0..4 {
                let (qa, qb) = (f * q / 4, f * (q + 1) / 4);
                let num: Complex32 = (qa..qb).map(|k| (zall[k] - d[k]) * ch_u[k].conj()).sum();
                let c = num / (qb - qa) as f32;
                for k in qa..qb {
                    zn[k] -= c * ch_u[k];
                }
            }
            let err: f64 = (0..f).map(|k| f64::from((zn[k] - d[k]).norm_sqr())).sum();
            let var = (err / f as f64).max(1e-3);
            let mut info2 = info_bits.clone();
            let (ok2, b2) = decode_all(&zn, var, &mut info2);
            if ok2 > ok_count {
                ok_count = ok2;
                blocks = b2;
                info_bits = info2;
                zall = zn;
                nv = var;
            }
        }
        // decision-directed 7-tap equaliser
        const L: usize = 3;
        const T: usize = 2 * L + 1;
        let mut pass = 0;
        while ok_count < BLOCKS_PER_FRAME && pass < 2 {
            let d = build_targets(&info_bits);
            let mut m = vec![Complex64::new(0.0, 0.0); T * T];
            let mut r = vec![Complex64::new(0.0, 0.0); T];
            for k in L..f - L {
                let x: Vec<Complex64> = (0..T)
                    .map(|i| {
                        Complex64::new(f64::from(zall[k + i - L].re), f64::from(zall[k + i - L].im))
                    })
                    .collect();
                let dk = Complex64::new(f64::from(d[k].re), f64::from(d[k].im));
                for i in 0..T {
                    r[i] += x[i].conj() * dk;
                    for j in 0..T {
                        m[i * T + j] += x[i].conj() * x[j];
                    }
                }
            }
            let tr: f64 = (0..T).map(|i| m[i * T + i].re).sum();
            for i in 0..T {
                m[i * T + i] += 1e-3 * tr / T as f64;
            }
            let Some(c) = solve(m, r, T) else { break };
            let mut zn = zall.clone();
            let mut err = 0.0;
            for k in L..f - L {
                let o: Complex64 = (0..T)
                    .map(|i| {
                        c[i] * Complex64::new(
                            f64::from(zall[k + i - L].re),
                            f64::from(zall[k + i - L].im),
                        )
                    })
                    .sum();
                zn[k] = Complex32::new(o.re as f32, o.im as f32);
                err += (o - Complex64::new(f64::from(d[k].re), f64::from(d[k].im))).norm_sqr();
            }
            let var = (err / (f - 2 * L) as f64).max(1e-3);
            let mut info2 = info_bits.clone();
            let (ok2, b2) = decode_all(&zn, var, &mut info2);
            if ok2 > ok_count {
                ok_count = ok2;
                blocks = b2;
                info_bits = info2;
                zall = zn;
                nv = var;
                eq_passes = pass + 1;
                pass += 1;
            } else {
                break;
            }
        }
        let nd = rm.data.len();
        let step = (nd / 400).max(1);
        let data_syms = (0..nd)
            .step_by(step)
            .map(|i| zall[base + rm.data[i]])
            .collect();
        let end = t0 + (f * SPS) as f64;
        St::Ok(
            Box::new(RxFrame {
                hdr,
                prof: p,
                blocks,
                all_ok: ok_count == BLOCKS_PER_FRAME,
                esn0_db: 10.0 * (1.0 / nv).log10(),
                cfo_hz: f2 * p.sym_rate,
                eq_passes,
                data_syms,
            }),
            end,
        )
    }
}
