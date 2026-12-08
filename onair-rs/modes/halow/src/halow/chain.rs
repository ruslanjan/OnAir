// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wi-Fi HaLow receive chain at one internal rate (4, 8 or 16 Msps): front end, STF delay-and-correlate detector (lag 8 us), and per
//! candidate the long training symbols (timing, residual offset, channel), the SIG field of the S1G_1M / S1G_SHORT / S1G_LONG
//! preambles (the long one told by the QBPSK rotation of its second SIG symbol) and the data field (BCC, MCS 0 - 10, one stream).
//! Several streams, STBC, LDPC, A-MPDU and NDP are reported from the SIG field only. Port of core/src/halow/halow_chain.cpp and
//! halow_demod.cpp.

use super::phy::*;
use onair_core::Complex32;
use onair_dsp::Resampler;
use std::collections::VecDeque;
use std::f64::consts::PI;
use std::sync::Arc;

const THR: f64 = 0.30;

/// One PPDU the chain read.
#[derive(Clone, Debug)]
pub struct Event {
    pub sig: Sig,
    /// Some: the data field was decoded (bytes with their FCS, not yet checked).
    pub psdu: Option<Vec<u8>>,
    pub why: &'static str,
    pub cfo_hz: f64,
    pub rssi: f32,
    pub snr_db: f32,
    /// Chain-rate sample of the first long training symbol.
    pub at: i64,
}

#[derive(Clone, Copy, Default, Debug)]
pub struct Stats {
    pub preambles: u64,
    pub sig_ok: u64,
    pub sig_bad: u64,
    pub data_bad: u64,
    pub per_width: [u64; NUM_WIDTHS],
}

#[derive(Clone, Default)]
struct Cand {
    fire: i64,
    cfo: f64,
    stage: u8,
    s0: i64,
    cfo_total: f64,
    w: usize,
    b1: i64,
    sig: Sig,
    h: Vec<Complex32>,
    sigma2: f32,
    rssi: f32,
    snr: f32,
}

/// FFT of symbol windows and the per-symbol demodulation.
struct Demod {
    n: usize,
    fft: Arc<dyn rustfft::Fft<f32>>,
    y: Vec<Complex32>,
}

fn polar(a: f64) -> Complex32 {
    Complex32::new(a.cos() as f32, a.sin() as f32)
}

impl Demod {
    fn new(n: usize) -> Self {
        Demod {
            n,
            fft: fft_plan(n, false),
            y: vec![Complex32::default(); n],
        }
    }
    fn fft_win(&self, x: &[Complex32], y: &mut [Complex32]) {
        y[..self.n].copy_from_slice(&x[..self.n]);
        self.fft.process(&mut y[..self.n]);
        let g = 1.0 / self.n as f32;
        y[..self.n].iter_mut().for_each(|v| *v *= g);
    }

    /// Common phase and slope from the pilots; residual mean squared error.
    fn pilot_fit(
        y: &[Complex32],
        n: usize,
        lays: &[Layout],
        pol_idx: usize,
        h: &[Complex32],
    ) -> (f64, f64, f64) {
        let pol = pilot_polarity(pol_idx);
        let mut pr: Vec<(i32, (f64, f64), f32)> = Vec::new();
        let (mut ar, mut ai) = (0f64, 0f64);
        for l in lays {
            for (i, &k) in l.pilot_k.iter().enumerate() {
                let r0 = ((if i % 4 == 3 { -1 } else { 1 }) * pol) as f32;
                let r = y[bin(k, n)] * h[bin(k, n)].conj() * r0;
                pr.push((k, (r.re as f64, r.im as f64), r0));
                ar += r.re as f64;
                ai += r.im as f64;
            }
        }
        if pr.is_empty() {
            return (0.0, 0.0, 0.0);
        }
        let a = ai.atan2(ar);
        let (mut num, mut den) = (0.0, 0.0);
        for &(k, (re, im), _) in &pr {
            let (c, s) = (a.cos(), -a.sin());
            let th = (im * c + re * s).atan2(re * c - im * s);
            num += k as f64 * th;
            den += (k as f64) * (k as f64);
        }
        let b = if den > 0.0 { num / den } else { 0.0 };
        let mut e = 0.0;
        for &(k, _, r0) in &pr {
            let d = y[bin(k, n)] * polar(-(a + b * k as f64)) - h[bin(k, n)] * r0;
            e += d.norm_sqr() as f64;
        }
        (a, b, e / pr.len() as f64)
    }

    /// SIG symbol: the copies of the layout added with their channel weights; soft bits for BPSK (re) and QBPSK (im).
    fn sig_sym(
        &mut self,
        x: &[Complex32],
        lays: &[Layout],
        pol_idx: usize,
        h: &[Complex32],
        re: &mut Vec<f32>,
        im: &mut Vec<f32>,
        nsum: &mut f64,
        ncnt: &mut usize,
    ) {
        let n = self.n;
        let mut y = std::mem::take(&mut self.y);
        self.fft_win(x, &mut y);
        let (a, b, _) = Self::pilot_fit(&y, n, lays, pol_idx, h);
        re.clear();
        re.resize(lays[0].data_k.len(), 0.0);
        im.clear();
        im.resize(lays[0].data_k.len(), 0.0);
        for l in lays {
            for (i, &k) in l.data_k.iter().enumerate() {
                if k == 0 {
                    continue;
                }
                let hk = h[bin(k, n)];
                let z = y[bin(k, n)] * hk.conj() * polar(-(a + b * k as f64));
                re[i] += z.re;
                im[i] += z.im;
                let h2 = hk.norm_sqr();
                if h2 > 1e-12 {
                    let (zr, zi) = (z.re / h2, z.im / h2);
                    let e1 = (zr.abs() - 1.0).powi(2) + zi * zi;
                    let e2 = (zi.abs() - 1.0).powi(2) + zr * zr;
                    *nsum += e1.min(e2) as f64;
                    *ncnt += 1;
                }
            }
        }
        self.y = y;
    }

    /// Data symbol: equalised tones and their noise variance per real dimension.
    fn data_sym(
        &mut self,
        x: &[Complex32],
        lay: &Layout,
        pol_idx: usize,
        h: &[Complex32],
        sigma2_ltf: f32,
        z: &mut Vec<Complex32>,
        nv: &mut Vec<f32>,
    ) {
        let n = self.n;
        let mut y = std::mem::take(&mut self.y);
        self.fft_win(x, &mut y);
        let (a, b, resid) = Self::pilot_fit(&y, n, std::slice::from_ref(lay), pol_idx, h);
        let s2 = (1.5 * sigma2_ltf).max(resid as f32);
        z.clear();
        z.resize(lay.data_k.len(), Complex32::default());
        nv.clear();
        nv.resize(lay.data_k.len(), 1e9);
        for (i, &k) in lay.data_k.iter().enumerate() {
            if k == 0 {
                continue;
            }
            let hk = h[bin(k, n)];
            let h2 = hk.norm_sqr();
            if h2 < 1e-14 {
                continue;
            }
            z[i] = y[bin(k, n)] * hk.conj() * polar(-(a + b * k as f64)) * (1.0 / h2);
            nv[i] = (s2 / h2 * 0.5).max(1e-7);
        }
        self.y = y;
    }
}

/// Soft coded bits of one data symbol in transmit order.
fn symbol_llr(z: &[Complex32], nv: &[f32], wi: &WidthInfo, mcs: u32, coded: &mut Vec<f32>) {
    let m = mcs_info(mcs);
    let nb = m.nbpscs;
    let ncbps = wi.nsd * nb;
    let mut il = vec![0f32; ncbps];
    let mut l = [0f32; 8];
    for t in 0..z.len().min(wi.nsd) {
        demap_qam(z[t], nv[t], nb, &mut l);
        il[t * nb..t * nb + nb].copy_from_slice(&l[..nb]);
    }
    let raw: Vec<f32> = (0..ncbps)
        .map(|k| il[interleave_j(wi.ncol, wi.nrow * nb, ncbps, nb, k)])
        .collect();
    if m.rep {
        coded.extend((0..ncbps / 2).map(|i| raw[i] + raw[i + ncbps / 2]));
    } else {
        coded.extend_from_slice(&raw);
    }
}

/// Coded bits of the whole data field -> PSDU bytes.
fn decode_data_field(
    coded: &[f32],
    w: usize,
    mcs: u32,
    nsym: usize,
    len: usize,
) -> Option<Vec<u8>> {
    let m = mcs_info(mcs);
    let nd = data_bits_per_sym(w, mcs, 1);
    let nes = encoders(w, mcs, 1);
    if nd == 0 || nsym == 0 {
        return None;
    }
    let eff = if m.rep {
        info(w).nsd / 2
    } else {
        info(w).nsd * m.nbpscs
    };
    if coded.len() < nsym * eff {
        return None;
    }
    let bits: Vec<u8> = if nes == 1 {
        let upto = 2 * (8 + 8 * len + 6);
        let mut d = depuncture(&coded[..nsym * eff], m.num, m.den, nsym * nd * 2);
        d.truncate(upto);
        viterbi(&d)
    } else {
        let s = (m.nbpscs / 2).max(1);
        let mut co = vec![Vec::new(); nes];
        let (mut at, mut e) = (0, 0);
        while at < nsym * eff {
            for i in 0..s {
                if let Some(&v) = coded.get(at + i) {
                    co[e].push(v);
                }
            }
            at += s;
            e = (e + 1) % nes;
        }
        let per = nsym * nd / nes;
        let st: Vec<Vec<u8>> = co
            .iter()
            .map(|c| viterbi(&depuncture(c, m.num, m.den, per * 2)))
            .collect();
        let total = nsym * nd - 6 * nes;
        (0..total)
            .map(|i| st[i % nes].get(i / nes).copied().unwrap_or(0))
            .collect()
    };
    let need = 8 + 8 * len;
    if len < 1 || bits.len() < need + 6 {
        return None;
    }
    let sc = scrambler_from(&bits, bits.len());
    let mut psdu = vec![0u8; len];
    for (i, p) in psdu.iter_mut().enumerate() {
        for b in 0..8 {
            let j = 8 + 8 * i + b;
            *p |= (bits[j] ^ sc[j]) << b;
        }
    }
    Some(psdu)
}

/// One receive chain.
pub struct Chain {
    ri: f64,
    s: i64,
    n: usize,
    lag: usize,
    k_w: usize,
    k_run_min: i32,
    delta: i64,
    back: i64,
    gate: i64,
    widths: Vec<usize>,
    mask: u32,
    dm: Demod,
    pub stats: Stats,
    rs: Option<Resampler>,
    rs_out: Vec<Complex32>,
    buf: Vec<Complex32>,
    p_re: Vec<f32>,
    p_im: Vec<f32>,
    q1: Vec<f32>,
    q2: Vec<f32>,
    base: i64,
    g: i64,
    sa: (f64, f64),
    sp1: f64,
    sp2: f64,
    run: i32,
    armed: bool,
    quiet_until: i64,
    cands: VecDeque<Cand>,
    ltf_t: Vec<Vec<Complex32>>,
    ltf_s: Vec<Vec<f32>>,
}

impl Chain {
    /// `in_rate`: rate of the input; `ri`: 4, 8 or 16 Msps; `widths`: the channel widths this chain tries.
    pub fn new(in_rate: f64, ri: f64, widths: &[usize]) -> Self {
        let s = (ri / 4e6).round().max(1.0) as i64;
        let su = s as usize;
        let gate = if widths.contains(&W1) {
            2300
        } else {
            (240e-6 * ri) as i64 + 500 * s
        };
        let direct = (in_rate - ri).abs() < 1.0;
        Chain {
            ri,
            s,
            n: 128 * su,
            lag: 32 * su,
            k_w: 96 * su,
            k_run_min: 64 * s as i32,
            delta: 8 * s,
            back: 520 * s,
            gate,
            widths: widths.to_vec(),
            mask: 31,
            dm: Demod::new(128 * su),
            stats: Stats::default(),
            rs: (!direct).then(|| Resampler::new(in_rate, ri)),
            rs_out: Vec::new(),
            buf: Vec::new(),
            p_re: Vec::new(),
            p_im: Vec::new(),
            q1: Vec::new(),
            q2: Vec::new(),
            base: 0,
            g: 0,
            sa: (0.0, 0.0),
            sp1: 0.0,
            sp2: 0.0,
            run: 0,
            armed: true,
            quiet_until: 0,
            cands: VecDeque::new(),
            ltf_t: (0..NUM_WIDTHS)
                .map(|w| {
                    if nfft(w) == 128 * su {
                        ltf_time(w)
                    } else {
                        Vec::new()
                    }
                })
                .collect(),
            ltf_s: (0..NUM_WIDTHS).map(ltf_spectrum).collect(),
        }
    }

    pub fn rate(&self) -> f64 {
        self.ri
    }

    pub fn set_width_mask(&mut self, m: u32) {
        self.mask = m;
    }

    fn active(&self) -> bool {
        self.widths.iter().any(|&w| self.mask >> w & 1 != 0)
    }

    /// Takes samples centred on the channel; events of PPDUs read go to `ev`.
    pub fn feed(&mut self, x: &[Complex32], ev: &mut Vec<Event>) {
        if !self.active() {
            return;
        }
        if let Some(rs) = &mut self.rs {
            let mut o = std::mem::take(&mut self.rs_out);
            rs.process(x, &mut o);
            self.detect(&o);
            self.rs_out = o;
        } else {
            self.detect(x);
        }
        self.process(ev);
    }

    fn detect(&mut self, y: &[Complex32]) {
        if y.is_empty() {
            return;
        }
        let n0 = self.buf.len();
        let n = y.len();
        self.buf.extend_from_slice(y);
        let l = self.lag;
        for i in n0..n0 + n {
            let (yr, yi) = (self.buf[i].re, self.buf[i].im);
            let (zr, zi) = if i >= l {
                (self.buf[i - l].re, self.buf[i - l].im)
            } else {
                (0.0, 0.0)
            };
            self.p_re.push(yr * zr + yi * zi);
            self.p_im.push(yi * zr - yr * zi);
            self.q1.push(yr * yr + yi * yi);
            self.q2.push(zr * zr + zi * zi);
        }
        self.g += n as i64;
        let w = self.k_w;
        for i in n0..n0 + n {
            let (mut dr, mut di, mut d1, mut d2) = (
                self.p_re[i] as f64,
                self.p_im[i] as f64,
                self.q1[i] as f64,
                self.q2[i] as f64,
            );
            if i >= w {
                dr -= self.p_re[i - w] as f64;
                di -= self.p_im[i - w] as f64;
                d1 -= self.q1[i - w] as f64;
                d2 -= self.q2[i - w] as f64;
            }
            self.sa.0 += dr;
            self.sa.1 += di;
            self.sp1 += d1;
            self.sp2 += d2;
            let a2 = self.sa.0 * self.sa.0 + self.sa.1 * self.sa.1;
            let pp = self.sp1 * self.sp2 + 1e-30;
            if a2 > THR * THR * pp && self.sp1 > 1e-8 {
                self.run += 1;
            } else {
                self.run = 0;
            }
            if a2 < 0.09 * pp {
                self.armed = true;
            }
            let n_abs = self.base + i as i64;
            if self.armed && self.run >= self.k_run_min && n_abs >= self.quiet_until {
                self.armed = false;
                self.stats.preambles += 1;
                if self.cands.len() >= 8 {
                    continue;
                }
                let (mut sr, mut si) = (0f64, 0f64);
                for k in 1..=(64 * self.s as usize).min(i + 1) {
                    sr += self.p_re[i + 1 - k] as f64;
                    si += self.p_im[i + 1 - k] as f64;
                }
                self.cands.push_back(Cand {
                    fire: n_abs,
                    cfo: si.atan2(sr) * self.ri / (2.0 * PI * self.lag as f64),
                    sigma2: 1e-9,
                    rssi: -200.0,
                    ..Cand::default()
                });
            }
        }
        // the sliding sums drift in floating point: re-sum them exactly once in a while
        if self.g % (1 << 20) < n as i64 {
            let e = self.buf.len();
            let st = e.saturating_sub(w);
            self.sa = (
                self.p_re[st..e].iter().map(|&v| v as f64).sum(),
                self.p_im[st..e].iter().map(|&v| v as f64).sum(),
            );
            self.sp1 = self.q1[st..e].iter().map(|&v| v as f64).sum();
            self.sp2 = self.q2[st..e].iter().map(|&v| v as f64).sum();
        }
    }

    /// Samples s0 .. end rotated by -cfo.
    fn make_seg(&self, s0: i64, end: i64, cfo: f64) -> Option<Vec<Complex32>> {
        if s0 < self.base || end > self.g || end <= s0 || end - s0 > 131_072 * self.s {
            return None;
        }
        let w = -2.0 * PI * cfo / self.ri;
        let off = (s0 - self.base) as usize;
        Some(
            self.buf[off..off + (end - s0) as usize]
                .iter()
                .enumerate()
                .map(|(i, v)| v * polar(w * i as f64))
                .collect(),
        )
    }

    fn sig_start(&self, w: usize, b1: i64) -> i64 {
        let n = self.n as i64;
        let full = n + n / 4;
        if w == W1 {
            b1 - n / 4 + 4 * full
        } else {
            b1 + 2 * n
        }
    }
    fn data_start(&self, s: &Sig, b1: i64) -> i64 {
        let n = self.n as i64;
        self.sig_start(s.w, b1)
            + (info(s.w).sig_syms + extra_syms(s.pre, s.nsts)) as i64 * (n + n / 4)
    }
    fn nsym_of(s: &Sig) -> usize {
        if s.ndp {
            0
        } else if s.agg {
            s.len
        } else {
            data_symbols(s.w, s.mcs, s.len, s.nss(), s.stbc)
        }
    }
    fn frame_end(&self, s: &Sig, b1: i64) -> i64 {
        self.data_start(s, b1) + (Self::nsym_of(s) * sym_len(s.w, s.sgi)) as i64
    }

    /// 0 failed (drop), 1 done, 2 wait for more samples.
    fn try_cand(&mut self, c: &mut Cand, ev: &mut Vec<Event>) -> u8 {
        let s = self.s;
        let n = self.n;
        if c.stage == 0 {
            let end = c.fire + self.gate + 200 * s;
            if self.g < end {
                return 2;
            }
            let s0 = self.base.max(c.fire - self.back);
            let Some(seg) = self.make_seg(s0, end, c.cfo) else {
                return 0;
            };
            let mut hyps: Vec<(usize, i64, f64)> = Vec::new();
            for pass in 0..2 {
                if pass == 1 && hyps.first().is_some_and(|h| h.2 >= 0.6) {
                    break;
                }
                let mut found = Vec::new();
                for &w in &self.widths {
                    if self.mask >> w & 1 == 0 || self.ltf_t[w].is_empty() {
                        continue;
                    }
                    let w1 = w == W1;
                    let ltag = if w1 { n + n / 4 } else { n };
                    let k_n = if w1 { 4 } else { 2 };
                    let lt = &self.ltf_t[w];
                    let el: f64 = lt.iter().map(|v| v.norm_sqr() as f64).sum();
                    let b_stf = (info(w).stf_samples + if w1 { n / 4 } else { n / 2 }) as i64;
                    let (from, to) = if pass == 0 {
                        (
                            c.fire - 109 * s + b_stf - 40 * s,
                            c.fire - 109 * s + b_stf + 40 * s,
                        )
                    } else {
                        (
                            c.fire - 150 * s + b_stf - 128 * s,
                            c.fire - 150 * s + b_stf + 128 * s,
                        )
                    };
                    let (mut best_m, mut best_b) = (0.0, -1i64);
                    for b in from..=to {
                        let r = b - s0;
                        if r < 0 || r as usize + (k_n - 1) * ltag + n > seg.len() {
                            continue;
                        }
                        let mut m = 0.0;
                        for k in 0..k_n {
                            let p = &seg[r as usize + k * ltag..];
                            let mut acc = Complex32::default();
                            for i in 0..n {
                                acc += p[i] * lt[i].conj();
                            }
                            m += acc.norm() as f64;
                        }
                        if m > best_m {
                            best_m = m;
                            best_b = b;
                        }
                    }
                    if best_b < 0 {
                        continue;
                    }
                    let p = &seg[(best_b - s0) as usize..];
                    let mut ew = 0.0;
                    for k in 0..k_n {
                        ew += p[k * ltag..k * ltag + n]
                            .iter()
                            .map(|v| v.norm_sqr() as f64)
                            .sum::<f64>();
                    }
                    let q = best_m / (el * ew / k_n as f64 + 1e-30).sqrt() / k_n as f64;
                    if q > 0.4 {
                        found.push((w, best_b, q));
                    }
                }
                for f in found {
                    match hyps.iter_mut().find(|h| h.0 == f.0) {
                        Some(h) => {
                            if f.2 > h.2 {
                                *h = f;
                            }
                        }
                        None => hyps.push(f),
                    }
                }
                hyps.sort_by(|a, b| b.2.total_cmp(&a.2));
            }
            for (w, b1, _) in hyps {
                let mut work = seg.clone();
                if self.sig_attempt(c, &mut work, s0, w, b1) {
                    break;
                }
            }
            if c.stage == 0 {
                self.stats.sig_bad += 1;
                return 0;
            }
            self.stats.sig_ok += 1;
            self.stats.per_width[c.w] += 1;
            let fe = self.frame_end(&c.sig, c.b1).min(c.b1 + 400_000 * s);
            self.quiet_until = self.quiet_until.max(fe);
        }
        self.decode_data(c, ev)
    }

    fn decode_data(&mut self, c: &Cand, ev: &mut Vec<Event>) -> u8 {
        let sg = &c.sig;
        let wi = info(c.w);
        let n = self.n;
        let mut e = Event {
            sig: sg.clone(),
            psdu: None,
            why: "",
            cfo_hz: c.cfo_total,
            rssi: c.rssi,
            snr_db: c.snr,
            at: c.b1,
        };
        let why = if sg.ndp {
            "NDP"
        } else if sg.stbc {
            "STBC"
        } else if sg.nss() > 1 {
            "spatial streams"
        } else if sg.ldpc {
            "LDPC"
        } else if sg.agg {
            "A-MPDU"
        } else if sg.len < 1 {
            "empty"
        } else {
            ""
        };
        if !why.is_empty() {
            e.why = why;
            ev.push(e);
            return 1;
        }
        let nsym = Self::nsym_of(sg);
        if nsym == 0 || nsym > 1024 {
            e.why = "length";
            ev.push(e);
            return 1;
        }
        let sl = sym_len(c.w, sg.sgi) as i64;
        let gi_d = if sg.sgi { n / 8 } else { n / 4 } as i64;
        let d0 = self.data_start(sg, c.b1);
        let need_end = d0 + nsym as i64 * sl + 8;
        if self.g < need_end {
            return 2;
        }
        let Some(seg) = self.make_seg(c.s0, need_end, c.cfo_total) else {
            return 0;
        };
        let mut h = c.h.clone();
        if sg.pre == PRE_LONG {
            let at = self.sig_start(c.w, c.b1)
                + (wi.sig_syms as i64 + 1) * (n as i64 + n as i64 / 4)
                + n as i64 / 4
                - self.delta
                - c.s0;
            if at < 0 || at as usize + n > seg.len() {
                return 0;
            }
            let mut y = vec![Complex32::default(); n];
            self.dm.fft_win(&seg[at as usize..], &mut y);
            let lt = &self.ltf_s[c.w];
            for t in 0..n {
                h[t] = if lt[t] != 0.0 {
                    y[t] * lt[t]
                } else {
                    Complex32::default()
                };
            }
        }
        let pol_base = wi.sig_syms + usize::from(sg.pre == PRE_LONG);
        let (mut coded, mut nvv, mut z) = (Vec::new(), Vec::new(), Vec::new());
        for j in 0..nsym {
            let at = d0 + j as i64 * sl + gi_d - self.delta - c.s0;
            if at < 0 || at as usize + n > seg.len() {
                self.stats.data_bad += 1;
                return 1;
            }
            self.dm.data_sym(
                &seg[at as usize..],
                &wi.data,
                pol_base + j,
                &h,
                c.sigma2,
                &mut z,
                &mut nvv,
            );
            symbol_llr(&z, &nvv, wi, sg.mcs, &mut coded);
        }
        match decode_data_field(&coded, c.w, sg.mcs, nsym, sg.len) {
            Some(p) => {
                e.psdu = Some(p);
                ev.push(e);
            }
            None => self.stats.data_bad += 1,
        }
        1
    }

    fn sig_attempt(
        &mut self,
        c: &mut Cand,
        seg: &mut [Complex32],
        s0: i64,
        w: usize,
        b1: i64,
    ) -> bool {
        let wi = info(w);
        let n = self.n;
        let w1 = w == W1;
        let full = n + n / 4;
        let ltag = if w1 { full } else { n };
        let k_n = if w1 { 4 } else { 2 };
        let r1 = b1 - s0 - self.delta;
        if r1 < 0 {
            return false;
        }
        let r1 = r1 as usize;
        let sig_win = r1 + if w1 { 4 * full } else { 2 * n + n / 4 };
        let end_sig = sig_win + (wi.sig_syms - 1) * full + n;
        if end_sig + 8 > seg.len() || r1 + (k_n - 1) * ltag + n > seg.len() {
            return false;
        }
        let lt = self.ltf_s[w].clone();
        let mut y = vec![vec![Complex32::default(); n]; k_n];
        for k in 0..k_n {
            self.dm.fft_win(&seg[r1 + k * ltag..], &mut y[k]);
        }
        let (mut dr, mut di) = (0f64, 0f64);
        for k in 0..k_n - 1 {
            for t in 0..n {
                if lt[t] != 0.0 {
                    let z = y[k + 1][t] * y[k][t].conj();
                    dr += z.re as f64;
                    di += z.im as f64;
                }
            }
        }
        let fres = di.atan2(dr) * self.ri / (2.0 * PI * ltag as f64);
        let wst = -2.0 * PI * fres / self.ri;
        for (i, v) in seg.iter_mut().enumerate() {
            *v *= polar(wst * i as f64);
        }
        for k in 0..k_n {
            self.dm.fft_win(&seg[r1 + k * ltag..], &mut y[k]);
        }
        let mut h = vec![Complex32::default(); n];
        let (mut dev, mut dn) = (0f64, 0usize);
        for t in 0..n {
            if lt[t] == 0.0 {
                continue;
            }
            let mut s = Complex32::default();
            for yk in &y {
                s += yk[t];
            }
            s *= 1.0 / k_n as f32;
            h[t] = s * lt[t];
            for yk in &y {
                dev += (yk[t] - s).norm_sqr() as f64;
                dn += 1;
            }
        }
        let sigma2 = if dn > 0 {
            (dev / dn as f64 * k_n as f64 / (k_n - 1).max(1) as f64) as f32
        } else {
            1e-9
        };
        let mut re = vec![Vec::new(); wi.sig_syms];
        let mut im = vec![Vec::new(); wi.sig_syms];
        let (mut nsum, mut ncnt) = (0f64, 0usize);
        for j in 0..wi.sig_syms {
            self.dm.sig_sym(
                &seg[sig_win + j * full..],
                &wi.sig,
                j,
                &h,
                &mut re[j],
                &mut im[j],
                &mut nsum,
                &mut ncnt,
            );
        }
        let pre = if w1 {
            PRE_1M
        } else {
            let e_re: f64 = re[1].iter().map(|v| v.abs() as f64).sum();
            let e_im: f64 = im[1].iter().map(|v| v.abs() as f64).sum();
            if e_im > e_re { PRE_LONG } else { PRE_SHORT }
        };
        let mut coded = Vec::new();
        for j in 0..wi.sig_syms {
            let v = if pre == PRE_LONG && j == 1 {
                &im[j]
            } else {
                &re[j]
            };
            let raw: Vec<f32> = (0..wi.sig_ncbps)
                .map(|k| v[interleave(wi.sig_ncol, wi.sig_nrow, k)])
                .collect();
            if w1 {
                coded.extend((0..wi.sig_ncbps / 2).map(|i| raw[i] + raw[i + wi.sig_ncbps / 2]));
            } else {
                coded.extend_from_slice(&raw);
            }
        }
        let bits = viterbi(&coded);
        let Some(sg) = parse_sig(&bits, w, pre) else {
            return false;
        };
        c.stage = 1;
        c.w = w;
        c.b1 = b1;
        c.sig = sg;
        c.h = h;
        c.sigma2 = sigma2;
        c.s0 = s0;
        c.cfo_total = c.cfo + fres;
        let n0 = r1 + self.delta as usize;
        let n1 = seg.len().min(n0 + 256 * self.s as usize);
        let pw: f64 = seg[n0..n1].iter().map(|v| v.norm_sqr() as f64).sum();
        c.rssi = (10.0 * (pw / (n1 - n0).max(1) as f64 + 1e-20).log10()) as f32;
        let noise = if ncnt > 0 { nsum / ncnt as f64 } else { 1.0 };
        c.snr = (-10.0 * (noise + 1e-6).log10()).clamp(0.0, 40.0) as f32;
        true
    }

    fn process(&mut self, ev: &mut Vec<Event>) {
        while let Some(mut c) = self.cands.pop_front() {
            if c.fire < self.quiet_until && c.stage == 0 {
                continue;
            }
            if self.try_cand(&mut c, ev) == 2 {
                self.cands.push_front(c);
                break;
            }
        }
        let s = self.s;
        let mut keep = self.g - 16_384 * s;
        if let Some(c) = self.cands.front() {
            keep = keep.min(if c.stage == 0 {
                c.fire - self.back - 8
            } else {
                c.s0
            });
        }
        if keep > self.base && keep - self.base > 262_144 * s {
            let drop = ((keep - self.base - 16_384 * s) as usize).min(self.buf.len());
            if drop > 0 {
                self.buf.drain(..drop);
                self.p_re.drain(..drop);
                self.p_im.drain(..drop);
                self.q1.drain(..drop);
                self.q2.drain(..drop);
                self.base += drop as i64;
            }
        }
        while self.cands.len() > 8 {
            self.cands.pop_front();
        }
    }
}
