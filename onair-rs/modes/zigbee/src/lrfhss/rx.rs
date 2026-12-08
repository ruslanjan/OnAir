// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The LR-FHSS receiver. Port of core/src/lrfhss/lrfhss_rx.cpp.
//!
//! The input rate is Np x 488.28125 Hz (Np = 1024, 2048 or 4096: 0.5, 1 or 2 Msps), so one symbol is Np samples and one FFT
//! bin is one symbol rate. A ring keeps the last 0.8 s. Every Np samples an FFT updates a smoothed power per bin; a bin group
//! that stays above a per-bin noise floor is a carrier candidate. After 144 symbols the window of the candidate is mixed to
//! its carrier and cut into 1/16-symbol sums: sliding sums over one symbol are integrate-and-dump values, and the phase step
//! between two of them half a symbol apart is the GMSK bit. The squared steps have a line at the symbol rate whose phase is
//! the carrier error and whose position is the timing. The 32-bit sync word is correlated in both polarities and the header
//! is decoded (CRC-8). The header names the hop sequence, so every payload fragment's carrier is known; its time is found by
//! fitting one inter-hop gap to the energy edges of all fragments, and the soft symbols go to the payload decoder (CRC-16).
//! Everything runs per sample, so any block split gives the same decodes.

use super::proto::{self, HDR_SYMS, Header, PAY_HOP_SYMS, SYM_RATE, SYNC_WORD};
use crate::util::hex;
use onair_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use onair_mode_mesh::proto::decode_lorawan;
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

type C32 = Complex32;
type C64 = rustfft::num_complex::Complex<f64>;

const KCH: usize = 16;
const PRE: i64 = 26;
const WIN_SYMS: i64 = 170;
const TRIGGER: i64 = 144;
const DET: f32 = 1.6;
const WARM: i64 = 48;
const ALPHA: f32 = 1.0 / 16.0;
const ODD: f64 = 244.140625;
const MAX_PKTS: usize = 16;
const ROWS_MAX: usize = 200;

#[derive(Clone, Copy, Default)]
struct Trk {
    k: usize,
    b0: i64,
    b_last: i64,
    missed: i32,
    evaluated: bool,
    matched: bool,
    best: f32,
    f0: f64,
}

struct HdrFound {
    h: Header,
    t: f64,
    f: f64,
    snr: f32,
    level: f32,
}

struct Rep {
    idx: u8,
    t: f64,
}

#[derive(Clone, Default)]
struct Frag {
    ok: bool,
    r0: i64,
    l: usize,
    z: Vec<C32>,
    pe: Vec<f64>,
    pt: f32,
    mu: f64,
    cmin: f64,
    cmax: f64,
    smin: i64,
    smax: i64,
    sbest: i64,
}

struct Pkt {
    h: Header,
    n_grid: usize,
    nf: usize,
    headers_max: usize,
    pos: Vec<i32>,
    reps: Vec<Rep>,
    anchor_t: f64,
    anchor_f: f64,
    anchor_idx: u8,
    f_centre: f64,
    t_end: f64,
    gap: f64,
    gap_sig: f64,
    next_frag: usize,
    frags: Vec<Frag>,
    snr: f32,
    level: f32,
}

struct Seen {
    phy: Vec<u8>,
    fc: f64,
    t: f64,
}

struct Row {
    sec: f64,
    freq: f64,
    level: f32,
    seq_id: u32,
    cr: u8,
    ocw: u32,
    headers: usize,
    len: usize,
    hops: String,
    summary: String,
    hex: String,
}

fn make_z(w: &[C32]) -> Vec<C32> {
    let n = w.len();
    if n < KCH {
        return Vec::new();
    }
    let nz = n - KCH + 1;
    let mut z = Vec::with_capacity(nz);
    let mut s = C64::new(0.0, 0.0);
    for v in &w[..KCH] {
        s += C64::new(v.re as f64, v.im as f64);
    }
    z.push(C32::new(s.re as f32, s.im as f32));
    for m in 1..nz {
        let a = w[m + KCH - 1];
        let b = w[m - 1];
        s += C64::new(a.re as f64 - b.re as f64, a.im as f64 - b.im as f64);
        z.push(C32::new(s.re as f32, s.im as f32));
    }
    z
}

fn step_of(z: &[C32], m: usize) -> C32 {
    z[m] * z[m - KCH].conj()
}

fn cr_name(cr: u8) -> &'static str {
    match cr {
        0 => "1/3",
        1 => "2/3",
        2 => "1/2",
        _ => "5/6",
    }
}

/// Mean of the strongest `q` values (partially sorts `v`).
fn top_mean(v: &mut [f32], q: usize) -> f64 {
    let q = q.clamp(1, v.len().max(1));
    if v.is_empty() {
        return 0.0;
    }
    if q < v.len() {
        v.select_nth_unstable_by(q, |a, b| b.total_cmp(a));
    }
    v[..q].iter().map(|&x| x as f64).sum::<f64>() / q as f64
}

pub struct LrfhssReceiver {
    id: ModeId,
    rate: f64,
    running: bool,
    /// Operating channel width to accept (kHz), 0: any.
    ocw_khz: u32,
    np: usize,
    d: usize,
    fs_o: f64,
    ring: Vec<C32>,
    ring_len: i64,
    n_out: i64,
    wr: usize,
    fft: Option<Arc<dyn Fft<f32>>>,
    fbuf: Vec<C32>,
    scratch: Vec<C32>,
    s: Vec<f32>,
    nb: Vec<f32>,
    ev: Vec<f32>,
    tv: Vec<f32>,
    noise: f64,
    trks: Vec<Trk>,
    pkts: Vec<Pkt>,
    recent: Vec<Seen>,
    rows: Vec<Row>,
    pending: Vec<Decode>,
    ok: u64,
    bad: u64,
    last_snr: f32,
    level: f32,
}

impl LrfhssReceiver {
    pub fn new(id: ModeId, rate: f64) -> Self {
        let mut r = LrfhssReceiver {
            id,
            rate,
            running: false,
            ocw_khz: 0,
            np: 0,
            d: 0,
            fs_o: 0.0,
            ring: Vec::new(),
            ring_len: 0,
            n_out: 0,
            wr: 0,
            fft: None,
            fbuf: Vec::new(),
            scratch: Vec::new(),
            s: Vec::new(),
            nb: Vec::new(),
            ev: Vec::new(),
            tv: Vec::new(),
            noise: 1.0,
            trks: Vec::new(),
            pkts: Vec::new(),
            recent: Vec::new(),
            rows: Vec::new(),
            pending: Vec::new(),
            ok: 0,
            bad: 0,
            last_snr: 0.0,
            level: -200.0,
        };
        r.reset_state();
        r
    }

    fn reset_state(&mut self) {
        self.trks.clear();
        self.pkts.clear();
        self.recent.clear();
        self.n_out = 0;
        self.wr = 0;
        self.np = [1024usize, 2048, 4096]
            .into_iter()
            .find(|&n| (self.rate - n as f64 * SYM_RATE).abs() < 1e-6 * self.rate)
            .unwrap_or(0);
        self.running = self.np > 0;
        if !self.running {
            return;
        }
        let np = self.np;
        self.d = np / KCH;
        self.fs_o = np as f64 * SYM_RATE;
        let n_blk = (0.8 * self.fs_o / np as f64).ceil() as i64;
        self.ring_len = n_blk * np as i64;
        self.ring = vec![C32::new(0.0, 0.0); self.ring_len as usize];
        let fft = FftPlanner::new().plan_fft_forward(np);
        self.scratch = vec![C32::new(0.0, 0.0); fft.get_inplace_scratch_len()];
        self.fft = Some(fft);
        self.fbuf = vec![C32::new(0.0, 0.0); np];
        self.s = vec![0.0; np];
        self.nb = vec![0.0; np];
        self.ev = vec![0.0; np];
        self.tv = vec![0.0; np];
        self.noise = 1.0;
    }

    fn push_out(&mut self, v: C32) {
        self.ring[self.wr] = v;
        self.wr += 1;
        if self.wr == self.ring_len as usize {
            self.wr = 0;
        }
        self.n_out += 1;
        if self.n_out % self.np as i64 == 0 {
            self.block(self.n_out / self.np as i64 - 1);
        }
    }

    fn block(&mut self, b: i64) {
        let np = self.np;
        let base = ((b * np as i64) % self.ring_len) as usize;
        self.fbuf.copy_from_slice(&self.ring[base..base + np]);
        if let Some(f) = &self.fft {
            f.process_with_scratch(&mut self.fbuf, &mut self.scratch);
        }
        let first = b == 0;
        for k in 0..np {
            let p = self.fbuf[k].norm_sqr();
            self.s[k] = if first {
                p
            } else {
                self.s[k] + ALPHA * (p - self.s[k])
            };
        }
        if b < WARM {
            self.nb.copy_from_slice(&self.s);
        } else {
            for k in 0..np {
                let s = self.s[k];
                let n = &mut self.nb[k];
                *n += 0.0003 * (s - *n);
                if s < 1.5 * *n {
                    *n += 0.004 * (s - *n);
                }
            }
        }
        if b % 16 == 0 || b == WARM {
            let mut tmp = self.nb.clone();
            let (_, m, _) = tmp.select_nth_unstable_by(np / 2, |a, b| a.total_cmp(b));
            self.noise = (*m as f64).max(np as f64 * 1e-10);
        }
        if b >= WARM {
            self.detect(b);
        }
        self.service_packets();
    }

    fn bin_freq(&self, k: usize) -> f64 {
        let k = k as i64;
        let np = self.np as i64;
        (if k < np / 2 { k } else { k - np }) as f64 * SYM_RATE
    }

    fn centroid(&self, k: usize) -> f64 {
        let mask = self.np - 1;
        let (mut sw, mut sj) = (0.0, 0.0);
        for j in -1i64..=1 {
            let q = (k as i64 + j) as usize & mask;
            let w = (self.s[q] as f64 - self.nb[q] as f64).max(0.0);
            sw += w;
            sj += j as f64 * w;
        }
        self.bin_freq(k) + if sw > 0.0 { sj / sw } else { 0.0 } * SYM_RATE
    }

    fn detect(&mut self, b: i64) {
        let np = self.np;
        let mask = np - 1;
        let at = |k: usize, d: i64| (k as i64 + d) as usize & mask;
        for k in 0..np {
            self.ev[k] = self.s[at(k, -1)] + self.s[k] + self.s[at(k, 1)];
            self.tv[k] = DET * (self.nb[at(k, -1)] + self.nb[k] + self.nb[at(k, 1)]);
        }
        let mut peaks: Vec<(f32, usize)> = Vec::new();
        for k in 0..np {
            let e = self.ev[k];
            if e.is_nan() || e <= self.tv[k] {
                continue;
            }
            if [-2, -1, 1, 2].iter().any(|&d| e < self.ev[at(k, d)]) {
                continue;
            }
            peaks.push((e / self.tv[k], k));
        }
        peaks.sort_by(|a, b| b.0.total_cmp(&a.0));
        peaks.truncate(24);
        for t in &mut self.trks {
            t.matched = false;
        }
        for &(ratio, k) in &peaks {
            let mut best = None;
            let mut bd = 99;
            for (i, t) in self.trks.iter().enumerate() {
                if t.matched {
                    continue;
                }
                let d = k.abs_diff(t.k);
                let d = d.min(np - d);
                if d <= 1 && d < bd {
                    best = Some(i);
                    bd = d;
                }
            }
            if let Some(i) = best {
                let c = self.centroid(k);
                let t = &mut self.trks[i];
                t.matched = true;
                t.k = k;
                t.b_last = b;
                t.missed = 0;
                if ratio > t.best {
                    t.best = ratio;
                    t.f0 = c;
                }
            } else if self.trks.len() < 64 {
                let f0 = self.centroid(k);
                self.trks.push(Trk {
                    k,
                    b0: b,
                    b_last: b,
                    matched: true,
                    best: ratio,
                    f0,
                    ..Trk::default()
                });
            }
        }
        let mut i = 0;
        while i < self.trks.len() {
            if !self.trks[i].matched {
                self.trks[i].missed += 1;
            }
            let t = self.trks[i];
            let dur = t.b_last - t.b0;
            if !t.evaluated && b >= t.b0 + TRIGGER && dur >= 60 {
                self.trks[i].evaluated = true;
                if !self.expected_fragment(&t)
                    && let Some(hf) = self.try_header(&t)
                {
                    self.on_header(hf);
                }
            }
            let t = self.trks[i];
            if t.missed >= 8 && (t.evaluated || dur < 60) {
                self.trks.remove(i);
            } else {
                i += 1;
            }
        }
    }

    /// Sums of `d` samples mixed down by `f`, from ring sample `r0`.
    fn mix_chunks(&self, f: f64, r0: i64, n: usize) -> Vec<C32> {
        let d = self.d;
        let w = -2.0 * PI * f / self.fs_o;
        let (sr, si) = (w.cos() as f32, w.sin() as f32);
        let rl = self.ring_len;
        let mut out = Vec::with_capacity(n);
        for m in 0..n {
            let mut turns = f * (m * d) as f64 / self.fs_o;
            turns -= turns.floor();
            let ph = -2.0 * PI * turns;
            let (mut pr, mut pi) = (ph.cos() as f32, ph.sin() as f32);
            let (mut ar, mut ai) = (0f32, 0f32);
            let mut idx = ((r0 + (m * d) as i64) % rl + rl) % rl;
            for _ in 0..d {
                let x = self.ring[idx as usize];
                ar += x.re * pr - x.im * pi;
                ai += x.re * pi + x.im * pr;
                let nr = pr * sr - pi * si;
                let ni = pr * si + pi * sr;
                pr = nr;
                pi = ni;
                idx += 1;
                if idx == rl {
                    idx = 0;
                }
            }
            out.push(C32::new(ar, ai));
        }
        out
    }

    fn try_header(&self, t: &Trk) -> Option<HdrFound> {
        let np = self.np as i64;
        let d = self.d as i64;
        let r0 = ((t.b0 - PRE) * np).max(0);
        if r0 < self.n_out - self.ring_len {
            return None;
        }
        let r_end = (r0 + WIN_SYMS * np).min(self.n_out);
        let n = ((r_end - r0) / d).max(0) as usize;
        if n < 100 * KCH {
            return None;
        }
        let z = make_z(&self.mix_chunks(t.f0, r0, n));
        let nz = z.len();
        let mut c = vec![C32::new(0.0, 0.0); nz];
        let mut u = [C64::new(0.0, 0.0); KCH];
        for m in KCH..nz {
            c[m] = step_of(&z, m);
            let q = c[m] * c[m];
            u[m & (KCH - 1)] += C64::new(q.re as f64, q.im as f64);
        }
        let mut ps = 0;
        let mut um = 0.0;
        for (p, v) in u.iter().enumerate() {
            if v.norm() > um {
                um = v.norm();
                ps = p;
            }
        }
        if um <= 0.0 || !um.is_finite() {
            return None;
        }
        let bhat = 0.5 * (-u[ps]).arg();
        let mut ev: Vec<f32> = z.iter().map(|v| v.norm_sqr()).collect();
        let pe = top_mean(&mut ev, (0.45 * nz as f64) as usize);
        if pe < 1.5 * self.noise {
            return None;
        }
        let snr = ((pe - self.noise) / self.noise).max(0.05);
        let kappa = (snr / (1.0 + 0.5 / snr)).min(300.0);
        let (cb, sb) = (bhat.cos() as f32, bhat.sin() as f32);
        let mut x = vec![0f32; nz];
        for m in KCH..nz {
            x[m] = ((c[m].im * cb - c[m].re * sb) as f64 / pe) as f32;
        }
        let sgn: Vec<f32> = (0..32)
            .map(|i| {
                if (SYNC_WORD >> (31 - i)) & 1 != 0 {
                    1.0
                } else {
                    -1.0
                }
            })
            .collect();
        let mut corr = vec![0f32; nz];
        let mut m0 = KCH;
        while m0 + KCH * 31 < nz {
            let ph = (m0 as i64 - ps as i64).rem_euclid(KCH as i64);
            if ph <= 2 || ph >= KCH as i64 - 2 {
                corr[m0] = (0..32).map(|i| sgn[i] * x[m0 + KCH * i]).sum();
            }
            m0 += 1;
        }
        for _ in 0..6 {
            let mut m0 = None;
            let mut bv = 0f32;
            for (m, &v) in corr.iter().enumerate() {
                if v.abs() > bv {
                    bv = v.abs();
                    m0 = Some(m);
                }
            }
            let Some(m0) = m0 else { break };
            if bv < 7.0 {
                break;
            }
            let pol = if corr[m0] >= 0.0 { 1f32 } else { -1.0 };
            let lo = m0.saturating_sub(24);
            let hi = (m0 + 24).min(nz - 1);
            corr[lo..=hi].fill(0.0);
            let mut llr = [0f32; 114];
            for (j, v) in llr.iter_mut().enumerate() {
                let ci = m0 as i64 + KCH as i64 * (j as i64 - 42);
                if ci >= KCH as i64 && ci < nz as i64 {
                    *v = (-pol * x[ci as usize]) * kappa as f32;
                }
            }
            let Some(h) = proto::decode_header(&llr) else {
                continue;
            };
            if h.len < 1
                || h.bw > 9
                || !h.hop
                || (h.grid != 0 && h.bw < 6)
                || h.seq_id >= proto::hop_sequence_count(h.bw, h.grid)
            {
                continue;
            }
            if self.ocw_khz > 0 && proto::ocw_to_bw(self.ocw_khz as f64) != h.bw {
                continue;
            }
            let mut dh = bhat * SYM_RATE / (2.0 * PI);
            if pol < 0.0 {
                dh -= if dh >= 0.0 { 1.0 } else { -1.0 } * ODD;
            }
            return Some(HdrFound {
                h,
                f: t.f0 + dh,
                t: r0 as f64 + (m0 as f64 - 8.0 - (KCH * 42) as f64) * d as f64,
                snr: snr as f32,
                level: (10.0 * ((pe - self.noise).max(1e-20) / (np as f64 * np as f64)).log10())
                    as f32,
            });
        }
        None
    }

    fn frag_start(&self, p: &Pkt, f: usize, gap: f64) -> f64 {
        let h = p.anchor_idx as f64 + 1.0;
        p.anchor_t
            + self.np as f64
                * (h * (HDR_SYMS as f64 + gap) + f as f64 * (PAY_HOP_SYMS as f64 + gap))
    }

    /// A carrier that starts where a known packet's payload fragment is expected is not a header.
    fn expected_fragment(&self, t: &Trk) -> bool {
        let np = self.np as f64;
        for p in &self.pkts {
            for f in p.next_frag.saturating_sub(2)..p.nf {
                let ts = self.frag_start(p, f, p.gap);
                let tb = t.b0 as f64 * np;
                if (tb - ts).abs() > 40.0 * np {
                    if tb < ts {
                        break;
                    }
                    continue;
                }
                if (t.f0 - frag_freq(p, f)).abs() < 2.5 * SYM_RATE {
                    return true;
                }
            }
        }
        false
    }

    fn on_header(&mut self, hf: HdrFound) {
        let h = hf.h;
        let n_grid = proto::channel_count(h.bw, h.grid);
        let nf = proto::fragment_count(h.len, h.cr);
        if nf > 400 || n_grid < 2 {
            return;
        }
        let pos = proto::hop_channels(h.bw, h.grid, h.seq_id, 4 + nf);
        let hh = proto::hop_offset_hz(h.grid, n_grid, pos[3 - h.idx as usize], 0);
        let f_centre = hf.f - if h.idx & 1 != 0 { ODD } else { 0.0 } - hh;
        let np = self.np as f64;
        let t_end = hf.t + np * (h.idx as f64 + 1.0) * (HDR_SYMS as f64 + proto::GAP_SYMS);
        for p in &mut self.pkts {
            if p.h.len != h.len
                || p.h.cr != h.cr
                || p.h.grid != h.grid
                || p.h.bw != h.bw
                || p.h.seq_id != h.seq_id
            {
                continue;
            }
            if (p.f_centre - f_centre).abs() > 250.0 || (p.t_end - t_end).abs() > 24.0 * np {
                continue;
            }
            if p.reps.iter().any(|r| r.idx == h.idx) {
                return;
            }
            p.reps.push(Rep {
                idx: h.idx,
                t: hf.t,
            });
            p.headers_max = p.headers_max.max(h.idx as usize + 1);
            if h.idx < p.anchor_idx {
                p.anchor_idx = h.idx;
                p.anchor_t = hf.t;
                p.anchor_f = hf.f;
                p.h = h;
            }
            if p.reps.len() >= 2 {
                let a = p.reps.iter().max_by_key(|r| r.idx);
                let z = p.reps.iter().min_by_key(|r| r.idx);
                if let (Some(a), Some(z)) = (a, z)
                    && a.idx > z.idx
                {
                    let g = (z.t - a.t) / (np * (a.idx - z.idx) as f64) - HDR_SYMS as f64;
                    if g > 0.2 && g < 14.0 {
                        p.gap = g;
                        p.gap_sig = 0.25;
                    }
                }
            }
            return;
        }
        if self.pkts.len() >= MAX_PKTS {
            self.pkts.remove(0);
        }
        self.pkts.push(Pkt {
            h,
            n_grid,
            nf,
            headers_max: h.idx as usize + 1,
            pos,
            reps: vec![Rep {
                idx: h.idx,
                t: hf.t,
            }],
            anchor_t: hf.t,
            anchor_f: hf.f,
            anchor_idx: h.idx,
            f_centre,
            t_end,
            gap: proto::GAP_SYMS,
            gap_sig: 2.5,
            next_frag: 0,
            frags: vec![Frag::default(); nf],
            snr: hf.snr,
            level: hf.level,
        });
    }

    fn plan_frag(&self, p: &Pkt, f: usize) -> (i64, usize) {
        let h = p.anchor_idx as f64 + 1.0;
        let l = proto::fragment_symbols(f, p.h.len, p.h.cr);
        let pred = self.frag_start(p, f, p.gap);
        let m = (4.0 + (h + f as f64) * p.gap_sig).clamp(4.0, 24.0).ceil() as usize;
        let r0 = (pred - (m as f64 + 1.0) * self.np as f64).floor() as i64;
        (r0, (l + 2 * m + 2) * KCH)
    }

    fn capture_frag(&self, p: &mut Pkt, f: usize, r0: i64, n: usize) {
        let mut fr = Frag {
            l: proto::fragment_symbols(f, p.h.len, p.h.cr),
            r0,
            ..Frag::default()
        };
        let fp = frag_freq(p, f);
        if fp.abs() > self.fs_o * 0.5 - 400.0 || r0 < 0 || r0 < self.n_out - self.ring_len {
            p.frags[f] = fr;
            return;
        }
        fr.z = make_z(&self.mix_chunks(fp, r0, n));
        let nz = fr.z.len();
        fr.pe = vec![0.0; nz + 1];
        let mut ev = Vec::with_capacity(nz);
        for m in 0..nz {
            let e = fr.z[m].norm_sqr();
            ev.push(e);
            fr.pe[m + 1] = fr.pe[m] + e as f64;
        }
        let frac = 0.6 * fr.l as f64 / (nz as f64 / KCH as f64).max(1.0);
        let q = ((frac * nz as f64) as usize)
            .min(nz.saturating_sub(1))
            .max(8);
        let pt = top_mean(&mut ev, q);
        fr.pt = pt as f32;
        fr.smin = 8;
        fr.smax = nz as i64 - 1 - (KCH * (fr.l - 1)) as i64 - 8;
        if fr.smax < fr.smin || pt < 1.7 * self.noise {
            p.frags[f] = fr;
            return;
        }
        fr.mu = 0.5 * (self.noise + pt);
        fr.cmin = f64::INFINITY;
        fr.cmax = f64::NEG_INFINITY;
        fr.sbest = fr.smin;
        for s0 in fr.smin..=fr.smax {
            let v = crit(&fr, s0);
            if v < fr.cmin {
                fr.cmin = v;
            }
            if v > fr.cmax {
                fr.cmax = v;
                fr.sbest = s0;
            }
        }
        fr.ok = true;
        let h = p.anchor_idx as f64 + 1.0;
        let st = r0 as f64 + (fr.sbest * self.d as i64) as f64;
        let g = ((st - p.anchor_t) / self.np as f64
            - h * HDR_SYMS as f64
            - f as f64 * PAY_HOP_SYMS as f64)
            / (h + f as f64);
        if g > 0.2 && g < 14.0 {
            p.gap = g;
            p.gap_sig = (0.8 / (h + f as f64)).clamp(0.05, 2.5);
        }
        p.frags[f] = fr;
    }

    fn service_packets(&mut self) {
        let mut i = 0;
        while i < self.pkts.len() {
            let mut p = std::mem::replace(&mut self.pkts[i], dummy_pkt());
            while p.next_frag < p.nf {
                let (r0, n) = self.plan_frag(&p, p.next_frag);
                if r0 + (n * self.d) as i64 > self.n_out {
                    break;
                }
                let f = p.next_frag;
                self.capture_frag(&mut p, f, r0, n);
                p.next_frag += 1;
            }
            if p.next_frag >= p.nf {
                self.pkts.remove(i);
                self.finalize(&p);
            } else {
                self.pkts[i] = p;
                i += 1;
            }
        }
    }

    /// Soft symbols of one fragment starting at chunk `s0` (timing refined by +-3 chunks); llr > 0 favours 0.
    fn frag_llr(&self, fr: &Frag, s0: i64, out: &mut [f32]) {
        let l = fr.l;
        let nz = fr.z.len() as i64;
        out.fill(0.0);
        let mut best_s = s0;
        let mut best_u = -1.0;
        let mut best_c = C64::new(0.0, 0.0);
        for ds in -3..=3 {
            let sv = s0 + ds;
            let mut u = C64::new(0.0, 0.0);
            for j in 1..l {
                let ci = sv + (KCH * j) as i64 + 8;
                if ci < KCH as i64 || ci >= nz {
                    continue;
                }
                let cc = step_of(&fr.z, ci as usize);
                let qq = cc * cc;
                u += C64::new(qq.re as f64, qq.im as f64);
            }
            if u.norm() > best_u {
                best_u = u.norm();
                best_c = u;
                best_s = sv;
            }
        }
        if best_u <= 0.0 || !best_u.is_finite() {
            return;
        }
        let bh = 0.5 * (-best_c).arg();
        let mut pe = 0.0;
        let mut cnt = 0;
        for j in 1..l.saturating_sub(1) {
            let m = best_s + (KCH * j) as i64;
            if m >= 0 && m < nz {
                pe += fr.z[m as usize].norm_sqr() as f64;
                cnt += 1;
            }
        }
        if cnt == 0 {
            return;
        }
        pe /= cnt as f64;
        if pe < 1.2 * self.noise {
            return;
        }
        let snr = ((pe - self.noise) / self.noise).max(0.05);
        let kappa = (snr / (1.0 + 0.5 / snr)).min(300.0);
        let (cb, sb) = (bh.cos() as f32, bh.sin() as f32);
        for (j, o) in out.iter_mut().enumerate().take(l) {
            let ci = best_s + (KCH * j) as i64 + 8;
            if ci < KCH as i64 || ci >= nz {
                continue;
            }
            let cc = step_of(&fr.z, ci as usize);
            *o = (-((cc.im * cb - cc.re * sb) as f64) / pe * kappa) as f32;
        }
    }

    fn finalize(&mut self, p: &Pkt) {
        let h = p.anchor_idx as usize + 1;
        let nf = p.nf;
        let d = self.d as f64;
        let mut best_g = p.gap;
        let mut best_sc = f64::NEG_INFINITY;
        if p.frags.iter().any(|f| f.ok) {
            let step = 1.0 / (16.0 * (h + nf) as f64);
            let mut g = 0.2;
            while g <= 14.0 {
                let mut sc = 0.0;
                for (f, fr) in p.frags.iter().enumerate() {
                    if !fr.ok {
                        continue;
                    }
                    let st = self.frag_start(p, f, g);
                    let s0 = ((st - fr.r0 as f64) / d).round() as i64;
                    let scale = 1.0 / (fr.pt as f64 - self.noise).max(1e-9);
                    sc += if s0 < fr.smin || s0 > fr.smax {
                        fr.cmin
                    } else {
                        crit(fr, s0)
                    } * scale;
                }
                if sc > best_sc {
                    best_sc = sc;
                    best_g = g;
                }
                g += step;
            }
        }
        let mut llr = Vec::new();
        for (f, fr) in p.frags.iter().enumerate() {
            let l = proto::fragment_symbols(f, p.h.len, p.h.cr);
            let at = llr.len();
            llr.resize(at + l, 0.0);
            if !fr.ok {
                continue;
            }
            let st = self.frag_start(p, f, best_g);
            let s0 = ((st - fr.r0 as f64) / d).round() as i64;
            let s0 = s0.clamp(fr.smin, fr.smax.max(fr.smin));
            self.frag_llr(fr, s0, &mut llr[at..at + l]);
        }
        let mut phy = proto::decode_payload(&llr, p.h.len, p.h.cr);
        if phy.is_none() {
            llr.iter_mut().for_each(|v| *v = -*v);
            phy = proto::decode_payload(&llr, p.h.len, p.h.cr);
        }
        match phy {
            Some(phy) => self.emit(p, phy),
            None => self.bad += 1,
        }
    }

    fn emit(&mut self, p: &Pkt, phy: Vec<u8>) {
        let sec = p.anchor_t / self.fs_o;
        self.recent.retain(|s| sec - s.t <= 6.0);
        if self
            .recent
            .iter()
            .any(|s| s.phy == phy && (s.fc - p.f_centre).abs() < 600.0)
        {
            return;
        }
        self.recent.push(Seen {
            phy: phy.clone(),
            fc: p.f_centre,
            t: sec,
        });
        let bw = p.h.bw;
        let ocw = proto::bw_to_ocw_khz(bw);
        let mut hops: Vec<String> = p
            .pos
            .iter()
            .skip(4)
            .take(40)
            .map(|v| v.to_string())
            .collect();
        if p.nf > 40 {
            hops.push("...".into());
        }
        let label = match (bw, p.h.cr) {
            (2, 0) => "EU868 DR8",
            (2, 1) => "EU868 DR9",
            (4, 0) => "EU868 DR10",
            (4, 1) => "EU868 DR11",
            (8, 0) => "US915 DR5",
            (8, 1) => "US915 DR6",
            _ => "",
        };
        let b = format!("{} bytes, {} kHz, CR {}", p.h.len, ocw, cr_name(p.h.cr));
        let lw = decode_lorawan(&phy);
        let mut s = if label.is_empty() {
            b.clone()
        } else {
            label.to_string()
        };
        if lw.ok {
            let mut w = lw.kind.clone();
            if !lw.from.is_empty() {
                w += &format!(" {}", lw.from);
            }
            if !lw.to.is_empty() {
                w += &format!(" -> {}", lw.to);
            }
            if !lw.detail.is_empty() {
                w += &format!(", {}", lw.detail);
            }
            s += &format!(": {w}");
        } else if !label.is_empty() {
            s += &format!(", {b}");
        }
        let row = Row {
            sec,
            freq: p.anchor_f,
            level: p.level,
            seq_id: p.h.seq_id,
            cr: p.h.cr,
            ocw,
            headers: p.headers_max,
            len: p.h.len,
            hops: hops.join(" "),
            summary: s.clone(),
            hex: hex(&phy, " "),
        };
        let mut dcd = Decode::new(self.id, s)
            .field("length", row.len)
            .field("ocw_khz", row.ocw)
            .field("coding_rate", cr_name(row.cr))
            .field("grid_hz", proto::grid_hz(p.h.grid))
            .field("hop_sequence", row.seq_id)
            .field("headers", row.headers)
            .field("hops", p.headers_max + p.nf)
            .field("hop_positions", &row.hops)
            .field("freq_hz", format!("{:.0}", row.freq))
            .field("centre_offset_hz", format!("{:.0}", p.f_centre))
            .field("level_dbfs", format!("{:.1}", row.level))
            .field("time_s", format!("{:.3}", row.sec))
            .field("lorawan", lw.ok)
            .field("hex", &row.hex);
        if !label.is_empty() {
            dcd = dcd.field("data_rate", label);
        }
        for (k, v) in &lw.fields {
            dcd = dcd.field(k, v);
        }
        self.pending.push(dcd);
        self.rows.insert(0, row);
        self.rows.truncate(ROWS_MAX);
        self.ok += 1;
        self.last_snr = 10.0 * p.snr.max(0.05).log10();
    }

    fn table(&self, out: &mut RxOutput) {
        let cols = [
            "Time s", "Freq Hz", "Level dB", "OCW kHz", "CR", "Seq", "Headers", "Bytes", "Hops",
            "Summary", "Hex",
        ];
        out.tables.push(TableOut {
            key: "packets".into(),
            title: "Packets".into(),
            columns: cols.iter().map(|s| s.to_string()).collect(),
            rows: self
                .rows
                .iter()
                .map(|r| {
                    vec![
                        format!("{:.3}", r.sec),
                        format!("{:.0}", r.freq),
                        format!("{:.1}", r.level),
                        r.ocw.to_string(),
                        cr_name(r.cr).to_string(),
                        r.seq_id.to_string(),
                        r.headers.to_string(),
                        r.len.to_string(),
                        r.hops.clone(),
                        r.summary.clone(),
                        r.hex.clone(),
                    ]
                })
                .collect(),
        });
    }
}

fn crit(fr: &Frag, s0: i64) -> f64 {
    let m1 = s0 + (KCH * (fr.l - 1)) as i64;
    fr.pe[m1 as usize + 1] - fr.pe[s0 as usize] - fr.mu * (m1 - s0 + 1) as f64
}

fn frag_freq(p: &Pkt, f: usize) -> f64 {
    let hh = proto::hop_offset_hz(p.h.grid, p.n_grid, p.pos[3 - p.anchor_idx as usize], 0);
    let hf = proto::hop_offset_hz(p.h.grid, p.n_grid, p.pos[4 + f], 0);
    p.anchor_f - if p.anchor_idx & 1 != 0 { ODD } else { 0.0 } + (hf - hh)
}

fn dummy_pkt() -> Pkt {
    Pkt {
        h: Header::default(),
        n_grid: 0,
        nf: 0,
        headers_max: 0,
        pos: Vec::new(),
        reps: Vec::new(),
        anchor_t: 0.0,
        anchor_f: 0.0,
        anchor_idx: 0,
        f_centre: 0.0,
        t_end: 0.0,
        gap: 0.0,
        gap_sig: 0.0,
        next_frag: 0,
        frags: Vec::new(),
        snr: 0.0,
        level: 0.0,
    }
}

const OCW_CHOICES: &[&str] = &["auto", "137", "336", "1523"];

impl Receiver for LrfhssReceiver {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut pw = 0f64;
        for x in iq {
            if x.re.is_finite() && x.im.is_finite() {
                pw += (x.re as f64).powi(2) + (x.im as f64).powi(2);
            }
        }
        self.level = (10.0 * (pw / iq.len() as f64 + 1e-20).log10()) as f32;
        if !self.running {
            return;
        }
        let before = self.ok;
        for &x in iq {
            let v = if x.re.is_finite() && x.im.is_finite() {
                x
            } else {
                C32::new(0.0, 0.0)
            };
            self.push_out(v);
        }
        out.decodes.append(&mut self.pending);
        if self.ok != before {
            self.table(out);
        }
    }

    fn status(&self) -> RxStatus {
        let text = if !self.running {
            "LR-FHSS needs 0.5, 1 or 2 Msps".to_string()
        } else if self.ok == 0 && self.bad == 0 {
            format!("searching, {} packets in progress", self.pkts.len())
        } else {
            format!("{} packets ({} payload CRC failed)", self.ok, self.bad)
        };
        RxStatus {
            locked: self.ok > 0,
            level_db: self.level,
            snr_db: (self.ok > 0).then_some(self.last_snr),
            text,
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.rows.clear();
        self.pending.clear();
        self.ok = 0;
        self.bad = 0;
        self.reset_state();
    }

    fn params(&self) -> Vec<Param> {
        let v = if self.ocw_khz == 0 {
            "auto".to_string()
        } else {
            self.ocw_khz.to_string()
        };
        vec![Param::choice(
            "ocw",
            "Operating channel width kHz",
            &v,
            OCW_CHOICES,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "ocw" => {
                self.ocw_khz = match value {
                    "auto" | "0" => 0,
                    v => match v.parse::<u32>() {
                        Ok(k) if (30..=1600).contains(&k) => k,
                        _ => {
                            return Err(Error::Format(format!("\"{value}\": not a channel width")));
                        }
                    },
                };
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}
