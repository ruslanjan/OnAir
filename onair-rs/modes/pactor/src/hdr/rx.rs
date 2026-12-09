// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! MIL-STD-188-110B/C Appendix C (STANAG 4539) receiver (port of the receiver of core/src/hfutil/hfu_hdr.cpp, its
//! equaliser path). The 103-symbol block is found by a differential correlation at every sample; the frequency is
//! searched on the channel of its two mini-probes; the rate and interleaver are read from D0 D1 D2. A 16-tap channel
//! estimate from every mini-probe and reinserted preamble (the probes are a periodic Frank sequence, so the estimate
//! is exact over 16 symbols) is interpolated between the probes, and MMSE decision-feedback filters are computed from
//! it every 16 symbols. Then the deinterleaver, the tail-biting Viterbi decoder, the end-of-message pattern and the
//! STANAG 5066 D_PDUs.

use super::coding::*;
use crate::ale3g::common::{Cf, FS, Front, SPS};
use num_complex::Complex64 as Cd;
use onair_mode_hfutil::serial::{D5066, Parser5066};
use std::collections::VecDeque;
use std::f64::consts::PI;

const BAUD: f64 = 2400.0;
const CIR_N: usize = 16;
const FF_LO: i64 = -8;
const FF_HI: i64 = 12;
const NFF: usize = (FF_HI - FF_LO + 1) as usize;
const MAX_FB: usize = 48;
const EQ_SEG: usize = 16;
/// Superframes kept per lock (a lock longer than this, about 24 hours, starts again).
const SUPERS_MAX: usize = 10_000;

#[derive(Clone, Copy, Default)]
struct ProbeEst {
    /// The centre, in symbols from the lock block.
    c: f64,
    p0: i64,
    h: [Cf; CIR_N],
    ok: bool,
    e: f64,
}

#[derive(Clone, Copy)]
struct SuperInfo {
    bps: u32,
    frames: u32,
    blk: [u8; BLOCK],
}

#[derive(Clone, Debug, Default)]
pub struct HdrStatus {
    /// 0 searching, 2 decoding.
    pub state: u8,
    pub cfo_hz: f64,
    pub snr_db: f64,
    pub bps: u32,
    pub frames: u32,
    pub mode: String,
    pub messages: u64,
    pub superframes: u64,
    pub frames_rx: u64,
    pub blocks: u64,
    pub bytes_out: u64,
    pub eoms: u64,
}

struct Filters {
    w: [Cd; NFF],
    b: [Cd; MAX_FB],
    nfb: usize,
    g: f64,
    l1: i64,
}

pub struct HighRateRx {
    front: Front,
    ybuf: Vec<Cf>,
    y: Vec<Cf>,
    y0: i64,
    ny: i64,
    tk: Vec<usize>,
    te: Vec<Cf>,
    scan: i64,
    lock_scan: i64,
    cand_m: f64,
    cand_t: i64,
    cand_c: Cf,
    state: u8,
    t0: f64,
    sps: f64,
    cfo: f64,
    bps: u32,
    frames: u32,
    bad_probes: u32,
    good_probes: u64,
    h_prev_pos: f64,
    ph_ref: f64,
    ph_pos: f64,
    ph_hist: VecDeque<(f64, f64, f64)>,
    cir_l0: i64,
    prof_c: [f64; 16],
    l0_votes: u32,
    prs: Vec<ProbeEst>,
    frame_k: i64,
    probed_frames: i64,
    sync_before: bool,
    supers: Vec<SuperInfo>,
    in_scale: f32,
    eq_noise: f64,
    soft: Vec<f32>,
    eom_win: u32,
    pending_bits: VecDeque<u8>,
    cur_byte: u8,
    cur_bits: u32,
    parser: Parser5066,
    good_est: i64,
    noise_updates: u32,
    block_bad: u32,
    cv_noise: f64,
    dd_noise: f64,
    pub st: HdrStatus,
    /// Outputs since the last take: events, bytes, D_PDUs, and an end-of-message flag per event.
    pub events: Vec<String>,
    pub bytes: Vec<u8>,
    pub pdus: Vec<D5066>,
    /// A message ended (end-of-message pattern, or the signal was lost after good data).
    pub ended: Vec<&'static str>,
}

impl Default for HighRateRx {
    fn default() -> Self {
        Self::new()
    }
}

fn psk8c(n: i32) -> Cf {
    if n < 0 { Cf::default() } else { psk8(n) }
}

impl HighRateRx {
    pub fn new() -> Self {
        let b = block103([0, 0, 0]);
        let mut tk = Vec::new();
        let mut te = Vec::new();
        for k in 1..BLOCK {
            let same_barker = (33..=70).contains(&k) && (k - 32) % 13 != 0;
            if !(known_fixed(k) && known_fixed(k - 1)) && !same_barker {
                continue;
            }
            tk.push(k);
            te.push((psk8(b[k] as i32) * psk8(b[k - 1] as i32).conj()).conj());
        }
        HighRateRx {
            front: Front::new(),
            ybuf: Vec::new(),
            y: Vec::new(),
            y0: 0,
            ny: 0,
            tk,
            te,
            scan: 0,
            lock_scan: 0,
            cand_m: 0.0,
            cand_t: -1,
            cand_c: Cf::default(),
            state: 0,
            t0: 0.0,
            sps: SPS as f64,
            cfo: 0.0,
            bps: 0,
            frames: 0,
            bad_probes: 0,
            good_probes: 0,
            h_prev_pos: 0.0,
            ph_ref: 0.0,
            ph_pos: 0.0,
            ph_hist: VecDeque::new(),
            cir_l0: -6,
            prof_c: [0.0; 16],
            l0_votes: 0,
            prs: Vec::new(),
            frame_k: 1,
            probed_frames: 0,
            sync_before: false,
            supers: Vec::new(),
            in_scale: 1.0,
            eq_noise: 0.05,
            soft: Vec::new(),
            eom_win: 0,
            pending_bits: VecDeque::new(),
            cur_byte: 0,
            cur_bits: 0,
            parser: Parser5066::default(),
            good_est: 0,
            noise_updates: 0,
            block_bad: 0,
            cv_noise: 0.05,
            dd_noise: -1.0,
            st: HdrStatus::default(),
            events: Vec::new(),
            bytes: Vec::new(),
            pdus: Vec::new(),
            ended: Vec::new(),
        }
    }

    fn event(&mut self, s: String) {
        self.events.push(s);
    }

    /// The interpolated sample at an absolute position, the frequency error removed (with the correction that was in
    /// force there).
    fn at(&self, pos: f64) -> Cf {
        let i = pos.floor() as i64;
        let fr = (pos - i as f64) as f32;
        let a = i - self.y0;
        if a < 0 || a + 1 >= self.y.len() as i64 {
            return Cf::default();
        }
        let v = self.y[a as usize] * (1.0 - fr) + self.y[a as usize + 1] * fr;
        let ph = if pos >= self.ph_pos || self.ph_hist.is_empty() {
            self.ph_ref - 2.0 * PI * self.cfo * (pos - self.ph_pos) / FS
        } else {
            let mut k = self.ph_hist.len();
            while k > 1 && self.ph_hist[k - 1].0 > pos {
                k -= 1;
            }
            let (gp, gph, gf) = self.ph_hist[k - 1];
            gph - 2.0 * PI * gf * (pos - gp) / FS
        };
        v * Cf::new(ph.cos() as f32, ph.sin() as f32)
    }

    /// A new frequency from sample `pos` on; the phase stays continuous.
    fn set_cfo(&mut self, f: f64, pos: f64) {
        self.ph_hist.push_back((self.ph_pos, self.ph_ref, self.cfo));
        if self.ph_hist.len() > 64 {
            self.ph_hist.pop_front();
        }
        let p = self.ph_ref - 2.0 * PI * self.cfo * (pos - self.ph_pos) / FS;
        self.ph_ref = p - 2.0 * PI * (p / (2.0 * PI)).round();
        self.ph_pos = pos;
        self.cfo = if f.is_finite() {
            f.clamp(-300.0, 300.0)
        } else {
            self.cfo
        };
    }

    fn pos_of(&self, m: i64) -> f64 {
        self.t0 + m as f64 * self.sps
    }
    fn sym_at(&self, m: i64) -> Cf {
        self.at(self.pos_of(m))
    }
    fn sample_at(&self, m: i64) -> Cf {
        self.at(self.pos_of(m)) * self.in_scale
    }

    pub fn push(&mut self, x: &[Cf]) {
        for c in x.chunks(4096) {
            self.ybuf.clear();
            self.front.process(c, &mut self.ybuf);
            self.y.extend_from_slice(&self.ybuf);
            self.ny += c.len() as i64;
            self.work();
            let mut keep_from = self.ny - 60_000;
            keep_from = if self.state == 2 {
                keep_from.min(self.h_prev_pos as i64 - 4000)
            } else {
                keep_from.min(self.scan - 4000)
            };
            if keep_from > self.y0 + 48_000 {
                self.y.drain(..(keep_from - self.y0) as usize);
                self.y0 = keep_from;
            }
        }
    }

    fn work(&mut self) {
        loop {
            let go = if self.state == 0 {
                self.acquire()
            } else {
                self.track_eq()
            };
            if !go {
                return;
            }
        }
    }

    fn acquire(&mut self) -> bool {
        let span = (BLOCK * SPS) as i64 + 4;
        if self.scan < self.y0 + SPS as i64 {
            self.scan = self.y0 + SPS as i64;
        }
        while self.scan + span < self.ny {
            let base = (self.scan - self.y0) as usize;
            let mut c = Cf::default();
            let mut nrm = 0.0f32;
            let mut q = [0.0f32; 4];
            for (i, &k) in self.tk.iter().enumerate() {
                let a = base + k * SPS;
                let p = self.y[a] * self.y[a - SPS].conj();
                c += p * self.te[i];
                let ap = p.norm();
                nrm += ap;
                q[(k / 26).min(3)] += ap;
            }
            let qmax = q.iter().cloned().fold(0.0, f32::max);
            let qmin = q.iter().cloned().fold(f32::MAX, f32::min);
            // uneven quarters: the start or end of a signal, not the block
            let m = if nrm > 0.0 && qmax < 2.0 * qmin {
                (c.norm() / nrm) as f64
            } else {
                0.0
            };
            // two equal paths halve the match
            if m > 0.3 && m > self.cand_m {
                self.cand_m = m;
                self.cand_t = self.scan;
                self.cand_c = c;
            }
            // the highest within a block length: partly overlapping windows already pass the threshold
            if self.cand_t >= 0 && self.scan > self.cand_t + 110 * SPS as i64 {
                let t = self.cand_t;
                let cc = self.cand_c;
                self.cand_m = 0.0;
                self.cand_t = -1;
                self.scan = t + SPS as i64;
                self.lock_scan = t + SPS as i64;
                if self.lock_at(t, cc.arg() as f64 * BAUD / (2.0 * PI)) {
                    return true;
                }
                continue;
            }
            self.scan += 1;
        }
        false
    }

    /// Coherent fit of the D-independent symbols of the 103 block at position t with frequency f.
    fn fit_fixed(&mut self, t: f64, f: f64, lo: usize, hi: usize) -> Cf {
        let (ts, cs) = (self.t0, self.cfo);
        self.t0 = t;
        self.cfo = f;
        let b = block103([0, 0, 0]);
        let acc: Cf = (lo..hi)
            .filter(|&k| known_fixed(k))
            .map(|k| self.sym_at(k as i64) * psk8(b[k] as i32).conj())
            .sum();
        self.t0 = ts;
        self.cfo = cs;
        acc
    }

    fn best_timing(&mut self, t: i64, f: f64) -> f64 {
        let (mut best_t, mut best_e) = (t as f64, -1.0f32);
        for i in 0..=20 {
            let tt = t as f64 - 1.0 + 0.1 * i as f64;
            let e = self.fit_fixed(tt, f, 0, BLOCK).norm();
            if e > best_e {
                best_e = e;
                best_t = tt;
            }
        }
        best_t
    }

    fn lock_at(&mut self, t: i64, _f0: f64) -> bool {
        self.ph_ref = 0.0;
        self.ph_pos = 0.0;
        self.ph_hist.clear();
        // with multipath the differential phase is biased (the probes are periodic): the frequency from the channel
        let f = self.search_freq(t as f64);
        let best_t = self.best_timing(t, f);
        self.t0 = best_t;
        self.cfo = f;
        self.sps = SPS as f64;
        let (ok, mut dv, hh, snr) = self.read_d();
        // with multipath the other paths count as noise in this fit
        if !ok && snr < -8.0 {
            return false;
        }
        if !self.eq_acquire(&mut dv, hh) {
            return false;
        }
        let Some((r, fr)) = from_d(dv) else {
            self.event(format!(
                "preamble with an unknown rate code D = {} {} {}",
                dv[0], dv[1], dv[2]
            ));
            return false;
        };
        // the start of a transmission (the 184 sync symbols just before) or a reinserted preamble?
        let (mut s, mut e) = (Cf::default(), 0.0f32);
        for k in 0..184 {
            let v = self.sym_at(k as i64 - 184);
            s += v * psk8(SYNC184[k] as i32).conj();
            e += v.norm();
        }
        let start = e > 0.0 && s.norm() / e > 0.35;
        self.bps = r;
        self.frames = fr;
        self.bad_probes = 0;
        self.good_probes = 0;
        self.eq_start(start, dv, hh);
        self.h_prev_pos = self.pos_of(BLOCK as i64 - 16);
        self.soft.clear();
        self.cur_byte = 0;
        self.cur_bits = 0;
        self.eom_win = 0;
        self.pending_bits.clear();
        self.state = 2;
        let m = mode_name(r, fr);
        self.st.state = 2;
        self.st.bps = r;
        self.st.frames = fr;
        self.st.cfo_hz = self.cfo;
        self.st.snr_db = snr;
        self.st.messages += 1;
        self.st.mode = m.clone();
        self.event(format!(
            "{}: {m}, frequency error {:+.1} Hz, SNR {snr:.0} dB",
            if start {
                "transmission start"
            } else {
                "joined at a reinserted preamble"
            },
            self.cfo
        ));
        true
    }

    /// D0 D1 D2 from the 103 block at t0 (and the channel there): (fits, D, channel, SNR).
    fn read_d(&mut self) -> (bool, [u8; 3], Cf, f64) {
        let a = self.fit_fixed(self.t0, self.cfo, 0, BLOCK);
        let b = block103([0, 0, 0]);
        let hh = a / 64.0;
        let mut dv = [0u8; 3];
        if hh.norm() < 1e-9 {
            return (false, dv, hh, -99.0);
        }
        let (mut er, mut nk) = (0.0f64, 0);
        for k in (0..BLOCK).filter(|&k| known_fixed(k)) {
            er += (self.sym_at(k as i64) - hh * psk8(b[k] as i32)).norm_sqr() as f64;
            nk += 1;
        }
        for i in 0..3 {
            let mut z = Cf::default();
            for k in 0..13 {
                z += self.sym_at((32 + 13 * i + k) as i64) * psk8(BARKER[k] as i32).conj();
            }
            z /= hh;
            let q = (z.arg() as f64 / (PI / 2.0)).round() as i64;
            dv[i] = (q.rem_euclid(4) * 2) as u8;
        }
        let ns = er / nk.max(1) as f64;
        let snr = 10.0 * (hh.norm_sqr() as f64 / ns.max(1e-12)).log10();
        (snr > 0.0, dv, hh, snr)
    }

    /// The channel at lags lo..=hi samples (step) from n known symbols from symbol m0.
    fn cir_at(&self, m0: i64, sym: &[u8], lo: i64, hi: i64, step: i64) -> Vec<Cf> {
        let mut c = Vec::new();
        let mut l = lo;
        while l <= hi {
            let a: Cf = sym
                .iter()
                .enumerate()
                .map(|(i, &s)| {
                    self.at(self.pos_of(m0 + i as i64) + l as f64) * psk8(s as i32).conj()
                })
                .sum();
            c.push(a / sym.len() as f32);
            l += step;
        }
        c
    }

    /// The frequency error at a 103-symbol block at sample t: the two mini-probes' channels added coherently over
    /// -96 .. +96 Hz, then the phase change between them (72 symbols apart).
    fn search_freq(&mut self, t: f64) -> f64 {
        let (ts, cs, pr, pp0) = (self.t0, self.cfo, self.ph_ref, self.ph_pos);
        let pp: Vec<u8> = PROBE_PLUS.to_vec();
        let pm: Vec<u8> = PROBE_PLUS.iter().map(|&p| (p + 4) & 7).collect();
        self.t0 = t;
        self.ph_ref = 0.0;
        self.ph_pos = t;
        let eval = |s: &mut Self, f: f64| -> (f64, Cf) {
            s.cfo = f;
            let c1 = s.cir_at(0, &pp, -50, 60, 5);
            let c2 = s.cir_at(72, &pm, -50, 60, 5);
            let mut e = 0.0;
            let mut cross = Cf::default();
            for (a, b) in c1.iter().zip(&c2) {
                e += (a + b).norm_sqr() as f64;
                cross += b * a.conj();
            }
            (e, cross)
        };
        let (mut best, mut fb) = (-1.0, 0.0);
        for i in 0..=64 {
            let f = -96.0 + 3.0 * i as f64;
            let (e, _) = eval(self, f);
            if e > best {
                best = e;
                fb = f;
            }
        }
        for _ in 0..2 {
            let (_, cr) = eval(self, fb);
            fb += cr.arg() as f64 * BAUD / (2.0 * PI * 72.0);
        }
        self.t0 = ts;
        self.cfo = cs;
        self.ph_ref = pr;
        self.ph_pos = pp0;
        fb
    }

    // ---- the decision-feedback equaliser ----

    fn data_start_of(k: i64) -> i64 {
        let s_idx = (k - 1) / FRAMES_PER_SUPER as i64;
        let f = (k - 1) % FRAMES_PER_SUPER as i64 + 1;
        s_idx * SUPER as i64 + BLOCK as i64 + (f - 1) * FRAME as i64
    }

    /// The 8-PSK number of a known symbol (sync, the 103 block, a mini-probe), or -1 for data.
    fn sym_known(&self, m: i64) -> i32 {
        if m < 0 {
            return if self.sync_before && m >= -184 {
                SYNC184[(m + 184) as usize] as i32
            } else {
                -1
            };
        }
        let s_idx = (m / SUPER as i64) as usize;
        let r = (m % SUPER as i64) as usize;
        let Some(si) = self.supers.get(s_idx) else {
            return -1;
        };
        if r < BLOCK {
            return si.blk[r] as i32;
        }
        let q = (r - BLOCK) % FRAME;
        let f = (r - BLOCK) / FRAME + 1;
        if q < DATA {
            return -1;
        }
        let add = if probe_sign(f, si.bps, si.frames) < 0 {
            4
        } else {
            0
        };
        ((PROBE_PLUS[q - DATA] + add) & 7) as i32
    }

    /// The channel from the 31 known symbols at symbol p0, for the 16 lags l0 .. l0 + 15.
    fn estimate(&self, p0: i64) -> ProbeEst {
        let l0 = self.cir_l0;
        let mut e = ProbeEst {
            p0,
            c: p0 as f64 + l0 as f64 + 22.5,
            ..ProbeEst::default()
        };
        let sy: Vec<i32> = (0..31).map(|i| self.sym_known(p0 + i)).collect();
        let yv: Vec<Cf> = (l0 + 15..=l0 + 30)
            .map(|m| self.sample_at(p0 + m))
            .collect();
        for l in 0..CIR_N as i64 {
            let mut a = Cf::default();
            for m in l0 + 15..=l0 + 30 {
                let idx = m - (l + l0);
                let s = if (0..31).contains(&idx) {
                    sy[idx as usize]
                } else {
                    -1
                };
                a += yv[(m - l0 - 15) as usize] * psk8c(s).conj();
            }
            e.h[l as usize] = a / 16.0;
            e.e += e.h[l as usize].norm_sqr() as f64;
        }
        e
    }

    /// The channel at symbol m: Lagrange interpolation over up to two usable probes on each side.
    fn interp_h(&self, m: f64) -> [Cf; CIR_N] {
        let mut out = [Cf::default(); CIR_N];
        let after = self.prs.iter().position(|p| p.c > m);
        let start = after.unwrap_or(self.prs.len());
        let usable =
            |i: usize| self.prs[i].e > 1e-9 && (self.prs[i].c - m).abs() < 2.5 * FRAME as f64;
        let mut idx: Vec<usize> = Vec::with_capacity(4);
        let mut c = 0;
        for i in (0..start).rev() {
            if c >= 2 {
                break;
            }
            if usable(i) {
                idx.push(i);
                c += 1;
            }
        }
        if let Some(a) = after {
            let mut c = 0;
            for i in a..self.prs.len() {
                if c >= 2 {
                    break;
                }
                if usable(i) {
                    idx.push(i);
                    c += 1;
                }
            }
        }
        let n = idx.len();
        if n == 0 {
            return out;
        }
        if n == 1 {
            return self.prs[idx[0]].h;
        }
        if n == 2 && (self.prs[idx[0]].c < m) == (self.prs[idx[1]].c < m) {
            let closest = if (self.prs[idx[0]].c - m).abs() < (self.prs[idx[1]].c - m).abs() {
                idx[0]
            } else {
                idx[1]
            };
            return self.prs[closest].h;
        }
        idx.sort_unstable();
        // the mean rotation between the probes is taken out before the interpolation
        let (mut om, mut ow) = (0.0, 0.0);
        for a in 0..n - 1 {
            let p = &self.prs[idx[a]];
            let q = &self.prs[idx[a + 1]];
            let cc: Cf = (0..CIR_N).map(|l| q.h[l] * p.h[l].conj()).sum();
            let w = cc.norm() as f64;
            om += w * cc.arg() as f64 / (q.c - p.c);
            ow += w;
        }
        let om = if ow > 0.0 { om / ow } else { 0.0 };
        for a in 0..n {
            let mut wgt = 1.0;
            for b in 0..n {
                if b != a {
                    wgt *= (m - self.prs[idx[b]].c) / (self.prs[idx[a]].c - self.prs[idx[b]].c);
                }
            }
            let ph = om * (m - self.prs[idx[a]].c);
            let r = Cf::new(ph.cos() as f32, ph.sin() as f32) * wgt as f32;
            for l in 0..CIR_N {
                out[l] += self.prs[idx[a]].h[l] * r;
            }
        }
        out
    }

    /// MMSE decision-feedback filters for the channel h; the reference is the first path within 10 dB of the
    /// strongest.
    fn mmse(&self, h: &[Cf; CIR_N]) -> Filters {
        let mx = h.iter().map(|v| v.norm_sqr()).fold(0.0f32, f32::max);
        let l0 = self.cir_l0;
        let mut l1 = l0;
        for (l, v) in h.iter().enumerate() {
            if v.norm_sqr() >= 0.1 * mx {
                l1 = l as i64 + l0;
                break;
            }
        }
        let tap = |l: i64| -> Cd {
            let l = l + l1;
            if l >= l0 && l < l0 + CIR_N as i64 {
                let v = h[(l - l0) as usize];
                Cd::new(v.re as f64, v.im as f64)
            } else {
                Cd::default()
            }
        };
        let l_min = l0 - l1;
        let l_max = l0 + CIR_N as i64 - 1 - l1;
        let nfb = (l_max - FF_LO).clamp(0, MAX_FB as i64) as usize;
        let mut r = [[Cd::default(); NFF]; NFF];
        for d in 0..=(FF_HI - l_min) {
            let c: [Cd; NFF] = std::array::from_fn(|k| tap(FF_LO + k as i64 - d));
            for i in 0..NFF {
                if c[i] != Cd::default() {
                    for j in 0..NFF {
                        r[i][j] += c[i] * c[j].conj();
                    }
                }
            }
        }
        for (i, row) in r.iter_mut().enumerate() {
            row[i] += self.eq_noise.max(1e-4);
        }
        let c0: [Cd; NFF] = std::array::from_fn(|k| tap(FF_LO + k as i64));
        // Cholesky R = L L^H, then w = R^-1 c0
        let mut lm = [[Cd::default(); NFF]; NFF];
        for j in 0..NFF {
            let mut sum = r[j][j];
            for k in 0..j {
                sum -= lm[j][k] * lm[j][k].conj();
            }
            let dj = sum.re.max(1e-12).sqrt();
            lm[j][j] = Cd::new(dj, 0.0);
            for i in j + 1..NFF {
                let mut v = r[i][j];
                for k in 0..j {
                    v -= lm[i][k] * lm[j][k].conj();
                }
                lm[i][j] = v / dj;
            }
        }
        let mut yv = [Cd::default(); NFF];
        for i in 0..NFF {
            let mut v = c0[i];
            for k in 0..i {
                v -= lm[i][k] * yv[k];
            }
            yv[i] = v / lm[i][i];
        }
        let mut w = [Cd::default(); NFF];
        for i in (0..NFF).rev() {
            let mut v = yv[i];
            for k in i + 1..NFF {
                v -= lm[k][i].conj() * w[k];
            }
            w[i] = v / lm[i][i].conj();
        }
        let gg: Cd = (0..NFF).map(|k| w[k].conj() * c0[k]).sum();
        let mut b = [Cd::default(); MAX_FB];
        for j in 1..=nfb {
            b[j - 1] = (0..NFF)
                .map(|k| w[k].conj() * tap(FF_LO + k as i64 + j as i64))
                .sum();
        }
        Filters {
            w,
            b,
            nfb,
            g: gg.re.max(1e-6),
            l1,
        }
    }

    /// Symbol m through the filters; `prev(j)` gives s(m - j).
    fn eq_symbol(&self, m: i64, f: &Filters, prev: impl Fn(usize) -> Cf) -> Cf {
        let mut z = Cd::default();
        for k in 0..NFF {
            let v = self.sample_at(m + f.l1 + FF_LO + k as i64);
            z += f.w[k].conj() * Cd::new(v.re as f64, v.im as f64);
        }
        for j in 1..=f.nfb {
            let p = prev(j);
            z -= f.b[j - 1] * Cd::new(p.re as f64, p.im as f64);
        }
        z /= f.g;
        Cf::new(z.re as f32, z.im as f32)
    }

    /// A new channel estimate: its quality, the frequency error, the window of lags, the noise.
    fn add_probe(&mut self, mut e: ProbeEst) {
        let mut ea: f64 = e.h.iter().map(|v| v.norm_sqr() as f64).sum();
        e.ok = ea > 1e-6;
        if let (Some(p), true) = (self.prs.last().copied(), e.ok) {
            let a: Cf = (0..CIR_N).map(|l| e.h[l] * p.h[l].conj()).sum();
            let eb: f64 = p.h.iter().map(|v| v.norm_sqr() as f64).sum();
            let rho = if eb > 0.0 {
                a.norm() as f64 / (ea * eb).sqrt()
            } else {
                0.0
            };
            e.ok = ea > 4.0 * self.eq_noise.max(1e-4) && rho > 0.3;
            if e.ok && p.ok {
                let dt = (e.c - p.c) * self.sps / FS;
                if dt > 0.0 {
                    let f = self.cfo + 0.15 * a.arg() as f64 / (2.0 * PI * dt);
                    self.set_cfo(f, self.pos_of(e.c as i64));
                }
            }
        }
        if e.ok {
            // where the window of lags should start: in the middle of the longest run of lags (modulo 16) with little
            // averaged power, so that no path is split
            for l in 0..CIR_N {
                let c = ((l as i64 + self.cir_l0).rem_euclid(16)) as usize;
                let v = e.h[l].norm_sqr() as f64 / ea;
                self.prof_c[c] = if self.good_est == 0 {
                    v
                } else {
                    0.9 * self.prof_c[c] + 0.1 * v
                };
            }
            let mxp = self.prof_c.iter().cloned().fold(0.0, f64::max);
            let (mut run_start, mut run_len) = (None, 0usize);
            for s0 in 0..16 {
                if self.prof_c[(s0 + 15) % 16] < 0.03 * mxp || self.prof_c[s0] >= 0.03 * mxp {
                    continue;
                }
                let mut len = 0;
                while len < 16 && self.prof_c[(s0 + len) % 16] < 0.03 * mxp {
                    len += 1;
                }
                if len > run_len {
                    run_len = len;
                    run_start = Some(s0);
                }
            }
            let mut best_l = self.cir_l0;
            if let Some(rs) = run_start.filter(|_| run_len < 16) {
                let cut = ((rs + (run_len - 1) / 2) % 16) as i64;
                best_l = ((cut + 1) % 16) - 16;
                if best_l < -12 {
                    best_l += 16;
                }
            }
            self.l0_votes = if best_l != self.cir_l0 {
                self.l0_votes + 1
            } else {
                0
            };
            if self.l0_votes >= 2 || (self.good_est == 0 && best_l != self.cir_l0) {
                // move the window and estimate the stored probes again (their samples are still here)
                self.cir_l0 = best_l;
                self.l0_votes = 0;
                for i in 0..self.prs.len() {
                    let ok = self.prs[i].ok;
                    self.prs[i] = self.estimate(self.prs[i].p0);
                    self.prs[i].ok = ok;
                }
                let ok = e.ok;
                e = self.estimate(e.p0);
                e.ok = ok;
                ea = e.h.iter().map(|v| v.norm_sqr() as f64).sum();
                self.good_est = self.good_est.min(1);
            }
            let _ = ea;
            self.good_est += 1;
        }
        self.prs.push(e);
        if self.prs.len() > 12 {
            self.prs.remove(0);
        }
        // the noise: the probe two back against the cubic through its neighbours
        let n = self.prs.len();
        if n >= 5 && self.prs[n - 5..].iter().all(|p| p.ok) {
            let q = self.prs[n - 3];
            let ids = [n - 5, n - 4, n - 2, n - 1];
            let mut num = 0.0;
            for l in 0..CIR_N {
                let mut pr = Cf::default();
                for a in 0..4 {
                    let mut wgt = 1.0;
                    for b in 0..4 {
                        if b != a {
                            wgt *= (q.c - self.prs[ids[b]].c)
                                / (self.prs[ids[a]].c - self.prs[ids[b]].c);
                        }
                    }
                    pr += self.prs[ids[a]].h[l] * wgt as f32;
                }
                num += (pr - q.h[l]).norm_sqr() as f64;
            }
            let nz = num * 16.0 / (CIR_N as f64 * 2.0);
            let al = if self.noise_updates < 5 { 0.5 } else { 0.2 };
            self.noise_updates += 1;
            self.cv_noise = (1.0 - al) * self.cv_noise + al * nz.clamp(1e-5, 2.0);
        }
    }

    /// The probes after frame k (a mini-probe, or after frame 72 the next 103 block and its D values).
    fn probes_after(&mut self, k: i64) -> bool {
        let s_idx = ((k - 1) / FRAMES_PER_SUPER as i64) as usize;
        let f = (k - 1) % FRAMES_PER_SUPER as i64 + 1;
        if f < FRAMES_PER_SUPER as i64 {
            let p0 = Self::data_start_of(k) + DATA as i64;
            if self.pos_of(p0 + 31 + 12) + 4.0 >= self.ny as f64 {
                return false;
            }
            let e = self.estimate(p0);
            self.add_probe(e);
            return true;
        }
        let bs = (s_idx as i64 + 1) * SUPER as i64;
        if self.pos_of(bs + BLOCK as i64 + 12) + 4.0 >= self.ny as f64 {
            return false;
        }
        if self.supers.len() <= s_idx + 1 {
            let mut ni = self.supers[s_idx];
            ni.blk = block103([0, 0, 0]);
            for v in &mut ni.blk[32..71] {
                *v = 0;
            }
            self.supers.push(ni);
        }
        let e = self.estimate(bs);
        self.add_probe(e);
        let e = self.estimate(bs + 72);
        self.add_probe(e);
        let blk = self.supers[s_idx + 1].blk;
        let dv = self.read_d_eq(bs, &blk);
        let ni = &mut self.supers[s_idx + 1];
        if let Some((r, fr)) = from_d(dv) {
            ni.bps = r;
            ni.frames = fr;
        }
        ni.blk = block103(d_values(ni.bps, ni.frames));
        true
    }

    /// D0 D1 D2 of the 103 block at symbol bs, equalised with the channel of its probes; decisions on the four even
    /// phases.
    fn read_d_eq(&self, bs: i64, blk: &[u8; BLOCK]) -> [u8; 3] {
        let mut dec = [0u8; 39];
        let mut zd = [Cf::default(); 39];
        let mut flt = self.mmse(&self.interp_h((bs + 32 + 6) as f64));
        for k2 in 32..71usize {
            if (k2 - 32) % 13 == 0 {
                flt = self.mmse(&self.interp_h((bs + k2 as i64 + 6) as f64));
            }
            let z = self.eq_symbol(bs + k2 as i64, &flt, |j| {
                let r = k2 as i64 - j as i64;
                if r >= 32 {
                    psk8(dec[(r - 32) as usize] as i32)
                } else if r >= 0 {
                    psk8(blk[r as usize] as i32)
                } else {
                    Cf::default()
                }
            });
            let q = (z.arg() as f64 / (PI / 2.0)).round() as i64;
            dec[k2 - 32] = (q.rem_euclid(4) * 2) as u8;
            zd[k2 - 32] = z;
        }
        std::array::from_fn(|i| {
            let a: Cf = (0..13)
                .map(|k| zd[13 * i + k] * psk8(BARKER[k] as i32).conj())
                .sum();
            let q = (a.arg() as f64 / (PI / 2.0)).round() as i64;
            (q.rem_euclid(4) * 2) as u8
        })
    }

    /// At an acquisition: the channel of the block's two probes must agree (else it was data that looked like the
    /// block), and D0 D1 D2 through the equaliser.
    fn eq_acquire(&mut self, dv: &mut [u8; 3], hh: Cf) -> bool {
        self.in_scale = 1.0 / hh.norm().max(1e-6);
        self.prs.clear();
        self.supers.clear();
        self.cir_l0 = -6;
        self.sync_before = false;
        self.supers.push(SuperInfo {
            bps: 0,
            frames: 0,
            blk: block103([0, 0, 0]),
        });
        let mut a = self.estimate(0);
        let mut b = self.estimate(72);
        let ea: f64 = a.h.iter().map(|v| v.norm_sqr() as f64).sum();
        let eb: f64 = b.h.iter().map(|v| v.norm_sqr() as f64).sum();
        let c: Cf = (0..CIR_N).map(|l| b.h[l] * a.h[l].conj()).sum();
        let rho = if ea > 0.0 && eb > 0.0 {
            c.norm() as f64 / (ea * eb).sqrt()
        } else {
            0.0
        };
        if rho < 0.6 {
            return false;
        }
        a.ok = true;
        b.ok = true;
        self.prs.push(a);
        self.prs.push(b);
        self.eq_noise = 0.02;
        let blk = self.supers[0].blk;
        *dv = self.read_d_eq(0, &blk);
        true
    }

    /// At a lock: the rate, the known symbols of the lock block and its two channel estimates.
    fn eq_start(&mut self, start: bool, dv: [u8; 3], hh: Cf) {
        self.in_scale = 1.0 / hh.norm().max(1e-6);
        self.prs.clear();
        self.supers.clear();
        self.good_est = 0;
        self.cir_l0 = -6;
        self.l0_votes = 0;
        self.prof_c = [0.0; 16];
        self.sync_before = start;
        self.supers.push(SuperInfo {
            bps: self.bps,
            frames: self.frames,
            blk: block103(dv),
        });
        self.frame_k = 1;
        self.probed_frames = 0;
        self.block_bad = 0;
        self.eq_noise = 0.05;
        let e = self.estimate(0);
        self.add_probe(e);
        let e = self.estimate(72);
        self.add_probe(e);
        // the first noise figure: the two estimates of the lock block against each other, the common turn taken out
        if self.prs.len() >= 2 {
            let a = self.prs[0];
            let b = self.prs[1];
            let c: Cf = (0..CIR_N).map(|l| b.h[l] * a.h[l].conj()).sum();
            let r = if c.norm() > 0.0 {
                c.conj() / c.norm()
            } else {
                Cf::new(1.0, 0.0)
            };
            let d: f64 = (0..CIR_N)
                .map(|l| (b.h[l] * r - a.h[l]).norm_sqr() as f64)
                .sum();
            let v = (d * 16.0 / (CIR_N as f64 * 2.0)).clamp(1e-5, 0.5);
            self.eq_noise = v;
            self.cv_noise = v;
        }
        self.dd_noise = -1.0;
        self.noise_updates = 0;
    }

    /// One data frame through the equaliser (once the channel estimates of the next two probes are in).
    fn track_eq(&mut self) -> bool {
        while self.probed_frames < self.frame_k {
            if !self.probes_after(self.probed_frames + 1) {
                return false;
            }
            self.probed_frames += 1;
        }
        let k = self.frame_k;
        let s_idx = ((k - 1) / FRAMES_PER_SUPER as i64) as usize;
        let f = (k - 1) % FRAMES_PER_SUPER as i64 + 1;
        let d0 = Self::data_start_of(k);
        if self.probed_frames < self.frame_k + 1 {
            // the channel after the next probe as well, unless the signal ends here
            let nx = Self::data_start_of(k + 1);
            if self.pos_of(nx + 48) + 4.0 >= self.ny as f64 {
                return false;
            }
            let e: f64 = (8..40)
                .map(|i| self.sample_at(nx + i).norm_sqr() as f64)
                .sum();
            let ef: f64 = (0..DATA as i64)
                .step_by(8)
                .map(|i| self.sample_at(d0 + i).norm_sqr() as f64)
                .sum();
            if e / 32.0 > 0.1 * ef / (DATA / 8) as f64 {
                if !self.probes_after(self.probed_frames + 1) {
                    return false;
                }
                self.probed_frames += 1;
            }
        }
        let si = self.supers[s_idx];
        if si.bps != self.bps || si.frames != self.frames {
            if valid(si.bps, si.frames) {
                self.event("the rate changed at a reinserted preamble".into());
                self.bps = si.bps;
                self.frames = si.frames;
                self.soft.clear();
                self.st.mode = mode_name(self.bps, self.frames);
                self.st.bps = self.bps;
                self.st.frames = self.frames;
            } else {
                self.supers[s_idx].bps = self.bps;
                self.supers[s_idx].frames = self.frames;
            }
        }
        let bps = self.bps;
        let bpsym = bits_per_symbol(bps);
        let it = scr_iters(bps);
        let mm = 1usize << bpsym;
        let mut pts = [Cf::default(); DATA];
        let (mut dd_sum, mut seg_dd) = (0.0f64, 0.0f64);
        let mut seg_soft = [0.0f32; EQ_SEG * 6];
        let mut flt = self.mmse(&self.interp_h((d0 + EQ_SEG as i64 / 2) as f64));
        let mut var = 1.0;
        for i in 0..DATA {
            if i % EQ_SEG == 0 {
                flt = self.mmse(&self.interp_h((d0 + (i + EQ_SEG / 2) as i64) as f64));
                let g = flt.g.min(0.9999);
                var = ((1.0 - g) / g).max(1e-4);
            }
            let z = self.eq_symbol(d0 + i as i64, &flt, |j| {
                if i >= j {
                    pts[i - j]
                } else {
                    psk8c(self.sym_known(d0 + i as i64 - j as i64))
                }
            });
            let s = scramble(i, it);
            let mut best0 = [1e30f32; 6];
            let mut best1 = [1e30f32; 6];
            let (mut best_l, mut best_d) = (0usize, 1e30f32);
            for l in 0..mm {
                let dd = (z - data_point(bps, l, s)).norm_sqr();
                if dd < best_d {
                    best_d = dd;
                    best_l = l;
                }
                for q in 0..bpsym {
                    if (l >> (bpsym - 1 - q)) & 1 == 1 {
                        best1[q] = best1[q].min(dd);
                    } else {
                        best0[q] = best0[q].min(dd);
                    }
                }
            }
            for q in 0..bpsym {
                seg_soft[(i % EQ_SEG) * bpsym + q] = best1[q] - best0[q];
            }
            pts[i] = data_point(bps, best_l, s);
            dd_sum += best_d as f64;
            seg_dd += best_d as f64;
            if i % EQ_SEG == EQ_SEG - 1 {
                // the noise the filters expect, or the error the decisions show if larger (a fade the channel missed)
                let v = var.max(1.5 * seg_dd / EQ_SEG as f64) as f32;
                for q in 0..EQ_SEG * bpsym {
                    let x = seg_soft[q] / v;
                    self.soft.push(if x.is_finite() {
                        x.clamp(-50.0, 50.0)
                    } else {
                        0.0
                    });
                }
                seg_dd = 0.0;
            }
        }
        // the probe after the frame: a good estimate, or noise (or the end of the signal)
        let good = self
            .prs
            .iter()
            .filter(|p| p.p0 == d0 + DATA as i64)
            .map(|p| p.ok)
            .next_back()
            .unwrap_or(false);
        self.bad_probes = if good { 0 } else { self.bad_probes + 1 };
        if good {
            self.good_probes += 1;
        } else {
            self.block_bad += 1;
        }
        // a fade of every path can last a second or more in ITU-R Poor conditions: a well established signal is held
        let hold = match self.good_probes {
            0 => 3,
            1..=3 => 6,
            _ => 24,
        };
        if self.bad_probes >= hold || self.supers.len() > SUPERS_MAX {
            if self.good_probes == 0 {
                self.st.messages = self.st.messages.saturating_sub(1);
                self.unlock(Some("false start dropped"), self.lock_scan as f64, false);
            } else {
                let p = self.pos_of(d0);
                self.unlock(Some("signal lost"), p, true);
            }
            return true;
        }
        let dd = dd_sum / DATA as f64;
        self.dd_noise = if self.dd_noise < 0.0 {
            dd
        } else {
            0.7 * self.dd_noise + 0.3 * dd
        };
        self.eq_noise = self.dd_noise.min(self.cv_noise).clamp(1e-5, 0.5);
        self.st.snr_db = 10.0 * (1.0 / self.eq_noise.max(1e-6)).log10();
        self.h_prev_pos = self.pos_of(d0 + DATA as i64 + 15);
        self.st.frames_rx += 1;
        let frames = self.frames as i64;
        if f % frames == 0 || (frames == 72 && f == FRAMES_PER_SUPER as i64) {
            let need = interleaver_bits(bps, self.frames);
            if self.soft.len() == need {
                let bits = decode_block(&self.soft, bps, self.frames);
                self.st.blocks += 1;
                self.soft.clear();
                let mostly_lost = 2 * self.block_bad as i64 > frames;
                self.block_bad = 0;
                if !mostly_lost && self.deliver(&bits) {
                    let p = self.pos_of(d0 + DATA as i64);
                    self.unlock(Some("end of message"), p, false);
                    return true;
                }
            } else if self.soft.len() > need {
                self.soft.clear();
                self.block_bad = 0;
            }
        }
        if f == FRAMES_PER_SUPER as i64 {
            self.st.superframes += 1;
        }
        self.frame_k += 1;
        self.st.cfo_hz = self.cfo;
        true
    }

    fn unlock(&mut self, why: Option<&'static str>, resume_at: f64, lost: bool) {
        if let Some(w) = why {
            self.event(w.into());
        }
        self.state = 0;
        self.st.state = 0;
        self.scan = (self.y0 + SPS as i64).max(resume_at as i64);
        // whatever is held back (the last 32 bits) belongs to the message
        while let Some(b) = self.pending_bits.pop_front() {
            self.out_bit(b);
        }
        if lost {
            self.ended.push("signal lost");
        }
    }

    fn out_bit(&mut self, b: u8) {
        self.parser.push_bit(b, &mut self.pdus);
        self.cur_byte |= b << self.cur_bits;
        self.cur_bits += 1;
        if self.cur_bits == 8 {
            self.bytes.push(self.cur_byte);
            self.st.bytes_out += 1;
            self.cur_byte = 0;
            self.cur_bits = 0;
        }
    }

    /// True when it stopped at an end-of-message.
    fn deliver(&mut self, bits: &[u8]) -> bool {
        for &b in bits {
            self.eom_win = (self.eom_win << 1) | b as u32;
            self.pending_bits.push_back(b);
            if self.pending_bits.len() >= 32 && self.eom_win == EOM {
                let n = self.pending_bits.len() - 32;
                self.pending_bits.truncate(n);
                while let Some(q) = self.pending_bits.pop_front() {
                    self.out_bit(q);
                }
                self.st.eoms += 1;
                self.ended.push("end of message");
                return true;
            }
            if self.pending_bits.len() > 32
                && let Some(q) = self.pending_bits.pop_front()
            {
                self.out_bit(q);
            }
        }
        false
    }
}
