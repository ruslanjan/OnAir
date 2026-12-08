// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-T2 demodulator, after `core/src/t2/t2rx_*.cpp`, frame by frame: P1 detection (the C-A-B correlation) and
//! decoding (S1, S2, the carrier offset over +-17 hypotheses of 1/542 T), guard interval detection from the cyclic
//! prefix, the fine carrier offset from the cyclic prefixes of the frame, the integer offset checked on the P2 pilots,
//! common phase and timing slope from the pilots that two neighbouring symbols share, channel estimation (P2
//! pilots; in the data symbols every known pilot of a carrier on the scattered grid, linear in time, then windowed
//! sinc in frequency), L1-pre and L1-post, the frequency, cell and time de-interleavers, demapping, LDPC (blocks in
//! parallel), BCH, the BB descrambler and the BB frames to transport packets. Samples at the native rate in.

use super::fec::{
    PlpFec, bb_randomiser, bch_for, bit_map, cell_deinterleave, dims, qam_demap_block,
};
use super::l1::{self, L1Post, L1Pre};
use super::ldpc::{LdpcWork, ldpc_for};
use super::modulator::{P1_A, P1_B, P1_C, P1_LEN, p1_randomiser};
use super::ofdm::*;
use super::tables::*;
use crate::dvbt::fec::FecOut;
use crate::fft::Fft;
use crate::ofdm::{GridInterp, rotate};
use onair_core::Complex32;

/// Direction of the fractional timing correction of [`T2Demod::symbol`].
const TIMING_SIGN: f64 = 1.0;
use onair_mode_tvcore::bbunpack::BbUnpacker;
use onair_mode_tvcore::ts::{TS_PACKET, TsSink};
use rayon::prelude::*;
use std::f64::consts::PI;

const P1_THRESHOLD: f64 = 0.30;
const PEAK_HALF: i64 = 700;
const P1_MIN_CONF: f64 = 0.40;
const MAX_BUF: usize = 6_000_000;

/// What the T2 receiver has found.
#[derive(Clone, Debug, Default)]
pub struct T2Status {
    /// 0 searching, 1 P1 found, 2 L1 decoded, 3 transport stream flowing.
    pub level: u8,
    pub s1: u8,
    pub fft_name: &'static str,
    pub gi: Option<u8>,
    pub pre: Option<L1Pre>,
    pub post: Option<L1Post>,
    pub plp: Option<PlpFec>,
    pub plp_id: Option<u32>,
    pub snr_db: f32,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub frames: u64,
    pub blocks_ok: u64,
    pub blocks_failed: u64,
    pub packets: u64,
    pub note: String,
}

struct Collect<'a>(&'a mut Vec<FecOut>, &'a mut u64);

impl TsSink for Collect<'_> {
    fn push_packet(&mut self, p: &[u8; TS_PACKET]) {
        *self.1 += 1;
        self.0.push(FecOut::Packet(*p));
    }
    fn mark_loss(&mut self) {
        self.0.push(FecOut::Loss);
    }
}

#[derive(Clone, Copy, Debug)]
struct P1Info {
    pos: i64,
    s1: u8,
    s2: u8,
    cfo: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Phase {
    /// Search the whole buffer for a P1.
    Search,
    /// Search a window around an expected P1 position.
    Expect(f64),
    /// A P1 at this position: process its frame.
    Frame(f64),
}

pub struct T2Demod {
    fs: f64,
    buf: Vec<Complex32>,
    base: i64,
    scan_pos: i64,
    phase: Phase,
    misses: usize,
    // signal
    p1: Option<P1Info>,
    fft_code: u8,
    n: usize,
    g: usize,
    gi: Option<u8>,
    n_p2: usize,
    cfo: f64,
    sro: f64,
    frame_syms: usize,
    last_p1: Option<f64>,
    pre: Option<L1Pre>,
    post: Option<L1Post>,
    pm: Option<PilotMap>,
    want_plp: Option<u32>,
    // work
    fft: Option<Fft>,
    p1fft: Fft,
    interp: GridInterp,
    bb: BbUnpacker,
    out: Vec<FecOut>,
    // stats
    frames: u64,
    blocks_ok: u64,
    blocks_failed: u64,
    packets: u64,
    snr_db: f32,
    /// Half-width (symbols) of the channel's time smoothing in the last frame; 0 linear interpolation.
    smooth: usize,
    level: u8,
    plp: Option<PlpFec>,
    plp_id: Option<u32>,
    note: String,
    l1_fails: usize,
}

impl T2Demod {
    pub fn new(fs: f64) -> Self {
        T2Demod {
            fs,
            buf: Vec::new(),
            base: 0,
            scan_pos: 0,
            phase: Phase::Search,
            misses: 0,
            p1: None,
            fft_code: 0,
            n: 0,
            g: 0,
            gi: None,
            n_p2: 0,
            cfo: 0.0,
            sro: 0.0,
            frame_syms: 0,
            last_p1: None,
            pre: None,
            post: None,
            pm: None,
            want_plp: None,
            fft: None,
            p1fft: Fft::new(1024),
            interp: GridInterp::default(),
            bb: BbUnpacker::new(),
            out: Vec::new(),
            frames: 0,
            blocks_ok: 0,
            blocks_failed: 0,
            packets: 0,
            snr_db: 0.0,
            smooth: 0,
            level: 0,
            plp: None,
            plp_id: None,
            note: String::new(),
            l1_fails: 0,
        }
    }

    pub fn reset(&mut self) {
        let (fs, want) = (self.fs, self.want_plp);
        *self = T2Demod::new(fs);
        self.want_plp = want;
    }

    /// The data PLP to decode (None: the first).
    pub fn set_plp(&mut self, id: Option<u32>) {
        self.want_plp = id;
    }

    /// True once an L1-pre was decoded (the signal is DVB-T2).
    pub fn locked(&self) -> bool {
        self.level >= 2
    }

    pub fn status(&self) -> T2Status {
        T2Status {
            level: self.level,
            s1: self.p1.map_or(0, |p| p.s1),
            fft_name: if self.n > 0 {
                fft_mode(self.fft_code).map_or("?", |m| m.name)
            } else {
                ""
            },
            gi: self.gi,
            pre: self.pre.clone(),
            post: self.post.clone(),
            plp: self.plp,
            plp_id: self.plp_id,
            snr_db: self.snr_db,
            cfo_hz: self.cfo,
            clock_ppm: self.sro * 1e6,
            frames: self.frames,
            blocks_ok: self.blocks_ok,
            blocks_failed: self.blocks_failed,
            packets: self.packets,
            note: self.note.clone(),
        }
    }

    fn end(&self) -> i64 {
        self.base + self.buf.len() as i64
    }

    fn at(&self, i: i64) -> Complex32 {
        let k = i - self.base;
        if k >= 0 && (k as usize) < self.buf.len() {
            self.buf[k as usize]
        } else {
            Complex32::new(0.0, 0.0)
        }
    }

    /// Samples in; packets and loss marks out.
    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<FecOut>) {
        self.buf.extend_from_slice(x);
        let mut guard = 0;
        while self.step() {
            guard += 1;
            if guard > 10_000 {
                break;
            }
        }
        out.append(&mut self.out);
        self.trim();
    }

    fn trim(&mut self) {
        let keep_from = match self.phase {
            Phase::Search => self.scan_pos - 4096,
            Phase::Expect(p) => p as i64 - self.search_window() - 8192,
            Phase::Frame(p) => p as i64 - 8192,
        };
        let cut = keep_from - self.base;
        if cut > 1 << 16 {
            let cut = (cut as usize).min(self.buf.len());
            self.buf.drain(..cut);
            self.base += cut as i64;
        }
        if self.buf.len() > MAX_BUF {
            // nothing consumes the samples (a frame longer than any T2 frame): start over
            let drop = self.buf.len() - (1 << 20);
            self.buf.drain(..drop);
            self.base += drop as i64;
            self.phase = Phase::Search;
            self.scan_pos = self.base;
        }
    }

    fn search_window(&self) -> i64 {
        let fl = self.frame_len() as f64;
        (600.0 + fl * 200e-6) as i64
    }

    fn frame_len(&self) -> usize {
        P1_LEN + self.frame_syms * (self.n + self.g)
    }

    fn step(&mut self) -> bool {
        match self.phase {
            Phase::Search => {
                let lo = self.scan_pos.max(self.base + P1_B as i64);
                let hi = self.end() - P1_LEN as i64 - 1;
                if hi - lo < 2 * PEAK_HALF + 4096 {
                    return false;
                }
                match self.search(lo, hi, true) {
                    Some(p) => {
                        self.found_p1(p, false);
                        true
                    }
                    None => {
                        self.scan_pos = hi - 2 * PEAK_HALF;
                        false
                    }
                }
            }
            Phase::Expect(pos) => {
                let w = self.search_window();
                let lo = (pos as i64 - w).max(self.base + P1_B as i64);
                let hi = pos as i64 + w;
                if self.end() < hi + P1_LEN as i64 + PEAK_HALF + 2 {
                    return false;
                }
                match self.search(lo, hi, false) {
                    Some(p) => {
                        self.misses = 0;
                        self.found_p1(p, true);
                    }
                    None => {
                        self.misses += 1;
                        if self.misses >= 3 || self.p1.is_none() {
                            self.lose("no P1 where it was expected");
                            self.phase = Phase::Search;
                            self.scan_pos = lo;
                        } else {
                            // fly on: the frame where the P1 should have been
                            self.phase = Phase::Frame(pos);
                        }
                    }
                }
                true
            }
            Phase::Frame(pos) => self.frame(pos),
        }
    }

    fn lose(&mut self, why: &str) {
        self.note = why.to_owned();
        self.level = self.level.min(1);
        self.bb.lost(&mut Collect(&mut self.out, &mut self.packets));
    }

    // ------------------------------------------------------------------ P1
    /// The P1 metric at every position in [lo, hi]; the best peak above the threshold that is a maximum within
    /// +-PEAK_HALF and decodes.
    fn search(&mut self, lo: i64, hi: i64, full: bool) -> Option<P1Info> {
        let from = lo - P1_B as i64;
        let to = hi + P1_LEN as i64;
        if from < self.base || to > self.end() {
            return None;
        }
        let n = (to - from) as usize;
        let x = &self.buf[(from - self.base) as usize..(to - self.base) as usize];
        // prefix sums of x[i] x*[i+542] e^-j2pi i/1024, x[i] x*[i-482] e^-j2pi i/1024 and |x|^2
        let mut pc = vec![(0f64, 0f64); n + 1];
        let mut pb = vec![(0f64, 0f64); n + 1];
        let mut pe = vec![0f64; n + 1];
        let tab: Vec<(f32, f32)> = (0..1024)
            .map(|i| {
                let a = -2.0 * PI * i as f64 / 1024.0;
                (a.cos() as f32, a.sin() as f32)
            })
            .collect();
        let (mut cr, mut ci, mut br, mut bi, mut e) = (0f64, 0f64, 0f64, 0f64, 0f64);
        for i in 0..n {
            let a = x[i];
            let (c, s) = tab[((from + i as i64) & 1023) as usize];
            if i + P1_C < n {
                let y = x[i + P1_C];
                let tr = a.re * y.re + a.im * y.im;
                let ti = a.im * y.re - a.re * y.im;
                cr += (tr * c - ti * s) as f64;
                ci += (tr * s + ti * c) as f64;
            }
            if i >= P1_B {
                let y = x[i - P1_B];
                let tr = a.re * y.re + a.im * y.im;
                let ti = a.im * y.re - a.re * y.im;
                br += (tr * c - ti * s) as f64;
                bi += (tr * s + ti * c) as f64;
            }
            e += a.norm_sqr() as f64;
            pc[i + 1] = (cr, ci);
            pb[i + 1] = (br, bi);
            pe[i + 1] = e;
        }
        let off = (lo - from) as usize;
        let cnt = (hi - lo + 1) as usize;
        let mut m = vec![0f32; cnt];
        for (j, mv) in m.iter_mut().enumerate() {
            let d = off + j;
            let sc = (pc[d + P1_C].0 - pc[d].0, pc[d + P1_C].1 - pc[d].1);
            let sb = (
                pb[d + P1_LEN].0 - pb[d + P1_C + P1_A].0,
                pb[d + P1_LEN].1 - pb[d + P1_C + P1_A].1,
            );
            let en = 0.5 * (pe[d + P1_LEN] - pe[d]);
            let v = if en > 1e-12 {
                ((sc.0 * sc.0 + sc.1 * sc.1).sqrt() + (sb.0 * sb.0 + sb.1 * sb.1).sqrt()) / en
            } else {
                0.0
            };
            *mv = if v.is_finite() { v as f32 } else { 0.0 };
        }
        // candidates: local maxima above the threshold, strongest first
        let w = PEAK_HALF as usize;
        let mut cands: Vec<usize> = Vec::new();
        let mut j = 0;
        while j < cnt {
            if (m[j] as f64) < P1_THRESHOLD {
                j += 1;
                continue;
            }
            let a = j.saturating_sub(w);
            let b = (j + w).min(cnt - 1);
            let peak = (a..=b).all(|k| m[k] < m[j] || (m[k] == m[j] && k >= j));
            if peak {
                // a peak at the edge of a full search may continue past it: leave it for the next pass
                if full && j + w >= cnt {
                    break;
                }
                cands.push(j);
                j += w;
            } else {
                j += 1;
            }
        }
        cands.sort_by(|&a, &b| m[b].total_cmp(&m[a]));
        for j in cands {
            let d = lo + j as i64;
            let doff = off + j;
            let sc = (
                pc[doff + P1_C].0 - pc[doff].0,
                pc[doff + P1_C].1 - pc[doff].1,
            );
            // arg(sc e^{+j2pi d/1024}) = -2 pi f 542 / fs
            let rot = 2.0 * PI * ((d & 1023) as f64) / 1024.0;
            let ph = sc.1.atan2(sc.0) + rot;
            let cfo_c = -wrap_pi(ph) * self.fs / (2.0 * PI * P1_C as f64);
            if let Some(p) = self.decode_p1(d, cfo_c) {
                return Some(p);
            }
        }
        None
    }

    fn decode_p1(&mut self, d: i64, cfo_c: f64) -> Option<P1Info> {
        let step = self.fs / P1_C as f64;
        let rnd = p1_randomiser();
        let bit = |bytes: &[u8], i: usize| ((bytes[i >> 3] >> (7 - (i & 7))) & 1) as f64;
        let mut best: Option<(f64, u8, u8, f64)> = None;
        let mut y = vec![Complex32::new(0.0, 0.0); 1024];
        for k in -17i32..=17 {
            let cfo = cfo_c + k as f64 * step;
            let w = -2.0 * PI * cfo / self.fs;
            for t in 0..1024 {
                y[t] = self.at(d + (P1_C + t) as i64);
            }
            rotate(&mut y, w * (d + P1_C as i64) as f64 % (2.0 * PI), w);
            self.p1fft.forward(&mut y);
            let mut z = [Complex32::new(0.0, 0.0); 384];
            let mut prev = Complex32::new(0.0, 0.0);
            let mut tot = 0f64;
            for i in 0..384 {
                let f = P1_ACTIVE_CARRIERS[i] as i64 + 86 - 512;
                let v = y[f.rem_euclid(1024) as usize] * rnd[i];
                if i > 0 {
                    z[i] = v * prev.conj();
                    tot += z[i].norm() as f64;
                }
                prev = v;
            }
            if !(tot > 0.0) || !tot.is_finite() {
                continue;
            }
            let (mut bs1, mut i1) = (-1e30, 0u8);
            for s in 0..8 {
                let mut sc = 0.0;
                for i in 1..64 {
                    sc += (1.0 - 2.0 * bit(&S1_PATTERNS[s], i)) * z[i].re as f64;
                }
                for i in 0..64 {
                    sc += (1.0 - 2.0 * bit(&S1_PATTERNS[s], i)) * z[320 + i].re as f64;
                }
                if sc > bs1 {
                    bs1 = sc;
                    i1 = s as u8;
                }
            }
            let (mut bs2, mut i2) = (-1e30, 0u8);
            for s in 0..16 {
                let mut sc = 0.0;
                for i in 0..256 {
                    sc += (1.0 - 2.0 * bit(&S2_PATTERNS[s], i)) * z[64 + i].re as f64;
                }
                if sc > bs2 {
                    bs2 = sc;
                    i2 = s as u8;
                }
            }
            let conf = (bs1 + bs2) / tot;
            if best.is_none_or(|b| conf > b.0) {
                best = Some((conf, i1, i2, cfo));
            }
        }
        let (conf, s1, s2, cfo) = best?;
        (conf >= P1_MIN_CONF && s1 < 5).then_some(P1Info {
            pos: d,
            s1,
            s2,
            cfo,
        })
    }

    fn found_p1(&mut self, p: P1Info, tracked: bool) {
        self.scan_pos = p.pos + P1_LEN as i64;
        let code = match p.s2 >> 1 {
            6 => 1,
            7 => 5,
            c => c,
        };
        let usable = matches!(p.s1, 0 | 3) && code <= 5;
        if !usable {
            // MISO, non-T2 or a FEF: nothing to demodulate here
            self.note = format!("P1: {} (not demodulated)", s1_name(p.s1));
            self.p1 = Some(p);
            if self.level == 0 {
                self.level = 1;
            }
            self.phase = Phase::Search;
            return;
        }
        let changed = self.p1.is_none_or(|q| q.s1 != p.s1) || code != self.fft_code || self.n == 0;
        if changed {
            let Some(m) = fft_mode(code) else { return };
            self.fft_code = code;
            self.n = m.n;
            self.n_p2 = m.n_p2;
            self.gi = None;
            self.g = 0;
            self.frame_syms = 0;
            self.sro = 0.0;
            self.last_p1 = None;
            self.pre = None;
            self.post = None;
            self.pm = None;
            self.fft = Some(Fft::new(m.n));
            self.cfo = p.cfo;
        }
        if !tracked {
            self.cfo = p.cfo;
        }
        let pos = p.pos as f64;
        if let Some(lp) = self.last_p1
            && self.frame_syms > 0
        {
            let nominal = self.frame_len() as f64;
            let l = pos - lp;
            let k = (l / nominal).round();
            if k >= 1.0 {
                let meas = (l - k * nominal) / (k * nominal);
                if meas.abs() < 300e-6 {
                    self.sro = if self.sro == 0.0 {
                        meas
                    } else {
                        self.sro + 0.3 * (meas - self.sro)
                    };
                }
            }
        }
        self.last_p1 = Some(pos);
        self.p1 = Some(p);
        if self.level == 0 {
            self.level = 1;
        }
        self.phase = Phase::Frame(pos);
    }

    // ------------------------------------------------------------------ frames
    fn sym_start(&self, anchor: f64, s: usize) -> f64 {
        anchor
            + P1_LEN as f64 * (1.0 + self.sro)
            + (s * (self.n + self.g)) as f64 * (1.0 + self.sro)
    }

    fn detect_gi(&mut self, anchor: f64) -> Option<bool> {
        let n = self.n;
        let first = self.sym_start(anchor, 0) as i64;
        let need = first + 3 * (n + n / 4) as i64 + n as i64 + 16;
        if self.end() < need {
            return None;
        }
        let mut best = (0f64, 0u8);
        let mut second = 0f64;
        for gi in 0..NUM_GI as u8 {
            let g = guard_samples(n, gi);
            let mut acc = 0.0;
            for k in 0..3 {
                let s = first + (k * (n + g)) as i64;
                let (mut cr, mut ci, mut e) = (0f64, 0f64, 0f64);
                for i in 0..g as i64 {
                    let a = self.at(s + i);
                    let b = self.at(s + i + n as i64);
                    cr += (a.re * b.re + a.im * b.im) as f64;
                    ci += (a.im * b.re - a.re * b.im) as f64;
                    e += 0.5 * (a.norm_sqr() + b.norm_sqr()) as f64;
                }
                acc += if e > 0.0 {
                    (cr * cr + ci * ci).sqrt() / e
                } else {
                    0.0
                };
            }
            let sc = acc / 3.0;
            if sc > best.0 {
                second = best.0;
                best = (sc, gi);
            } else if sc > second {
                second = sc;
            }
        }
        if best.0 < 0.25 {
            return Some(false);
        }
        self.gi = Some(best.1);
        self.g = guard_samples(n, best.1);
        Some(true)
    }

    /// Process the frame of the P1 at `anchor` once its samples are in. Returns false when more samples are needed.
    fn frame(&mut self, anchor: f64) -> bool {
        if self.gi.is_none() {
            match self.detect_gi(anchor) {
                None => return false,
                Some(false) => {
                    self.note = "no guard interval found".into();
                    self.phase = Phase::Search;
                    return true;
                }
                Some(true) => {}
            }
        }
        let n = self.n;
        let sym = n + self.g;
        // the P2 symbols first (L1), then the whole frame
        let p2_end = self.sym_start(anchor, self.n_p2) as i64 + sym as i64 + 64;
        if self.end() < p2_end {
            return false;
        }
        let syms_known = self.frame_syms;
        if syms_known > 0 {
            let fe = self.sym_start(anchor, syms_known) as i64 + 64;
            if self.end() < fe {
                return false;
            }
        }
        let ok = match self.decode_frame(anchor) {
            None => return false,
            Some(v) => v,
        };
        if !ok {
            self.l1_fails += 1;
            if self.l1_fails >= 4 {
                self.lose("L1 not decoded");
                self.gi = None;
                self.frame_syms = 0;
                self.l1_fails = 0;
                self.phase = Phase::Search;
                return true;
            }
            if self.frame_syms == 0 {
                self.phase = Phase::Search;
                return true;
            }
        } else {
            self.l1_fails = 0;
        }
        if self.frame_syms > 0 {
            let next = anchor + self.frame_len() as f64 * (1.0 + self.sro);
            self.phase = Phase::Expect(next);
        } else {
            self.phase = Phase::Search;
        }
        true
    }

    /// FFT of the symbol starting at `start` (derotated by the carrier offset), carriers 0..k into `y`.
    fn symbol(
        &mut self,
        start: f64,
        k: usize,
        shift: i64,
        y: &mut Vec<Complex32>,
        work: &mut Vec<Complex32>,
    ) {
        let n = self.n;
        let back = (self.g / 4).min(24);
        let w0 = start.round() as i64 + self.g as i64 - back as i64;
        work.clear();
        let lo = w0 - self.base;
        if lo >= 0 && (lo as usize) + n <= self.buf.len() {
            work.extend_from_slice(&self.buf[lo as usize..lo as usize + n]);
        } else {
            work.extend((0..n as i64).map(|i| self.at(w0 + i)));
        }
        let w = -2.0 * PI * self.cfo / self.fs;
        let ph0 = (w * w0 as f64) % (2.0 * PI);
        rotate(work, ph0, w);
        for v in work.iter_mut() {
            if !(v.re.is_finite() && v.im.is_finite()) {
                *v = Complex32::new(0.0, 0.0);
            }
        }
        if let Some(f) = self.fft.as_mut() {
            f.forward(work);
        }
        let kc = ((k - 1) / 2) as i64;
        let ni = n as i64;
        y.clear();
        y.extend((0..k as i64).map(|kk| work[((kk - kc + shift).rem_euclid(ni)) as usize]));
        // the window starts at a whole sample: take the fraction out as a phase slope, so that the timing of the
        // symbols stays continuous under a clock offset (whole-sample steps would upset the time interpolation)
        let frac = start - start.round();
        if frac.is_finite() && frac != 0.0 {
            let d = TIMING_SIGN * 2.0 * PI * frac / n as f64;
            rotate(y, d * (shift - kc) as f64, d);
        }
    }

    /// The fine carrier offset from the cyclic prefixes of `count` symbols.
    fn fine_cfo(&self, anchor: f64, count: usize) -> Option<f64> {
        let n = self.n;
        let g = self.g;
        let skip = g / 4;
        let (mut cr, mut ci) = (0f64, 0f64);
        for s in 0..count {
            let st = self.sym_start(anchor, s).round() as i64;
            for i in skip as i64..g as i64 {
                let a = self.at(st + i);
                let b = self.at(st + i + n as i64);
                cr += (a.re * b.re + a.im * b.im) as f64;
                ci += (a.im * b.re - a.re * b.im) as f64;
            }
        }
        if cr == 0.0 && ci == 0.0 {
            return None;
        }
        // arg = -2 pi f N / fs, taken modulo the carrier spacing around the estimate
        let df = self.fs / n as f64;
        let f_cp = -ci.atan2(cr) * self.fs / (2.0 * PI * n as f64);
        let k = ((self.cfo - f_cp) / df).round();
        Some(f_cp + k * df)
    }

    /// None: the frame's samples are not all in yet.
    fn decode_frame(&mut self, anchor: f64) -> Option<bool> {
        let n_p2 = self.n_p2;
        // the carrier offset from the P2 symbols' prefixes (the data symbols' too once the frame length is known)
        let cnt = if self.frame_syms > 0 {
            self.frame_syms
        } else {
            n_p2.max(1)
        };
        if let Some(f) = self.fine_cfo(anchor, cnt.min(64)) {
            self.cfo = if self.frames == 0 || self.level < 2 {
                f
            } else {
                self.cfo + 0.5 * (f - self.cfo)
            };
        }
        let Some(m) = fft_mode(self.fft_code) else {
            return Some(false);
        };
        let gi = self.gi.unwrap_or(0);
        // L1: the P2 symbols, normal carriers first (and extended when the mode has them)
        let exts: &[bool] = if m.k_ext > 0 {
            &[false, true]
        } else {
            &[false]
        };
        let mut decoded = None;
        let known_ext = self.pre.as_ref().map(|p| p.bwt_ext != 0);
        for &ext in exts {
            if known_ext.is_some_and(|e| e != ext) {
                continue;
            }
            if let Some(r) = self.decode_l1(anchor, ext, gi) {
                decoded = Some(r);
                break;
            }
        }
        let Some((pre, post, p2_cells, p2_n0, shift)) = decoded else {
            self.note = "L1-pre not decoded".into();
            return Some(false);
        };
        // the pilot map of the frame
        let pp = pre.pilot_pattern.min(7) as u8;
        let cfg = PilotConfig {
            fft: self.fft_code,
            ext: pre.bwt_ext != 0,
            pp,
            tr: pre.papr == 2 || pre.papr == 3,
            gi: pre.guard_interval as u8,
        };
        if self.pm.as_ref().is_none_or(|p| p.cfg != cfg) {
            self.pm = PilotMap::new(cfg);
        }
        let Some(pm) = self.pm.take() else {
            self.note = "pilot pattern not supported".into();
            return Some(false);
        };
        let syms = n_p2 + pre.num_data_syms as usize;
        self.frame_syms = syms;
        let fe = self.sym_start(anchor, syms) as i64 + 64;
        if self.end() < fe {
            self.pm = Some(pm);
            return None;
        }
        if pre.guard_interval as u8 != gi {
            // L1 says otherwise: believe it from the next frame on
            self.gi = Some(pre.guard_interval as u8);
            self.g = guard_samples(self.n, pre.guard_interval as u8);
        }
        self.level = self.level.max(2);
        self.pre = Some(pre.clone());
        let Some(post) = post else {
            self.pm = Some(pm);
            self.note = "L1-post not decoded".into();
            return Some(true);
        };
        self.post = Some(post.clone());
        self.frames += 1;
        let data = self.data_symbols(anchor, &pm, syms, shift);
        self.pm = Some(pm);
        let Some((cells, n0)) = data else {
            return Some(true);
        };
        self.decode_plp(&pre, &post, &p2_cells, &p2_n0, &cells, &n0);
        Some(true)
    }

    /// Channel estimate and equalisation of the P2 symbols; L1-pre and L1-post. Returns the L1, the cells after the
    /// L1 in the P2 symbols (and their noise) and the integer carrier shift.
    #[allow(clippy::type_complexity)]
    fn decode_l1(
        &mut self,
        anchor: f64,
        ext: bool,
        gi: u8,
    ) -> Option<(L1Pre, Option<L1Post>, Vec<Complex32>, Vec<f32>, i64)> {
        let pm = PilotMap::new(PilotConfig {
            fft: self.fft_code,
            ext,
            pp: if self.fft_code == 5 { 1 } else { 0 },
            tr: false,
            gi,
        })?;
        let k = pm.k;
        let n_p2 = pm.n_p2;
        let mut types = Vec::new();
        pm.symbol_types(0, n_p2 + 2, &mut types);
        let step = if self.fft_code == 5 { 6 } else { 3 };
        let mut y = Vec::new();
        let mut work = Vec::new();
        // integer offset: the P2 pilots of the first P2 symbol at shifts -3..3
        let st0 = self.sym_start(anchor, 0);
        self.symbol(st0, k, 0, &mut y, &mut work);
        let full = work.clone();
        let kc = ((k - 1) / 2) as i64;
        let ni = self.n as i64;
        let mut best = (0f64, 0i64);
        for sh in -3i64..=3 {
            let get = |kk: usize| full[((kk as i64 - kc + sh).rem_euclid(ni)) as usize];
            let (mut ar, mut ai) = (0f64, 0f64);
            let mut kk = 0;
            while kk + step < k {
                let a = get(kk) * pm.pilot(0, kk, CELL_P2_PILOT);
                let b = get(kk + step) * pm.pilot(0, kk + step, CELL_P2_PILOT);
                let z = a * b.conj();
                ar += z.re as f64;
                ai += z.im as f64;
                kk += step;
            }
            let v = (ar * ar + ai * ai).sqrt();
            if v > best.0 {
                best = (v, sh);
            }
        }
        let shift = best.1;
        // P2 symbols: equalise
        let tau0 = f64::NAN;
        let mut p2sym: Vec<Vec<Complex32>> = Vec::with_capacity(n_p2);
        let mut p2n0: Vec<Vec<f32>> = Vec::with_capacity(n_p2);
        let mut grid = Vec::new();
        let mut h = Vec::new();
        let mut sig_acc = (0f64, 0usize);
        let mut noise_acc = (0f64, 0usize);
        for s in 0..n_p2 {
            let st = self.sym_start(anchor, s);
            self.symbol(st, k, shift, &mut y, &mut work);
            grid.clear();
            let mut kk = 0;
            while kk < k {
                grid.push(y[kk] / pm.pilot(s, kk, CELL_P2_PILOT));
                kk += step;
            }
            // noise: the pilots against the mean of their neighbours
            for i in 1..grid.len().saturating_sub(1) {
                let r = grid[i] - (grid[i - 1] + grid[i + 1]) * 0.5;
                noise_acc.0 += r.norm_sqr() as f64;
                noise_acc.1 += 1;
                sig_acc.0 += grid[i].norm_sqr() as f64;
                sig_acc.1 += 1;
            }
            self.interp.run(&grid, step, k, self.n, tau0, &mut h);
            let mut cells = Vec::with_capacity(pm.c_p2);
            let mut gains = Vec::with_capacity(pm.c_p2);
            for kk in 0..k {
                if types[kk] == CELL_DATA {
                    let hh = h[kk];
                    let g2 = hh.norm_sqr().max(1e-12);
                    cells.push(y[kk] * hh.conj() / g2);
                    gains.push(g2);
                }
            }
            // frequency de-interleaving: carrier cell j is logical cell H[j]
            let hs = freq_seq(self.fft_code, cells.len(), s & 1 == 1);
            let mut logical = vec![Complex32::new(0.0, 0.0); cells.len()];
            let mut lg = vec![1f32; cells.len()];
            for (j, &hj) in hs.iter().enumerate().take(cells.len()) {
                if let Some(v) = logical.get_mut(hj as usize) {
                    *v = cells[j];
                    lg[hj as usize] = gains[j];
                }
            }
            p2sym.push(logical);
            p2n0.push(lg);
        }
        // pilot amplitude: P2 pilots are boosted; noise per data cell = sigma^2 of the pilot ratio times the amplitude^2
        let amp = pm.pilot(0, 0, CELL_P2_PILOT).abs() as f64;
        let s2p = if noise_acc.1 > 0 {
            noise_acc.0 / noise_acc.1 as f64 / 1.5
        } else {
            0.1
        };
        let sigma2 = (s2p * amp * amp).max(1e-6);
        let sp = if sig_acc.1 > 0 {
            sig_acc.0 / sig_acc.1 as f64
        } else {
            1.0
        };
        let snr = 10.0 * (sp / s2p.max(1e-12)).log10();
        for v in p2n0.iter_mut() {
            for g in v.iter_mut() {
                *g = (sigma2 / 2.0 / *g as f64) as f32;
            }
        }
        let c_p2 = pm.c_p2;
        let stream = l1::p2_gather(&p2sym, n_p2, c_p2, 1840, 0);
        let n0s = l1::p2_gather(&p2n0, n_p2, c_p2, 1840, 0);
        let (r, pre) = l1::decode_pre(&stream, &n0s);
        let pre = pre.filter(|_| r.ok)?;
        if (pre.bwt_ext != 0) != ext {
            return None;
        }
        self.snr_db = snr as f32;
        let npost = l1::post_cells(&pre, n_p2);
        let Some(npost) = npost else {
            return Some((pre, None, Vec::new(), Vec::new(), shift));
        };
        let stream = l1::p2_gather(&p2sym, n_p2, c_p2, 1840, npost);
        let n0s = l1::p2_gather(&p2n0, n_p2, c_p2, 1840, npost);
        let fef = pre.s2 & 1 != 0;
        let (_, post) = l1::decode_post(&stream[1840..], &n0s[1840..], &pre, n_p2, fef);
        let rest = stream[1840 + npost..].to_vec();
        let rest_n0 = n0s[1840 + npost..].to_vec();
        Some((pre, post, rest, rest_n0, shift))
    }

    /// The data symbols of the frame: equalised logical cells (frequency de-interleaved) and their noise.
    fn data_symbols(
        &mut self,
        anchor: f64,
        pm: &PilotMap,
        syms: usize,
        shift: i64,
    ) -> Option<(Vec<Complex32>, Vec<f32>)> {
        let k = pm.k;
        let kc = ((k - 1) / 2) as f64;
        let n_p2 = pm.n_p2;
        let dx = pm.dx;
        let gn = (k - 1) / dx + 1;
        // FFT of every symbol (P2 included, for their pilots), common phase / slope chained from symbol to symbol
        let mut ys: Vec<Vec<Complex32>> = Vec::with_capacity(syms);
        let mut types_all: Vec<Vec<u8>> = Vec::with_capacity(syms);
        let mut y = Vec::new();
        let mut work = Vec::new();
        let (mut cum_a, mut cum_b) = (0f64, 0f64);
        let mut prev_known: Vec<Option<Complex32>> = Vec::new();
        for s in 0..syms {
            let st = self.sym_start(anchor, s);
            self.symbol(st, k, shift, &mut y, &mut work);
            let mut t = Vec::new();
            pm.symbol_types(s, syms, &mut t);
            // pilot ratios of this symbol
            let known: Vec<Option<Complex32>> = (0..k)
                .map(|kk| match t[kk] {
                    CELL_P2_PILOT | CELL_SCATTERED | CELL_CONTINUAL => {
                        Some(y[kk] / pm.pilot(s, kk, t[kk]))
                    }
                    _ => None,
                })
                .collect();
            if s > 0 {
                // carriers known in both symbols
                let mut prod: Vec<(usize, Complex32)> = Vec::new();
                for kk in 0..k {
                    if let (Some(a), Some(b)) = (known[kk], prev_known[kk]) {
                        prod.push((kk, a * b.conj()));
                    }
                }
                if prod.len() >= 4 {
                    // the common phase only: a timing slope chained from symbol to symbol would add its noise up
                    // (times the carrier index) over the frame; the clock error is taken out by the symbol positions
                    let beta = 0.0f64;
                    let (mut ar, mut ai) = (0f64, 0f64);
                    for &(_, z) in &prod {
                        ar += z.re as f64;
                        ai += z.im as f64;
                    }
                    let alpha = ai.atan2(ar);
                    if alpha.is_finite() && beta.is_finite() {
                        cum_a = (cum_a + alpha) % (2.0 * PI);
                        cum_b += beta;
                    }
                }
            }
            prev_known = known;
            rotate(&mut y, -(cum_a - cum_b * kc), -cum_b);
            ys.push(y.clone());
            types_all.push(t);
        }
        // pilot observations on the grid (carriers multiple of dx): per grid carrier, (symbol, ratio)
        let mut obs: Vec<Vec<(usize, Complex32)>> = vec![Vec::new(); gn];
        let mut amp2 = (0f64, 0usize);
        for s in 0..syms {
            let t = &types_all[s];
            for gi in 0..gn {
                let kk = gi * dx;
                if kk >= k {
                    break;
                }
                let ty = t[kk];
                if matches!(ty, CELL_P2_PILOT | CELL_SCATTERED | CELL_CONTINUAL) {
                    let pv = pm.pilot(s, kk, ty);
                    obs[gi].push((s, ys[s][kk] / pv));
                    if ty == CELL_SCATTERED {
                        amp2.0 += (pv * pv) as f64;
                        amp2.1 += 1;
                    }
                }
            }
        }
        // noise from scattered pilots in time: the middle of three observations dy apart
        let dy = pm.dy;
        let (e, sp, cnt) = second_difference(&obs, dy, n_p2);
        // the time smoothing the channel allows: when observations further apart differ no more than neighbours
        // (a still channel), the channel is averaged over a longer window, which takes the noise out of it
        let mut half = 0usize;
        if cnt > 8 {
            let narrow = e / cnt as f64;
            for wide in [4 * dy, 8 * dy] {
                let (ew, _, cw) = second_difference(&obs, wide, n_p2);
                if cw > 8 && ew / (cw as f64) < 1.3 * narrow {
                    half = wide;
                } else {
                    break;
                }
            }
        }
        self.smooth = half;
        let amp_sq = if amp2.1 > 0 {
            amp2.0 / amp2.1 as f64
        } else {
            1.0
        };
        let s2p = if cnt > 8 { e / cnt as f64 / 1.5 } else { 0.01 };
        let sigma2 = (s2p * amp_sq).max(1e-6);
        if cnt > 8 {
            // the data cells' SNR: |H|^2 against the noise of a unit cell
            self.snr_db = (10.0 * (sp / cnt as f64 / (s2p * amp_sq).max(1e-12)).log10()) as f32;
        }
        // per data symbol: time interpolation on the grid, frequency interpolation, equalisation, de-interleaving
        let tau0 = f64::NAN;
        let mut cells = Vec::new();
        let mut n0 = Vec::new();
        let mut grid = vec![Complex32::new(0.0, 0.0); gn];
        let mut h = Vec::new();
        let mut idx = vec![0usize; gn];
        for s in n_p2..syms {
            for gi in 0..gn {
                let o = &obs[gi];
                // the last observation at or before s, and the first after
                while idx[gi] + 1 < o.len() && o[idx[gi] + 1].0 <= s {
                    idx[gi] += 1;
                }
                let v = if o.is_empty() {
                    Complex32::new(1.0, 0.0)
                } else if half > 0 {
                    local_linear(o, s, half)
                } else {
                    let (sa, a) = o[idx[gi]];
                    if sa == s || idx[gi] + 1 >= o.len() || sa > s {
                        a
                    } else {
                        let (sb, b) = o[idx[gi] + 1];
                        let w = (s - sa) as f32 / (sb - sa) as f32;
                        a + (b - a) * w
                    }
                };
                grid[gi] = v;
            }
            self.interp.run(&grid, dx, k, self.n, tau0, &mut h);
            let t = &types_all[s];
            let yv = &ys[s];
            let mut sc = Vec::with_capacity(pm.c_data);
            let mut sn = Vec::with_capacity(pm.c_data);
            for kk in 0..k {
                if t[kk] == CELL_DATA {
                    let hh = h[kk];
                    let g2 = hh.norm_sqr().max(1e-12);
                    sc.push(yv[kk] * hh.conj() / g2);
                    sn.push(((sigma2 / 2.0) / g2 as f64).min(1e6) as f32);
                }
            }
            let hs = freq_seq(self.fft_code, sc.len(), s & 1 == 1);
            let base = cells.len();
            cells.resize(base + sc.len(), Complex32::new(0.0, 0.0));
            n0.resize(base + sc.len(), 1.0);
            for (j, &hj) in hs.iter().enumerate().take(sc.len()) {
                let d = base + hj as usize;
                if d < cells.len() {
                    cells[d] = sc[j];
                    n0[d] = sn[j];
                }
            }
        }
        Some((cells, n0))
    }

    fn decode_plp(
        &mut self,
        pre: &L1Pre,
        post: &L1Post,
        p2: &[Complex32],
        p2n0: &[f32],
        data: &[Complex32],
        dn0: &[f32],
    ) {
        // the PLP: the one asked for, else the first data PLP
        let idx = post
            .plps
            .iter()
            .position(|p| self.want_plp.is_none_or(|w| w == p.id) && (p.kind == 1 || p.kind == 2))
            .or_else(|| post.plps.iter().position(|p| p.kind == 1 || p.kind == 2));
        let Some(idx) = idx else {
            self.note = "no data PLP".into();
            return;
        };
        let c = &post.plps[idx];
        let Some(dynp) = post.dynamic.get(idx) else {
            return;
        };
        let f = PlpFec {
            short: c.fec_type == 0,
            rate: c.cod as u8,
            modulation: c.modulation as u8,
            rotation: c.rotation != 0,
        };
        self.plp = Some(f);
        self.plp_id = Some(c.id);
        let Some(d) = dims(&f) else {
            self.note = "PLP FEC not supported".into();
            return;
        };
        if c.kind == 2 && post.sub_slices > 1 {
            self.note = "sub-sliced PLP not supported".into();
            return;
        }
        if c.time_il_type != 0 || c.frame_interval > 1 {
            self.note = "time interleaving over several frames not supported".into();
            return;
        }
        let _ = pre;
        let blocks = dynp.num_blocks as usize;
        let start = dynp.start as usize;
        let need = blocks * d.cells_per_block;
        if blocks == 0 {
            return;
        }
        let total = p2.len() + data.len();
        if start + need > total {
            self.note = "PLP larger than the frame".into();
            return;
        }
        let mut cells = Vec::with_capacity(need);
        let mut n0 = Vec::with_capacity(need);
        for a in start..start + need {
            if a < p2.len() {
                cells.push(p2[a]);
                n0.push(p2n0[a]);
            } else {
                cells.push(data[a - p2.len()]);
                n0.push(dn0[a - p2.len()]);
            }
        }
        let ti = c.time_il_length as usize;
        let mut dc = Vec::new();
        let mut dn = Vec::new();
        let mut buf = Vec::new();
        cell_deinterleave(&f, blocks, ti, &cells, &mut dc, &mut buf);
        let mut bufn = Vec::new();
        cell_deinterleave(&f, blocks, ti, &n0, &mut dn, &mut bufn);
        if dc.len() < need || dn.len() < need {
            return;
        }
        let (Some(ldpc), Some(bch)) = (ldpc_for(f.short, f.rate), bch_for(f.short, d.t)) else {
            return;
        };
        let map = bit_map(&f);
        let rnd = bb_randomiser();
        let cpb = d.cells_per_block;
        let results: Vec<Option<Vec<u8>>> = (0..blocks)
            .into_par_iter()
            .map_init(
                || (vec![0f32; d.n_ldpc], Vec::new(), LdpcWork::default()),
                |(llr, hard, work), b| {
                    let cs = &dc[b * cpb..(b + 1) * cpb];
                    let ns = &dn[b * cpb..(b + 1) * cpb];
                    qam_demap_block(&f, cs, ns, llr, Some(&map));
                    let ok = ldpc.decode(llr, 50, 0.78, hard, work).is_some();
                    let mut word = hard[..d.k_ldpc].to_vec();
                    let fixed = bch.decode(&mut word);
                    if fixed < 0 && !ok {
                        return None;
                    }
                    if fixed < 0 {
                        return None;
                    }
                    let mut bytes = vec![0u8; d.k_bch / 8];
                    for (i, byte) in bytes.iter_mut().enumerate() {
                        let mut v = 0u8;
                        for q in 0..8 {
                            v = (v << 1) | (word[i * 8 + q] ^ rnd[i * 8 + q]);
                        }
                        *byte = v;
                    }
                    Some(bytes)
                },
            )
            .collect();
        let mut sink = Collect(&mut self.out, &mut self.packets);
        for r in results {
            match r {
                Some(bytes) => {
                    self.blocks_ok += 1;
                    self.bb.push(&bytes, &mut sink);
                }
                None => {
                    self.blocks_failed += 1;
                    self.bb.lost(&mut sink);
                }
            }
        }
        if self.packets > 0 && self.blocks_ok > 0 {
            self.level = 3;
            self.note.clear();
        }
    }
}

fn wrap_pi(v: f64) -> f64 {
    if !v.is_finite() {
        return 0.0;
    }
    let t = 2.0 * PI;
    v - t * ((v + PI) / t).floor()
}

/// The middle of three observations `d` symbols apart against their mean, over the symbols from `from`:
/// (sum of squared residuals, sum of the middles' power, count).
fn second_difference(obs: &[Vec<(usize, Complex32)>], d: usize, from: usize) -> (f64, f64, usize) {
    let (mut e, mut sp, mut cnt) = (0f64, 0f64, 0usize);
    if d == 0 {
        return (e, sp, cnt);
    }
    for o in obs {
        // observations are in symbol order; a and c are found by walking two cursors
        let (mut ia, mut ic) = (0usize, 0usize);
        for &(sb, b) in o {
            if sb < from + d {
                continue;
            }
            while ia < o.len() && o[ia].0 < sb - d {
                ia += 1;
            }
            while ic < o.len() && o[ic].0 < sb + d {
                ic += 1;
            }
            if ia < o.len() && o[ia].0 == sb - d && ic < o.len() && o[ic].0 == sb + d {
                let r = b - (o[ia].1 + o[ic].1) * 0.5;
                e += r.norm_sqr() as f64;
                sp += b.norm_sqr() as f64;
                cnt += 1;
            }
        }
    }
    (e, sp, cnt)
}

/// A straight line fitted to the observations within `half` symbols of `s`, at `s`.
fn local_linear(o: &[(usize, Complex32)], s: usize, half: usize) -> Complex32 {
    let lo = o.partition_point(|x| x.0 + half < s);
    let hi = o.partition_point(|x| x.0 <= s + half);
    if hi <= lo {
        // nothing near: the nearest observation
        let i = lo.min(o.len() - 1);
        return o[i].1;
    }
    let (mut n, mut st, mut stt) = (0f64, 0f64, 0f64);
    let (mut sv, mut stv) = (Complex32::new(0.0, 0.0), Complex32::new(0.0, 0.0));
    for &(t, v) in &o[lo..hi] {
        let t = t as f64 - s as f64;
        n += 1.0;
        st += t;
        stt += t * t;
        sv += v;
        stv += v * t as f32;
    }
    let den = n * stt - st * st;
    if den.abs() < 1e-9 {
        return sv / n as f32;
    }
    let slope = (stv * n as f32 - sv * st as f32) / den as f32;
    // the line at t = 0 (symbol s)
    (sv - slope * st as f32) / n as f32
}
