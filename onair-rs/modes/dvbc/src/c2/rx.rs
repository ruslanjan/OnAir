// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The DVB-C2 receiver, port of `core/src/dvbc2/dvbc2_rx.cpp`. Input: complex baseband of a 7.61 MHz window of the
//! C2 system at 64/7 Msample/s. Chain: guard interval correlation (symbol timing, the guard interval, the fractional
//! carrier offset) -> the preamble found from its pilot structure, the absolute carrier index of the window from the
//! differential pilot reference sequence (around the tuned frequency, or over the whole sequence when it is not
//! known) -> the preamble channel (pilots every 6 carriers), the preamble header (Reed-Muller 32,16), the L1 part 2
//! (16K LDPC, BCH, CRC-32) -> the data symbols: scattered, continual and edge pilots for the channel, common phase
//! and clock tracking -> the chosen data slice: frequency and time de-interleaving, Data Slice Packets (the
//! PLP_START pointer of Type 1, the FECFrame headers of Type 2) -> LDPC, BCH, BB frames -> transport stream packets.
//! The C++ runs it on its own thread; here it all runs in `feed`. The sample clock error is followed as a timing
//! drift (a phase slope per symbol and a whole sample of window shift when it adds up to one).

use super::bicm::{Fec, decode_block, dims, mod_cod_valid, nearest_error, xfec_frame_cells};
use super::frame::*;
use super::l1::{L1Part2, decode_l1, l1_geometry};
use super::tx::ti_depth;
use crate::c::rx::RxOut;
use crate::util::{Fft, clean};
use onair_core::Complex32;
use onair_mode_dvbt::ofdm::GridInterp;
use onair_mode_dvbt::t2::ofdm::freq_seq;
use onair_mode_tvcore::bbunpack::{BbHeader, BbUnpacker};
use onair_mode_tvcore::ts::{TS_PACKET, TsSink};
use std::collections::VecDeque;
use std::f64::consts::PI;

const SEARCH_SYMBOLS: usize = 8;
const GI_THRESHOLD: f32 = 0.22;
const PILOT_PHASE_RATIO: f32 = 3.0;
const KBASE_THRESHOLD: f32 = 0.35;
const KBASE_SEARCH: i64 = 64;
const HEADER_OK: f32 = 22.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Search,
    Timing,
    Preamble,
    Data,
}

/// A PLP the L1 lists.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PlpRow {
    pub slice_id: u8,
    pub plp_id: u8,
    pub fec: Fec,
    pub payload_type: u8,
}

#[derive(Clone, Debug, Default)]
pub struct C2Status {
    /// 0 searching, 1 symbol timing, 2 preamble found, 3 L1 decoded, 4 decoding data.
    pub state: u8,
    pub cfo_hz: f64,
    pub snr_db: f32,
    pub guard_interval: Option<u8>,
    pub clock_ppm: f64,
    pub window_carrier: Option<i64>,
    pub l1: Option<L1Part2>,
    pub plps: Vec<PlpRow>,
    pub selected: Option<(u8, u8)>,
    /// The FEC of the PLP being decoded (Type 2: from the last FECFrame header).
    pub fec: Option<Fec>,
    pub mer_db: f64,
    pub pre_ber: f64,
    pub blocks_ok: u64,
    pub blocks_bad: u64,
    pub packets: u64,
    pub frames: u64,
    pub l1_good: u64,
    pub l1_bad: u64,
    pub sync_losses: u64,
    pub gse_frames: u64,
    pub stage: String,
}

struct Sink<'a>(&'a mut Vec<RxOut>, &'a mut u64);
impl TsSink for Sink<'_> {
    fn push_packet(&mut self, p: &[u8; TS_PACKET]) {
        *self.1 += 1;
        self.0.push(RxOut::Packet(*p));
    }
    fn mark_loss(&mut self) {
        if self.0.last() != Some(&RxOut::Loss) {
            self.0.push(RxOut::Loss);
        }
    }
}

pub struct C2Demod {
    center_hz: f64,
    want_slice: Option<u8>,
    want_plp: Option<u8>,
    // front end
    clock_ppm: f64,
    cfo_hz: f64,
    nco_phase: f64,
    slope_acc: f64,
    buf: Vec<Complex32>,
    buf_pos: usize,
    fft: Fft,
    // sync
    pub state: State,
    gi: u8,
    gs: usize,
    ns: usize,
    dxv: i64,
    k_base: i64,
    have_k_base: bool,
    prev_preamble_like: bool,
    sym_index: usize,
    preamble_syms: usize,
    l1_width: usize,
    hdr: PreambleHeader,
    l1: Option<L1Part2>,
    l1_rows: Vec<Vec<Complex32>>,
    l1_n0: Vec<Vec<f32>>,
    preamble_miss: usize,
    wk: Vec<u8>,
    pilot_bit: Vec<u8>,
    cp_mask: Vec<bool>,
    q_of: Vec<i32>,
    // channel
    havg: Vec<Complex32>,
    hvalid: Vec<bool>,
    data_est: bool,
    h: Vec<Complex32>,
    present_mask: Vec<bool>,
    interp: GridInterp,
    sigma2: f32,
    sig_power: f32,
    // the slice being decoded
    slice_ok: bool,
    slice_idx: Option<usize>,
    plp_idx: Option<usize>,
    geom: SliceCells,
    ti_d: usize,
    ti_rows: Vec<Vec<Complex32>>,
    ti_n0: Vec<Vec<f32>>,
    stream: VecDeque<Complex32>,
    stream_n0: VecDeque<f32>,
    aligned: bool,
    plp_start_valid: bool,
    plp_start: usize,
    header_locked: bool,
    header_fails: u32,
    cur_fec: Fec,
    cur_blocks: usize,
    cur_cells: usize,
    cur_wanted: bool,
    decode_fails: u32,
    unpack: BbUnpacker,
    // counters
    packets: u64,
    blocks_ok: u64,
    blocks_bad: u64,
    frames: u64,
    l1_good: u64,
    l1_bad: u64,
    sync_losses: u64,
    gse_frames: u64,
    mer_sum: f64,
    mer_n: u64,
    pre_ber_sum: f64,
    pre_ber_n: u64,
    rows: Vec<PlpRow>,
    stage: String,
    sym_start: usize,
    nco_at_sym: f64,
    /// Recent equalised data cells (at most 2048).
    pub cells: Vec<Complex32>,
    /// Log lines (taken by the caller).
    pub log: Vec<String>,
}

impl Default for C2Demod {
    fn default() -> Self {
        Self::new()
    }
}

impl C2Demod {
    pub fn new() -> Self {
        C2Demod {
            center_hz: 0.0,
            want_slice: None,
            want_plp: None,
            clock_ppm: 0.0,
            cfo_hz: 0.0,
            nco_phase: 0.0,
            slope_acc: 0.0,
            buf: Vec::new(),
            buf_pos: 0,
            fft: Fft::new(FFT),
            state: State::Search,
            gi: 1,
            gs: 64,
            ns: FFT + 64,
            dxv: 12,
            k_base: 0,
            have_k_base: false,
            prev_preamble_like: false,
            sym_index: 0,
            preamble_syms: 1,
            l1_width: 0,
            hdr: PreambleHeader::default(),
            l1: None,
            l1_rows: Vec::new(),
            l1_n0: Vec::new(),
            preamble_miss: 0,
            wk: Vec::new(),
            pilot_bit: Vec::new(),
            cp_mask: Vec::new(),
            q_of: Vec::new(),
            havg: vec![Complex32::new(0.0, 0.0); FFT],
            hvalid: vec![false; FFT],
            data_est: false,
            h: vec![Complex32::new(0.0, 0.0); FFT],
            present_mask: vec![false; FFT],
            interp: GridInterp::default(),
            sigma2: 1.0,
            sig_power: 1.0,
            slice_ok: false,
            slice_idx: None,
            plp_idx: None,
            geom: SliceCells::default(),
            ti_d: 1,
            ti_rows: Vec::new(),
            ti_n0: Vec::new(),
            stream: VecDeque::new(),
            stream_n0: VecDeque::new(),
            aligned: false,
            plp_start_valid: false,
            plp_start: 0,
            header_locked: false,
            header_fails: 0,
            cur_fec: Fec::default(),
            cur_blocks: 0,
            cur_cells: 0,
            cur_wanted: false,
            decode_fails: 0,
            unpack: BbUnpacker::new(),
            packets: 0,
            blocks_ok: 0,
            blocks_bad: 0,
            frames: 0,
            l1_good: 0,
            l1_bad: 0,
            sync_losses: 0,
            gse_frames: 0,
            mer_sum: 0.0,
            mer_n: 0,
            pre_ber_sum: 0.0,
            pre_ber_n: 0,
            rows: Vec::new(),
            stage: "searching for a signal".into(),
            sym_start: 0,
            nco_at_sym: 0.0,
            cells: Vec::new(),
            log: Vec::new(),
        }
    }

    pub fn reset(&mut self) {
        let (c, s, p) = (self.center_hz, self.want_slice, self.want_plp);
        *self = C2Demod::new();
        self.center_hz = c;
        self.want_slice = s;
        self.want_plp = p;
    }

    /// The tuned frequency (0 = unknown: the absolute carrier index is searched).
    pub fn set_center_hz(&mut self, hz: f64) {
        self.center_hz = if hz.is_finite() && hz > 0.0 && hz < 4e10 {
            hz
        } else {
            0.0
        };
    }

    /// None, None: the first data slice and its first PLP.
    pub fn select_plp(&mut self, slice: Option<u8>, plp: Option<u8>) {
        if (slice, plp) != (self.want_slice, self.want_plp) {
            self.want_slice = slice;
            self.want_plp = plp;
            if let Some(l1) = self.l1.clone() {
                self.apply_l1(l1, true);
            }
        }
    }

    pub fn locked(&self) -> bool {
        self.state == State::Data && self.slice_ok && self.blocks_ok > 0
    }

    fn log(&mut self, s: String) {
        if self.log.len() < 64 {
            self.log.push(s);
        }
    }

    fn advance(&mut self, n: usize) {
        self.buf_pos = (self.buf_pos + n).min(self.buf.len());
    }

    // ---------------------------------------------------------------- symbol timing
    fn search(&mut self) -> bool {
        let need = (FFT + 64) * (SEARCH_SYMBOLS + 1);
        if self.buf.len() - self.buf_pos < need {
            return false;
        }
        let x = &self.buf[self.buf_pos..self.buf_pos + need];
        let nc = need - FFT;
        let mut sc = vec![Complex32::new(0.0, 0.0); nc + 1];
        let mut se = vec![0f32; nc + 1];
        for n in 0..nc {
            sc[n + 1] = sc[n] + x[n] * x[n + FFT].conj();
            se[n + 1] = se[n] + 0.5 * (x[n].norm_sqr() + x[n + FFT].norm_sqr());
        }
        let (mut best_v, mut best_gi, mut best_m, mut best_c) =
            (0f32, None, 0usize, Complex32::new(0.0, 0.0));
        for g in 0..2u8 {
            let gl = guard_samples(g);
            let nsym = FFT + gl;
            let mut j = 0;
            while (j + 1) * nsym + gl <= nc {
                j += 1;
            }
            let j = j.min(SEARCH_SYMBOLS);
            if j < 2 {
                continue;
            }
            for m in 0..nsym {
                let mut acc = 0f32;
                let mut cs = Complex32::new(0.0, 0.0);
                for jj in 0..j {
                    let p = m + jj * nsym;
                    let c = sc[p + gl] - sc[p];
                    let e = se[p + gl] - se[p];
                    if e > 0.0 {
                        acc += c.norm() / e;
                    }
                    cs += c;
                }
                acc /= j as f32;
                if acc > best_v && acc.is_finite() {
                    best_v = acc;
                    best_gi = Some(g);
                    best_m = m;
                    best_c = cs;
                }
            }
        }
        let Some(g) = best_gi.filter(|_| best_v >= GI_THRESHOLD) else {
            self.advance(self.ns * 4);
            self.stage = "searching for a signal".into();
            return true;
        };
        self.gi = g;
        self.gs = guard_samples(g);
        self.ns = symbol_samples(g);
        self.dxv = dx(g);
        let eps = -(best_c.im as f64).atan2(best_c.re as f64) / (2.0 * PI);
        self.advance(best_m);
        self.cfo_hz = eps * CARRIER_SPACING;
        self.nco_phase = 0.0;
        self.data_est = false;
        self.state = State::Timing;
        self.prev_preamble_like = false;
        let m = format!(
            "symbol timing found, guard interval 1/{}, correlation {:.2}, carrier offset {:+.0} Hz",
            if g == 1 { 64 } else { 128 },
            best_v,
            self.cfo_hz
        );
        self.log(m);
        self.stage = "looking for the preamble".into();
        true
    }

    // ---------------------------------------------------------------- one OFDM symbol -> window bins
    fn take_symbol(&mut self) -> Option<Vec<Complex32>> {
        if self.buf.len() - self.buf_pos < self.ns + 1 {
            return None;
        }
        self.sym_start = self.buf_pos;
        self.nco_at_sym = self.nco_phase;
        Some(self.extract_symbol())
    }

    fn retake_symbol(&mut self, delta: i64) -> Option<Vec<Complex32>> {
        let s = self.sym_start as i64 + delta;
        if s < 0 || s as usize + self.ns + 1 > self.buf.len() {
            return None;
        }
        self.buf_pos = s as usize;
        self.nco_phase = self.nco_at_sym;
        self.sym_start = self.buf_pos;
        Some(self.extract_symbol())
    }

    fn extract_symbol(&mut self) -> Vec<Complex32> {
        let win_off = self.gs / 2;
        let x0 = self.buf_pos + win_off;
        let mut t: Vec<Complex32> = self.buf[x0..x0 + FFT].to_vec();
        let dph = -2.0 * PI * self.cfo_hz / SAMPLE_RATE;
        let mut ph = self.nco_phase + dph * win_off as f64;
        let (mut c, mut s) = (ph.cos(), ph.sin());
        let (dc, ds) = (dph.cos(), dph.sin());
        for (i, v) in t.iter_mut().enumerate() {
            *v *= Complex32::new(c as f32, s as f32);
            let nc = c * dc - s * ds;
            s = c * ds + s * dc;
            c = nc;
            if i & 255 == 255 {
                ph += dph * 256.0;
                c = ph.cos();
                s = ph.sin();
            }
        }
        self.nco_phase += dph * self.ns as f64;
        if self.have_k_base {
            let r = ((self.k_base + (FFT / 2) as i64) as i128 * self.ns as i128)
                .rem_euclid(FFT as i128);
            self.nco_phase += 2.0 * PI * r as f64 / FFT as f64;
        }
        self.nco_phase = self.nco_phase.rem_euclid(2.0 * PI);
        self.fft.forward(&mut t);
        let mut y = vec![Complex32::new(0.0, 0.0); FFT];
        for i in 0..FFT {
            y[(i + FFT / 2) % FFT] = t[i];
        }
        if self.slope_acc != 0.0 {
            for (b, v) in y.iter_mut().enumerate() {
                let p = -self.slope_acc * (b as f64 - (FFT / 2) as f64);
                *v *= Complex32::new(p.cos() as f32, p.sin() as f32);
            }
        }
        self.advance(self.ns);
        // a whole sample of timing offset moves the window instead
        let one = 2.0 * PI / FFT as f64;
        if self.slope_acc <= -one && self.buf.len() - self.buf_pos > 1 {
            self.advance(1);
            self.slope_acc += one;
        } else if self.slope_acc >= one && self.buf_pos >= 1 {
            self.buf_pos -= 1;
            self.slope_acc -= one;
        }
        y
    }

    fn pilot_ref(&self, b: usize, amp: f32) -> f32 {
        amp * (1.0 - 2.0 * self.pilot_bit[b] as f32)
    }

    /// The delay of the useful part against the FFT window, from the phase step between preamble pilots.
    fn preamble_delay(&self, y: &[Complex32], b0: usize) -> Option<f64> {
        let app = preamble_pilot_amp(self.gi);
        let mut pw: Vec<f32> = (b0..FFT).step_by(6).map(|b| y[b].norm_sqr()).collect();
        if pw.is_empty() {
            return None;
        }
        pw.sort_by(|a, b| a.total_cmp(b));
        let rf = pw[pw.len() / 2] * 0.2;
        let mut r = Complex32::new(0.0, 0.0);
        let mut n = 0;
        let mut b = b0;
        while b + 6 < FFT {
            if y[b].norm_sqr() >= rf && y[b + 6].norm_sqr() >= rf {
                r += (y[b + 6] / self.pilot_ref(b + 6, app))
                    * (y[b] / self.pilot_ref(b, app)).conj();
                n += 1;
            }
            b += 6;
        }
        (n >= 50).then(|| -(r.im as f64).atan2(r.re as f64) * FFT as f64 / (2.0 * PI * 6.0))
    }

    fn pilot_phase_ratio(&self, y: &[Complex32]) -> f32 {
        let m = (self.dxv * DY) as usize;
        let mut p = vec![0f32; m];
        for (b, v) in y.iter().enumerate() {
            p[b % m] += v.norm_sqr();
        }
        p.sort_by(|a, b| a.total_cmp(b));
        let med = p[m / 2];
        if med > 0.0 { p[m - 1] / med } else { 0.0 }
    }

    // ---------------------------------------------------------------- the absolute carrier index
    fn k_base_metric(kb: i64, prod: &[Complex32]) -> f32 {
        let (mut num, mut den) = (0f64, 0f64);
        let p = floor_mod(-kb, 6) as usize;
        for b in (p..FFT).step_by(6) {
            if b < 6 {
                continue;
            }
            let k = kb + b as i64;
            if floor_mod(k, L1_CARRIERS) == 0 {
                continue;
            }
            let d = data_scramble(k) ^ pilot_prbs(floor_mod(k, L1_CARRIERS) / 6);
            let v = prod[b].re as f64;
            num += if d != 0 { -v } else { v };
            den += prod[b].norm() as f64;
        }
        if den > 0.0 { (num / den) as f32 } else { 0.0 }
    }

    fn products(y: &[Complex32]) -> Vec<Complex32> {
        let mut prod = vec![Complex32::new(0.0, 0.0); FFT];
        for b in 6..FFT {
            prod[b] = y[b] * y[b - 6].conj();
        }
        prod
    }

    fn find_k_base(&mut self, y: &[Complex32]) -> bool {
        let prod = Self::products(y);
        let (best, best_k);
        if self.center_hz > 0.0 {
            let nominal = (self.center_hz / CARRIER_SPACING).round() as i64 - (FFT / 2) as i64;
            let mut b = 0f32;
            let mut bk = 0;
            for kb in nominal - KBASE_SEARCH..=nominal + KBASE_SEARCH {
                let m = Self::k_base_metric(kb, &prod);
                if m > b {
                    b = m;
                    bk = kb;
                }
            }
            best = b;
            best_k = bk;
        } else {
            // the pilot phase from the pilot energy, then every (k mod 3408, k mod 2047)
            let mut ph = [0f64; 6];
            for (b, v) in y.iter().enumerate() {
                ph[b % 6] += v.norm_sqr() as f64;
            }
            let mut p = 0;
            for i in 1..6 {
                if ph[i] > ph[p] {
                    p = i;
                }
            }
            let bins: Vec<usize> = (p..FFT).step_by(6).filter(|&b| b >= 6).collect();
            let t: Vec<f32> = bins.iter().map(|&b| prod[b].re).collect();
            let den: f64 = bins.iter().map(|&b| prod[b].norm() as f64).sum();
            if !(den > 0.0) {
                return false;
            }
            let wsign2: Vec<f32> = (0..2 * 2047 + 16)
                .map(|i| {
                    if data_scramble(i as i64 % 2047) != 0 {
                        -1.0
                    } else {
                        1.0
                    }
                })
                .collect();
            let bmod: Vec<usize> = bins.iter().map(|&b| b % 2047).collect();
            let mut u = vec![0f32; bins.len()];
            let (mut best_full, mut best_c, mut best_n) = (0f32, 0i64, 0usize);
            let mut c = floor_mod(-(p as i64), 6);
            while c < L1_CARRIERS {
                for i in 0..bins.len() {
                    let kk = (c + bins[i] as i64) % L1_CARRIERS;
                    u[i] = if kk == 0 {
                        0.0
                    } else if pilot_prbs(kk / 6) != 0 {
                        -t[i]
                    } else {
                        t[i]
                    };
                }
                let mut n0 = 0;
                while n0 < 2047 {
                    let mut acc = [0f32; 8];
                    for i in 0..bins.len() {
                        let w = &wsign2[n0 + bmod[i]..n0 + bmod[i] + 8];
                        for j in 0..8 {
                            acc[j] += u[i] * w[j];
                        }
                    }
                    for j in 0..8 {
                        if n0 + j < 2047 && acc[j] > best_full {
                            best_full = acc[j];
                            best_c = c;
                            best_n = n0 + j;
                        }
                    }
                    n0 += 8;
                }
                c += 6;
            }
            best = (best_full as f64 / den) as f32;
            // kb = c (mod 3408) = n (mod 2047)
            let Some(kb) = (0..2047i64)
                .map(|i| best_c + i * L1_CARRIERS)
                .find(|&cand| floor_mod(cand, 2047) == best_n as i64)
            else {
                return false;
            };
            best_k = kb;
        }
        if best < KBASE_THRESHOLD {
            return false;
        }
        self.set_k_base(best_k);
        let m = format!(
            "preamble found, window centre at carrier {} ({:.4} MHz), pilot correlation {:.2}",
            best_k + (FFT / 2) as i64,
            (best_k + (FFT / 2) as i64) as f64 * CARRIER_SPACING / 1e6,
            best
        );
        self.log(m);
        true
    }

    fn set_k_base(&mut self, kb: i64) {
        if !self.have_k_base {
            // the symbol just taken went without the common phase step of clause 10.1 (the window's carrier index
            // was not known yet): the next one needs it (fixed from the C++, where the first data symbols then
            // pulled the frequency loop off by up to a few hundred Hz and the first FEC block failed)
            let r = ((kb + (FFT / 2) as i64) as i128 * self.ns as i128).rem_euclid(FFT as i128);
            self.nco_phase += 2.0 * PI * r as f64 / FFT as f64;
        }
        self.k_base = kb;
        self.have_k_base = true;
        self.wk = vec![0; FFT];
        self.pilot_bit = vec![0; FFT];
        self.cp_mask = vec![false; FFT];
        self.q_of = vec![-1; FFT];
        let mut rb = ReferenceBlock::default();
        for b in 0..FFT {
            let k = kb + b as i64;
            self.wk[b] = data_scramble(k);
            self.cp_mask[b] = is_continual_pilot(k);
            if floor_mod(k, 6) == 0 {
                rb.set(floor_div(k, L1_CARRIERS));
                self.pilot_bit[b] = rb.bit(k);
            } else {
                self.q_of[b] = preamble_cell_index(floor_mod(k, L1_CARRIERS)) as i32;
            }
        }
    }

    // ---------------------------------------------------------------- channel from a pilot grid
    fn interpolate_grid(&mut self, s: usize, b0: usize) {
        let m = (FFT - b0).div_ceil(s);
        let mut grid = vec![Complex32::new(0.0, 0.0); m];
        let mut pw = Vec::new();
        for n in 0..m {
            let b = b0 + s * n;
            if self.hvalid[b] {
                grid[n] = self.havg[b];
                pw.push(self.havg[b].norm_sqr());
            }
        }
        if pw.is_empty() {
            self.h = vec![Complex32::new(0.0, 0.0); FFT];
            self.present_mask = vec![false; FFT];
            return;
        }
        pw.sort_by(|a, b| a.total_cmp(b));
        let upper = &pw[pw.len() / 2..];
        let rf = upper.iter().sum::<f32>() / upper.len() as f32;
        self.sig_power = rf;
        let present: Vec<bool> = (0..m)
            .map(|n| self.hvalid[b0 + s * n] && grid[n].norm_sqr() > 0.1 * rf)
            .collect();
        for b in 0..FFT {
            let n = ((b as i64 - b0 as i64 + (s / 2) as i64) / s as i64).clamp(0, m as i64 - 1)
                as usize;
            self.present_mask[b] = present[n];
        }
        let (mut last, mut first) = (None, None);
        for n in 0..m {
            if present[n] {
                last = Some(n);
                if first.is_none() {
                    first = Some(n);
                }
            } else if let Some(l) = last {
                grid[n] = grid[l];
            }
        }
        if let Some(f) = first {
            for n in 0..f {
                grid[n] = grid[f];
            }
        }
        let mut hs = Vec::new();
        self.interp.run(
            &grid,
            s,
            FFT - b0,
            FFT,
            (self.gs - self.gs / 2) as f64,
            &mut hs,
        );
        for b in 0..FFT {
            self.h[b] = if b >= b0 { hs[b - b0] } else { hs[0] };
        }
    }

    fn present(&self, b: usize) -> bool {
        self.present_mask[b]
    }

    fn n0_of(&self, b: usize) -> f32 {
        let h2 = self.h[b].norm_sqr();
        if h2 > 1e-12 {
            0.5 * self.sigma2 / h2
        } else {
            1e9
        }
    }

    // ---------------------------------------------------------------- preamble symbol lp
    fn preamble_symbol(&mut self, mut y: Vec<Complex32>, lp: usize) -> bool {
        let b0 = floor_mod(-self.k_base, 6) as usize;
        let app = preamble_pilot_amp(self.gi);
        if let Some(d) = self.preamble_delay(&y, b0) {
            let delta = (d - (self.gs / 2) as f64).round() as i64;
            if delta != 0
                && delta.unsigned_abs() < 3 * self.gs as u64
                && let Some(y2) = self.retake_symbol(delta)
            {
                y = y2;
                self.slope_acc = 0.0;
                self.data_est = false;
            }
        }
        let mut hp = Vec::new();
        for b in (b0..FFT).step_by(6) {
            self.havg[b] = y[b] / self.pilot_ref(b, app);
            self.hvalid[b] = true;
            hp.push(self.havg[b]);
        }
        self.interpolate_grid(6, b0);
        let (mut acc, mut n) = (0f64, 0);
        let sp = self.sig_power;
        for i in 1..hp.len().saturating_sub(1) {
            if hp[i].norm_sqr() <= 0.1 * sp
                || hp[i - 1].norm_sqr() <= 0.1 * sp
                || hp[i + 1].norm_sqr() <= 0.1 * sp
            {
                continue;
            }
            acc += (hp[i - 1] - hp[i] * 2.0 + hp[i + 1]).norm_sqr() as f64;
            n += 1;
        }
        if !self.data_est && n > 0 {
            self.sigma2 = (acc / n as f64 / 6.0 * (app * app) as f64) as f32;
        }
        // the 2840 cells of the L1 block, both copies combined
        let mut x = vec![Complex32::new(0.0, 0.0); L1_DATA_CELLS];
        let mut w = vec![0f32; L1_DATA_CELLS];
        for b in 0..FFT {
            let q = self.q_of[b];
            if q < 0 || !self.present(b) {
                continue;
            }
            let mut z = y[b] / self.h[b];
            if self.wk[b] != 0 {
                z = -z;
            }
            let wt = 1.0 / self.n0_of(b);
            if !(z.re.is_finite() && z.im.is_finite() && wt.is_finite()) {
                continue;
            }
            x[q as usize] += z * wt;
            w[q as usize] += wt;
        }
        let mut orig = vec![Complex32::new(0.0, 0.0); L1_DATA_CELLS];
        let mut on0 = vec![1e9f32; L1_DATA_CELLS];
        let hs = freq_seq(2, L1_DATA_CELLS, lp & 1 != 0);
        for q in 0..L1_DATA_CELLS {
            if w[q] > 0.0 {
                let d = hs[q] as usize;
                if d < L1_DATA_CELLS {
                    orig[d] = x[q] / w[q];
                    on0[d] = 1.0 / w[q];
                }
            }
        }
        let (hv, metric) = decode_header(&orig[..32], &on0[..32], false);
        if metric < HEADER_OK {
            return false;
        }
        let h = PreambleHeader::unpack(hv);
        let Some((fb, ps, _ks, cpb)) = l1_geometry(&h) else {
            return false;
        };
        if lp == 0 {
            self.hdr = h;
            self.preamble_syms = ps;
            self.l1_width = fb * cpb / ps;
            self.l1_rows = vec![Vec::new(); ps];
            self.l1_n0 = vec![Vec::new(); ps];
        } else if h != self.hdr {
            return false;
        }
        if lp >= self.preamble_syms || self.l1_width == 0 {
            return false;
        }
        let u = PREAMBLE_HEADER_CELLS + self.l1_width;
        let mut row = vec![Complex32::new(0.0, 0.0); self.l1_width];
        let mut rown0 = vec![1e9f32; self.l1_width];
        for c in 0..self.l1_width {
            let (mut s, mut wt) = (Complex32::new(0.0, 0.0), 0f32);
            let mut q = PREAMBLE_HEADER_CELLS + c;
            while q < L1_DATA_CELLS {
                let ww = 1.0 / on0[q];
                s += orig[q] * ww;
                wt += ww;
                q += u;
            }
            if wt > 0.0 {
                row[c] = s / wt;
                rown0[c] = 1.0 / wt;
            }
        }
        self.l1_rows[lp] = row;
        self.l1_n0[lp] = rown0;
        true
    }

    fn apply_l1(&mut self, nl: L1Part2, force: bool) {
        let changed = force
            || self.l1.as_ref().is_none_or(|o| {
                nl.start_frequency != o.start_frequency
                    || nl.bandwidth != o.bandwidth
                    || nl.slices.len() != o.slices.len()
                    || nl.guard_interval != o.guard_interval
                    || nl.notches != o.notches
            });
        if changed && !force {
            let m = format!("L1: {}", nl.summary());
            self.log(m);
        }
        self.l1 = Some(nl.clone());
        let l1 = nl;
        if l1.guard_interval != self.gi {
            self.log(
                "the L1 signals another guard interval than the one found: resynchronising".into(),
            );
            self.state = State::Search;
            return;
        }
        let si = l1.slices.iter().position(|s| {
            self.want_slice.is_none_or(|w| s.id == w) && s.offset_right > s.offset_left
        });
        let pi = si.and_then(|si| {
            let s = &l1.slices[si];
            s.plps
                .iter()
                .position(|p| self.want_plp.is_none_or(|w| p.id == w))
                .or((!s.plps.is_empty()).then_some(0))
        });
        let new_sel = si != self.slice_idx || pi != self.plp_idx || changed;
        self.slice_idx = si;
        self.plp_idx = pi;
        let old_rows = std::mem::take(&mut self.rows);
        for s in &l1.slices {
            for p in &s.plps {
                let mut r = PlpRow {
                    slice_id: s.id,
                    plp_id: p.id,
                    payload_type: p.payload_type,
                    fec: Fec::default(),
                };
                if s.slice_type == 0 {
                    r.fec = Fec {
                        fec_type: p.fec_type,
                        modulation: p.modulation,
                        cod: p.cod,
                    };
                } else if let Some(o) = old_rows
                    .iter()
                    .find(|o| o.slice_id == s.id && o.plp_id == p.id)
                {
                    r.fec = o.fec;
                }
                self.rows.push(r);
            }
        }
        let (Some(si), Some(pi)) = (si, pi) else {
            self.slice_ok = false;
            self.stage = "no data slice to decode".into();
            return;
        };
        let s = &l1.slices[si];
        if new_sel {
            let d = dx(self.gi);
            self.geom = SliceCells {
                gi: self.gi,
                sys_k_min: l1.k_min(),
                sys_k_max: l1.k_max(),
                reserved_tones: l1.reserved_tone != 0,
                notches: l1
                    .notches
                    .iter()
                    .filter(|n| n.width > 0)
                    .map(|n| (l1.notch_k_min(n), l1.notch_k_max(n)))
                    .collect(),
                k_min: l1.slice_k_min(s),
                k_max: l1.slice_k_max(s),
            };
            let _ = d;
            self.ti_d = ti_depth(s.ti_depth);
            self.slice_ok = self.geom.k_min - self.k_base >= 0
                && self.geom.k_max - self.k_base < FFT as i64
                && self.geom.width() <= L1_CARRIERS as usize
                && self.geom.width() > 0;
            if !self.slice_ok {
                self.stage = "the data slice is outside the input window".into();
                let m = format!(
                    "data slice {} is not inside the 7.61 MHz window: tune to its tuning position",
                    s.id
                );
                self.log(m);
                return;
            }
            self.stream.clear();
            self.stream_n0.clear();
            self.aligned = false;
            self.header_locked = false;
            self.header_fails = 0;
            self.decode_fails = 0;
            self.unpack = BbUnpacker::new();
            self.ti_rows.clear();
            let m = format!(
                "decoding data slice {} ({} carriers, Type {}, time interleaving {}) PLP {}",
                s.id,
                self.geom.width(),
                s.slice_type + 1,
                self.ti_d,
                s.plps[pi].id
            );
            self.log(m);
            if s.slice_type == 0 {
                let p = &s.plps[pi];
                self.cur_fec = Fec {
                    fec_type: p.fec_type,
                    modulation: p.modulation,
                    cod: p.cod,
                };
            }
        }
        if s.slice_type == 0 {
            self.plp_start = s.plps[pi].start as usize;
            self.plp_start_valid = true;
        }
        self.stage = "decoding".into();
    }

    // ---------------------------------------------------------------- data symbol ld
    fn data_symbol(&mut self, mut y: Vec<Complex32>, ld: usize, out: &mut Vec<RxOut>) {
        let Some(l1) = self.l1.as_ref() else { return };
        let (kmin, kmax) = (l1.k_min(), l1.k_max());
        let gi = self.gi;
        let mut pil = Vec::new();
        for b in 0..FFT {
            let k = self.k_base + b as i64;
            if k < kmin || k > kmax || floor_mod(k, 6) != 0 {
                continue;
            }
            let p = self.cp_mask[b]
                || k == kmin
                || k == kmax
                || is_scattered_pilot(k, ld, gi)
                || self
                    .geom
                    .notches
                    .iter()
                    .any(|n| k == n.0 - 1 || k == n.1 + 1);
            if p && !self.geom.is_notch(k) {
                pil.push(b);
            }
        }
        // common phase and timing slope against the averaged channel
        let (mut sw, mut sx, mut sy, mut sxx, mut sxy) = (0f64, 0f64, 0f64, 0f64, 0f64);
        for &b in &pil {
            if !self.hvalid[b] || self.havg[b].norm_sqr() < 0.1 * self.sig_power {
                continue;
            }
            let e = y[b] * (self.havg[b] * self.pilot_ref(b, PILOT_AMP)).conj();
            let w = e.norm() as f64;
            if !w.is_finite() {
                continue;
            }
            let ph = (e.im as f64).atan2(e.re as f64);
            let x = b as f64 - (FFT / 2) as f64;
            sw += w;
            sx += w * x;
            sy += w * ph;
            sxx += w * x * x;
            sxy += w * x * ph;
        }
        if sw > 0.0 {
            let det = sw * sxx - sx * sx;
            let beta = if det != 0.0 {
                (sw * sxy - sx * sy) / det
            } else {
                0.0
            };
            let a = (sy - beta * sx) / sw;
            if a.is_finite() && beta.is_finite() {
                for (b, v) in y.iter_mut().enumerate() {
                    let ph = -(a + beta * (b as f64 - (FFT / 2) as f64));
                    *v *= Complex32::new(ph.cos() as f32, ph.sin() as f32);
                }
                self.nco_phase -= a;
                self.slope_acc += beta;
                let ts = symbol_seconds(gi);
                self.cfo_hz += 0.3 * a / (2.0 * PI * ts);
                let ppm =
                    (-beta * FFT as f64 / (2.0 * PI * self.ns as f64) * 1e6).clamp(-2000.0, 2000.0);
                self.clock_ppm = 0.9 * self.clock_ppm + 0.1 * ppm;
            }
        }
        // noise from the pilots against the averaged channel, then the average
        let (mut acc, mut n) = (0f64, 0);
        for &b in &pil {
            if self.hvalid[b] {
                let r = self.havg[b] * self.pilot_ref(b, PILOT_AMP);
                acc += (y[b] - r).norm_sqr() as f64;
                n += 1;
            }
        }
        if n > 8 && acc.is_finite() {
            self.sigma2 = 0.8 * self.sigma2 + 0.2 * (acc / n as f64) as f32;
        }
        for &b in &pil {
            let h = y[b] / self.pilot_ref(b, PILOT_AMP);
            if self.hvalid[b] {
                self.havg[b] = self.havg[b] * 0.75 + h * 0.25;
            } else {
                self.havg[b] = h;
                self.hvalid[b] = true;
            }
        }
        self.data_est = true;
        let b0 = floor_mod(-self.k_base, self.dxv) as usize;
        self.interpolate_grid(self.dxv as usize, b0);
        if !self.slice_ok {
            return;
        }
        let carriers = self.geom.data_carriers(ld);
        let nc = carriers.len();
        let r = ld % self.ti_d;
        if r == 0 {
            self.ti_rows = vec![Vec::new(); self.ti_d];
            self.ti_n0 = vec![Vec::new(); self.ti_d];
        }
        if self.ti_rows.len() != self.ti_d {
            return; // joined in the middle of a time interleaving block
        }
        let hs = freq_seq(2, nc, ld & 1 != 0);
        let mut orig = vec![Complex32::new(0.0, 0.0); nc];
        let mut on0 = vec![1e9f32; nc];
        for q in 0..nc {
            let b = (carriers[q] - self.k_base) as usize;
            let z = y[b] / self.h[b];
            let d = hs[q] as usize;
            if d < nc {
                orig[d] = if z.re.is_finite() && z.im.is_finite() {
                    z
                } else {
                    Complex32::new(0.0, 0.0)
                };
                on0[d] = self.n0_of(b);
            }
            if q % 7 == 0 && self.cells.len() < 2048 {
                self.cells.push(z);
            }
        }
        self.ti_rows[r] = orig;
        self.ti_n0[r] = on0;
        if r != self.ti_d - 1 {
            return;
        }
        // time de-interleaving of the block
        let ld0 = ld - r;
        let width = self.geom.width();
        let depth = self.ti_d;
        let mut mem = vec![vec![Complex32::new(0.0, 0.0); width]; depth];
        let mut mem_n0 = vec![vec![1e9f32; width]; depth];
        let mut is_data = vec![vec![false; width]; depth];
        for rr in 0..depth {
            let mut i = 0;
            for c in 0..width {
                if !self.geom.is_data(self.geom.k_min + c as i64, ld0 + rr) {
                    continue;
                }
                is_data[rr][c] = true;
                if i < self.ti_rows[rr].len() {
                    mem[rr][c] = self.ti_rows[rr][i];
                    mem_n0[rr][c] = self.ti_n0[rr][i];
                }
                i += 1;
            }
        }
        for (rr, c) in ti_write_order(depth, width) {
            if is_data[rr][c] {
                self.stream.push_back(mem[rr][c]);
                self.stream_n0.push_back(mem_n0[rr][c]);
            }
        }
        // bounded: a slice that never aligns does not grow the stream forever
        if self.stream.len() > 4 * 16200 + 64 * 3408 {
            let n = self.stream.len() - 4 * 16200;
            self.drop_cells(n);
            self.aligned = false;
        }
        self.parse_stream(out);
    }

    // ---------------------------------------------------------------- Data Slice Packets
    fn drop_cells(&mut self, n: usize) {
        let n = n.min(self.stream.len());
        self.stream.drain(..n);
        self.stream_n0.drain(..n);
    }

    fn head(&self, n: usize) -> (Vec<Complex32>, Vec<f32>) {
        (
            self.stream.iter().take(n).copied().collect(),
            self.stream_n0.iter().take(n).copied().collect(),
        )
    }

    fn set_row_fec(&mut self, slice_id: u8, h: &FecFrameHeader) {
        if h.modulation == 0 {
            return;
        }
        if let Some(r) = self
            .rows
            .iter_mut()
            .find(|r| r.slice_id == slice_id && r.plp_id == h.plp_id)
        {
            r.fec = Fec {
                fec_type: h.fec_type,
                modulation: h.modulation,
                cod: h.cod,
            };
        }
    }

    fn parse_stream(&mut self, out: &mut Vec<RxOut>) {
        let (Some(l1), Some(si), Some(pi)) = (self.l1.as_ref(), self.slice_idx, self.plp_idx)
        else {
            return;
        };
        let s = l1.slices[si].clone();
        let want_id = s.plps[pi].id;
        if s.slice_type == 0 {
            if !self.aligned {
                if !self.plp_start_valid || self.stream.len() < self.plp_start {
                    return;
                }
                self.drop_cells(self.plp_start);
                self.aligned = true;
                let d = dims(&self.cur_fec);
                self.cur_cells = d.map(|d| d.cells).unwrap_or(0);
                self.cur_wanted = d.is_some();
                if self.cur_cells == 0 {
                    return;
                }
            }
            while self.cur_cells > 0 && self.stream.len() >= self.cur_cells {
                self.decode_one(out);
            }
            return;
        }
        // Type 2: FECFrame headers
        let hem = s.fec_header_type == 1;
        let hc = header_cells(hem);
        loop {
            if !self.header_locked {
                if self.stream.len() < hc + 1 {
                    return;
                }
                let (c, n0) = self.head(hc);
                if header_correlation(&c, hem) < 0.45 {
                    self.drop_cells(1);
                    continue;
                }
                let (v, metric) = decode_header(&c, &n0, hem);
                let h = FecFrameHeader::unpack(v);
                let len = xfec_frame_cells(h.fec_type, h.modulation);
                let f = Fec {
                    fec_type: h.fec_type,
                    modulation: h.modulation,
                    cod: h.cod,
                };
                let valid = len > 0
                    && (h.modulation == 0 || (h.modulation <= 5 && (1..=5).contains(&h.cod)));
                if metric < HEADER_OK || !valid {
                    self.drop_cells(1);
                    continue;
                }
                self.drop_cells(hc);
                self.header_locked = true;
                self.header_fails = 0;
                self.start_frame(f, len, &h, want_id, s.id);
                continue;
            }
            if self.cur_blocks > 0 {
                if self.stream.len() < self.cur_cells {
                    return;
                }
                self.decode_one(out);
                self.cur_blocks -= 1;
                continue;
            }
            if self.stream.len() < hc {
                return;
            }
            let (c, n0) = self.head(hc);
            let (v, metric) = decode_header(&c, &n0, hem);
            let h = FecFrameHeader::unpack(v);
            let len = xfec_frame_cells(h.fec_type, h.modulation);
            if metric < HEADER_OK || len == 0 {
                self.header_fails += 1;
                if self.header_fails >= 2 {
                    self.header_locked = false;
                    self.sync_losses += 1;
                } else {
                    self.drop_cells(hc);
                }
                continue;
            }
            self.header_fails = 0;
            self.drop_cells(hc);
            let f = Fec {
                fec_type: h.fec_type,
                modulation: h.modulation,
                cod: h.cod,
            };
            self.start_frame(f, len, &h, want_id, s.id);
        }
    }

    fn start_frame(&mut self, f: Fec, len: usize, h: &FecFrameHeader, want_id: u8, slice_id: u8) {
        self.cur_fec = f;
        self.cur_cells = len;
        self.cur_blocks = h.counter as usize + 1;
        self.cur_wanted = (1..=5).contains(&h.modulation)
            && h.plp_id == want_id
            && dims(&f).is_some()
            && dims(&f).is_some_and(|d| d.cells == len);
        if self.cur_wanted && !mod_cod_valid(&f) {
            // not in tables 11, but decodable: decode it anyway
        }
        self.set_row_fec(slice_id, h);
    }

    fn decode_one(&mut self, out: &mut Vec<RxOut>) {
        let (c, n0) = self.head(self.cur_cells);
        self.drop_cells(self.cur_cells);
        if !self.cur_wanted {
            return;
        }
        let mut bb = Vec::new();
        let r = decode_block(&self.cur_fec, &c, &n0, &mut bb, 50);
        if !r.ok {
            self.blocks_bad += 1;
            self.decode_fails += 1;
            self.unpack.lost(&mut Sink(out, &mut self.packets));
            let type1 = self
                .l1
                .as_ref()
                .zip(self.slice_idx)
                .is_some_and(|(l, si)| l.slices[si].slice_type == 0);
            if type1 && self.decode_fails >= 8 {
                self.aligned = false;
                self.plp_start_valid = false;
                self.stream.clear();
                self.stream_n0.clear();
                self.decode_fails = 0;
                self.sync_losses += 1;
            }
            return;
        }
        self.decode_fails = 0;
        self.blocks_ok += 1;
        self.pre_ber_sum += r.pre_ber;
        self.pre_ber_n += 1;
        {
            let step = (self.cur_cells / 200).max(1);
            let (mut sp, mut ep) = (0f64, 0f64);
            for z in c.iter().step_by(step) {
                sp += 1.0;
                ep += nearest_error(self.cur_fec.modulation, *z) as f64;
            }
            if ep > 0.0 {
                self.mer_sum += 10.0 * (sp / ep).log10();
                self.mer_n += 1;
            }
            if self.mer_n > 256 {
                self.mer_sum /= 2.0;
                self.mer_n /= 2;
                self.pre_ber_sum /= 2.0;
                self.pre_ber_n /= 2;
            }
        }
        let bytes: Vec<u8> = bb
            .chunks_exact(8)
            .map(|c| c.iter().fold(0u8, |a, &b| (a << 1) | (b & 1)))
            .collect();
        match BbHeader::parse(&bytes) {
            Some(h) if h.crc_ok && h.ts_gs == 2 => {
                // GSE (IP) payloads are not taken apart here
                self.gse_frames += 1;
            }
            Some(h) if h.crc_ok => self.unpack.push(&bytes, &mut Sink(out, &mut self.packets)),
            _ => self.unpack.lost(&mut Sink(out, &mut self.packets)),
        }
    }

    // ---------------------------------------------------------------- the symbol loop
    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<RxOut>) {
        self.buf.extend(x.iter().map(|v| clean(*v)));
        self.process(out);
        if self.buf_pos > self.ns * 16 {
            self.buf.drain(..self.buf_pos);
            self.sym_start = self.sym_start.saturating_sub(self.buf_pos);
            self.buf_pos = 0;
        }
    }

    fn process(&mut self, out: &mut Vec<RxOut>) {
        loop {
            if self.state == State::Search {
                if !self.search() {
                    return;
                }
                continue;
            }
            let Some(y) = self.take_symbol() else { return };
            match self.state {
                State::Timing => {
                    let pre = self.pilot_phase_ratio(&y) < PILOT_PHASE_RATIO;
                    if pre && !self.prev_preamble_like {
                        let got = if self.have_k_base {
                            Self::k_base_metric(self.k_base, &Self::products(&y)) >= KBASE_THRESHOLD
                        } else {
                            self.find_k_base(&y)
                        };
                        if got {
                            self.preamble_miss = 0;
                            if self.preamble_symbol(y, 0) {
                                self.sym_index = 1;
                                self.state = State::Preamble;
                                self.stage = "decoding the L1 signalling".into();
                                self.finish_preamble();
                                self.prev_preamble_like = true;
                                continue;
                            }
                        }
                    }
                    self.prev_preamble_like = pre;
                    self.preamble_miss += 1;
                    if self.preamble_miss > 3 * (DATA_SYMBOLS + 8) {
                        self.log("no preamble found in three frames: searching again".into());
                        self.state = State::Search;
                        self.preamble_miss = 0;
                        self.have_k_base = false;
                    }
                }
                State::Preamble => {
                    if !self.preamble_symbol(y, self.sym_index) {
                        self.l1_bad += 1;
                        self.state = State::Timing;
                        self.prev_preamble_like = true;
                        self.stage = "looking for the preamble".into();
                        continue;
                    }
                    self.sym_index += 1;
                    self.finish_preamble();
                }
                State::Data => {
                    if self.sym_index >= self.preamble_syms + DATA_SYMBOLS {
                        self.frames += 1;
                        if self.pilot_phase_ratio(&y) < PILOT_PHASE_RATIO
                            && self.preamble_symbol(y, 0)
                        {
                            self.sym_index = 1;
                            self.state = State::Preamble;
                            self.finish_preamble();
                        } else {
                            self.sync_losses += 1;
                            self.l1_bad += 1;
                            self.state = State::Timing;
                            self.sym_index = 0;
                            self.prev_preamble_like = false;
                            self.stage = "looking for the preamble".into();
                            self.log(
                                "the preamble did not decode: looking for the next frame".into(),
                            );
                            self.unpack.lost(&mut Sink(out, &mut self.packets));
                        }
                        continue;
                    }
                    let ld = self.sym_index - self.preamble_syms;
                    self.data_symbol(y, ld, out);
                    self.sym_index += 1;
                }
                State::Search => {}
            }
        }
    }

    fn finish_preamble(&mut self) {
        if self.state != State::Preamble || self.sym_index < self.preamble_syms {
            return;
        }
        let Some(nl) = decode_l1(&self.hdr, &self.l1_rows, &self.l1_n0) else {
            self.l1_bad += 1;
            if self.l1.is_some() {
                // keep the old L1 (Type 1 alignment waits for a good one)
                self.state = State::Data;
                self.sym_index = self.preamble_syms;
                self.plp_start_valid = false;
                if !self.aligned {
                    self.stream.clear();
                    self.stream_n0.clear();
                }
                return;
            }
            self.state = State::Timing;
            self.prev_preamble_like = true;
            self.stage = "looking for the preamble (L1 did not decode)".into();
            return;
        };
        self.l1_good += 1;
        self.apply_l1(nl, false);
        if self.state == State::Search {
            return;
        }
        self.state = State::Data;
        self.sym_index = self.preamble_syms;
        let type1 = self
            .l1
            .as_ref()
            .zip(self.slice_idx)
            .is_some_and(|(l, si)| l.slices[si].slice_type == 0);
        if type1 && !self.aligned {
            self.stream.clear();
            self.stream_n0.clear();
        }
    }

    pub fn status(&self) -> C2Status {
        let selected = self
            .l1
            .as_ref()
            .zip(self.slice_idx.zip(self.plp_idx))
            .map(|(l, (si, pi))| (l.slices[si].id, l.slices[si].plps[pi].id));
        let fec = selected.and_then(|(s, p)| {
            self.rows
                .iter()
                .find(|r| r.slice_id == s && r.plp_id == p)
                .map(|r| r.fec)
                .filter(|f| f.modulation > 0)
        });
        C2Status {
            state: match self.state {
                State::Search => 0,
                State::Timing => 1,
                State::Preamble => 2,
                State::Data => {
                    if self.slice_ok {
                        4
                    } else {
                        3
                    }
                }
            },
            cfo_hz: self.cfo_hz
                + if self.center_hz > 0.0 && self.have_k_base {
                    ((self.center_hz / CARRIER_SPACING).round()
                        - (self.k_base + (FFT / 2) as i64) as f64)
                        * CARRIER_SPACING
                } else {
                    0.0
                },
            snr_db: if self.sigma2 > 0.0 && self.sig_power > 0.0 {
                10.0 * (self.sig_power / self.sigma2).log10()
            } else {
                0.0
            },
            guard_interval: (self.state != State::Search).then_some(self.gi),
            clock_ppm: self.clock_ppm,
            window_carrier: self.have_k_base.then_some(self.k_base + (FFT / 2) as i64),
            l1: self.l1.clone(),
            plps: self.rows.clone(),
            selected,
            fec,
            mer_db: if self.mer_n > 0 {
                self.mer_sum / self.mer_n as f64
            } else {
                0.0
            },
            pre_ber: if self.pre_ber_n > 0 {
                self.pre_ber_sum / self.pre_ber_n as f64
            } else {
                0.0
            },
            blocks_ok: self.blocks_ok,
            blocks_bad: self.blocks_bad,
            packets: self.packets,
            frames: self.frames,
            l1_good: self.l1_good,
            l1_bad: self.l1_bad,
            sync_losses: self.sync_losses,
            gse_frames: self.gse_frames,
            stage: self.stage.clone(),
        }
    }
}
