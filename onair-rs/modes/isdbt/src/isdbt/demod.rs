// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ISDB-T demodulator core (port of `core/src/isdbt/isdbt_demod.cpp`): from the FFT output of consecutive symbols
//! (carriers in band order) to transport packets, layer by layer. Common phase and timing slope from the pilots,
//! channel estimate from the scattered pilots (time interpolation between pilots, averaging gain chosen from the
//! noise against the channel's motion, windowed-sinc frequency interpolation), differential detection of the DQPSK
//! segments, frequency and time de-interleaving, demapping, bit de-interleaving, Viterbi, byte de-interleaving,
//! energy dispersal removal, Reed-Solomon. The layers' packets are merged in time order.

use super::core::*;
use super::fec::{ConvInterleaver, Prbs, RS, depuncture, viterbi};
use super::ofdm::GridInterp;
use super::tx::branch_delay;
use onair_core::Complex32;
use std::collections::VecDeque;
use std::f64::consts::PI;

const SWITCH_AFTER: u32 = 64;
const ERASURE: f32 = 1e9;
const HIST: usize = 5;
const TI_DELAY: i64 = 8;
/// Bound of the merged packet queues (packets per layer).
const MAX_QUEUE: usize = 20_000;

#[derive(Clone, Copy, Debug, Default)]
pub struct LayerStats {
    pub packets: u64,
    pub rs_clean: u64,
    pub rs_corrected: u64,
    pub rs_failed: u64,
    /// Path metric of the last frame against a noiseless one (1 = clean).
    pub viterbi_margin: f64,
    /// Reed-Solomon works.
    pub synced: bool,
}

/// A packet out of a layer: the 188 bytes and whether Reed-Solomon repaired it.
#[derive(Clone, Debug)]
pub struct LayerPacket {
    pub layer: usize,
    pub ok: bool,
    pub data: [u8; 188],
}

fn c64(z: Complex32) -> (f64, f64) {
    (z.re as f64, z.im as f64)
}

#[derive(Default)]
struct LayerDecoder {
    cfg: Layer,
    mode: u8,
    nc: usize,
    k: usize,
    m: usize,
    st: LayerStats,
    ring: Vec<Vec<f32>>,
    ring_pos: Vec<usize>,
    skip_cells: usize,
    two_symbols: bool,
    restart: bool,
    model_known: bool,
    any_good: bool,
    good_run: u32,
    wait_frame: bool,
    holdoff: i64,
    llr_q: Vec<f32>,
    carry: Vec<i8>,
    bits: Vec<u8>,
    deint: Option<ConvInterleaver>,
    t: u64,
    u: u64,
    prbs: Prbs,
    block: Vec<u8>,
    out: VecDeque<(f64, LayerPacket)>,
    packets_out: u64,
    fail_streak: u32,
    sym_llr: Vec<f32>,
    soft: Vec<i8>,
    window: Vec<i8>,
    dec_bits: Vec<u8>,
    index: usize,
}

impl LayerDecoder {
    fn configure(&mut self, index: usize, mode: u8, l: Layer) {
        self.index = index;
        self.cfg = l;
        self.mode = mode;
        if !self.any_good {
            self.model_known = false;
        }
        self.any_good = false;
        self.nc = data_per_segment(mode) * l.segments as usize;
        self.k = packets_per_frame(mode, &l).max(1);
        self.m = bits_per_cell(l.modulation);
        self.ring = (0..self.m)
            .map(|r| vec![0f32; 120 - branch_delay(l.modulation, r)])
            .collect();
        self.ring_pos = vec![0; self.m];
        self.skip_cells = if self.two_symbols { 2 * self.nc } else { 0 };
        self.llr_q.clear();
        self.carry.clear();
        self.bits.clear();
        self.block.clear();
        self.out.clear();
        self.deint = Some(ConvInterleaver::new(true));
        self.t = 0;
        self.u = 0;
        self.packets_out = 0;
        self.fail_streak = 0;
        self.st = LayerStats::default();
        self.restart = false;
        self.good_run = 0;
        self.holdoff = (95 * interleaving_length(mode, l.ti)
            + time_interleave_adjust(mode, l.ti)
            + 4 * SYMBOLS_PER_FRAME) as i64;
    }

    /// Every packet failed for a while: the other bit-delay model of the transmitter is tried.
    fn switch_model(&mut self) {
        let keep = self.st;
        let pos = self.packets_out;
        self.two_symbols = !self.two_symbols;
        self.configure(self.index, self.mode, self.cfg);
        self.st = keep;
        self.packets_out = pos;
        self.wait_frame = true;
        self.holdoff = 0;
        self.model_known = false;
    }

    fn push_symbol(&mut self, cells: &[Complex32], n0: &[f32], sym: usize) {
        if self.wait_frame {
            if sym != 0 {
                return;
            }
            self.wait_frame = false;
        }
        if self.holdoff > 0 {
            self.holdoff -= 1;
        }
        let (nc, m) = (self.nc, self.m);
        self.sym_llr.resize(nc * m, 0.0);
        let md = if self.cfg.modulation == DQPSK {
            QPSK
        } else {
            self.cfg.modulation
        };
        demap_cells(md, &cells[..nc], &n0[..nc], &mut self.sym_llr);
        for r in 0..m {
            let rg = &mut self.ring[r];
            let len = rg.len();
            if len == 0 {
                continue;
            }
            let mut pos = self.ring_pos[r];
            for c in 0..nc {
                let d = &mut self.sym_llr[c * m + r];
                std::mem::swap(&mut rg[pos], d);
                pos += 1;
                if pos == len {
                    pos = 0;
                }
            }
            self.ring_pos[r] = pos;
        }
        let skip = self.skip_cells.min(nc);
        if skip < nc {
            self.llr_q.extend_from_slice(&self.sym_llr[skip * m..]);
        }
        self.skip_cells -= skip;
        let frame_bits = SYMBOLS_PER_FRAME * nc * m;
        while self.llr_q.len() >= frame_bits {
            let q = std::mem::take(&mut self.llr_q);
            self.process_frame(&q[..frame_bits]);
            if self.restart {
                self.switch_model();
                break;
            }
            self.llr_q = q;
            self.llr_q.drain(..frame_bits);
        }
    }

    fn process_frame(&mut self, llr: &[f32]) {
        let mean = llr.iter().map(|v| v.abs() as f64).sum::<f64>() / llr.len().max(1) as f64;
        let scale = (22.0 / mean.max(1e-6)).min(40.0) as f32;
        depuncture(llr, self.cfg.rate, scale, &mut self.soft);
        const L: usize = 192;
        self.window.clear();
        self.window.extend_from_slice(&self.carry);
        self.window.extend_from_slice(&self.soft);
        let steps = self.window.len() / 2;
        let metric = viterbi(&self.window, &mut self.dec_bits);
        self.st.viterbi_margin = if steps > 0 {
            metric as f64 / (steps as f64 * 2.0 * 22.0)
        } else {
            0.0
        };
        let from = if self.carry.is_empty() { 0 } else { L };
        let to = steps.saturating_sub(L);
        if to > from {
            self.bits.extend_from_slice(&self.dec_bits[from..to]);
        }
        let keep = steps.min(2 * L);
        self.carry.clear();
        self.carry
            .extend_from_slice(&self.window[self.window.len() - 2 * keep..]);
        let nb = self.bits.len() / 8 / 12 * 12;
        if nb == 0 {
            return;
        }
        let frame_bytes = (self.k * 204) as u64;
        let bits = std::mem::take(&mut self.bits);
        let mut deint = self
            .deint
            .take()
            .unwrap_or_else(|| ConvInterleaver::new(true));
        for i in 0..nb {
            let by = bits[8 * i..8 * i + 8]
                .iter()
                .fold(0u8, |c, &b| (c << 1) | (b & 1));
            let mut b = deint.push(by);
            let t = self.t;
            self.t += 1;
            if t < frame_bytes {
                continue;
            }
            if self.u.is_multiple_of(frame_bytes) {
                self.prbs.reset();
            }
            let x = self.prbs.byte();
            if self.u % 204 != 203 {
                b ^= x;
            }
            if self.u >= 203 {
                self.block.push(b);
                if self.block.len() == 204 {
                    self.finish_block();
                    self.block.clear();
                }
            }
            self.u += 1;
            if self.restart {
                break;
            }
        }
        self.deint = Some(deint);
        self.bits = bits;
        self.bits.drain(..nb * 8);
    }

    fn finish_block(&mut self) {
        let sync_ok = self.block[0] == 0x47;
        let r = RS.decode(&mut self.block, false);
        self.st.packets += 1;
        let mut data = [0u8; 188];
        data.copy_from_slice(&self.block[..188]);
        let ok = r >= 0 && data[0] == 0x47;
        if !ok {
            self.st.rs_failed += 1;
            self.good_run = 0;
            self.fail_streak += 1;
            if self.fail_streak >= SWITCH_AFTER && !self.model_known && self.holdoff <= 0 {
                self.restart = true;
            }
        } else {
            if r == 0 {
                self.st.rs_clean += 1;
            } else {
                self.st.rs_corrected += 1;
            }
            self.fail_streak = 0;
            self.any_good = true;
            self.good_run += 1;
            if self.good_run >= 32 {
                self.model_known = true;
            }
        }
        self.st.synced = self.fail_streak < 8 && (ok || sync_ok);
        self.packets_out += 1;
        let t = self.packets_out as f64 / self.k as f64;
        self.out.push_back((
            t,
            LayerPacket {
                layer: self.index,
                ok,
                data,
            },
        ));
        if self.out.len() > MAX_QUEUE {
            self.out.pop_front();
        }
    }
}

struct Run {
    p0: usize,
    p1: usize,
    top: usize,
    carriers: usize,
    grid: Vec<Complex32>,
    h: Vec<Complex32>,
    filled: u32,
    lag: (f64, f64),
    raw1: Vec<Complex32>,
    raw2: Vec<Complex32>,
    raw_n: Vec<u8>,
    cnt: Vec<u16>,
    hv: Vec<Complex32>,
    ht: Vec<i64>,
    edge: VecDeque<(i64, Complex32)>,
}

struct Pend {
    y: Vec<Complex32>,
    sym: usize,
    t: i64,
}

/// The demodulator.
pub struct Demod {
    p: Params,
    mode: u8,
    cps: usize,
    dps: usize,
    k: usize,
    n: usize,
    k_edge: usize,
    pos_edge: usize,
    seg: [SegmentInfo; SEGMENTS],
    layers: [LayerDecoder; 3],
    used: [bool; 3],
    tau0: f64,
    started: bool,
    symbols: u64,
    runs: Vec<Run>,
    interp: GridInterp,
    pend: VecDeque<Pend>,
    prev_out: Vec<Complex32>,
    prev_out_valid: bool,
    ce_d1: f64,
    ce_d2: f64,
    ce_alpha: f64,
    ce_stats: u64,
    prev_y: Vec<Complex32>,
    prev_valid: bool,
    sigma2: f64,
    snr: f64,
    acc_phi: f64,
    acc_slope: f64,
    cp_k: Vec<usize>,
    cp_ref: Vec<Complex32>,
    cp_ref_valid: bool,
    yd: Vec<Complex32>,
    have_tmcc: bool,
    tmcc_bits: [[u8; SYMBOLS_PER_FRAME]; 2],
    tmcc_car: Vec<(usize, usize)>,
    /// data carrier indices of each segment by symbol phase (differential segments: phase 0 only)
    data_idx: Vec<[Vec<usize>; 4]>,
    ti_v: Vec<Vec<Complex32>>,
    ti_n: Vec<Vec<f32>>,
    ti_pos: Vec<usize>,
    val: Vec<Vec<Complex32>>,
    nv: Vec<Vec<f32>>,
    dv: Vec<Vec<Complex32>>,
    dn: Vec<Vec<f32>>,
    cells: [Vec<Complex32>; 3],
    nn: [Vec<f32>; 3],
    gi: Vec<Complex32>,
    carry_out: Vec<LayerPacket>,
    rand: &'static [u16],
}

impl Default for Demod {
    fn default() -> Self {
        Self::new()
    }
}

impl Demod {
    pub fn new() -> Demod {
        let mut d = Demod {
            p: Params::default(),
            mode: 3,
            cps: 0,
            dps: 0,
            k: 0,
            n: 0,
            k_edge: 0,
            pos_edge: 12,
            seg: [SegmentInfo::default(); SEGMENTS],
            layers: Default::default(),
            used: [false; 3],
            tau0: 0.0,
            started: false,
            symbols: 0,
            runs: Vec::new(),
            interp: GridInterp::default(),
            pend: VecDeque::new(),
            prev_out: Vec::new(),
            prev_out_valid: false,
            ce_d1: 0.0,
            ce_d2: 0.0,
            ce_alpha: 1.0,
            ce_stats: 0,
            prev_y: Vec::new(),
            prev_valid: false,
            sigma2: 1e-3,
            snr: 0.0,
            acc_phi: 0.0,
            acc_slope: 0.0,
            cp_k: Vec::new(),
            cp_ref: Vec::new(),
            cp_ref_valid: false,
            yd: Vec::new(),
            have_tmcc: false,
            tmcc_bits: [[0; SYMBOLS_PER_FRAME]; 2],
            tmcc_car: Vec::new(),
            data_idx: Vec::new(),
            ti_v: Vec::new(),
            ti_n: Vec::new(),
            ti_pos: Vec::new(),
            val: Vec::new(),
            nv: Vec::new(),
            dv: Vec::new(),
            dn: Vec::new(),
            cells: Default::default(),
            nn: Default::default(),
            gi: Vec::new(),
            carry_out: Vec::new(),
            rand: &super::tables::RANDOMIZING3,
        };
        let mut p = Params::default();
        p.layer[0] = Layer::new(13, QPSK, R12, 0);
        d.configure(&p);
        d
    }

    pub fn params(&self) -> &Params {
        &self.p
    }

    fn run_top_pilot(&self, p1: usize) -> usize {
        if p1 == self.pos_edge {
            return self.k_edge;
        }
        if self.p.tsb != 0 && p1 + 1 < SEGMENTS {
            let s = SEGMENT_AT_POSITION[p1 + 1];
            if self.seg[s].layer.is_some() && self.seg[s].diff {
                return (p1 + 1) * self.cps;
            }
        }
        0
    }

    /// The signal parameters (from the TMCC); starts over.
    pub fn configure(&mut self, p: &Params) {
        // what the merge would already have released
        let mut rel = Vec::new();
        self.merge_into(&mut rel);
        self.carry_out.extend(rel);
        for li in 0..3 {
            if self.used[li] {
                // the rest of the old configuration's packets
                let rest: Vec<LayerPacket> = self.layers[li].out.drain(..).map(|x| x.1).collect();
                self.carry_out.extend(rest);
            }
        }
        if self.carry_out.len() > MAX_QUEUE {
            let cut = self.carry_out.len() - MAX_QUEUE;
            self.carry_out.drain(..cut);
        }
        self.p = *p;
        let mode = p.mode;
        self.mode = mode;
        self.cps = carriers_per_segment(mode);
        self.dps = data_per_segment(mode);
        self.k = total_carriers(mode);
        self.n = fft_n(mode) / tsb_decimation(p.tsb);
        self.k_edge = edge_carrier(mode, p.tsb);
        self.pos_edge = last_position(p.tsb);
        self.rand = match mode {
            1 => &super::tables::RANDOMIZING1,
            2 => &super::tables::RANDOMIZING2,
            _ => &super::tables::RANDOMIZING3,
        };
        self.seg = segment_layout(p).unwrap_or([SegmentInfo::default(); SEGMENTS]);
        for i in 0..3 {
            if p.layer[i].used() {
                self.layers[i].configure(i, mode, p.layer[i]);
            } else {
                self.layers[i] = LayerDecoder::default();
            }
            self.used[i] = p.layer[i].used();
        }
        self.have_tmcc = false;
        self.tmcc_car.clear();
        for pos in 0..SEGMENTS {
            let s = SEGMENT_AT_POSITION[pos];
            if self.seg[s].layer.is_none() {
                continue;
            }
            for k in tmcc_carriers(mode, pos, self.seg[s].diff) {
                self.tmcc_car
                    .push((k, if self.seg[s].diff { 0 } else { 1 }));
            }
        }
        self.started = false;
        self.symbols = 0;
        self.prev_valid = false;
        self.sigma2 = 1e-3;
        self.pend.clear();
        self.prev_out_valid = false;
        self.ce_d1 = 0.0;
        self.ce_d2 = 0.0;
        self.ce_alpha = 1.0;
        self.ce_stats = 0;
        self.acc_phi = 0.0;
        self.acc_slope = 0.0;
        self.cp_ref_valid = false;
        self.cp_k.clear();
        for pos in 0..SEGMENTS {
            let s = SEGMENT_AT_POSITION[pos];
            if self.seg[s].layer.is_some() && self.seg[s].diff {
                self.cp_k.push(pos * self.cps);
            }
        }
        self.cp_k.push(self.k_edge);
        self.cp_ref = vec![Complex32::new(1.0, 0.0); self.cp_k.len()];
        self.runs.clear();
        let mut pos = 0;
        while pos < SEGMENTS {
            let s = SEGMENT_AT_POSITION[pos];
            if self.seg[s].layer.is_some() && !self.seg[s].diff {
                let mut q = pos;
                while q + 1 < SEGMENTS {
                    let sn = SEGMENT_AT_POSITION[q + 1];
                    if self.seg[sn].layer.is_some() && !self.seg[sn].diff {
                        q += 1;
                    } else {
                        break;
                    }
                }
                let top = self.run_top_pilot(q);
                let carriers = (q - pos + 1) * self.cps + (top != 0) as usize;
                let ng = carriers.div_ceil(3);
                let z = Complex32::new(0.0, 0.0);
                self.runs.push(Run {
                    p0: pos,
                    p1: q,
                    top,
                    carriers,
                    grid: vec![z; ng],
                    h: Vec::new(),
                    filled: 0,
                    lag: (0.0, 0.0),
                    raw1: vec![z; ng],
                    raw2: vec![z; ng],
                    raw_n: vec![0; ng],
                    cnt: vec![0; ng],
                    hv: vec![z; ng * HIST],
                    ht: vec![-1; ng * HIST],
                    edge: VecDeque::new(),
                });
                pos = q + 1;
            } else {
                pos += 1;
            }
        }
        let dps = self.dps;
        self.ti_v = vec![Vec::new(); SEGMENTS * dps];
        self.ti_n = vec![Vec::new(); SEGMENTS * dps];
        self.ti_pos = vec![0; SEGMENTS * dps];
        self.data_idx = (0..SEGMENTS).map(|_| Default::default()).collect();
        let mut roles = vec![0u8; self.cps];
        for s in 0..SEGMENTS {
            let Some(li) = self.seg[s].layer else {
                continue;
            };
            let ii = interleaving_length(mode, p.layer[li].ti);
            for i in 0..dps {
                let d = ii * (95 - (i * 5) % 96);
                self.ti_v[s * dps + i] = vec![Complex32::new(0.0, 0.0); d];
                self.ti_n[s * dps + i] = vec![ERASURE; d];
            }
            for ph in 0..4 {
                segment_roles(mode, s, self.seg[s].diff, ph, &mut roles);
                self.data_idx[s][ph] = (0..self.cps).filter(|&i| roles[i] == ROLE_DATA).collect();
            }
        }
        self.val = vec![Vec::new(); SEGMENTS];
        self.nv = vec![Vec::new(); SEGMENTS];
        self.dv = vec![Vec::new(); SEGMENTS];
        self.dn = vec![Vec::new(); SEGMENTS];
    }

    /// The TMCC information bits once known: the TMCC carriers then also serve as pilots for the tracking.
    pub fn set_tmcc_info(&mut self, info: &[u8; TMCC_INFO_BITS]) {
        self.tmcc_bits[0] = tmcc_frame_bits(info, true, true);
        self.tmcc_bits[1] = tmcc_frame_bits(info, true, false);
        self.have_tmcc = true;
    }

    pub fn set_delay_centre(&mut self, tau0: f64) {
        self.tau0 = tau0;
    }

    pub fn snr_db(&self) -> f64 {
        self.snr
    }

    pub fn layer_stats(&self, i: usize) -> LayerStats {
        self.layers[i.min(2)].st
    }

    /// The last symbol after the common phase and timing correction (K carriers).
    pub fn corrected(&self) -> &[Complex32] {
        &self.yd
    }

    fn cp_pilot(&self, k: usize) -> f32 {
        if k == self.k_edge {
            return edge_carrier_value(self.mode, self.p.tsb);
        }
        let pos = k / self.cps;
        pilot_value(prbs_w(self.mode, SEGMENT_AT_POSITION[pos.min(12)])[0])
    }

    fn track(&mut self, yraw: &[Complex32], sym: usize) {
        let kc = (self.k / 2) as f64;
        let sp = sym % 4;
        // (carrier, phase, weight, decided)
        let mut pts: Vec<(usize, f64, f64, bool)> = Vec::new();
        let (aphi, asl) = (self.acc_phi, self.acc_slope);
        let mut collect = |k: usize, z: Complex32, r: Complex32, decided: bool| {
            let a = aphi + asl * (k as f64 - kc);
            let (zr, zi) = c64(z);
            let (rr, ri) = c64(r);
            let (c, s) = (-a).sin_cos();
            let (c, s) = (s, c);
            // z * e^{-ja} * conj(r)
            let (ur, ui) = (zr * c - zi * s, zr * s + zi * c);
            let (vr, vi) = (ur * rr + ui * ri, ui * rr - ur * ri);
            let w = (vr * vr + vi * vi).sqrt();
            if w > 1e-12 {
                pts.push((k, vi.atan2(vr), w, decided));
            }
        };
        let cps = self.cps;
        for r in &self.runs {
            if r.filled < 4 {
                continue;
            }
            let k0 = r.p0 * cps;
            for pos in r.p0..=r.p1 {
                let w = prbs_w(self.mode, SEGMENT_AT_POSITION[pos]);
                let mut i = 3 * sp;
                while i < cps {
                    let k = pos * cps + i;
                    let g = (k - k0) / 3;
                    if r.raw_n[g] > 0 {
                        collect(k, yraw[k] / pilot_value(w[i]), r.raw1[g], false);
                    }
                    i += 12;
                }
            }
        }
        if self.have_tmcc && self.prev_valid && sym >= 17 {
            for &(k, ty) in &self.tmcc_car {
                let f = if self.tmcc_bits[ty][sym] != 0 {
                    -1.0
                } else {
                    1.0
                };
                collect(k, yraw[k], self.prev_y[k] * f, true);
            }
        }
        if self.cp_ref_valid && self.runs.is_empty() {
            for j in 0..self.cp_k.len() {
                let k = self.cp_k[j];
                if k == self.k_edge || self.seg[SEGMENT_AT_POSITION[(k / cps).min(12)]].diff {
                    collect(k, yraw[k] / self.cp_pilot(k), self.cp_ref[j], false);
                }
            }
        }
        if !pts.is_empty() {
            let (mut sr, mut si) = (0.0, 0.0);
            for q in pts.iter().filter(|q| !q.3) {
                sr += q.2 * q.1.cos();
                si += q.2 * q.1.sin();
            }
            if sr != 0.0 || si != 0.0 {
                let rf = si.atan2(sr);
                pts.retain(|q| !(q.3 && (q.1 - rf).cos() < 0.0));
            }
            let (mut sr, mut si) = (0.0, 0.0);
            for q in &pts {
                sr += q.2 * q.1.cos();
                si += q.2 * q.1.sin();
            }
            let phi0 = si.atan2(sr);
            let (mut sw, mut sx, mut sy, mut sxx, mut sxy) = (0.0, 0.0, 0.0, 0.0, 0.0);
            for q in &pts {
                let mut d = q.1 - phi0;
                while d > PI {
                    d -= 2.0 * PI;
                }
                while d < -PI {
                    d += 2.0 * PI;
                }
                let x = q.0 as f64 - kc;
                sw += q.2;
                sx += q.2 * x;
                sy += q.2 * d;
                sxx += q.2 * x * x;
                sxy += q.2 * x * d;
            }
            let mut ds = 0.0;
            let mut dp = phi0;
            let det = sw * sxx - sx * sx;
            if pts.len() >= 6 && det > 1e-12 * sw * sw {
                ds = (sw * sxy - sx * sy) / det;
                dp = phi0 + (sy - ds * sx) / sw;
            }
            if ds.is_finite() && dp.is_finite() {
                self.acc_phi = (self.acc_phi + dp) % (2.0 * PI);
                self.acc_slope += ds;
            }
        }
        self.yd.resize(self.k, Complex32::new(0.0, 0.0));
        let ph0 = -(self.acc_phi - self.acc_slope * kc);
        let dph = -self.acc_slope;
        for (o, &y) in self.yd.iter_mut().zip(yraw.iter()) {
            *o = y;
        }
        super::ofdm::rotate(&mut self.yd, ph0, dph);
        for j in 0..self.cp_k.len() {
            let k = self.cp_k[j];
            let v = self.yd[k] / self.cp_pilot(k);
            self.cp_ref[j] = if self.cp_ref_valid {
                self.cp_ref[j] * 0.85 + v * 0.15
            } else {
                v
            };
        }
        self.cp_ref_valid = true;
    }

    fn time_interp(r: &Run, g: usize, m: i64) -> Complex32 {
        let hv = &r.hv[g * HIST..g * HIST + HIST];
        let ht = &r.ht[g * HIST..g * HIST + HIST];
        let Some(j1) = (0..HIST).find(|&j| ht[j] >= 0 && ht[j] > m) else {
            return r.grid[g];
        };
        if j1 == 0 || ht[j1 - 1] < 0 {
            return hv[j1];
        }
        if j1 >= 2 && j1 + 1 < HIST && ht[j1 - 2] >= 0 && ht[j1 + 1] >= 0 {
            let t = [
                ht[j1 - 2] as f64,
                ht[j1 - 1] as f64,
                ht[j1] as f64,
                ht[j1 + 1] as f64,
            ];
            let mut acc = Complex32::new(0.0, 0.0);
            for a in 0..4 {
                let mut w = 1.0;
                for b in 0..4 {
                    if b != a {
                        w *= (m as f64 - t[b]) / (t[a] - t[b]);
                    }
                }
                acc += hv[j1 - 2 + a] * w as f32;
            }
            return acc;
        }
        let f = (m - ht[j1 - 1]) as f32 / (ht[j1] - ht[j1 - 1]) as f32;
        hv[j1 - 1] + (hv[j1] - hv[j1 - 1]) * f
    }

    /// One symbol: `y` has `total_carriers(mode)` entries; `sym` is its place in the frame (0..203).
    pub fn push_symbol(&mut self, yraw: &[Complex32], sym: usize) {
        if yraw.len() < self.k {
            return;
        }
        self.symbols += 1;
        self.track(yraw, sym);
        let y = std::mem::take(&mut self.yd);
        let sp = sym % 4;
        let now = self.symbols as i64;
        let cps = self.cps;
        let (mut d1, mut d2, mut n1, mut n2) = (0.0f64, 0.0f64, 0u64, 0u64);
        let ce_alpha = self.ce_alpha;
        let topv: Vec<f32> = self
            .runs
            .iter()
            .map(|r| {
                if r.top != 0 {
                    self.cp_pilot(r.top)
                } else {
                    1.0
                }
            })
            .collect();
        for (ri, r) in self.runs.iter_mut().enumerate() {
            let k0 = r.p0 * cps;
            for pos in r.p0..=r.p1 {
                let w = prbs_w(self.mode, SEGMENT_AT_POSITION[pos]);
                let mut i = 3 * sp;
                while i < cps {
                    let k = pos * cps + i;
                    let g = (k - k0) / 3;
                    let v = y[k] / pilot_value(w[i]);
                    if r.raw_n[g] >= 1 {
                        d1 += (v - r.raw1[g]).norm_sqr() as f64;
                        n1 += 1;
                    }
                    if r.raw_n[g] >= 2 {
                        d2 += (v - r.raw2[g]).norm_sqr() as f64;
                        n2 += 1;
                    }
                    r.raw2[g] = r.raw1[g];
                    r.raw1[g] = v;
                    if r.raw_n[g] < 2 {
                        r.raw_n[g] += 1;
                    }
                    if r.cnt[g] == 0 {
                        r.grid[g] = v;
                        r.cnt[g] = 1;
                    } else {
                        r.cnt[g] = (r.cnt[g] + 1).min(1000);
                        let a = ce_alpha.max(1.0 / r.cnt[g] as f64) as f32;
                        r.grid[g] = r.grid[g] + (v - r.grid[g]) * a;
                    }
                    let hv = &mut r.hv[g * HIST..g * HIST + HIST];
                    hv.copy_within(1.., 0);
                    hv[HIST - 1] = r.grid[g];
                    let ht = &mut r.ht[g * HIST..g * HIST + HIST];
                    ht.copy_within(1.., 0);
                    ht[HIST - 1] = now;
                    i += 12;
                }
            }
            if r.top != 0 {
                let v = y[r.top] / topv[ri];
                let gl = (r.carriers - 1) / 3;
                r.grid[gl] = v;
                r.edge.push_back((now, v));
                while r.edge.len() > (2 * TI_DELAY + 4) as usize {
                    r.edge.pop_front();
                }
            }
            if r.filled < 4 {
                r.filled += 1;
            }
            if r.filled < 4 {
                continue;
            }
            let (mut cr, mut ci) = (0.0f64, 0.0f64);
            for gw in r.grid.windows(2) {
                let z = gw[1] * gw[0].conj();
                cr += z.re as f64;
                ci += z.im as f64;
            }
            let m = (cr * cr + ci * ci).sqrt();
            if m > 0.0 {
                cr /= m;
                ci /= m;
            }
            r.lag = if r.lag == (0.0, 0.0) {
                (cr, ci)
            } else {
                (0.85 * r.lag.0 + 0.15 * cr, 0.85 * r.lag.1 + 0.15 * ci)
            };
        }
        // noise and channel speed: E|p - p(-4)|^2 = 2r + q, E|p - p(-8)|^2 = 2r + 4q
        if n1 > 0 {
            let s2old = (0.5 * d1 / n1 as f64 * (16.0 / 9.0)).max(1e-9);
            if n2 == 0 {
                if self.ce_stats < 8 {
                    self.sigma2 = 0.9 * self.sigma2 + 0.1 * s2old;
                }
            } else {
                let d1 = d1 / n1 as f64;
                let d2 = d2 / n2 as f64;
                if self.ce_stats == 0 {
                    self.ce_d1 = d1;
                    self.ce_d2 = d2;
                } else {
                    self.ce_d1 += 0.08 * (d1 - self.ce_d1);
                    self.ce_d2 += 0.08 * (d2 - self.ce_d2);
                }
                self.ce_stats += 1;
                if self.ce_stats >= 8 {
                    let rr = ((4.0 * self.ce_d1 - self.ce_d2) / 6.0).max(1e-12);
                    let q = ((self.ce_d2 - self.ce_d1) / 3.0).max(0.0);
                    let mut best = 1.0;
                    let mut best_e = f64::INFINITY;
                    for i in 1..=20 {
                        let a = i as f64 / 20.0;
                        let e = q * ((1.0 - a) / a).powi(2) + rr * a / (2.0 - a);
                        if e < best_e {
                            best_e = e;
                            best = a;
                        }
                    }
                    self.ce_alpha = best.max(0.1);
                    self.sigma2 = 0.9 * self.sigma2 + 0.1 * (rr * (16.0 / 9.0)).max(1e-9);
                } else {
                    self.sigma2 = 0.9 * self.sigma2 + 0.1 * s2old;
                }
            }
        }
        if self.runs.is_empty() && self.cp_ref_valid {
            let mut acc = 0.0;
            let mut cnt = 0;
            for j in 0..self.cp_k.len().saturating_sub(1) {
                let k = self.cp_k[j];
                acc += (y[k] / self.cp_pilot(k) - self.cp_ref[j]).norm_sqr() as f64;
                cnt += 1;
            }
            acc *= 1.2;
            if cnt > 0 {
                self.sigma2 = 0.9 * self.sigma2 + 0.1 * (acc / cnt as f64 * (16.0 / 9.0)).max(1e-9);
            }
            let (mut pw, mut n) = (0.0, 0);
            let mut k = first_position(self.p.tsb) * cps;
            while k <= self.k_edge {
                pw += y[k].norm_sqr() as f64;
                n += 1;
                k += 5;
            }
            if n > 0 {
                self.snr = 10.0
                    * ((pw / n as f64 - self.sigma2) / self.sigma2)
                        .max(1e-9)
                        .log10();
            }
        }
        if !self.sigma2.is_finite() {
            self.sigma2 = 1e-3;
        }
        self.prev_y.clear();
        self.prev_y.extend_from_slice(&y[..self.k]);
        self.prev_valid = true;
        self.pend.push_back(Pend { y, sym, t: now });
        let up_to = now - TI_DELAY;
        while self.pend.front().is_some_and(|p| p.t <= up_to) {
            if let Some(q) = self.pend.pop_front() {
                self.equalise(&q);
            }
        }
        self.yd.clear();
        self.yd.extend_from_slice(&self.prev_y);
    }

    fn equalise(&mut self, pq: &Pend) {
        let y = &pq.y[..];
        let sym = pq.sym;
        if !self.started && sym == 0 {
            self.started = true;
        }
        let (cps, dps, n) = (self.cps, self.dps, self.n);
        let sp = sym % 4;
        for s in 0..SEGMENTS {
            self.val[s].clear();
            self.nv[s].clear();
        }
        // synchronous segments: channel from the scattered pilots
        let tau0 = self.tau0;
        let mut runs = std::mem::take(&mut self.runs);
        for r in runs.iter_mut() {
            if r.filled < 4 {
                continue;
            }
            let k0 = r.p0 * cps;
            let tau = if r.lag == (0.0, 0.0) {
                tau0
            } else {
                -r.lag.1.atan2(r.lag.0) * n as f64 / (2.0 * PI * 3.0)
            };
            self.gi.clear();
            for g in 0..r.grid.len() {
                self.gi.push(Self::time_interp(r, g, pq.t));
            }
            if r.top != 0 {
                let (mut s, mut c) = (Complex32::new(0.0, 0.0), 0);
                for e in &r.edge {
                    if e.0 >= pq.t - 1 && e.0 <= pq.t + 1 {
                        s += e.1;
                        c += 1;
                    }
                }
                if c > 0 {
                    let gl = (r.carriers - 1) / 3;
                    self.gi[gl] = s / c as f32;
                }
            }
            self.interp.run(&self.gi, 3, r.carriers, n, tau, &mut r.h);
            for pos in r.p0..=r.p1 {
                let s = SEGMENT_AT_POSITION[pos];
                let v = &mut self.val[s];
                let nvv = &mut self.nv[s];
                for &i in &self.data_idx[s][sp] {
                    let k = pos * cps + i;
                    let h = r.h.get(k - k0).copied().unwrap_or(Complex32::new(1.0, 0.0));
                    let g2 = h.norm_sqr().max(1e-9);
                    v.push(y[k] * h.conj() / g2);
                    nvv.push((self.sigma2 / g2 as f64) as f32);
                }
            }
        }
        if !runs.is_empty() {
            let (mut hp, mut hn) = (0.0, 0);
            for r in &runs {
                let mut i = 0;
                while i < r.h.len() {
                    hp += r.h[i].norm_sqr() as f64;
                    hn += 1;
                    i += 7;
                }
            }
            if hn > 0 {
                self.snr = 10.0 * (hp / hn as f64 / self.sigma2).max(1e-9).log10();
            }
        }
        self.runs = runs;
        // differential segments: the phase step against the preceding symbol
        let s2 = self.sigma2 as f32;
        for pos in 0..SEGMENTS {
            let s = SEGMENT_AT_POSITION[pos];
            if self.seg[s].layer.is_none() || !self.seg[s].diff || !self.prev_out_valid {
                continue;
            }
            let v = &mut self.val[s];
            let nvv = &mut self.nv[s];
            for &i in &self.data_idx[s][0] {
                let k = pos * cps + i;
                let u = y[k] * self.prev_out[k].conj();
                let pw = (0.5 * (y[k].norm_sqr() + self.prev_out[k].norm_sqr()) - s2).max(1e-9);
                let mag = u.norm();
                if mag > 1e-12 && mag.is_finite() {
                    v.push(u / mag);
                    nvv.push(2.0 * s2 / pw + s2 * s2 / (pw * pw));
                } else {
                    v.push(Complex32::new(0.0, 0.0));
                    nvv.push(ERASURE);
                }
            }
        }
        self.prev_out.clear();
        self.prev_out.extend_from_slice(y);
        self.prev_out_valid = true;
        // frequency de-interleaving
        for grp in 0..3 {
            let members: Vec<usize> = (0..SEGMENTS)
                .filter(|&s| self.seg[s].layer.is_some() && self.seg[s].group == grp)
                .collect();
            let nm = members.len();
            for &s in &members {
                self.dv[s].clear();
                self.dv[s].resize(dps, Complex32::new(0.0, 0.0));
                self.dn[s].clear();
                self.dn[s].resize(dps, ERASURE);
            }
            for (kk, &s) in members.iter().enumerate() {
                if self.val[s].len() != dps {
                    continue;
                }
                for i in 0..dps {
                    let src = self.rand[i] as usize;
                    let v = self.val[s][src];
                    let nv = self.nv[s][src];
                    let ii = (i + kk) % dps;
                    let (ts, tc) = if grp == 0 {
                        (s, ii)
                    } else {
                        let idx = ii * nm + kk;
                        (members[idx / dps], idx % dps)
                    };
                    self.dv[ts][tc] = v;
                    self.dn[ts][tc] = nv;
                }
            }
        }
        // time de-interleaving into the layers' cells
        let mut first_seg = [0usize; 3];
        for s in (0..SEGMENTS).rev() {
            if let Some(li) = self.seg[s].layer {
                first_seg[li] = s;
            }
        }
        for li in 0..3 {
            if self.used[li] {
                let nc = self.layers[li].nc;
                self.cells[li].clear();
                self.cells[li].resize(nc, Complex32::new(0.0, 0.0));
                self.nn[li].clear();
                self.nn[li].resize(nc, ERASURE);
            }
        }
        for s in 0..SEGMENTS {
            let Some(li) = self.seg[s].layer else {
                continue;
            };
            let local = s - first_seg[li];
            for i in 0..dps {
                let mut v = self.dv[s].get(i).copied().unwrap_or_default();
                let mut x = self.dn[s].get(i).copied().unwrap_or(ERASURE);
                let j = s * dps + i;
                let fv = &mut self.ti_v[j];
                if !fv.is_empty() {
                    let fnn = &mut self.ti_n[j];
                    let pos = &mut self.ti_pos[j];
                    std::mem::swap(&mut fv[*pos], &mut v);
                    std::mem::swap(&mut fnn[*pos], &mut x);
                    *pos += 1;
                    if *pos == fv.len() {
                        *pos = 0;
                    }
                }
                if let Some(c) = self.cells[li].get_mut(local * dps + i) {
                    *c = v;
                    self.nn[li][local * dps + i] = x;
                }
            }
        }
        if self.started {
            for li in 0..3 {
                if self.used[li] {
                    self.layers[li].push_symbol(&self.cells[li], &self.nn[li], sym);
                }
            }
        }
    }

    fn merge_into(&mut self, out: &mut Vec<LayerPacket>) {
        let mut wm = f64::INFINITY;
        let mut any = false;
        for li in 0..3 {
            if !self.used[li] {
                continue;
            }
            any = true;
            let l = &self.layers[li];
            let last = match l.out.back() {
                Some(x) => x.0,
                None => l.packets_out as f64 / l.k.max(1) as f64,
            };
            wm = wm.min(last);
        }
        if !any {
            return;
        }
        let mut max_f: f64 = 0.0;
        for li in 0..3 {
            if let Some(x) = self.layers[li].out.back().filter(|_| self.used[li]) {
                max_f = max_f.max(x.0);
            }
        }
        if max_f - wm > 3.0 {
            wm = max_f - 3.0;
        }
        loop {
            let mut best = None;
            let mut bf = f64::INFINITY;
            for li in 0..3 {
                if !self.used[li] {
                    continue;
                }
                if let Some(f) = self.layers[li].out.front()
                    && f.0 <= wm
                    && f.0 < bf
                {
                    bf = f.0;
                    best = Some(li);
                }
            }
            let Some(b) = best else { break };
            if let Some(x) = self.layers[b].out.pop_front() {
                out.push(x.1);
            }
        }
    }

    /// The packets of all layers decoded since the last call, in the order a model receiver gives them.
    pub fn take_merged(&mut self, out: &mut Vec<LayerPacket>) {
        out.append(&mut self.carry_out);
        self.merge_into(out);
    }
}
