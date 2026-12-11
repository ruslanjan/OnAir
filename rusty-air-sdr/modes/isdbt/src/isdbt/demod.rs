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
use rusty_air_sdr_core::Complex32;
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

mod configure;
mod equalise;
