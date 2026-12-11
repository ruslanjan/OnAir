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
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_dvbt::ofdm::GridInterp;
use rusty_air_sdr_mode_dvbt::t2::ofdm::freq_seq;
use rusty_air_sdr_mode_tvcore::bbunpack::{BbHeader, BbUnpacker};
use rusty_air_sdr_mode_tvcore::ts::{TS_PACKET, TsSink};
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

mod apply_l1;
mod data_symbol;
mod find_k_base;
