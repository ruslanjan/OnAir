// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The back end: from equalised cells to messages. Reads the FAC of every transmission frame, the SDC of every super frame, and decodes the MSC
//! (time deinterleaver, multilevel decoder, descrambler) into the logical frames of the streams. The OFDM front end hands it one transmission
//! frame of cells at a time.
use crate::defs::*;
use crate::fec::{MlcCode, MlcParams, interleave_perm, scramble};
use num_complex::Complex32;
use rusty_air_sdr_drm::fac::{FacInfo, FacService, fac_parse};
use rusty_air_sdr_drm::sdc::{SdcInfo, sdc_check_bits, sdc_parse};
use std::collections::VecDeque;
use std::sync::Arc;

/// Equalised cells of one transmission frame: value = received / channel estimate, weight = |H|^2 / noise power.
#[derive(Clone, Default)]
pub struct CellGrid {
    pub ns: usize,
    pub kmin: i32,
    pub kmax: i32,
    pub z: Vec<Complex32>,
    pub w: Vec<f32>,
}

impl CellGrid {
    pub fn width(&self) -> usize {
        (self.kmax - self.kmin + 1).max(0) as usize
    }
    pub fn resize(&mut self, ns: usize, kmin: i32, kmax: i32) {
        self.ns = ns;
        self.kmin = kmin;
        self.kmax = kmax;
        let n = ns * self.width();
        self.z.clear();
        self.z.resize(n, Complex32::default());
        self.w.clear();
        self.w.resize(n, 0.0);
    }
    fn idx(&self, s: usize, k: i32) -> Option<usize> {
        (s < self.ns && k >= self.kmin && k <= self.kmax)
            .then(|| s * self.width() + (k - self.kmin) as usize)
    }
    pub fn at(&self, s: usize, k: i32) -> (Complex32, f32) {
        self.idx(s, k)
            .map(|i| (self.z[i], self.w[i]))
            .unwrap_or_default()
    }
}

/// The data of one stream for 400 ms (mode E 100 ms): part A then part B.
#[derive(Clone, Debug)]
pub struct LogicalFrame {
    pub stream: usize,
    pub len_a: usize,
    pub data: Vec<u8>,
    /// Multiplex frames decoded so far.
    pub index: u64,
    /// Frames were lost since the previous logical frame.
    pub after_gap: bool,
    /// Position of the multiplex frame in its super frame (mode E: an audio super frame starts at the even ones).
    pub position: usize,
}

/// Cells of a block are not decoded when their mean weight is below this share of the blocks that decode (a deep fade).
const FADE_REL: f64 = 0.03;
const FADE_MAX_WEIGHT: f64 = 2.0;

struct MuxFrame {
    z: Vec<Complex32>,
    w: Vec<f32>,
}

#[derive(Default)]
pub struct Backend {
    mode: Option<usize>,
    occ: i32,
    layout: Option<Arc<Layout>>,
    fac_valid: bool,
    sdc_seen: bool,
    pub hierarchical: bool,
    fac: FacInfo,
    fac_svc: [FacService; 4],
    fac_seen: [bool; 4],
    sdc: SdcInfo,
    pos: Option<usize>,
    pend_pos: Option<usize>,
    pend_fac: Option<FacInfo>,
    announced: i32,
    fac_code: Option<MlcCode>,
    sdc_code: Option<MlcCode>,
    sdc_code_mode: i32,
    msc_code: Option<MlcCode>,
    msc_key: i64,
    w_ref_fac: f64,
    w_ref_sdc: f64,
    w_ref_mux: f64,
    sdc_prev: Option<(Vec<Complex32>, Vec<f32>, u32)>,
    sf_z: Vec<Complex32>,
    sf_w: Vec<f32>,
    sdc_z: Vec<Complex32>,
    sdc_w: Vec<f32>,
    msc_filled: usize,
    frames_in_sf: usize,
    mux_done: usize,
    sf_valid: bool,
    msc_qam: i32,
    hist: VecDeque<MuxFrame>,
    mux_index: u64,
    stream_a: [usize; 4],
    stream_b: [usize; 4],
    n_streams: usize,
    depth: usize,
    gap: bool,
    pub fac_ok: u64,
    pub fac_bad: u64,
    pub fac_rejected: u64,
    pub sdc_ok: u64,
    pub sdc_bad: u64,
    pub msc_ok: u64,
    pub msc_bad: u64,
    /// Events for the log.
    pub log: Vec<String>,
    /// Equalised cells of the last blocks (for a constellation view).
    pub msc_const: Vec<Complex32>,
}

fn fade(mean_w: f64, r: f64) -> bool {
    r > 0.0 && mean_w < FADE_REL * r && mean_w < FADE_MAX_WEIGHT
}

fn learn(r: &mut f64, mean_w: f64) {
    *r = if *r > 0.0 {
        *r + (mean_w - *r) * 0.1
    } else {
        mean_w
    };
}

fn same_config(a: &FacInfo, b: &FacInfo) -> bool {
    a.occupancy == b.occupancy
        && a.interleaver == b.interleaver
        && a.msc_mode == b.msc_mode
        && a.sdc_mode == b.sdc_mode
        && a.num_services_code == b.num_services_code
}

impl Backend {
    fn decode_mux(&mut self, tx_pos: usize, out: &mut Vec<LogicalFrame>) {
        let (Some(mode), Some(l)) = (self.mode, self.layout.clone()) else {
            return;
        };
        let Some(code) = &self.msc_code else { return };
        if self.hist.len() < self.depth {
            return;
        }
        let m = l.n_mux;
        let pi = interleave_perm(m, 5);
        let mut z = vec![Complex32::default(); m];
        let mut w = vec![0f32; m];
        let mut wsum = 0.0f64;
        for i in 0..m {
            let f = &self.hist[if self.depth > 1 { i % self.depth } else { 0 }];
            z[pi[i]] = f.z[i];
            w[pi[i]] = f.w[i];
            wsum += f.w[i] as f64;
        }
        let mp = mode_params(mode);
        if fade(wsum / m as f64, self.w_ref_mux) {
            self.msc_bad += 1;
            self.mux_index += 1;
            self.gap = true;
            return;
        }
        learn(&mut self.w_ref_mux, wsum / m as f64);
        let mut u = code.decode(&z, &w, 4);
        scramble(&mut u);
        self.msc_const = z.iter().take(1024).copied().collect();
        let nb = u.len() / 8;
        let mut by = vec![0u8; nb];
        for i in 0..nb * 8 {
            by[i / 8] |= u[i] << (7 - i % 8);
        }
        let (mut off_a, mut off_b) = (
            0usize,
            self.stream_a[..self.n_streams].iter().sum::<usize>(),
        );
        self.msc_ok += 1;
        for i in 0..self.n_streams {
            let (la, lb) = (self.stream_a[i], self.stream_b[i]);
            if off_a + la > nb || off_b + lb > nb {
                break;
            }
            let mut data = by[off_a..off_a + la].to_vec();
            data.extend_from_slice(&by[off_b..off_b + lb]);
            off_a += la;
            off_b += lb;
            let fr = mp.frames as i64;
            out.push(LogicalFrame {
                stream: i,
                len_a: la,
                data,
                index: self.mux_index,
                after_gap: self.gap,
                position: (tx_pos as i64 - (self.depth as i64 - 1)).rem_euclid(fr) as usize,
            });
        }
        self.mux_index += 1;
        self.gap = false;
    }

    /// The next transmission frame, in order. Logical frames that complete go to `out`.
    pub fn frame(&mut self, g: &CellGrid, out: &mut Vec<LogicalFrame>) {
        let Some(mode) = self.mode else { return };
        let mp = mode_params(mode);
        let before = self.pos;
        let ok_before = self.fac_ok;
        self.decode_fac(g);
        let mut position = self.pos;
        if self.fac_ok != ok_before {
            let idn = self.fac.identity;
            let p = if mode == MODE_E {
                idn as usize
            } else {
                match idn {
                    1 => 1,
                    2 => 2,
                    _ => 0,
                }
            };
            if before.is_some_and(|b| b != p) {
                if self.pend_pos == Some(p) {
                    if self.sf_valid {
                        self.drop_data();
                    }
                    position = Some(p);
                    self.pend_pos = None;
                } else {
                    self.pend_pos = Some((p + 1) % mp.frames);
                    self.fac_rejected += 1;
                }
            } else {
                position = Some(p);
                self.pend_pos = None;
            }
        } else if let Some(pp) = self.pend_pos {
            self.pend_pos = Some((pp + 1) % mp.frames);
        }
        let Some(q) = position else {
            self.pos = None;
            return;
        };
        self.pos = Some((q + 1) % mp.frames);
        let Some(l) = self.layout.clone() else { return };
        if g.kmin != l.kmin || g.kmax != l.kmax {
            return;
        }
        if q == 0 {
            self.sf_z = vec![Complex32::default(); l.n_sfa];
            self.sf_w = vec![0.0; l.n_sfa];
            self.sdc_z.clear();
            self.sdc_w.clear();
            for &(s, k) in &l.sdc_cells {
                let (z, w) = g.at(s, k);
                self.sdc_z.push(z);
                self.sdc_w.push(w);
            }
            self.msc_filled = 0;
            self.frames_in_sf = 0;
            self.mux_done = 0;
            self.sf_valid = true;
            self.decode_sdc();
        }
        if !self.sf_valid || q != self.frames_in_sf {
            self.sf_valid = false;
            return;
        }
        let i0 = l.msc_cells.partition_point(|c| c.0 < q * mp.ns);
        let i1 = l.msc_cells.partition_point(|c| c.0 < (q + 1) * mp.ns);
        if i0 != self.msc_filled {
            self.sf_valid = false;
            return;
        }
        for i in i0..i1 {
            let (s, k) = l.msc_cells[i];
            let (z, w) = g.at(s - q * mp.ns, k);
            self.sf_z[i] = z;
            self.sf_w[i] = w;
        }
        self.msc_filled = i1;
        self.frames_in_sf += 1;
        if self.msc_code.is_some() {
            while self.mux_done < mp.frames && (self.mux_done + 1) * l.n_mux <= self.msc_filled {
                let f = self.mux_done;
                self.mux_done += 1;
                let m = MuxFrame {
                    z: self.sf_z[f * l.n_mux..(f + 1) * l.n_mux].to_vec(),
                    w: self.sf_w[f * l.n_mux..(f + 1) * l.n_mux].to_vec(),
                };
                self.hist.push_back(m);
                while self.hist.len() > self.depth {
                    self.hist.pop_front();
                }
                self.decode_mux(f, out);
                if self.msc_code.is_none() {
                    break;
                }
            }
        }
        if q == mp.frames - 1 {
            if self.msc_code.is_none() {
                self.msc_bad += 1;
            }
            self.sf_valid = false;
        }
    }
}

mod build_msc_code;
