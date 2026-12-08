// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The back end: from equalised cells to messages. Reads the FAC of every transmission frame, the SDC of every super frame, and decodes the MSC
//! (time deinterleaver, multilevel decoder, descrambler) into the logical frames of the streams. The OFDM front end hands it one transmission
//! frame of cells at a time.

use crate::defs::*;
use crate::fec::{MlcCode, MlcParams, interleave_perm, scramble};
use num_complex::Complex32;
use onair_drm::fac::{FacInfo, FacService, fac_parse};
use onair_drm::sdc::{SdcInfo, sdc_check_bits, sdc_parse};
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
    pub fn new() -> Self {
        Backend {
            occ: -1,
            sdc_code_mode: -1,
            msc_key: -1,
            depth: 1,
            gap: true,
            ..Default::default()
        }
    }

    fn drop_data(&mut self) {
        self.sf_valid = false;
        self.msc_filled = 0;
        self.frames_in_sf = 0;
        self.hist.clear();
        self.gap = true;
    }

    /// Forget the signal; the counters keep counting.
    pub fn reset(&mut self) {
        let keep = (
            self.fac_ok,
            self.fac_bad,
            self.fac_rejected,
            self.sdc_ok,
            self.sdc_bad,
            self.msc_ok,
            self.msc_bad,
        );
        *self = Backend::new();
        (
            self.fac_ok,
            self.fac_bad,
            self.fac_rejected,
            self.sdc_ok,
            self.sdc_bad,
            self.msc_ok,
            self.msc_bad,
        ) = keep;
    }

    pub fn set_mode(&mut self, mode: usize) {
        if self.mode == Some(mode) {
            return;
        }
        self.reset();
        self.mode = Some(mode);
        if mode == MODE_E {
            self.occ = 0;
            self.layout = layout(MODE_E, 0);
        }
    }

    pub fn mode(&self) -> Option<usize> {
        self.mode
    }
    pub fn layout(&self) -> Option<Arc<Layout>> {
        self.layout.clone()
    }
    pub fn fac(&self) -> Option<&FacInfo> {
        self.fac_valid.then_some(&self.fac)
    }
    pub fn fac_service(&self, short_id: usize) -> Option<&FacService> {
        self.fac_seen[short_id & 3].then_some(&self.fac_svc[short_id & 3])
    }
    pub fn sdc(&self) -> &SdcInfo {
        &self.sdc
    }
    pub fn sdc_valid(&self) -> bool {
        self.sdc_seen
    }
    pub fn msc_qam(&self) -> i32 {
        self.msc_qam
    }
    pub fn msc_ready(&self) -> bool {
        self.msc_code.is_some()
    }

    /// Frames were missed.
    pub fn frame_lost(&mut self) {
        self.drop_data();
        self.pos = None;
    }

    fn decode_fac(&mut self, g: &CellGrid) {
        let Some(mode) = self.mode else { return };
        let e = mode == MODE_E;
        let cells = fac_cells(mode);
        if self.fac_code.is_none() {
            // clause 7.5.2: 4-QAM, rate 0.6 (mode E 0.25)
            let p = MlcParams {
                levels: 1,
                n2: cells.len(),
                fac: true,
                rx_b: [if e { 1 } else { 3 }; 3],
                ry_b: [if e { 4 } else { 5 }; 3],
                ..Default::default()
            };
            self.fac_code = MlcCode::new(p);
        }
        let Some(code) = &self.fac_code else { return };
        let mut z = Vec::with_capacity(cells.len());
        let mut w = Vec::with_capacity(cells.len());
        let mut wsum = 0.0f64;
        for c in cells {
            if c[1] < g.kmin || c[1] > g.kmax || c[0] as usize >= g.ns {
                self.fac_bad += 1;
                return;
            }
            let (zz, ww) = g.at(c[0] as usize, c[1]);
            z.push(zz);
            w.push(ww);
            wsum += ww as f64;
        }
        let mean_w = wsum / cells.len() as f64;
        if self.fac_valid && fade(mean_w, self.w_ref_fac) {
            self.fac_bad += 1;
            return;
        }
        let mut u = code.decode(&z, &w, 1);
        scramble(&mut u);
        let f = match fac_parse(&u, e) {
            Some(f) if occupancy_valid(mode, f.occupancy) => f,
            _ => {
                self.fac_bad += 1;
                return;
            }
        };
        learn(&mut self.w_ref_fac, mean_w);
        let first = !self.fac_valid;
        let changed = self.fac_valid && !same_config(&f, &self.fac);
        if self.announced > 0 {
            self.announced -= 1;
        }
        if !changed {
            self.pend_fac = None;
        } else if self.announced == 0 && !self.pend_fac.as_ref().is_some_and(|p| same_config(&f, p))
        {
            // a new configuration is taken when the next block confirms it
            self.pend_fac = Some(f);
            self.fac_rejected += 1;
            return;
        }
        self.pend_fac = None;
        self.fac_ok += 1;
        if f.reconfig != 0 {
            self.announced = 12;
        }
        let msc_changed = changed
            && (f.occupancy != self.fac.occupancy
                || f.interleaver != self.fac.interleaver
                || f.msc_mode != self.fac.msc_mode);
        self.fac = f;
        self.fac_valid = true;
        for s in &f.svc[..(f.n_svc.clamp(0, 2) as usize)] {
            let id = (s.short_id & 3) as usize;
            self.fac_svc[id] = *s;
            self.fac_seen[id] = true;
        }
        if first {
            self.log.push(format!(
                "FAC read: mode {}, {}, {} interleaving, MSC {}",
                mode_params(mode).name,
                String::from_utf8_lossy(onair_drm::names::occupancy_name(e, f.occupancy)),
                if f.interleaver != 0 { "short" } else { "long" },
                String::from_utf8_lossy(onair_drm::names::msc_mode_name(e, f.msc_mode))
            ));
        }
        if changed {
            self.log
                .push("the channel parameters changed (reconfiguration)".into());
        }
        if first || msc_changed {
            if self.occ != f.occupancy {
                self.occ = f.occupancy;
                self.layout = layout(mode, self.occ);
            }
            if msc_changed {
                self.sdc_seen = false;
                self.msc_code = None;
                self.msc_key = -1;
            }
            self.drop_data();
        }
    }

    fn build_msc_code(&mut self) {
        let (Some(mode), Some(l)) = (self.mode, self.layout.clone()) else {
            return;
        };
        if !self.fac_valid || self.sdc.mux.present == 0 {
            self.msc_code = None;
            return;
        }
        let mx = self.sdc.mux;
        let bits = match (self.fac.msc_mode, mode == MODE_E) {
            (0, true) => 4,
            (0, false) => 6,
            (3, true) => 2,
            (3, false) => 4,
            _ => 0,
        };
        self.hierarchical = bits == 0;
        if bits == 0 {
            self.msc_code = None;
            self.msc_key = -1;
            return;
        }
        let ns = mx.n_streams.clamp(0, 4) as usize;
        let x: usize = mx.stream[..ns]
            .iter()
            .map(|s| s.len_a.max(0) as usize)
            .sum();
        let y: usize = mx.stream[..ns]
            .iter()
            .map(|s| s.len_b.max(0) as usize)
            .sum();
        let mut key = (((((mode as i64 * 8 + self.occ as i64) * 4 + mx.prot_a as i64) * 4
            + mx.prot_b as i64)
            * 2
            + self.fac.interleaver as i64)
            * 64
            + bits as i64 * 4)
            + ns as i64;
        for s in &mx.stream[..ns] {
            key = key
                .wrapping_mul(31)
                .wrapping_add(s.len_a as i64 * 7 + s.len_b as i64);
        }
        if key == self.msc_key && self.msc_code.is_some() {
            return;
        }
        self.msc_key = key;
        self.msc_code = None;
        self.hist.clear();
        self.n_streams = ns;
        for i in 0..4 {
            self.stream_a[i] = mx.stream[i].len_a.max(0) as usize;
            self.stream_b[i] = mx.stream[i].len_b.max(0) as usize;
        }
        let levels = msc_prot_levels(mode, bits);
        if mx.prot_b >= levels || (x > 0 && mx.prot_a >= levels) {
            self.log.push(format!("the SDC names MSC protection levels {} and {} that this constellation does not have", mx.prot_a, mx.prot_b));
            return;
        }
        let mut p = MlcParams {
            levels: (bits / 2) as usize,
            ..Default::default()
        };
        for lv in 0..p.levels {
            let b = msc_rate(mode, bits, mx.prot_b, lv);
            p.rx_b[lv] = b.rx;
            p.ry_b[lv] = b.ry;
            let a = msc_rate(mode, bits, if x > 0 { mx.prot_a } else { mx.prot_b }, lv);
            p.rx_a[lv] = a.rx;
            p.ry_a[lv] = a.ry;
        }
        if x > 0 {
            let lcm = msc_ry_lcm(mode, bits, mx.prot_a);
            let den: i32 = (0..p.levels)
                .map(|lv| 2 * p.rx_a[lv] * (lcm / p.ry_a[lv]))
                .sum();
            if den <= 0 {
                return;
            }
            p.n1 = (lcm * ((8 * x as i32 + den - 1) / den)) as usize;
        }
        if p.n1 + 20 > l.n_mux {
            self.log
                .push("the multiplex leaves too few cells for part B".into());
            return;
        }
        p.n2 = l.n_mux - p.n1;
        let Some(code) = MlcCode::new(p) else { return };
        if code.info_bits() < 8 * (x + y) {
            self.log
                .push("the multiplex description does not fit the multiplex frame".into());
            return;
        }
        self.msc_code = Some(code);
        self.msc_qam = 1 << bits;
        self.depth = if self.fac.interleaver == 0 {
            mode_params(mode).depth
        } else {
            1
        };
        self.log.push(format!("multiplex: {ns} stream(s), {x} bytes in part A and {y} in part B, {}-QAM, protection {}/{}", 1 << bits, mx.prot_a, mx.prot_b));
    }

    fn decode_sdc(&mut self) {
        let (Some(mode), Some(l)) = (self.mode, self.layout.clone()) else {
            return;
        };
        if !self.fac_valid {
            return;
        }
        let sm = self.fac.sdc_mode;
        if self.sdc_code.is_none() || self.sdc_code_mode != sm {
            let mut s = MlcParams {
                n2: l.n_sdc,
                ..Default::default()
            };
            if mode == MODE_E {
                s.ry_b[0] = if sm == 0 { 2 } else { 4 };
            } else if sm == 0 {
                s.levels = 2;
                s.ry_b = [3, 3, 2];
                s.rx_b = [1, 2, 1];
            }
            self.sdc_code = MlcCode::new(s);
            self.sdc_code_mode = sm;
        }
        let Some(code) = &self.sdc_code else { return };
        let mean_w = if self.sdc_w.is_empty() {
            0.0
        } else {
            self.sdc_w.iter().map(|&v| v as f64).sum::<f64>() / self.sdc_w.len() as f64
        };
        if fade(mean_w, self.w_ref_sdc) {
            self.sdc_bad += 1;
            return;
        }
        let f = sdc_data_bytes(mode, self.occ, sm);
        let mut u = code.decode(&self.sdc_z, &self.sdc_w, 2);
        scramble(&mut u);
        let mut good = f >= 4 && sdc_check_bits(&u, f).1;
        if !good && f >= 4 {
            // the SDC usually repeats unchanged: add the cells of the failed block to those of the earlier blocks
            if let Some((pz, pw, _)) = &self.sdc_prev
                && pz.len() == self.sdc_z.len()
            {
                let (mut z, mut w) = (Vec::with_capacity(pz.len()), Vec::with_capacity(pz.len()));
                for i in 0..pz.len() {
                    let (wa, wb) = (self.sdc_w[i], pw[i]);
                    let ws = wa + wb;
                    z.push(if ws > 0.0 {
                        (self.sdc_z[i] * wa + pz[i] * wb) / ws
                    } else {
                        self.sdc_z[i]
                    });
                    w.push(ws);
                }
                let mut u2 = code.decode(&z, &w, 2);
                scramble(&mut u2);
                if sdc_check_bits(&u2, f).1 {
                    good = true;
                    u = u2;
                }
            }
        }
        if !good {
            let restart = match &self.sdc_prev {
                Some((pz, _, n)) => pz.len() != self.sdc_z.len() || *n >= 3,
                None => true,
            };
            if restart {
                self.sdc_prev = Some((self.sdc_z.clone(), self.sdc_w.clone(), 1));
            } else if let Some((pz, pw, n)) = &mut self.sdc_prev {
                for i in 0..pz.len() {
                    let (wa, wb) = (self.sdc_w[i], pw[i]);
                    let ws = wa + wb;
                    if ws > 0.0 {
                        pz[i] = (self.sdc_z[i] * wa + pz[i] * wb) / ws;
                    }
                    pw[i] = ws;
                }
                *n += 1;
            }
            self.sdc_bad += 1;
            return;
        }
        self.sdc_prev = Some((self.sdc_z.clone(), self.sdc_w.clone(), 1));
        self.sdc_ok += 1;
        learn(&mut self.w_ref_sdc, mean_w);
        let mut field = vec![0u8; f];
        for i in 0..f * 8 {
            field[i / 8] |= u[4 + i] << (7 - i % 8);
        }
        let first = !self.sdc_seen;
        self.sdc_seen = true;
        let mut other = [0u8; 32];
        sdc_parse(&field, &mut self.sdc, &mut other);
        if first {
            self.log
                .push(format!("SDC read: {} data entities", self.sdc.entities));
        }
        self.build_msc_code();
    }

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
