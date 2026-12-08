// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The receiver of the links (port of core/src/xband/xband_rx.cpp): one receiver, one profile per mode.
//! The demodulator, then the phase and pairing ambiguities settled by the sync word (the buffered symbols
//! are searched under every hypothesis; a hypothesis is kept only when a frame decodes from it), the K = 7
//! Viterbi or none, NRZ-M, the CADU layer and the instrument decoders. DMSP, Oceansat-2 and Kanopus-V have
//! their own framing. `push_cadu` takes decoded CADUs (a .cadu file) without the demodulator.
//!
//! Output: a decode when a spacecraft / virtual channel is first seen and when the sync is found, tables
//! of the link, the virtual channels and the APIDs, the channel pictures and products, the constellation.

use crate::cadu::{ASM, Cadu, parse_header};
use crate::ccsds::{ConvEncoder, Deframer, Viterbi};
use crate::demod::Demod;
use crate::instr::{DMSP_SYNC, Instruments, OCM_FRAME, OCM_SYNC, PMSS_FRAME};
use crate::link::{Fec, Link, Mod, Profile};
use crate::products::make_products;
use crate::signal::kanopus_tables;
use crate::util::sat8;
use onair_core::{Complex32, Decode, ImageOut, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use std::collections::BTreeSet;

const KAN_BITS: usize = 3072 * 8;
const IMAGE_WIDTH: usize = 1600;

#[inline]
fn xform(t: usize, a: f32, b: f32) -> (f32, f32) {
    let b = if t & 4 != 0 { -b } else { b };
    match t & 3 {
        0 => (a, b),
        1 => (-b, a),
        2 => (-a, -b),
        _ => (b, -a),
    }
}

/// The 64 code bits of the sync word through the CCSDS encoder (G2 inverted), NRZ-M before it or not.
fn encoded_asm(nrz1: bool, nrz: bool) -> u64 {
    let mut e = ConvEncoder::new(true);
    let mut v = 0u64;
    let mut nz = nrz1 as u8;
    for i in (0..32).rev() {
        let mut b = (ASM >> i & 1) as u8;
        if nrz {
            nz ^= b;
            b = nz;
        }
        let (a, c) = e.push(b);
        v = v << 2 | (a as u64) << 1 | c as u64;
    }
    v
}

struct Stats {
    state: u8,
    blocks_ok: u64,
    blocks_bad: u64,
    asm_hits: u64,
    rs_corrected: u64,
    vcid_frames: [u64; 64],
    scid: Option<u32>,
    vcid: Option<u32>,
    phase: String,
    level_db: f32,
    frame_lock: bool,
}

impl Default for Stats {
    fn default() -> Self {
        Stats {
            state: 0,
            blocks_ok: 0,
            blocks_bad: 0,
            asm_hits: 0,
            rs_corrected: 0,
            vcid_frames: [0; 64],
            scid: None,
            vcid: None,
            phase: String::new(),
            level_db: -200.0,
            frame_lock: false,
        }
    }
}

struct Kanopus {
    bits: Vec<u8>,
    w: usize,
    skip: usize,
    bad: u32,
    locked: bool,
    prev: Option<(u8, u8)>,
    frm: Vec<u8>,
    left: usize,
    sr: [u8; 16],
    sync: bool,
    skip_bytes: usize,
}

impl Kanopus {
    fn new() -> Self {
        Kanopus {
            bits: vec![0; KAN_BITS],
            w: 0,
            skip: 0,
            bad: 0,
            locked: false,
            prev: None,
            frm: Vec::with_capacity(PMSS_FRAME),
            left: 0,
            sr: [0; 16],
            sync: false,
            skip_bytes: 0,
        }
    }
    #[inline]
    fn bit(&self, i: usize) -> u8 {
        self.bits[(self.w + i) % KAN_BITS]
    }
}

pub struct XbandRx {
    p: Profile,
    l: Link,
    id: ModeId,
    rate: f64,
    dem: Demod,
    cadu: Cadu,
    cadu_plain: Option<Cadu>,
    pub inst: Instruments,
    st: Stats,
    // the ambiguity search
    sym_i: Vec<f32>,
    sym_q: Vec<f32>,
    locked: bool,
    hyp_t: usize,
    hyp_al: usize,
    frame_syms: usize,
    since_search: usize,
    // the locked path
    pending: Option<f32>,
    align_done: bool,
    prev_i: u8,
    prev_q: u8,
    nrz_prev: u8,
    vit: Viterbi,
    def: Deframer,
    os_def: [Deframer; 2],
    os_prev: [u8; 2],
    kan: Kanopus,
    tmp: Vec<u8>,
    // time in input samples
    n_in: u64,
    last_frame_n: u64,
    next_pub: u64,
    next_img: u64,
    seen: BTreeSet<(u32, u32)>,
    decodes: Vec<Decode>,
    syms: Vec<(f32, f32)>,
}

impl XbandRx {
    pub fn new(p: Profile) -> Self {
        Self::with_rate(p, p.link().sample_rate)
    }

    pub fn with_rate(p: Profile, rate: f64) -> Self {
        let l = *p.link();
        let rate = if rate.is_finite() && rate > l.symbol_rate {
            rate
        } else {
            l.sample_rate
        };
        let frame_syms = if l.cadu > 0 {
            let bits = l.cadu * 8;
            match (l.fec, l.md) {
                (Fec::Conv, Mod::Bpsk) => bits * 2,
                (Fec::Conv, _) => bits,
                (_, Mod::Bpsk) => bits,
                _ => bits / 2,
            }
        } else {
            0
        };
        let def = match p {
            Profile::Dmsp => Deframer::new(DMSP_SYNC, 13, 150, 0, 5, true),
            _ if l.cadu > 0 => Deframer::new(ASM as u64, 32, l.cadu * 8, 3, 10, true),
            _ => Deframer::new(ASM as u64, 32, 64, 3, 10, true),
        };
        let mk_os = || {
            let mut d = Deframer::new(OCM_SYNC, 34, OCM_FRAME * 8, 2, 6, false);
            d.set_confirm(true);
            d
        };
        XbandRx {
            p,
            l,
            id: ModeId(l.id),
            rate,
            dem: Demod::new(rate, l.symbol_rate, l.md, l.alpha),
            cadu: Cadu::new(&l),
            cadu_plain: (p == Profile::ProbaS).then(|| Cadu::without_randomiser(&l)),
            inst: Instruments::new(p),
            st: Stats::default(),
            sym_i: Vec::new(),
            sym_q: Vec::new(),
            locked: false,
            hyp_t: 0,
            hyp_al: 0,
            frame_syms,
            since_search: 0,
            pending: None,
            align_done: false,
            prev_i: 0,
            prev_q: 0,
            nrz_prev: 0,
            vit: Viterbi::new(),
            def,
            os_def: [mk_os(), mk_os()],
            os_prev: [0; 2],
            kan: Kanopus::new(),
            tmp: Vec::new(),
            n_in: 0,
            last_frame_n: 0,
            next_pub: 0,
            next_img: 0,
            seen: BTreeSet::new(),
            decodes: Vec::new(),
            syms: Vec::new(),
        }
    }

    pub fn profile(&self) -> Profile {
        self.p
    }
    pub fn frames_ok(&self) -> u64 {
        self.st.blocks_ok
    }
    pub fn frames_bad(&self) -> u64 {
        self.st.blocks_bad
    }
    pub fn rs_corrected(&self) -> u64 {
        self.st.rs_corrected
    }
    pub fn lock_phase(&self) -> &str {
        &self.st.phase
    }
    pub fn cfo(&self) -> f64 {
        self.dem.current_cfo()
    }

    fn reset_state(&mut self) {
        self.dem.reset();
        self.locked = false;
        self.sym_i.clear();
        self.sym_q.clear();
        self.since_search = 0;
        self.def.reset();
        for d in &mut self.os_def {
            d.reset();
        }
        self.vit.reset();
        self.pending = None;
        self.prev_i = 0;
        self.prev_q = 0;
        self.nrz_prev = 0;
        self.kan = Kanopus::new();
        self.last_frame_n = self.n_in;
        self.st.state = 0;
        self.st.frame_lock = false;
        self.inst.reset();
    }

    // ---- bits after the (optional) convolutional decoder ----
    #[inline]
    fn out_bit(&mut self, mut b: u8) {
        if self.l.nrzm {
            let d = b ^ self.nrz_prev;
            self.nrz_prev = b;
            b = d;
        }
        if let Some(f) = self.def.push(b) {
            self.tmp.clear();
            self.tmp.extend_from_slice(f);
            self.frame();
        }
    }

    fn vit_push(&mut self, a: f32, b: f32) {
        // G2 is inverted on the link; the Viterbi expects it not inverted
        self.vit.push(sat8(a * 40.0) as i32, sat8(-b * 40.0) as i32);
        if self.vit.out().len() >= 256 {
            let o = std::mem::take(self.vit.out());
            for &x in &o {
                self.out_bit(x);
            }
            let mut o = o;
            o.clear();
            *self.vit.out() = o;
        }
    }

    fn serial_coded(&mut self, v: f32) {
        if self.hyp_al == 1 && !self.align_done {
            self.align_done = true;
            return;
        }
        match self.pending.take() {
            None => self.pending = Some(v),
            Some(a) => self.vit_push(a, v),
        }
    }

    /// One symbol under the locked hypothesis.
    fn path_symbol(&mut self, i: f32, q: f32) {
        let (t, l) = (self.hyp_t, self.l);
        if l.md == Mod::Oqpsk {
            let a0 = if t & 1 != 0 { -i } else { i };
            let b0 = if t & 2 != 0 { -q } else { q };
            if l.fec == Fec::Conv {
                self.serial_coded(a0);
                self.serial_coded(b0);
            } else {
                let (mut bi, mut bq) = ((a0 > 0.0) as u8, (b0 > 0.0) as u8);
                if l.rail_diff {
                    let (di, dq) = (bi ^ self.prev_i, bq ^ self.prev_q);
                    self.prev_i = bi;
                    self.prev_q = bq;
                    bi = di;
                    bq = dq;
                }
                self.out_bit(bi);
                self.out_bit(bq);
            }
            return;
        }
        if l.fec == Fec::Conv {
            if l.md == Mod::Bpsk {
                if self.hyp_al == 1 && self.pending.is_none() && !self.align_done {
                    self.align_done = true;
                    return;
                }
                match self.pending.take() {
                    None => self.pending = Some(i),
                    Some(p) => {
                        let (mut a, mut b) = (p, i);
                        if t & 1 != 0 {
                            a = -a;
                            b = -b;
                        }
                        if t & 2 != 0 {
                            std::mem::swap(&mut a, &mut b);
                        }
                        self.vit_push(a, b);
                    }
                }
                return;
            }
            let (ta, tb) = xform(t, i, q);
            if self.hyp_al == 0 {
                self.vit_push(ta, tb);
                return;
            }
            if let Some(p) = self.pending {
                self.vit_push(p, ta);
            }
            self.pending = Some(tb);
            return;
        }
        // uncoded
        if l.md == Mod::Bpsk {
            self.out_bit((i > 0.0) as u8);
            return;
        }
        let (ta, tb) = xform(t, i, q);
        let (mut bi, mut bq) = ((ta > 0.0) as u8, (tb > 0.0) as u8);
        if l.rail_diff {
            let (di, dq) = (bi ^ self.prev_i, bq ^ self.prev_q);
            self.prev_i = bi;
            self.prev_q = bq;
            bi = di;
            bq = dq;
        }
        self.out_bit(bi);
        self.out_bit(bq);
    }

    fn symbol(&mut self, i: f32, q: f32) {
        if self.l.cadu == 0 {
            self.special(i, q);
            return;
        }
        if self.locked {
            self.path_symbol(i, q);
            return;
        }
        self.sym_i.push(i);
        self.sym_q.push(q);
        let fs = self.frame_syms;
        let cap = fs * 3 + 800;
        // trim in steps of a frame
        if self.sym_i.len() > cap + fs.max(1000) {
            let cut = self.sym_i.len() - cap;
            self.sym_i.drain(..cut);
            self.sym_q.drain(..cut);
        }
        self.since_search += 1;
        if self.since_search >= fs.max(1000) && self.sym_i.len() >= fs * 2 + 800 {
            self.since_search = 0;
            self.search();
        }
    }

    fn search(&mut self) {
        let l = self.l;
        let np = self.sym_i.len();
        let n_t = if l.md == Mod::Qpsk { 8 } else { 4 };
        let n_al = if l.fec == Fec::Conv { 2 } else { 1 };
        let si = std::mem::take(&mut self.sym_i);
        let sq = std::mem::take(&mut self.sym_q);
        let mut found = None;
        'hyp: for t in 0..n_t {
            for al in 0..n_al {
                if l.fec == Fec::Conv {
                    // the encoded sync word, in code bits; the first 6 pairs depend on the bits before it
                    let pat0 = encoded_asm(false, l.nrzm);
                    let pat1 = encoded_asm(true, true);
                    let mask = (1u64 << 52) - 1;
                    let mut w = 0u64;
                    let mut seed = 0f32;
                    let mut hits = Vec::new();
                    for i in 0..np {
                        let (a, b);
                        match l.md {
                            Mod::Oqpsk => {
                                let s0 = if t & 1 != 0 { -si[i] } else { si[i] };
                                let s1 = if t & 2 != 0 { -sq[i] } else { sq[i] };
                                if al == 0 {
                                    (a, b) = (s0, s1);
                                } else {
                                    if i == 0 {
                                        seed = s1;
                                        continue;
                                    }
                                    (a, b) = (seed, s0);
                                    seed = s1;
                                }
                            }
                            Mod::Bpsk => {
                                if 2 * i + 1 + al >= np {
                                    break;
                                }
                                let (mut x, mut y) = (si[2 * i + al], si[2 * i + 1 + al]);
                                if t & 1 != 0 {
                                    x = -x;
                                    y = -y;
                                }
                                if t & 2 != 0 {
                                    std::mem::swap(&mut x, &mut y);
                                }
                                (a, b) = (x, y);
                            }
                            Mod::Qpsk => {
                                let (ta, tb) = xform(t, si[i], sq[i]);
                                if al == 0 {
                                    (a, b) = (ta, tb);
                                } else {
                                    if i == 0 {
                                        w = 0;
                                        seed = tb;
                                        continue;
                                    }
                                    (a, b) = (seed, ta);
                                    seed = tb;
                                }
                            }
                        }
                        w = w << 2 | ((a > 0.0) as u64) << 1 | (b > 0.0) as u64;
                        if i >= 31
                            && (((w ^ pat0) & mask).count_ones() <= 10
                                || (l.nrzm && ((w ^ pat1) & mask).count_ones() <= 10))
                        {
                            hits.push(i);
                        }
                    }
                    let want = l.cadu * 8;
                    if let Some(at) = pair_at(&hits, want) {
                        if self.lock_on(t, al, at as i64 + 1 - want as i64, &si, &sq) {
                            found = Some(());
                            break 'hyp;
                        }
                    }
                    continue;
                }
                // uncoded: the sync word in the bit stream of this ambiguity, both polarities
                let (mut pi, mut pq, mut nz) = (0u8, 0u8, 0u8);
                let mut w = 0u32;
                let mut hits = Vec::new();
                let mut ob = |mut b: u8, idx: usize| {
                    if l.nrzm {
                        let d = b ^ nz;
                        nz = b;
                        b = d;
                    }
                    w = w << 1 | b as u32;
                    let (d0, d1) = ((w ^ ASM).count_ones(), (!w ^ ASM).count_ones());
                    if idx >= 31 && (d0 <= 2 || d1 <= 2) && hits.len() < 4096 {
                        hits.push(idx);
                    }
                };
                for i in 0..np {
                    if l.md == Mod::Bpsk {
                        ob((si[i] > 0.0) as u8, i);
                        continue;
                    }
                    let (ta, tb) = if l.md == Mod::Oqpsk {
                        (
                            if t & 1 != 0 { -si[i] } else { si[i] },
                            if t & 2 != 0 { -sq[i] } else { sq[i] },
                        )
                    } else {
                        xform(t, si[i], sq[i])
                    };
                    let (mut bi, mut bq) = ((ta > 0.0) as u8, (tb > 0.0) as u8);
                    if l.rail_diff {
                        let (di, dq) = (bi ^ pi, bq ^ pq);
                        pi = bi;
                        pq = bq;
                        bi = di;
                        bq = dq;
                    }
                    ob(bi, 2 * i);
                    ob(bq, 2 * i + 1);
                }
                let fb = l.cadu * 8;
                if let Some(at) = pair_at(&hits, fb) {
                    let per = if l.md == Mod::Bpsk { 1 } else { 2 };
                    if self.lock_on(t, 0, (at as i64 + 1 - fb as i64) / per, &si, &sq) {
                        found = Some(());
                        break 'hyp;
                    }
                }
            }
        }
        if found.is_none() {
            self.sym_i = si;
            self.sym_q = sq;
            if self.sym_i.len() > self.frame_syms * 3 {
                self.st.state = self.st.state.max(1);
            }
        }
    }

    /// Replays the buffer under a hypothesis; kept only when a frame decoded (a wrong pairing of a rate 1/2 BPSK
    /// stream can look like the sync word for one frame).
    fn lock_on(&mut self, t: usize, al: usize, from: i64, si: &[f32], sq: &[f32]) -> bool {
        self.hyp_t = t;
        self.hyp_al = al;
        self.locked = true;
        self.vit.reset();
        self.def.reset();
        self.pending = None;
        self.align_done = false;
        self.prev_i = 0;
        self.prev_q = 0;
        self.nrz_prev = 0;
        let (ok0, hits0, bad0) = (self.st.blocks_ok, self.st.asm_hits, self.st.blocks_bad);
        let mut start = (from - 200).max(0) as usize;
        if self.l.md == Mod::Bpsk && self.l.fec == Fec::Conv {
            start = ((from - 200) * 2).max(0) as usize + al;
            self.align_done = true;
        }
        for k in start..si.len() {
            self.path_symbol(si[k], sq[k]);
        }
        let good = self.st.blocks_ok > ok0 || (self.l.rs_i == 0 && self.st.asm_hits >= hits0 + 2);
        if !good {
            self.locked = false;
            self.st.blocks_bad = bad0;
            return false;
        }
        self.st.phase = format!("sync word found, ambiguity {t}, pairing {al}");
        self.decodes.push(
            Decode::new(self.id, format!("{}: {}", self.l.name, self.st.phase))
                .field("ambiguity", t)
                .field("pairing", al),
        );
        self.last_frame_n = self.n_in;
        true
    }

    // ---- frames ----
    fn frame(&mut self) {
        self.st.asm_hits += 1;
        let raw = if self.cadu_plain.is_some() {
            self.tmp.clone()
        } else {
            Vec::new()
        };
        let mut e = self.cadu.decode(&mut self.tmp);
        if e.is_none() {
            if let Some(c) = &self.cadu_plain {
                // Proba-1 and Proba-2 are not randomised
                self.tmp.copy_from_slice(&raw);
                e = c.decode(&mut self.tmp);
            }
        }
        match e {
            None => {
                self.st.blocks_bad += 1;
                self.st.state = self.st.state.max(2);
            }
            Some(e) => {
                self.st.rs_corrected += e as u64;
                self.accept();
            }
        }
    }

    fn accept(&mut self) {
        self.st.blocks_ok += 1;
        self.st.state = 3;
        self.st.frame_lock = true;
        self.last_frame_n = self.n_in;
        if let Some(h) = parse_header(&self.l, &self.tmp) {
            self.st.scid = Some(h.scid);
            self.st.vcid = Some(h.vcid);
            self.st.vcid_frames[(h.vcid & 63) as usize] += 1;
            if self.seen.len() < 256 && self.seen.insert((h.scid, h.vcid)) {
                let sat = self.p.sat_name(h.scid).unwrap_or("");
                let mut d = Decode::new(
                    self.id,
                    format!(
                        "{}{}SCID {} VCID {}",
                        sat,
                        if sat.is_empty() { "" } else { ", " },
                        h.scid,
                        h.vcid
                    ),
                )
                .field("link", self.l.name)
                .field("scid", h.scid)
                .field("vcid", h.vcid);
                if !sat.is_empty() {
                    d = d.field("satellite", sat);
                }
                self.decodes.push(d);
            }
        }
        let f = std::mem::take(&mut self.tmp);
        self.inst.frame(&f);
        self.tmp = f;
    }

    /// A decoded CADU from a file, starting at its sync word (not yet derandomised or corrected).
    pub fn push_cadu(&mut self, f: &[u8], out: &mut RxOutput) {
        if self.l.cadu == 0 || f.len() < self.l.cadu {
            return;
        }
        self.tmp.clear();
        self.tmp.extend_from_slice(&f[..self.l.cadu]);
        self.frame();
        out.decodes.append(&mut self.decodes);
    }

    /// The end of a pass: what is buffered goes to the channels; everything is published.
    pub fn finish(&mut self, out: &mut RxOutput) {
        self.inst.finish();
        self.publish(out, true);
    }

    // ---- links with their own framing ----
    fn special(&mut self, i: f32, q: f32) {
        match self.p {
            Profile::Dmsp => {
                if let Some(f) = self.def.push((i > 0.0) as u8) {
                    self.tmp.clear();
                    self.tmp.extend_from_slice(f);
                    self.st.blocks_ok += 1;
                    self.st.asm_hits += 1;
                    self.st.state = 3;
                    self.last_frame_n = self.n_in;
                    let f = std::mem::take(&mut self.tmp);
                    self.inst.raw_frame(&f);
                    self.tmp = f;
                }
                self.st.frame_lock = self.def.locked();
            }
            Profile::Oceansat2 => {
                // DQPSK, one bit a symbol, tried with the two rail orders
                let v = match (i > 0.0, q > 0.0) {
                    (true, true) => 0u8,
                    (true, false) => 3,
                    (false, true) => 1,
                    (false, false) => 2,
                };
                let a = [v, ((v & 1) << 1) | (v >> 1)];
                for k in 0..2 {
                    let d = a[k].wrapping_sub(self.os_prev[k]) & 3;
                    self.os_prev[k] = a[k];
                    if let Some(f) = self.os_def[k].push((d >> 1) & 1) {
                        self.tmp.clear();
                        self.tmp.extend_from_slice(f);
                        self.st.blocks_ok += 1;
                        self.st.asm_hits += 1;
                        self.st.state = 3;
                        self.last_frame_n = self.n_in;
                        let f = std::mem::take(&mut self.tmp);
                        self.inst.oceansat_frame(&f);
                        self.tmp = f;
                    }
                }
                self.st.frame_lock = self.os_def.iter().any(|d| d.locked());
            }
            Profile::Kanopus => {
                let (xi, yi) = ((i >= 0.0) as u8, (q >= 0.0) as u8);
                let Some((px, py)) = self.kan.prev else {
                    self.kan.prev = Some((xi, yi));
                    return;
                };
                let (xo, yo) = if xi ^ yi == 1 {
                    (py ^ yi, px ^ xi)
                } else {
                    (px ^ xi, py ^ yi)
                };
                self.kan.prev = Some((xi, yi));
                self.kan_push(xo);
                self.kan_push(yo ^ 1);
                self.st.frame_lock = self.kan.locked;
            }
            _ => {}
        }
    }

    fn kan_push(&mut self, b: u8) {
        let k = &mut self.kan;
        k.bits[k.w] = b;
        k.w = (k.w + 1) % KAN_BITS;
        if k.skip > 0 {
            k.skip -= 1;
            return;
        }
        let (_, sy, _) = kanopus_tables();
        let mut diff = 0;
        for f in 0..2 {
            for (s, &syv) in sy.iter().enumerate() {
                let mut v = 0u8;
                for j in 0..8 {
                    v = v << 1 | k.bit((s * 384 + j) * 8 + f);
                }
                diff += (v ^ syv).count_ones();
            }
        }
        if if !k.locked { diff == 0 } else { diff < 10 } {
            k.locked = true;
            k.bad = 0;
            self.kan_write();
            self.kan.skip = KAN_BITS - 1;
        } else if k.locked {
            k.bad += 1;
            if k.bad > 10 {
                k.locked = false;
            }
        }
    }

    fn kan_write(&mut self) {
        let (der, _, order) = kanopus_tables();
        let mut dei = [[0u8; 384]; 8];
        for i in 0..KAN_BITS {
            let v = &mut dei[i % 8][i / 64];
            *v = *v << 1 | self.kan.bit(i);
        }
        for row in dei.iter_mut() {
            for i in 0..8 {
                for k in 0..48 {
                    row[i * 48 + k] ^= der[k];
                }
            }
        }
        let mut fin = Vec::with_capacity(384 * 8 - 16);
        for i in 0..8 {
            for k in 0..48 {
                for &f in order {
                    if f < 2 && k == 0 {
                        continue;
                    }
                    fin.push(dei[f][i * 48 + k]);
                }
            }
        }
        for b in fin {
            self.pmss_byte(b);
        }
    }

    fn pmss_byte(&mut self, b: u8) {
        let k = &mut self.kan;
        k.sr.copy_within(1.., 0);
        k.sr[15] = b;
        if k.left > 0 {
            k.frm.push(b);
            k.left -= 1;
            if k.left == 0 {
                self.st.blocks_ok += 1;
                self.st.state = 3;
                self.last_frame_n = self.n_in;
                let f = std::mem::take(&mut self.kan.frm);
                self.inst.kanopus_frame(&f);
                self.kan.frm = f;
            }
            return;
        }
        if k.skip_bytes > 0 {
            k.skip_bytes -= 1;
            return;
        }
        let mut e = 0;
        for (i, &v) in k.sr.iter().enumerate() {
            let sw = if i & 1 == 0 { 0xf5u8 } else { 0x0a };
            e += (v ^ sw).count_ones();
        }
        if if k.sync { e < 8 } else { e == 0 } {
            k.left = PMSS_FRAME - 16;
            k.skip_bytes = 15;
            k.frm.clear();
            k.frm.extend_from_slice(&k.sr);
            if e == 0 {
                k.sync = true;
            }
        } else {
            k.sync = false;
        }
    }

    // ---- output ----
    fn summary(&self) -> String {
        let l = &self.l;
        match self.st.state {
            3 => format!(
                "{}, {}{}{} frames, {} lines",
                l.name,
                self.inst.sat,
                if self.inst.sat.is_empty() { "" } else { ", " },
                self.st.blocks_ok,
                self.inst.lines()
            ),
            2 => format!("{}, frame sync, frames failing", l.name),
            1 => format!("{}, symbols, no frame sync", l.name),
            _ => format!("{}, searching", l.name),
        }
    }

    fn publish(&mut self, out: &mut RxOutput, images: bool) {
        let s = &self.st;
        let kv = |k: &str, v: String| vec![k.to_owned(), v];
        let mut rows = vec![
            kv("State", self.summary()),
            kv("Satellite", self.inst.sat.clone()),
            kv("SCID", s.scid.map(|v| v.to_string()).unwrap_or_default()),
            kv("Frames good", s.blocks_ok.to_string()),
            kv("Frames failing", s.blocks_bad.to_string()),
            kv("Sync words", s.asm_hits.to_string()),
            kv("Reed-Solomon symbols corrected", s.rs_corrected.to_string()),
            kv("Packets", self.inst.packets().to_string()),
            kv("Packets dropped", self.inst.packets_dropped().to_string()),
            kv("Lines", self.inst.lines().to_string()),
            kv(
                "Carrier offset",
                format!("{:.0} Hz", self.dem.current_cfo()),
            ),
            kv("SNR", format!("{:.1} dB", self.dem.snr_db())),
            kv("Carrier lock", format!("{:.2}", self.dem.carrier_lock)),
            kv("Lock", s.phase.clone()),
            kv(
                "Symbol rate",
                format!(
                    "{:.3} Msym/s at {:.1} Msps",
                    self.l.symbol_rate / 1e6,
                    self.rate / 1e6
                ),
            ),
            kv("Instruments", self.l.instruments.to_owned()),
        ];
        if let Some((k, v)) = self.inst.extra() {
            rows.push(kv(k, v.to_string()));
        }
        out.tables.push(TableOut {
            key: "xb_link".into(),
            title: format!("{} link", self.l.name),
            columns: vec!["Item".into(), "Value".into()],
            rows,
        });
        out.tables.push(TableOut {
            key: "xb_vcid".into(),
            title: "Virtual channels".into(),
            columns: vec!["VCID".into(), "Frames".into()],
            rows: s
                .vcid_frames
                .iter()
                .enumerate()
                .filter(|(_, n)| **n > 0)
                .map(|(v, n)| vec![v.to_string(), n.to_string()])
                .collect(),
        });
        if !self.inst.apids.is_empty() {
            out.tables.push(TableOut {
                key: "xb_apid".into(),
                title: "Packets per APID".into(),
                columns: vec!["APID".into(), "Packets".into()],
                rows: self
                    .inst
                    .apids
                    .iter()
                    .map(|(a, n)| vec![a.to_string(), n.to_string()])
                    .collect(),
            });
        }
        if images {
            out.images.push(self.constellation());
            out.images.extend(self.inst.store.images(IMAGE_WIDTH, true));
            out.images.extend(make_products(
                &self.inst.store,
                self.p,
                self.inst.avhrr_cal(),
                IMAGE_WIDTH,
            ));
        }
    }

    fn constellation(&self) -> ImageOut {
        const N: usize = 128;
        let mut rgba = vec![0u8; N * N * 4];
        for px in rgba.chunks_exact_mut(4) {
            px.copy_from_slice(&[16, 16, 24, 255]);
        }
        for k in 0..N {
            for o in [(N / 2) * N + k, k * N + N / 2] {
                rgba[o * 4..o * 4 + 3].copy_from_slice(&[60, 60, 70]);
            }
        }
        for &(i, q) in &self.dem.cons {
            if !i.is_finite() || !q.is_finite() {
                continue;
            }
            let x = ((i / 2.5 + 0.5) * N as f32) as i64;
            let y = ((0.5 - q / 2.5) * N as f32) as i64;
            if (0..N as i64).contains(&x) && (0..N as i64).contains(&y) {
                let o = (y as usize * N + x as usize) * 4;
                rgba[o..o + 3].copy_from_slice(&[120, 220, 255]);
            }
        }
        ImageOut {
            key: "xb_constellation".into(),
            title: "Constellation".into(),
            width: N as u32,
            height: N as u32,
            rgba,
            partial: true,
        }
    }
}

/// The later of the first two hits exactly `d` apart.
fn pair_at(hits: &[usize], d: usize) -> Option<usize> {
    for (x, &a) in hits.iter().enumerate() {
        for &b in &hits[x + 1..] {
            if b - a == d {
                return Some(b);
            }
            if b - a > d {
                break;
            }
        }
    }
    None
}

impl Receiver for XbandRx {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let st = (iq.len() / 64).max(1);
        let mut e = 0f64;
        let mut n = 0usize;
        for v in iq.iter().step_by(st) {
            let p = v.norm_sqr() as f64;
            if p.is_finite() {
                e += p;
            }
            n += 1;
        }
        self.st.level_db = (10.0 * (e / n.max(1) as f64).max(1e-12).log10()) as f32;
        // the demodulator calls back for each symbol; the symbols are handled after it (two borrows)
        let mut syms = std::mem::take(&mut self.syms);
        for chunk in iq.chunks(1 << 16) {
            syms.clear();
            self.dem.feed(chunk, &mut |i, q| syms.push((i, q)));
            for &(i, q) in &syms {
                self.symbol(i, q);
            }
            self.n_in += chunk.len() as u64;
        }
        syms.clear();
        self.syms = syms;
        let now = self.n_in as f64 / self.rate;
        let last = self.last_frame_n as f64 / self.rate;
        if self.dem.acquired {
            self.st.state = self
                .st
                .state
                .max(if self.dem.carrier_lock > 0.5 { 1 } else { 0 });
        }
        if self.l.cadu > 0
            && self.locked
            && !self.def.locked()
            && now - last > (0.5 * self.frame_syms as f64 / self.l.symbol_rate * 4.0).max(1.0)
        {
            self.locked = false;
            self.sym_i.clear();
            self.sym_q.clear();
            self.st.state = if self.dem.carrier_lock > 0.5 { 1 } else { 0 };
            self.st.frame_lock = false;
        }
        if self.l.cadu == 0 && self.st.state == 3 && now - last > 1.0 {
            self.st.state = 1;
            self.st.frame_lock = false;
        }
        if now - last > 8.0 && self.st.state < 2 {
            self.dem.reacquire();
            self.last_frame_n = self.n_in;
        }
        out.decodes.append(&mut self.decodes);
        if self.n_in >= self.next_pub {
            self.next_pub = self.n_in + (self.rate * 0.25) as u64;
            let img = self.n_in >= self.next_img;
            if img {
                self.next_img = self.n_in + self.rate as u64;
            }
            self.publish(out, img);
        }
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.st.state >= 3 && self.st.frame_lock,
            level_db: self.st.level_db,
            snr_db: self.dem.acquired.then(|| self.dem.snr_db()),
            text: self.summary(),
            decodes: self.st.blocks_ok,
        }
    }

    fn reset(&mut self) {
        self.reset_state();
    }
}
