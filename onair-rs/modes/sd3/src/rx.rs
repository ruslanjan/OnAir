// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The receiver of the table links (port of the non-DVB-S2 part of core/src/sd3/sd3_rx.cpp): GOES GVAR, CDA and MDL, GK-2A CDAS,
//! the S-band CCSDS satellite table and the UHF cubesats Geoscan, Lucky-7, Spino and Erminaz. One receiver, one profile per mode;
//! the satellites / links within a profile are a setting.
//!
//! The chain: the demodulator (demod.rs), then per link: NRZ-M, four-phase differential decoding (QPSK with NRZ-M), the QPSK phase
//! ambiguity (four deframers until one has seen three sync words a frame apart), or for convolutionally coded links a search of the
//! coded sync word over the eight phase / mirror ambiguities and a soft Viterbi decoder; then the deframer, Reed-Solomon and the
//! randomiser. Bursty cubesat links use a burst deframer (every sync word starts a frame); Lucky-7 correlates the discriminator
//! with its 16-bit sync word on every sample; Spino has variable-length frames.
//!
//! Link parameters from SatDump (GPL-3.0, Copyright Aang23 and contributors).

use crate::demod::{Demod, DemodSink};
use crate::links::{Link, MDL_SYNC, Mod, Profile, link_for_frequency};
use crate::proto::*;
use onair_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use onair_mode_wxsat::ccsds::{ConvEncoder, Deframer, Viterbi, xform};
use onair_mode_wxsat::util::{Picture, sat8};
use std::collections::VecDeque;

/// Decodes per second of signal at most (high-rate links: the rest are counted).
const DECODES_PER_SEC: f64 = 20.0;
const LOG_ROWS: usize = 32;

/// The 64 code bits of a sync word (NRZ-M inside the code when `nrzm`).
fn encoded_sync(sync: u32, nrzm: bool) -> u64 {
    let mut e = ConvEncoder::new(false);
    let mut v = 0u64;
    let mut prev = 0u8;
    for i in (0..32).rev() {
        let mut bit = (sync >> i & 1) as u8;
        if nrzm {
            prev ^= bit;
            bit = prev;
        }
        let (a, b) = e.push(bit);
        v = v << 2 | (a as u64) << 1 | b as u64;
    }
    v
}
/// The code bits that do not depend on the encoder's earlier state.
const CODED_MASK: u64 = (1u64 << 52) - 1;

/// Burst links: every sync word starts one frame, nothing is assumed about the next one.
#[derive(Clone, Debug, Default)]
struct BurstDeframer {
    sync: u32,
    sr: u32,
    bits: usize,
    tol: u32,
    left: usize,
    have: usize,
    inv: u8,
    frame: Vec<u8>,
}

impl BurstDeframer {
    fn new(sync: u32, frame_bits: usize, tol: u32) -> Self {
        BurstDeframer {
            sync,
            bits: frame_bits.max(33),
            tol,
            frame: vec![0; frame_bits.max(33).div_ceil(8)],
            ..Default::default()
        }
    }
    fn push(&mut self, b: u8) -> Option<&[u8]> {
        if self.left > 0 {
            let v = (b ^ self.inv) & 1;
            self.frame[self.have >> 3] |= v << (7 - (self.have & 7));
            self.have += 1;
            self.left -= 1;
            if self.left == 0 {
                self.sr = 0;
                return Some(&self.frame);
            }
            return None;
        }
        self.sr = (self.sr << 1) | (b & 1) as u32;
        let e0 = (self.sr ^ self.sync).count_ones();
        let e1 = 32 - e0;
        if e0 <= self.tol || e1 <= self.tol {
            self.inv = (e0 > self.tol) as u8;
            self.frame.fill(0);
            self.frame[..4].copy_from_slice(&self.sync.to_be_bytes());
            self.have = 32;
            self.left = self.bits - 32;
        }
        None
    }
}

/// Lucky-7 sends short bursts with a 16-bit sync word and no time for a clock loop: the discriminator is correlated against the sync
/// word on every sample (as SatDump's demodulator) and the symbols are taken from the burst's own timing.
#[derive(Clone, Debug, Default)]
struct Lucky7Burst {
    n: usize,
    pos: usize,
    have: usize,
    skip: usize,
    buf: Vec<f32>,
    edge: Vec<usize>,
}

impl Lucky7Burst {
    fn new(dec_rate: f64, sym: f64) -> Self {
        let sps = (dec_rate / sym).clamp(1.0, 1000.0);
        let n = (LUCKY7_BITS as f64 * sps).ceil() as usize + 2;
        Lucky7Burst {
            n,
            buf: vec![0.0; 2 * n],
            edge: (0..=LUCKY7_BITS)
                .map(|i| (i as f64 * sps).round() as usize)
                .collect(),
            ..Default::default()
        }
    }
    fn push(&mut self, v: f32) -> Option<[u8; 39]> {
        let n = self.n;
        self.buf[self.pos] = v;
        self.buf[self.pos + n] = v;
        self.pos = (self.pos + 1) % n;
        if self.have < n {
            self.have += 1;
        }
        if self.skip > 0 {
            self.skip -= 1;
            return None;
        }
        if self.have < n {
            return None;
        }
        let x = &self.buf[self.pos..self.pos + n];
        const SYNC: [f32; 16] = [
            -1., -1., 1., -1., 1., 1., -1., 1., 1., 1., -1., 1., -1., 1., -1., -1.,
        ];
        let (mut corr, mut mag) = (0f32, 0f32);
        for i in 0..16 {
            let mut sum = 0f32;
            for &xk in &x[self.edge[i]..self.edge[i + 1]] {
                sum += xk;
                mag += xk.abs();
            }
            corr += SYNC[i] * sum;
        }
        if mag < 1e-9 || corr.abs() < 0.72 * mag {
            return None;
        }
        let mut sym = [0f32; LUCKY7_BITS];
        let mut mean = 0f32;
        for (i, s) in sym.iter_mut().enumerate() {
            let (a, b) = (self.edge[i], self.edge[i + 1]);
            let sum: f32 = x[a..b].iter().sum();
            *s = sum / (b - a).max(1) as f32;
            mean += *s;
        }
        mean /= LUCKY7_BITS as f32;
        let inv = (corr < 0.0) as u8;
        let mut by = [0u8; 39];
        for (i, &s) in sym.iter().enumerate() {
            by[i >> 3] = (by[i >> 3] << 1) | (((s - mean > 0.0) as u8) ^ inv);
        }
        if lucky7_frame(&mut by) {
            self.skip = n - 1;
            return Some(by);
        }
        None
    }
}

/// A row of the frame log.
#[derive(Clone, Debug)]
struct LogRow {
    t: f64,
    ids: Option<(u32, u32)>,
    bytes: usize,
    ok: bool,
    hex: String,
}

/// Everything after the demodulator.
struct Chain {
    id: ModeId,
    profile: Profile,
    link: Link,
    simple_qpsk: bool,
    burst_link: bool,
    nrz_prev: u8,
    qdiff_prev: u8,
    qdiff_have: bool,
    def: Vec<Deframer>,
    def_use: Option<usize>,
    burst: BurstDeframer,
    lucky: Option<Lucky7Burst>,
    spino: [SpinoDeframer; 2],
    // convolutional links
    coded_pat: u64,
    soft: Vec<i8>,
    soft_since: usize,
    search_lock: bool,
    xt: usize,
    slip: bool,
    vit: Viterbi,
    conv_half: bool,
    conv_carry: i8,
    slip_carry: i8,
    // results
    pub now: f64,
    pub asm_hits: u64,
    pub ok: u64,
    pub bad: u64,
    pub rs_fixed: u64,
    pub last_good: f64,
    pub vcid: [u64; 64],
    pub last_ids: Option<(u32, u32)>,
    log: VecDeque<LogRow>,
    decodes: Vec<Decode>,
    budget: f64,
    budget_t: f64,
    pub skipped: u64,
    pub last_text: String,
    // GVAR
    vis: Picture,
    ir: Picture,
    pub lines: u64,
    tables_dirty: bool,
}

impl Chain {
    fn new(id: ModeId, profile: Profile, link: Link, dec_rate: f64) -> Self {
        let fb = link.frame_bits.max(64);
        let mut def = vec![Deframer::new(link.sync as u64, 32, fb, 3, 9, true); 4];
        match profile {
            Profile::Mdl => def = vec![Deframer::new(MDL_SYNC as u64, 32, 464 * 8, 3, 9, true); 4],
            Profile::Gvar => def = vec![Deframer::new(GVAR_SYNC, 64, GVAR_BYTES * 8, 6, 14, false)],
            _ => {}
        }
        Chain {
            id,
            profile,
            link,
            simple_qpsk: !link.conv && matches!(link.md, Mod::Qpsk | Mod::Oqpsk) && !link.nrzm,
            burst_link: matches!(profile, Profile::Geoscan | Profile::Erminaz),
            nrz_prev: 0,
            qdiff_prev: 0,
            qdiff_have: false,
            def,
            def_use: None,
            burst: BurstDeframer::new(link.sync, link.frame_bits, 4),
            lucky: (profile == Profile::Lucky7).then(|| Lucky7Burst::new(dec_rate, link.sym)),
            spino: Default::default(),
            coded_pat: encoded_sync(link.sync, link.nrzm),
            soft: Vec::new(),
            soft_since: 0,
            search_lock: false,
            xt: 0,
            slip: false,
            vit: Viterbi::new(),
            conv_half: false,
            conv_carry: 0,
            slip_carry: 0,
            now: 0.0,
            asm_hits: 0,
            ok: 0,
            bad: 0,
            rs_fixed: 0,
            last_good: -1e9,
            vcid: [0; 64],
            last_ids: None,
            log: VecDeque::new(),
            decodes: Vec::new(),
            budget: DECODES_PER_SEC,
            budget_t: 0.0,
            skipped: 0,
            last_text: String::new(),
            vis: Picture::new(
                "gvar_vis",
                "GOES GVAR visible",
                GVAR_IR_WIDTH / 4,
                1,
                GVAR_LINES + 1,
            ),
            ir: Picture::new(
                "gvar_ir",
                "GOES GVAR infrared",
                GVAR_IR_WIDTH / 4,
                4,
                GVAR_LINES + 1,
            ),
            lines: 0,
            tables_dirty: false,
        }
    }

    fn take_budget(&mut self) -> bool {
        let dt = self.now - self.budget_t;
        self.budget_t = self.now;
        if dt > 0.0 {
            self.budget = (self.budget + dt * DECODES_PER_SEC).min(DECODES_PER_SEC);
        }
        if self.budget >= 1.0 {
            self.budget -= 1.0;
            true
        } else {
            self.skipped += 1;
            false
        }
    }

    fn log(&mut self, f: &[u8], ok: bool) {
        self.log.push_back(LogRow {
            t: self.now,
            ids: if matches!(self.profile, Profile::Gvar | Profile::Mdl) || self.profile.cubesat() {
                None
            } else {
                frame_ids(f)
            },
            bytes: f.len(),
            ok,
            hex: hex(f, 24),
        });
        while self.log.len() > LOG_ROWS {
            self.log.pop_front();
        }
        self.tables_dirty = true;
    }

    fn good(&mut self) {
        self.ok += 1;
        self.last_good = self.now;
    }

    fn emit(&mut self, d: Decode) {
        if self.take_budget() {
            self.decodes.push(d);
        }
    }

    fn on_frame(&mut self, f: &[u8]) {
        self.asm_hits += 1;
        match self.profile {
            Profile::Gvar => return self.gvar_frame(f),
            Profile::Mdl => {
                let mut v = f[..464.min(f.len())].to_vec();
                for b in v.iter_mut().skip(4) {
                    *b ^= 0xFF;
                }
                self.good();
                self.log(&v, true);
                let d = Decode::new(self.id, format!("MDL frame, {} bytes", v.len()))
                    .field("link", self.link.name)
                    .field("data", hex(&v[4..], 64));
                self.emit(d);
                return;
            }
            Profile::Geoscan => {
                let mut v = f[..(GEOSCAN_DATA + 4).min(f.len())].to_vec();
                if v.len() == GEOSCAN_DATA + 4 && geoscan_frame(&mut v[4..]) {
                    self.good();
                    let p = v[4..4 + GEOSCAN_DATA - 2].to_vec();
                    self.log(&p, true);
                    let d = Decode::new(
                        self.id,
                        format!("{} frame, {} bytes", self.link.name, p.len()),
                    )
                    .field("satellite", self.link.name)
                    .field("data", hex(&p, 64))
                    .field("text", printable(&p));
                    self.decodes.push(d);
                } else {
                    self.bad += 1;
                }
                return;
            }
            _ => {}
        }
        let mut v = f[..self.link.frame_bytes().min(f.len())].to_vec();
        let r = decode_frame(&self.link, &mut v);
        let ok = r.is_some();
        if let Some(k) = r {
            self.good();
            self.rs_fixed += k as u64;
        } else {
            self.bad += 1;
        }
        let ids = frame_ids(&v);
        if ok && let Some((s, vc)) = ids {
            self.last_ids = Some((s, vc));
            self.vcid[vc as usize & 63] += 1;
        }
        self.log(&v, ok);
        if !ok {
            return;
        }
        let info = info_bytes(&self.link).min(v.len().saturating_sub(4));
        let data = &v[4..4 + info];
        let mut d = Decode::new(
            self.id,
            match ids {
                Some((s, vc)) => format!(
                    "{}: frame SCID {s} VCID {vc}, {} bytes",
                    self.link.name, info
                ),
                None => format!("{}: frame, {} bytes", self.link.name, info),
            },
        )
        .field("link", self.link.name);
        if let Some((s, vc)) = ids {
            d = d.field("scid", s).field("vcid", vc);
            if v.len() >= 9 && v[4] >> 6 == 1 {
                d = d.field(
                    "counter",
                    (v[6] as u32) << 16 | (v[7] as u32) << 8 | v[8] as u32,
                );
            }
        }
        if self.link.rs_i > 0 {
            d = d.field("rs_corrected", r.unwrap_or(0));
        }
        d = d.field("data", hex(data, 64));
        if self.profile.cubesat() {
            d = d.field("text", printable(data));
            self.decodes.push(d);
        } else {
            self.emit(d);
        }
    }

    fn gvar_frame(&mut self, fin: &[u8]) {
        if fin.len() < GVAR_BYTES {
            return;
        }
        let mut f = fin[..GVAR_BYTES].to_vec();
        gvar_scramble(&mut f);
        let b = gvar_header(&f);
        if b.id > 11 {
            self.bad += 1;
            return;
        }
        self.good();
        self.log(&f[..64], b.crc_ok);
        let Some(counter) = gvar_counter(&f) else {
            return;
        };
        if b.id == 1 || b.id == 2 {
            let mut ir: [Vec<u16>; 4] = Default::default();
            gvar_ir_pixels(&f, gvar_ir_words(&f), &mut ir);
            let w = self.ir.width;
            let c0 = (b.id as usize - 1) * 2;
            if let Some(l) = self.ir.line_mut(counter) {
                for x in 0..w {
                    l[c0 * w + x] = (ir[0][x * 4] >> 2) as u8;
                    l[(c0 + 1) * w + x] = (ir[2][x * 4] >> 2) as u8;
                }
                self.ir.got += 1;
            }
            self.lines += 1;
        } else if b.id == 3 {
            let mut px = vec![0u16; GVAR_VIS_WIDTH];
            gvar_vis_pixels(&f, &mut px);
            let w = self.vis.width;
            let line: Vec<u8> = (0..w).map(|x| (px[x * 16] >> 2) as u8).collect();
            self.vis.set_line(counter, &line);
            self.lines += 1;
        }
        if b.id == 3 || b.id == 1 {
            let d = Decode::new(self.id, format!("GVAR block {} line {counter}", b.id))
                .field("block", b.id)
                .field("line", counter)
                .field("header_crc", if b.crc_ok { "ok" } else { "voted" });
            self.emit(d);
        }
    }

    fn push_def(&mut self, k: usize, bit: u8) {
        if let Some(f) = self.def[k].push(bit) {
            let f = f.to_vec();
            self.on_frame(&f);
        }
    }

    fn qpsk_simple(&mut self, i: u8, q: u8) {
        // up to complement the four candidates are (i, q), (!q, i), (q, i), (!i, q)
        let pairs = |k: usize| match k {
            0 => (i, q),
            1 => (q ^ 1, i),
            2 => (q, i),
            _ => (i ^ 1, q),
        };
        match self.def_use {
            None => {
                for k in 0..self.def.len().min(4) {
                    let (a, b) = pairs(k);
                    self.push_def(k, a);
                    self.push_def(k, b);
                }
                // a candidate is chosen once it has seen three sync words a frame apart (one sync word within the tolerance
                // turns up in random bits)
                for k in 0..self.def.len().min(4) {
                    if self.def[k].locked() && self.def[k].hits >= 3 {
                        self.def_use = Some(k);
                        for j in 0..self.def.len() {
                            if j != k {
                                self.def[j].reset();
                            }
                        }
                        break;
                    }
                }
            }
            Some(k) => {
                if !self.def[k].locked() {
                    // lost (a phase slip): search all four again
                    self.def_use = None;
                    for d in &mut self.def {
                        d.reset();
                        d.hits = 0;
                    }
                    return self.qpsk_simple(i, q);
                }
                let (a, b) = pairs(k);
                self.push_def(k, a);
                self.push_def(k, b);
            }
        }
    }

    fn vit_pair(&mut self, a: i32, b: i32) {
        self.vit.push(a, b);
        let bits = std::mem::take(self.vit.out());
        for d in bits {
            let mut d = d & 1;
            if self.link.nrzm {
                let nd = d ^ self.nrz_prev;
                self.nrz_prev = d;
                d = nd;
            }
            self.push_def(0, d);
        }
    }

    fn conv_sym(&mut self, si: i8, sq: i8) {
        let two = matches!(self.link.md, Mod::Qpsk | Mod::Oqpsk);
        if self.search_lock {
            if two {
                if !self.slip {
                    let (a, b) = xform(self.xt, si as i32, sq as i32);
                    self.vit_pair(a, b);
                } else {
                    // half a pair late: (previous Q, I), then the current Q waits
                    let (a, b) = xform(self.xt, self.slip_carry as i32, si as i32);
                    self.slip_carry = sq;
                    self.vit_pair(a, b);
                }
            } else if !self.conv_half {
                self.conv_half = true;
                self.conv_carry = si;
            } else {
                self.conv_half = false;
                let (a, b) = xform(self.xt, self.conv_carry as i32, si as i32);
                self.vit_pair(a, b);
            }
            return;
        }
        self.soft.push(si);
        if two {
            self.soft.push(sq);
        }
        self.soft_since += if two { 2 } else { 1 };
        let frame_soft = self.link.frame_bits * 2;
        let need = 2 * frame_soft + 128;
        if self.soft.len() > 3 * need {
            let cut = self.soft.len() - 2 * need;
            self.soft.drain(..cut);
        }
        if self.soft_since >= frame_soft / 2 && self.soft.len() >= frame_soft + 128 {
            self.soft_since = 0;
            self.conv_search();
        }
    }

    fn conv_search(&mut self) {
        let nsoft = self.soft.len();
        let fb = self.link.frame_bits;
        for s in 0..2usize {
            let np = (nsoft - s) / 2;
            for t in 0..8usize {
                let mut w = 0u64;
                let mut hits: Vec<usize> = Vec::new();
                for i in 0..np {
                    let (a, b) = xform(
                        t,
                        self.soft[2 * i + s] as i32,
                        self.soft[2 * i + s + 1] as i32,
                    );
                    w = w << 2 | ((a > 0) as u64) << 1 | (b > 0) as u64;
                    if i >= 31 && ((w ^ self.coded_pat) & CODED_MASK).count_ones() <= 7 {
                        hits.push(i);
                    }
                }
                let mut at = None;
                'outer: for x in 0..hits.len() {
                    for y in x + 1..hits.len() {
                        if hits[y] - hits[x] == fb {
                            at = Some(hits[y]);
                            break 'outer;
                        }
                        if hits[y] - hits[x] > fb {
                            break;
                        }
                    }
                }
                let Some(at) = at else { continue };
                self.search_lock = true;
                self.xt = t;
                self.slip = s == 1;
                self.vit.reset();
                self.def[0].reset();
                self.conv_half = false;
                self.slip_carry = 0;
                self.nrz_prev = 0;
                let from = at.saturating_sub(31 + fb + 40);
                let soft = std::mem::take(&mut self.soft);
                for i in from..np {
                    let (a, b) = xform(t, soft[2 * i + s] as i32, soft[2 * i + s + 1] as i32);
                    self.vit_pair(a, b);
                }
                // what follows arrives as new symbols: keep the half pair the replay left
                let two = matches!(self.link.md, Mod::Qpsk | Mod::Oqpsk);
                if (nsoft - s) % 2 == 1
                    && let Some(&last) = soft.last()
                {
                    if two {
                        self.slip_carry = last;
                    } else {
                        self.conv_half = true;
                        self.conv_carry = last;
                    }
                }
                return;
            }
        }
    }

    fn lost_search(&mut self) {
        self.search_lock = false;
        self.soft.clear();
        self.def[0].reset();
    }
}

fn printable(p: &[u8]) -> String {
    p.iter()
        .map(|&b| {
            if (32..127).contains(&b) {
                b as char
            } else {
                '.'
            }
        })
        .collect()
}

impl DemodSink for Chain {
    fn sym(&mut self, i: f32, q: f32) {
        let sc = 60.0;
        let si = sat8(i * sc);
        let sq = sat8(q * sc);
        if self.profile == Profile::Spino {
            for (k, bit) in [(0usize, (si > 0) as u8), (1, (si <= 0) as u8)] {
                if let Some(f) = self.spino[k].push(bit) {
                    self.asm_hits += 1;
                    self.good();
                    self.log(&f, true);
                    let body = f.get(18..f.len().saturating_sub(2)).unwrap_or(&[]).to_vec();
                    let d = Decode::new(self.id, format!("Spino frame, {} bytes", body.len()))
                        .field("header", hex(&f[..16.min(f.len())], 16))
                        .field("data", hex(&body, 64))
                        .field("text", printable(&body));
                    self.decodes.push(d);
                }
            }
            return;
        }
        if self.profile == Profile::Gvar {
            let b = (si > 0) as u8;
            let d = (b ^ self.nrz_prev) ^ 1;
            self.nrz_prev = b;
            self.push_def(0, d);
            return;
        }
        if self.burst_link {
            if let Some(f) = self.burst.push((si > 0) as u8) {
                let f = f.to_vec();
                self.on_frame(&f);
            }
            return;
        }
        if self.profile == Profile::Mdl || self.simple_qpsk {
            return self.qpsk_simple((si > 0) as u8, (sq > 0) as u8);
        }
        if self.link.conv {
            return self.conv_sym(si, sq);
        }
        if matches!(self.link.md, Mod::Qpsk | Mod::Oqpsk) {
            // QPSK with NRZ-M: four-phase differential, as SatDump's QPSKDiff
            let cur = (if si > 0 { 2 } else { 0 }) | (sq > 0) as u8;
            if self.qdiff_have {
                let (x1, y1, x, y) = (self.qdiff_prev >> 1, self.qdiff_prev & 1, cur >> 1, cur & 1);
                let (xo, yo) = if x ^ y == 1 {
                    (y1 ^ y, x1 ^ x)
                } else {
                    (x1 ^ x, y1 ^ y)
                };
                self.push_def(0, yo);
                self.push_def(0, xo);
            }
            self.qdiff_prev = cur;
            self.qdiff_have = true;
            return;
        }
        // BPSK, PM, FSK
        let mut b = (si > 0) as u8;
        if self.link.nrzm {
            let d = b ^ self.nrz_prev;
            self.nrz_prev = b;
            b = d;
        }
        self.push_def(0, b);
    }

    fn fsk(&mut self, f: f32) {
        if let Some(l) = &mut self.lucky
            && let Some(by) = l.push(f)
        {
            self.asm_hits += 1;
            self.good();
            let p = by[2..37].to_vec();
            self.log(&p, true);
            self.last_text = lucky7_kind(&p).to_owned();
            let d = Decode::new(self.id, format!("Lucky-7 {} frame", lucky7_kind(&p)))
                .field("kind", lucky7_kind(&p))
                .field("data", hex(&p, 64));
            self.decodes.push(d);
        }
    }
}

/// The receiver of one profile.
pub struct LinkReceiver {
    id: ModeId,
    profile: Profile,
    rate: f64,
    link_idx: usize,
    dem: Demod,
    ch: Chain,
    n_in: u64,
    last_acq: f64,
    level: f32,
    next_pub: u64,
    next_img: f64,
    was_acquired: bool,
}

impl LinkReceiver {
    pub fn new(id: ModeId, profile: Profile, rate: f64) -> Self {
        let link = profile.link(0);
        let dem = Self::make_demod(profile, &link, rate);
        let ch = Chain::new(id, profile, link, dem.dec_rate);
        LinkReceiver {
            id,
            profile,
            rate,
            link_idx: 0,
            dem,
            ch,
            n_in: 0,
            last_acq: 0.0,
            level: -200.0,
            next_pub: 0,
            next_img: 0.0,
            was_acquired: false,
        }
    }

    fn make_demod(profile: Profile, link: &Link, rate: f64) -> Demod {
        let mut d = Demod::new(rate, link.sym, link.md, link.rrc);
        d.raw_fsk = profile == Profile::Lucky7;
        d
    }

    /// The link in use.
    pub fn link(&self) -> Link {
        self.ch.link
    }

    /// Chooses the link `i` of the profile's table.
    pub fn set_link(&mut self, i: usize) {
        let i = i.min(self.profile.links().len() - 1);
        self.link_idx = i;
        let link = self.profile.link(i);
        self.dem = Self::make_demod(self.profile, &link, self.rate);
        self.ch = Chain::new(self.id, self.profile, link, self.dem.dec_rate);
        self.last_acq = self.now();
        self.was_acquired = false;
    }

    /// Frames received with good checks.
    pub fn frames_ok(&self) -> u64 {
        self.ch.ok
    }

    fn now(&self) -> f64 {
        self.n_in as f64 / self.rate
    }

    fn tables(&self, out: &mut RxOutput) {
        let mut rows: Vec<Vec<String>> = self
            .ch
            .log
            .iter()
            .rev()
            .map(|r| {
                vec![
                    format!("{:.2}", r.t),
                    r.ids.map(|i| i.0.to_string()).unwrap_or_default(),
                    r.ids.map(|i| i.1.to_string()).unwrap_or_default(),
                    r.bytes.to_string(),
                    if r.ok { "ok" } else { "bad" }.into(),
                    r.hex.clone(),
                ]
            })
            .collect();
        rows.truncate(LOG_ROWS);
        out.tables.push(TableOut {
            key: "frames".into(),
            title: format!("{} frames", self.ch.link.name),
            columns: ["time s", "SCID", "VCID", "bytes", "check", "first bytes"]
                .iter()
                .map(|s| s.to_string())
                .collect(),
            rows,
        });
        let vc: Vec<Vec<String>> = self
            .ch
            .vcid
            .iter()
            .enumerate()
            .filter(|(_, n)| **n > 0)
            .map(|(v, n)| vec![v.to_string(), n.to_string()])
            .collect();
        if !vc.is_empty() {
            out.tables.push(TableOut {
                key: "vcids".into(),
                title: "Virtual channels".into(),
                columns: vec!["VCID".into(), "frames".into()],
                rows: vc,
            });
        }
    }

    fn images(&mut self, out: &mut RxOutput) {
        if self.profile != Profile::Gvar {
            return;
        }
        if self.ch.vis.dirty {
            self.ch.vis.dirty = false;
            out.images.push(
                self.ch
                    .vis
                    .channel_image(0, "(1/16 of the lines and pixels)"),
            );
        }
        if self.ch.ir.dirty {
            self.ch.ir.dirty = false;
            for c in 0..4 {
                out.images
                    .push(self.ch.ir.channel_image(c, &format!("channel {}", c + 2)));
            }
        }
    }
}

impl Receiver for LinkReceiver {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut p = 0f64;
        let mut np = 0usize;
        for x in iq.iter().step_by((iq.len() / 64).max(1)) {
            let v = x.norm_sqr();
            if v.is_finite() {
                p += v as f64;
                np += 1;
            }
        }
        if np > 0 {
            self.level = (10.0 * (p / np as f64).max(1e-20).log10()) as f32;
        }
        // feed in pieces so the signal time of the frames is right to a few ms
        let piece = ((self.rate * 0.005) as usize).max(256);
        for c in iq.chunks(piece) {
            self.ch.now = self.now();
            self.dem.feed(c, &mut self.ch);
            self.n_in += c.len() as u64;
        }
        let now = self.now();
        // the convolutional search starts again after a long loss; the carrier is searched again without frames
        if self.ch.search_lock && now - self.ch.last_good > 6.0 && now - self.ch.last_good < 1e8 {
            self.ch.lost_search();
        }
        if self.dem.acquired && !self.was_acquired {
            self.last_acq = now;
        }
        self.was_acquired = self.dem.acquired;
        // without frames for 3 s (and four frame times) after the carrier was taken, it is searched again
        let wait =
            (4.0 * self.ch.link.frame_bits as f64 * if self.ch.link.conv { 2.0 } else { 1.0 }
                / self.ch.link.sym)
                .max(3.0);
        if !self.ch.search_lock
            && self.dem.md != Mod::Fsk
            && self.dem.acquired
            && now - self.last_acq > wait
            && now - self.ch.last_good > wait
        {
            self.dem.reacquire();
            self.last_acq = now;
        }
        out.decodes.append(&mut self.ch.decodes);
        if self.ch.tables_dirty && self.n_in >= self.next_pub {
            self.next_pub = self.n_in + (self.rate * 0.5) as u64;
            self.ch.tables_dirty = false;
            self.tables(out);
        }
        if self.ch.vis.dirty || self.ch.ir.dirty {
            // pictures at most every two seconds of signal, and at the first lines
            let now = self.now();
            if self.ch.lines <= 16 || now >= self.next_img {
                self.next_img = now + 2.0;
                self.images(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let now = self.now();
        let name = if self.profile.links().len() > 1 {
            self.ch.link.name
        } else {
            match self.profile {
                Profile::Gvar => "GOES GVAR",
                Profile::Mdl => "GOES MDL",
                Profile::Cdas => "GK-2A CDAS",
                _ => self.ch.link.name,
            }
        };
        let locked = self.ch.ok > 0 && now - self.ch.last_good < 3.0;
        let text = if locked {
            let mut s = format!("{name}, {} frames", self.ch.ok);
            if self.ch.bad > 0 {
                s += &format!(", {} failed", self.ch.bad);
            }
            if let Some((sc, vc)) = self.ch.last_ids {
                s += &format!(", SCID {sc} VCID {vc}");
            }
            if self.ch.rs_fixed > 0 {
                s += &format!(", {} RS symbols fixed", self.ch.rs_fixed);
            }
            if self.ch.skipped > 0 {
                s += &format!(" ({} not listed)", self.ch.skipped);
            }
            s
        } else if self.ch.asm_hits > 0 {
            format!("{name}, frame sync, frames failing")
        } else if self.dem.acquired && self.dem.carrier_lock > 0.15 {
            format!(
                "{name}, symbols, no frame sync (carrier {:+.0} Hz)",
                self.dem.current_cfo()
            )
        } else {
            format!("{name}, searching")
        };
        RxStatus {
            locked,
            level_db: self.level,
            snr_db: (self.dem.acquired).then_some(self.dem.snr_db),
            text,
            decodes: self.ch.ok,
        }
    }

    fn reset(&mut self) {
        self.set_link(self.link_idx);
        self.n_in = 0;
    }

    fn params(&self) -> Vec<Param> {
        let links = self.profile.links();
        if links.len() < 2 {
            return Vec::new();
        }
        let names: Vec<&str> = links.iter().map(|l| l.name).collect();
        vec![Param::choice(
            "link",
            if self.profile == Profile::Sband {
                "Satellite"
            } else {
                "Link"
            },
            links[self.link_idx].name,
            &names,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "link" => {
                let links = self.profile.links();
                let i = links
                    .iter()
                    .position(|l| l.name == value || l.id == value)
                    .ok_or_else(|| Error::Format(format!("\"{value}\": no such link")))?;
                if i != self.link_idx || links.len() == 1 {
                    self.set_link(i);
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let f = center + offset;
        if !f.is_finite() || self.profile.links().len() < 2 {
            return;
        }
        let mhz = f / 1e6;
        let cur = self.profile.link(self.link_idx);
        if cur.mhz > 0.0 && (cur.mhz - mhz).abs() <= 1.0 {
            return;
        }
        if let Some(i) = link_for_frequency(self.profile, mhz)
            && i != self.link_idx
        {
            self.set_link(i);
        }
    }
}
