// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TETRA network information receiver for one carrier (after core/src/tetra/tetra_rx.cpp, `decodeCarrier`): the input is
//! cut into fixed blocks of 48 slots (the same output whatever the caller's block size), each block is matched-filtered,
//! its frequency error measured from the fourth power of the one-symbol differential and removed, the slot grid found by
//! folding the training sequence scores over the slot length, every slot tracked and classified (synchronisation burst,
//! normal burst with one or two blocks), and its soft bits taken from the differential symbols. The BSCH gives SYNC (MCC,
//! MNC, colour code, frame numbers, hence the scrambling code), the BNCH SYSINFO, the AACH the slot usage, and each
//! signalling block is walked by `onair_tetra` for SYSINFO, D-NWRK-BROADCAST and the counts of other and encrypted PDUs.

use super::phy::{
    BSCH, ChanSpec, FREQ_CORR, NB_BB1, NB_BB2, NB_BKN1, NB_BKN2, RATE, SB_BB, SB_BKN2, SB_SB,
    SCH_F, SCH_HD, SLOT_BITS, SLOT_SAMPLES, SLOT_SYMS, SPS, SYM_RATE, TRAIN_N, TRAIN_P, TRAIN_Q,
    TRAIN_Y, decode_aach, decode_channel, dibit_phase, rrc, scrambler_init,
};
use crate::common::buf_text;
use onair_core::{Complex32, Decode, RxOutput, RxStatus, TableOut};
use onair_tetra::abi::{Neighbour, Nwrk, Sync, Sysinfo};
use onair_tetra::mac::{Out, parse_block};
use onair_tetra::sysinfo::{
    Parsed, aach_dl_usage, dl_carrier_hz, dl_usage_text, network_time_text, parse_sync, security,
    service_text, ul_carrier_hz,
};
use std::collections::HashSet;
use std::f32::consts::PI;
use std::sync::OnceLock;

const BLOCK_SLOTS: usize = 48;
const BLOCK: usize = BLOCK_SLOTS * SLOT_SAMPLES;
const TAIL: usize = 3 * SLOT_SAMPLES;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Burst {
    Sync,
    Full,
    Half,
}

struct Tpl {
    k: Vec<i64>,
    e: Vec<Complex32>,
}

fn make_tpl(bits: &[u8], first: i64) -> Tpl {
    let mut t = Tpl {
        k: Vec::new(),
        e: Vec::new(),
    };
    for i in 0..bits.len() / 2 {
        let ph = dibit_phase(bits[2 * i], bits[2 * i + 1]) as f32 * PI / 4.0;
        t.k.push(first + i as i64);
        t.e.push(Complex32::new(ph.cos(), -ph.sin()));
    }
    t
}

struct Tpls {
    q: Tpl,
    n: Tpl,
    p: Tpl,
    y: Tpl,
}

fn tpls() -> &'static Tpls {
    static T: OnceLock<Tpls> = OnceLock::new();
    T.get_or_init(|| Tpls {
        q: make_tpl(&TRAIN_Q, -4),
        n: make_tpl(&TRAIN_N, 123),
        p: make_tpl(&TRAIN_P, 123),
        y: make_tpl(&TRAIN_Y, 108),
    })
}

#[derive(Clone, Copy, Default)]
struct Score {
    v: f32,
    sum: Complex32,
}

fn score(dd: &[Complex32], s: i64, t: &Tpl) -> Score {
    let mut r = Score::default();
    let mut mag = 0.0;
    for (k, e) in t.k.iter().zip(&t.e) {
        let p = s + 4 * (k - 1);
        if p < 0 || p >= dd.len() as i64 {
            return Score::default();
        }
        let v = dd[p as usize];
        r.sum += v * e;
        mag += v.norm();
    }
    r.v = if mag > 0.0 { r.sum.norm() / mag } else { 0.0 };
    r
}

#[derive(Clone, Copy)]
struct Fit {
    total: f32,
    mid: f32,
    kind: Burst,
}

fn fit_slot(dd: &[Complex32], s: i64) -> Fit {
    let t = tpls();
    let q = score(dd, s, &t.q);
    let n = score(dd, s, &t.n);
    let p = score(dd, s, &t.p);
    let y = score(dd, s, &t.y);
    let mut best = (n.v, Burst::Full);
    if p.v > best.0 {
        best = (p.v, Burst::Half);
    }
    if y.v > best.0 {
        best = (y.v, Burst::Sync);
    }
    Fit {
        total: q.v + best.0,
        mid: best.0,
        kind: best.1,
    }
}

fn mid_tpl(b: Burst) -> &'static Tpl {
    let t = tpls();
    match b {
        Burst::Sync => &t.y,
        Burst::Half => &t.p,
        Burst::Full => &t.n,
    }
}

fn mix(x: &mut [Complex32], f: f64) {
    let w = -2.0 * std::f64::consts::PI * f / RATE;
    for (i, v) in x.iter_mut().enumerate() {
        let ph = w * i as f64;
        *v *= Complex32::new(ph.cos() as f32, ph.sin() as f32);
    }
}

fn filter(x: &[Complex32], h: &[f32], y: &mut Vec<Complex32>) {
    let n = x.len();
    let half = h.len() / 2;
    y.clear();
    y.resize(n, Complex32::new(0.0, 0.0));
    for (i, out) in y.iter_mut().enumerate() {
        let lo = i.saturating_sub(half);
        let hi = (i + half).min(n - 1);
        let mut acc = Complex32::new(0.0, 0.0);
        for k in lo..=hi {
            acc += x[k] * h[k + half - i];
        }
        *out = acc;
    }
}

fn freq_estimate(y: &[Complex32]) -> f64 {
    let mut acc = [Complex32::new(0.0, 0.0); SPS];
    for i in SPS..y.len() {
        let d = y[i] * y[i - SPS].conj();
        let d2 = d * d;
        acc[i % SPS] += d2 * d2 / (d.norm() + 1e-20);
    }
    let bp = (0..SPS)
        .max_by(|&a, &b| acc[a].norm().total_cmp(&acc[b].norm()))
        .unwrap_or(0);
    let w = f64::from((-acc[bp]).arg()) / 4.0;
    w * SYM_RATE / (2.0 * std::f64::consts::PI)
}

/// What a block of samples gave.
#[derive(Default)]
struct BlockOut {
    tetra: bool,
    cfo_hz: f64,
    slots: usize,
    snr_db: Option<f32>,
}

/// Cell state kept across blocks.
#[derive(Default)]
struct Cell {
    sync: Option<Sync>,
    si: Option<Sysinfo>,
    /// Absolute input sample of a slot start and its absolute slot number (0 .. 4319).
    sync_ref: Option<(i64, i64)>,
    nwrk: Option<Nwrk>,
    nbrs: Vec<Neighbour>,
    time_text: String,
    usage: [i32; 4],
    traffic_slots: [u64; 4],
    encrypted: u64,
    by_pd: [u64; 8],
    blocks_ok: u64,
    blocks_bad: u64,
}

pub struct TetraReceiver {
    buf: Vec<Complex32>,
    buf_start: u64,
    h: Vec<f32>,
    y: Vec<Complex32>,
    x: Vec<Complex32>,
    cell: Cell,
    seen: HashSet<String>,
    level_db: f32,
    snr_db: Option<f32>,
    cfo_hz: f64,
    locked: bool,
    decodes: u64,
    dirty: bool,
    out: Vec<Decode>,
}

impl Default for TetraReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl TetraReceiver {
    pub fn new() -> TetraReceiver {
        TetraReceiver {
            buf: Vec::new(),
            buf_start: 0,
            h: rrc(SPS, 8),
            y: Vec::new(),
            x: Vec::new(),
            cell: Cell {
                usage: [-1; 4],
                ..Cell::default()
            },
            seen: HashSet::new(),
            level_db: -120.0,
            snr_db: None,
            cfo_hz: 0.0,
            locked: false,
            decodes: 0,
            dirty: false,
            out: Vec::new(),
        }
    }

    pub fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &v in iq {
            let ok = v.re.is_finite() && v.im.is_finite() && v.re.abs() < 1e6 && v.im.abs() < 1e6;
            self.buf.push(if ok { v } else { Complex32::new(0.0, 0.0) });
            if self.buf.len() >= BLOCK + TAIL {
                self.block();
                self.buf.drain(..BLOCK);
                self.buf_start += BLOCK as u64;
            }
        }
        if self.dirty {
            self.dirty = false;
            out.tables.push(self.cell_table());
            if !self.cell.nbrs.is_empty() {
                out.tables.push(self.nbr_table());
            }
        }
        out.decodes.append(&mut self.out);
    }

    fn emit_once(&mut self, key: String, d: Decode) {
        if self.seen.len() > 4096 {
            self.seen.clear();
        }
        if self.seen.insert(key) {
            self.decodes += 1;
            self.out.push(d);
        }
    }

    fn block(&mut self) {
        let p: f64 = self
            .buf
            .iter()
            .map(|v| f64::from(v.norm_sqr()))
            .sum::<f64>()
            / self.buf.len().max(1) as f64;
        self.level_db = (10.0 * p.max(1e-20).log10()) as f32;
        let r = self.demod_block();
        self.locked = r.tetra && self.cell.sync.is_some();
        if r.tetra {
            self.cfo_hz = r.cfo_hz;
            if r.snr_db.is_some() {
                self.snr_db = r.snr_db;
            }
        }
        let _ = r.slots;
    }

    fn demod_block(&mut self) -> BlockOut {
        let mut res = BlockOut::default();
        let n = self.buf.len();
        self.x.clear();
        self.x.extend_from_slice(&self.buf);
        // A radio's DC spike on a carrier at the centre pulls the fourth-power frequency estimate off and no slot is
        // found. pi/4-DQPSK has no component at 0 Hz, so the mean of the block is removed.
        if n > 0 {
            let mean = self.x.iter().sum::<Complex32>() / n as f32;
            for v in self.x.iter_mut() {
                *v -= mean;
            }
        }
        let mut y = std::mem::take(&mut self.y);
        filter(&self.x, &self.h, &mut y);
        let f1 = freq_estimate(&y);
        mix(&mut self.x, f1);
        filter(&self.x, &self.h, &mut y);
        let f2 = freq_estimate(&y);
        mix(&mut self.x, f2);
        filter(&self.x, &self.h, &mut y);
        res.cfo_hz = f1 + f2;
        let mut dd = vec![Complex32::new(0.0, 0.0); n];
        for i in SPS..n {
            dd[i] = y[i] * y[i - SPS].conj();
        }
        let s0: i64 = 32;
        let avail = n as i64 - s0 - SLOT_SAMPLES as i64 - 160 * SPS as i64;
        if avail < SLOT_SAMPLES as i64 {
            self.y = y;
            return res;
        }
        let m = (avail / SLOT_SAMPLES as i64).min(24);
        let mut fold = vec![0f32; SLOT_SAMPLES];
        for k in 0..m {
            for (ph, f) in fold.iter_mut().enumerate() {
                *f += fit_slot(&dd, s0 + k * SLOT_SAMPLES as i64 + ph as i64).total;
            }
        }
        let phase = (0..SLOT_SAMPLES)
            .max_by(|&a, &b| fold[a].total_cmp(&fold[b]))
            .unwrap_or(0);
        if fold[phase] / (m as f32) < 1.0 {
            self.y = y;
            return res;
        }
        res.tetra = true;
        // track the slots; only those starting inside this block (the tail belongs to the next one)
        let mut slots: Vec<(i64, Fit, f32)> = Vec::new();
        let mut s = s0 + phase as i64;
        while s + SLOT_SAMPLES as i64 + 8 < n as i64 {
            let mut best = fit_slot(&dd, s);
            let mut bs = s;
            for d in -3..=3 {
                if d == 0 {
                    continue;
                }
                let f = fit_slot(&dd, s + d);
                if f.total > best.total {
                    best = f;
                    bs = s + d;
                }
            }
            if best.total >= 1.1 {
                s = bs;
            } else {
                best = fit_slot(&dd, s);
            }
            if s < BLOCK as i64 + s0 {
                slots.push((s, best, 0.0));
            }
            s += SLOT_SAMPLES as i64;
        }
        res.slots = slots.len();
        for sl in slots.iter_mut() {
            let a = fit_slot(&dd, sl.0 - 1).total;
            let c = fit_slot(&dd, sl.0 + 1).total;
            let b = sl.1.total;
            let den = a - 2.0 * b + c;
            sl.2 = if den < -1e-6 {
                (0.5 * (a - c) / den).clamp(-0.5, 0.5)
            } else {
                0.0
            };
        }
        let at = |p: f64| -> Complex32 {
            let i = p.floor() as i64;
            if i < 0 || i + 1 >= n as i64 {
                return Complex32::new(0.0, 0.0);
            }
            let f = (p - i as f64) as f32;
            y[i as usize] * (1.0 - f) + y[i as usize + 1] * f
        };
        const KD0: i64 = -4;
        let mut snr_m = 0.0f64;
        let mut snr_v = 0.0f64;
        let mut snr_n = 0;
        let mut infos: Vec<(i64, Burst, Vec<f32>)> = Vec::new();
        for &(s, fit, mu) in &slots {
            if fit.mid < 0.5 || fit.total < 1.0 {
                continue;
            }
            let mut d = vec![Complex32::new(0.0, 0.0); (SLOT_SYMS as i64 - KD0 + 1) as usize];
            let mut prev = at(s as f64 + 4.0 * (KD0 - 2) as f64 + f64::from(mu));
            for k in KD0..=SLOT_SYMS as i64 {
                let cur = at(s as f64 + 4.0 * (k - 1) as f64 + f64::from(mu));
                d[(k - KD0) as usize] = cur * prev.conj();
                prev = cur;
            }
            let mid = mid_tpl(fit.kind);
            let mut sum = Complex32::new(0.0, 0.0);
            let mut vals = Vec::new();
            for t in [&tpls().q, mid] {
                for (k, e) in t.k.iter().zip(&t.e) {
                    let v = d[(k - KD0) as usize] * e;
                    sum += v;
                    vals.push(v);
                }
            }
            let rot = if sum.norm() > 0.0 {
                sum.conj() / sum.norm()
            } else {
                Complex32::new(1.0, 0.0)
            };
            let mag: f32 = d.iter().map(|v| v.norm()).sum::<f32>() / d.len() as f32;
            let g = if mag > 0.0 { 4.0 / mag } else { 1.0 };
            if fit.total >= 1.4 {
                let mu_v: Complex32 =
                    vals.iter().map(|v| v * rot * g).sum::<Complex32>() / vals.len() as f32;
                let var: f32 = vals
                    .iter()
                    .map(|v| (v * rot * g - mu_v).norm_sqr())
                    .sum::<f32>()
                    / vals.len() as f32;
                snr_m += f64::from(mu_v.norm_sqr());
                snr_v += f64::from(var);
                snr_n += 1;
            }
            let mut llr = vec![0f32; SLOT_BITS];
            for k in 1..=SLOT_SYMS as i64 {
                let v = d[(k - KD0) as usize] * rot * g;
                llr[(2 * k - 2) as usize] = -v.im;
                llr[(2 * k - 1) as usize] = -v.re;
            }
            infos.push((s, fit.kind, llr));
        }
        if snr_n > 0 && snr_v > 0.0 {
            res.snr_db = Some((10.0 * (snr_m / snr_v).log10() + 3.0) as f32);
        }
        self.y = y;
        // pass 1: the synchronisation bursts
        let scr0 = scrambler_init(0, 0, 0);
        for (s, kind, llr) in &infos {
            if *kind != Burst::Sync {
                continue;
            }
            let Some(t1) = decode_channel(&llr[SB_SB..SB_SB + 120], BSCH, scr0) else {
                self.cell.blocks_bad += 1;
                continue;
            };
            let mut sy = Sync::default();
            if parse_sync(&t1, &mut sy) != Parsed::Ok {
                self.cell.blocks_bad += 1;
                continue;
            }
            self.cell.blocks_ok += 1;
            let abs =
                ((i64::from(sy.mn) - 1) * 18 + i64::from(sy.fn_) - 1) * 4 + i64::from(sy.tn) - 1;
            self.cell.sync_ref = Some((self.buf_start as i64 + s, abs));
            self.on_sync(sy);
        }
        let Some(sy) = self.cell.sync else { return res };
        let scr = scrambler_init(sy.mcc, sy.mnc, sy.colour_code);
        // pass 2: access assignment and signalling blocks
        for (s, kind, llr) in &infos {
            let (tn, fn_) = match self.cell.sync_ref {
                Some((ref_s, ref_abs)) => {
                    let k = ((self.buf_start as i64 + s - ref_s) as f64 / SLOT_SAMPLES as f64)
                        .round() as i64;
                    let a = (ref_abs + k).rem_euclid(4320);
                    ((a % 4) as usize + 1, ((a / 4) % 18) as usize + 1)
                }
                None => (0, 0),
            };
            let mut bb = [0f32; 30];
            if *kind == Burst::Sync {
                bb.copy_from_slice(&llr[SB_BB..SB_BB + 30]);
            } else {
                bb[..14].copy_from_slice(&llr[NB_BB1..NB_BB1 + 14]);
                bb[14..].copy_from_slice(&llr[NB_BB2..NB_BB2 + 16]);
            }
            let usage = decode_aach(&bb, scr).map(|aa| aach_dl_usage(aa, fn_ == 18));
            if let (Some(u), true) = (usage, tn >= 1) {
                if u >= 0 && self.cell.usage[tn - 1] != u {
                    self.cell.usage[tn - 1] = u;
                    self.dirty = true;
                }
                if u >= 4 {
                    self.cell.traffic_slots[tn - 1] += 1;
                }
            }
            let mut blocks: Vec<(Vec<f32>, ChanSpec)> = Vec::new();
            match kind {
                Burst::Sync => blocks.push((llr[SB_BKN2..SB_BKN2 + 216].to_vec(), SCH_HD)),
                Burst::Half => {
                    blocks.push((llr[NB_BKN1..NB_BKN1 + 216].to_vec(), SCH_HD));
                    blocks.push((llr[NB_BKN2..NB_BKN2 + 216].to_vec(), SCH_HD));
                }
                Burst::Full => {
                    if usage.is_none_or(|u| u < 4) {
                        let mut v = llr[NB_BKN1..NB_BKN1 + 216].to_vec();
                        v.extend_from_slice(&llr[NB_BKN2..NB_BKN2 + 216]);
                        blocks.push((v, SCH_F));
                    }
                }
            }
            for (l, c) in blocks {
                match decode_channel(&l, c, scr) {
                    Some(t1) => {
                        self.cell.blocks_ok += 1;
                        self.mac_block(&t1);
                    }
                    None => self.cell.blocks_bad += 1,
                }
            }
        }
        let _ = FREQ_CORR;
        res
    }

    fn on_sync(&mut self, s: Sync) {
        let changed = self
            .cell
            .sync
            .is_none_or(|o| o.mcc != s.mcc || o.mnc != s.mnc || o.colour_code != s.colour_code);
        self.cell.sync = Some(s);
        if changed {
            self.dirty = true;
            let d = Decode::new(
                super::ID,
                format!(
                    "TETRA cell MCC {} MNC {}, colour code {}",
                    s.mcc, s.mnc, s.colour_code
                ),
            )
            .field("mcc", s.mcc)
            .field("mnc", s.mnc)
            .field("colour_code", s.colour_code)
            .field("system_code", s.system_code)
            .field("sharing_mode", s.sharing_mode)
            .field("cell_load", s.cell_load);
            self.emit_once(format!("sync {} {} {}", s.mcc, s.mnc, s.colour_code), d);
        }
    }

    fn mac_block(&mut self, t1: &[u8]) {
        let mut nwrk = [Nwrk::default(); 4];
        let mut nbr = [Neighbour::default(); 16];
        let mut o = Out {
            blk: Default::default(),
            nwrk: &mut nwrk,
            nbr: &mut nbr,
        };
        parse_block(t1, &mut o);
        let blk = o.blk;
        self.cell.encrypted += blk.encrypted.max(0) as u64;
        for (a, b) in self.cell.by_pd.iter_mut().zip(blk.by_pd) {
            *a += b.max(0) as u64;
        }
        if blk.sysinfo != 0 {
            self.on_sysinfo(blk.si);
        }
        let nn = (blk.n_nwrk as usize).min(nwrk.len());
        for w in nwrk.iter().take(nn) {
            let first = w.nbr_first as usize;
            let list: Vec<Neighbour> = nbr
                .iter()
                .skip(first)
                .take(w.nbr_count as usize)
                .copied()
                .collect();
            self.on_nwrk(*w, list);
        }
        if blk.encrypted > 0 || blk.n_call > 0 {
            self.dirty = true;
        }
        for c in blk.call.iter().take(blk.n_call.clamp(0, 4) as usize) {
            // the group and subscriber addresses stay inside onair_tetra (see `CallInfo`): only the call and its encryption are shown
            let d = Decode::new(
                super::ID,
                format!(
                    "TETRA call {} on timeslots {:04b}{}",
                    c.call_id,
                    c.slots & 15,
                    if c.enc == 1 {
                        ", end-to-end encrypted"
                    } else {
                        ""
                    }
                ),
            )
            .field("call_id", c.call_id)
            .field(
                "encrypted",
                if c.enc == 1 {
                    "yes"
                } else if c.enc == 0 {
                    "no"
                } else {
                    "not stated"
                },
            );
            self.emit_once(format!("call {} {}", c.call_id, c.kind), d);
        }
    }

    fn on_sysinfo(&mut self, si: Sysinfo) {
        let changed = self.cell.si.is_none_or(|o| o != si);
        self.cell.si = Some(si);
        if !changed {
            return;
        }
        self.dirty = true;
        let dl = dl_carrier_hz(si.band, si.main_carrier, si.offset);
        let ul = ul_carrier_hz(
            si.band,
            si.main_carrier,
            si.offset,
            si.duplex,
            si.reverse != 0,
        );
        let mut b = [0u8; 256];
        let n = service_text(si.bs_service, &mut b);
        let services = buf_text(&b[..n]);
        let sec = security(&si);
        let sec_text = if sec & 1 == 0 {
            "not stated".to_string()
        } else {
            let class = if sec & 16 != 0 {
                3
            } else if sec & 8 != 0 {
                2
            } else {
                1
            };
            format!(
                "class {class}{}",
                if sec & 2 != 0 {
                    ", authentication required"
                } else {
                    ""
                }
            )
        };
        let enc = si.bs_service & 2 != 0;
        let d = Decode::new(
            super::ID,
            format!(
                "TETRA SYSINFO: LA {}, carrier {} ({:.4} MHz), {}",
                si.la,
                si.main_carrier,
                dl / 1e6,
                if enc {
                    "air interface encryption"
                } else {
                    "no encryption"
                }
            ),
        )
        .field("location_area", si.la)
        .field("carrier", si.main_carrier)
        .field("downlink_mhz", format!("{:.4}", dl / 1e6))
        .field(
            "uplink_mhz",
            if ul > 0.0 {
                format!("{:.4}", ul / 1e6)
            } else {
                "-".into()
            },
        )
        .field("band", si.band)
        .field("services", services)
        .field("security", sec_text)
        .field("encryption", if enc { "yes" } else { "no" })
        .field("hyperframe", si.hyperframe_or_cck)
        .field("ms_tx_max", si.ms_tx_pwr_max)
        .field("rx_level_min", si.rx_lev_access_min);
        self.emit_once(
            format!(
                "si {} {} {} {}",
                si.la, si.main_carrier, si.bs_service, si.opt_value
            ),
            d,
        );
    }

    fn on_nwrk(&mut self, w: Nwrk, list: Vec<Neighbour>) {
        if w.has_time != 0 {
            let mut b = [0u8; 64];
            let n = network_time_text(w.time48, &mut b);
            if n > 0 {
                let t = buf_text(&b[..n]);
                if self.cell.time_text.is_empty() {
                    let d =
                        Decode::new(super::ID, format!("TETRA network time {t}")).field("time", &t);
                    self.emit_once("time".into(), d);
                }
                if t != self.cell.time_text {
                    self.cell.time_text = t;
                    self.dirty = true;
                }
            }
        }
        for nb in &list {
            let f = if nb.has_ext != 0 {
                dl_carrier_hz(nb.band, nb.carrier, nb.offset)
            } else {
                0.0
            };
            let mut s = format!(
                "TETRA neighbour cell {}: carrier {}",
                nb.cell_id, nb.carrier
            );
            if f > 0.0 {
                s.push_str(&format!(" ({:.4} MHz)", f / 1e6));
            }
            if nb.la >= 0 {
                s.push_str(&format!(", LA {}", nb.la));
            }
            let d = Decode::new(super::ID, s)
                .field("cell_id", nb.cell_id)
                .field("carrier", nb.carrier)
                .field("location_area", nb.la)
                .field("synchronised", nb.synced != 0)
                .field("cell_load", nb.cell_load);
            self.emit_once(format!("nbr {} {} {}", nb.cell_id, nb.carrier, nb.la), d);
        }
        if !list.is_empty() && list != self.cell.nbrs {
            self.cell.nbrs = list;
            self.dirty = true;
        }
        self.cell.nwrk = Some(w);
    }

    fn cell_table(&self) -> TableOut {
        let mut rows: Vec<Vec<String>> = Vec::new();
        let mut kv = |k: &str, v: String| rows.push(vec![k.to_string(), v]);
        if let Some(s) = &self.cell.sync {
            kv("MCC / MNC", format!("{} / {}", s.mcc, s.mnc));
            kv("Colour code", s.colour_code.to_string());
        }
        if let Some(si) = &self.cell.si {
            kv("Location area", si.la.to_string());
            kv(
                "Downlink",
                format!(
                    "{:.4} MHz",
                    dl_carrier_hz(si.band, si.main_carrier, si.offset) / 1e6
                ),
            );
            let mut b = [0u8; 256];
            let n = service_text(si.bs_service, &mut b);
            kv("Services", buf_text(&b[..n]));
        }
        if !self.cell.time_text.is_empty() {
            kv("Network time", self.cell.time_text.clone());
        }
        for tn in 0..4 {
            let u = self.cell.usage[tn];
            let t = buf_text(dl_usage_text(u))
                .trim_end_matches('\0')
                .to_string();
            kv(
                &format!("Timeslot {}", tn + 1),
                format!(
                    "{t}{}",
                    if self.cell.traffic_slots[tn] > 0 {
                        format!(" ({} traffic bursts)", self.cell.traffic_slots[tn])
                    } else {
                        String::new()
                    }
                ),
            );
        }
        kv("Encrypted signalling PDUs", self.cell.encrypted.to_string());
        kv(
            "Blocks good / bad",
            format!("{} / {}", self.cell.blocks_ok, self.cell.blocks_bad),
        );
        TableOut {
            key: "tetra_cell".into(),
            title: "TETRA cell".into(),
            columns: vec!["Item".into(), "Value".into()],
            rows,
        }
    }

    fn nbr_table(&self) -> TableOut {
        TableOut {
            key: "tetra_neighbours".into(),
            title: "TETRA neighbour cells".into(),
            columns: ["Cell", "Carrier", "Downlink (MHz)", "LA", "Load"]
                .iter()
                .map(|s| s.to_string())
                .collect(),
            rows: self
                .cell
                .nbrs
                .iter()
                .map(|n| {
                    vec![
                        n.cell_id.to_string(),
                        n.carrier.to_string(),
                        if n.has_ext != 0 {
                            format!("{:.4}", dl_carrier_hz(n.band, n.carrier, n.offset) / 1e6)
                        } else {
                            "-".into()
                        },
                        if n.la >= 0 {
                            n.la.to_string()
                        } else {
                            "-".into()
                        },
                        n.cell_load.to_string(),
                    ]
                })
                .collect(),
        }
    }

    pub fn status(&self) -> RxStatus {
        let text = match (&self.cell.sync, self.locked) {
            (Some(s), true) => {
                let mut t = format!("MCC {} MNC {} CC {}", s.mcc, s.mnc, s.colour_code);
                if let Some(si) = &self.cell.si {
                    t.push_str(&format!(", LA {}", si.la));
                }
                t.push_str(&format!(", offset {:+.0} Hz", self.cfo_hz));
                if self.cell.encrypted > 0 {
                    t.push_str(&format!(", {} encrypted PDUs", self.cell.encrypted));
                }
                t
            }
            _ => "searching".into(),
        };
        RxStatus {
            locked: self.locked,
            level_db: self.level_db,
            snr_db: if self.locked { self.snr_db } else { None },
            text,
            decodes: self.decodes,
        }
    }

    /// Signalling blocks decoded and failed, encrypted PDUs, traffic bursts of each timeslot.
    pub fn counts(&self) -> (u64, u64, u64, [u64; 4]) {
        (
            self.cell.blocks_ok,
            self.cell.blocks_bad,
            self.cell.encrypted,
            self.cell.traffic_slots,
        )
    }
}
