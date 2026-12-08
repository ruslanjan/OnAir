// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FY-3 AHRPT and MPT receiver (port of core/src/fy3/fy3_rx.cpp). The channel coding and the
//! instrument frame layouts follow SatDump's fengyun3 plug-in (GPL-3.0-or-later); see THIRD_PARTY.md.
//!
//! Chain: the symbol rate measured when it is not set (the line at the symbol rate in the spectrum of
//! the signal's power), the QPSK demodulator (crate::demod), two independent K = 7 Viterbi decoders
//! whose pair alignment and polarity are found from the path metrics, the differential decoder, the
//! sync word under the eight arrangements of the rails (all eight keep watching, so a quarter-turn
//! slip of the carrier costs a few frames), Reed-Solomon, virtual channels, instruments, pictures.

use super::proto::*;
use crate::ccsds::{PacketDemux, Viterbi, xform};
use crate::demod::{Demod, Mod};
use crate::util::{Picture, sat8};
use onair_core::{
    Complex32, Decode, Error, ImageOut, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use rustfft::num_complex::Complex;
use rustfft::{Fft, FftPlanner};
use std::collections::BTreeMap;
use std::sync::Arc;

pub const MAX_ROWS: usize = 4000;
const SEARCH_SYMS: usize = 40_000;
const ASM: u32 = 0x1ACF_FC1D;
const CODED_BITS: usize = CODED_BYTES * 8;
const RATE_N: usize = 1 << 14;
const RATE_BLOCKS: usize = 48;
const PUB_SEC: f64 = 1.0;
const SUP_SEC: f64 = 0.05;

/// A satellite preset: label, symbol rate, roll-off.
pub struct Preset {
    pub label: &'static str,
    pub rs: f64,
    pub alpha: f64,
}

pub const AHRPT_PRESETS: [Preset; 6] = [
    Preset {
        label: "FY-3C 1701.4 MHz (2.6 Msym/s)",
        rs: 2.6e6,
        alpha: 0.5,
    },
    Preset {
        label: "FY-3A / FY-3B 1704.5 MHz (2.8 Msym/s)",
        rs: 2.8e6,
        alpha: 0.5,
    },
    Preset {
        label: "FY-3G X-band (6 Msym/s)",
        rs: 6e6,
        alpha: 0.35,
    },
    Preset {
        label: "FY-3D X-band (30 Msym/s)",
        rs: 30e6,
        alpha: 0.35,
    },
    Preset {
        label: "FY-3F X-band (38.4 Msym/s)",
        rs: 38.4e6,
        alpha: 0.35,
    },
    Preset {
        label: "FY-3E / FY-3H X-band (38.4 Msym/s)",
        rs: 38.4e6,
        alpha: 0.35,
    },
];
pub const MPT_PRESETS: [Preset; 2] = [
    Preset {
        label: "FY-3A / FY-3B MPT 7750 MHz (18.7 Msym/s)",
        rs: 18.7e6,
        alpha: 0.5,
    },
    Preset {
        label: "FY-3C MPT 7780 MHz (18.7 Msym/s)",
        rs: 18.7e6,
        alpha: 0.5,
    },
];

/// The lowest input rate a symbol rate runs at (below the whole width of the signal the skirts are cut).
pub fn work_rate(rs: f64) -> f64 {
    rs * 1.06
}

fn presets(product: u8) -> &'static [Preset] {
    if product == 1 {
        &MPT_PRESETS
    } else {
        &AHRPT_PRESETS
    }
}

/// The candidate symbol rates (and roll-offs) of the automatic search that the sample rate fits.
fn candidates(product: u8, rate: f64) -> Vec<(f64, f64)> {
    let mut v: Vec<(f64, f64)> = Vec::new();
    for p in presets(product) {
        if rate >= work_rate(p.rs) && !v.iter().any(|c| c.0 == p.rs) {
            v.push((p.rs, p.alpha));
        }
    }
    v
}

/// The symbol rate line in the spectrum of |x|^2 (the signal's power is cyclostationary at the
/// symbol rate; a carrier offset does not move it).
struct RateMeter {
    fft: Arc<dyn Fft<f32>>,
    buf: Vec<Complex<f32>>,
    psd: Vec<f64>,
    fill: usize,
    blocks: usize,
}

impl RateMeter {
    fn new() -> Self {
        RateMeter {
            fft: FftPlanner::<f32>::new().plan_fft_forward(RATE_N),
            buf: Vec::with_capacity(RATE_N),
            psd: vec![0.0; RATE_N / 2],
            fill: 0,
            blocks: 0,
        }
    }
    /// One sample; true when enough blocks are summed.
    fn push(&mut self, x: Complex32) -> bool {
        self.buf.push(Complex::new(x.norm_sqr(), 0.0));
        self.fill += 1;
        if self.fill < RATE_N {
            return false;
        }
        self.fill = 0;
        let mean = self.buf.iter().map(|c| c.re as f64).sum::<f64>() / RATE_N as f64;
        for (i, c) in self.buf.iter_mut().enumerate() {
            let w = 0.5 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / RATE_N as f64).cos();
            *c = Complex::new(((c.re as f64 - mean) * w) as f32, 0.0);
        }
        self.fft.process(&mut self.buf);
        for (p, c) in self.psd.iter_mut().zip(&self.buf) {
            let v = c.norm_sqr() as f64;
            if v.is_finite() {
                *p += v;
            }
        }
        self.buf.clear();
        self.blocks += 1;
        self.blocks >= RATE_BLOCKS
    }
    /// The candidate whose line stands clearest (ratio over the floor > 2.5): its rate (snapped to the
    /// candidate within 0.3 %), its roll-off and the ratio.
    fn result(&self, rate: f64, cands: &[(f64, f64)]) -> Option<(f64, f64, f64)> {
        let bin = rate / RATE_N as f64;
        let half = RATE_N / 2;
        let mut best: Option<(f64, f64, f64)> = None;
        for &(r, a) in cands {
            if rate < 1.1 * r || r * 1.05 >= rate / 2.0 {
                continue;
            }
            let lo = ((r * 0.97 / bin).floor() as usize).max(2);
            let hi = ((r * 1.03 / bin).ceil() as usize).min(half - 2);
            if hi <= lo + 2 {
                continue;
            }
            let (mut pk, mut pv) = (lo, -1.0);
            for k in lo..=hi {
                if self.psd[k] > pv {
                    pv = self.psd[k];
                    pk = k;
                }
            }
            let fl0 = ((r * 0.5 / bin) as usize).max(2);
            let fl1 = ((r * 1.4 / bin) as usize).min(half - 1);
            let ex = ((r * 0.05 / bin) as usize).max(3);
            let (mut fl, mut cnt) = (0.0, 0usize);
            for k in fl0..=fl1 {
                if k.abs_diff(pk) > ex {
                    fl += self.psd[k];
                    cnt += 1;
                }
            }
            if cnt < 8 {
                continue;
            }
            let ratio = pv / (fl / cnt as f64).max(1e-30);
            let (l, m, u) = (self.psd[pk - 1], self.psd[pk], self.psd[pk + 1]);
            let den = l - 2.0 * m + u;
            let frac = if den < 0.0 {
                (0.5 * (l - u) / den).clamp(-0.5, 0.5)
            } else {
                0.0
            };
            let meas = (pk as f64 + frac) * bin;
            let rs = if (meas - r).abs() < 0.003 * r {
                r
            } else {
                meas
            };
            if ratio > 2.5 && best.is_none_or(|b| ratio > b.2) {
                best = Some((rs, a, ratio));
            }
        }
        best
    }
}

struct Stream {
    sync: Option<FrameSync>,
    mersi: Option<MersiReader>,
    last_counter: Option<u32>,
    demux: PacketDemux,
}

struct Img {
    inst: Inst,
    pic: Picture,
    have_line: bool,
    last_ms: u32,
    last_idx: usize,
    have_t: bool,
    t0: f64,
    last_seg: i64,
    cur_scan: Option<(u64, i64)>,
}

impl Img {
    fn new(inst: Inst) -> Self {
        Img {
            inst,
            pic: Picture::new(inst.key(), inst.name(), inst.width(), inst.kept(), MAX_ROWS),
            have_line: false,
            last_ms: 0,
            last_idx: 0,
            have_t: false,
            t0: 0.0,
            last_seg: -1,
            cur_scan: None,
        }
    }
    /// The place of a scan (MERSI) or a line (MWRI) from its time, `period` seconds apart.
    fn place_by_time(&mut self, time: f64, period: f64) -> i64 {
        let seg = if time > 0.0 && self.have_t {
            let s = ((time - self.t0) / period).round() as i64;
            if s <= self.last_seg || s > self.last_seg + 400 {
                self.last_seg + 1
            } else {
                s
            }
        } else {
            if time > 0.0 {
                self.have_t = true;
                self.t0 = time - (self.last_seg + 1) as f64 * period;
            }
            self.last_seg + 1
        };
        self.last_seg = seg;
        seg
    }
}

#[derive(Default, Clone, Copy)]
struct InstStat {
    frames: u64,
    units: u64,
}

pub struct Fy3Receiver {
    id: ModeId,
    product: u8,
    rate: f64,
    // settings
    preset: usize,
    rs_user: f64,
    view: String,
    // rate
    rs: f64,
    alpha: f64,
    rs_measured: f64,
    auto_idx: usize,
    meter: Option<RateMeter>,
    dem: Demod,
    // code search
    sym_abs: u64,
    sb_i: Vec<i8>,
    sb_q: Vec<i8>,
    buf_start: u64,
    hold: u64,
    rail_locked: bool,
    rail_t: [usize; 2],
    rail_q: [f32; 2],
    hyp: usize,
    phase_abs: u64,
    first: Option<(i8, i8)>,
    vit: [Viterbi; 2],
    dd: [DiffDecoder; 8],
    sr_w: [u32; 8],
    bit_cnt: i64,
    last_hit: [i64; 8],
    confirm: [u32; 8],
    // frames
    sr: u32,
    in_frame: bool,
    inv: bool,
    frame_lock: bool,
    frame_bits: usize,
    misses: u32,
    since_frame: u64,
    frame: Vec<u8>,
    // instruments
    streams: BTreeMap<u32, Stream>,
    imgs: BTreeMap<Inst, Img>,
    inst_stat: BTreeMap<Inst, InstStat>,
    vc_frames: BTreeMap<u32, u64>,
    // counters
    frames_ok: u64,
    frames_bad: u64,
    rs_corrected: u64,
    asm_hits: u64,
    lines: u64,
    scid: Option<u32>,
    last_vcdu: Option<(u32, u32, u32)>,
    onboard_ms: Option<u32>,
    // time
    n_in: u64,
    next_pub: u64,
    next_sup: u64,
    last_good: Option<u64>,
    rail_at: u64,
    start: u64,
    last_acq: u64,
    pending: Vec<Decode>,
}

impl Fy3Receiver {
    /// `product` 0 AHRPT, 1 MPT; `rate` the input sample rate.
    pub fn new(id: ModeId, product: u8, rate: f64) -> Self {
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            1.0
        };
        let mut r = Fy3Receiver {
            id,
            product: product.min(1),
            rate,
            preset: 0,
            rs_user: 0.0,
            view: "colour".into(),
            rs: 2.6e6,
            alpha: 0.5,
            rs_measured: 0.0,
            auto_idx: 0,
            meter: None,
            dem: Demod::new(rate, 2.6e6, Mod::Qpsk, 0.5),
            sym_abs: 0,
            sb_i: Vec::new(),
            sb_q: Vec::new(),
            buf_start: 0,
            hold: 0,
            rail_locked: false,
            rail_t: [0; 2],
            rail_q: [0.0; 2],
            hyp: 0,
            phase_abs: 0,
            first: None,
            vit: [Viterbi::new(), Viterbi::new()],
            dd: [DiffDecoder::default(); 8],
            sr_w: [0; 8],
            bit_cnt: 0,
            last_hit: [0; 8],
            confirm: [0; 8],
            sr: 0,
            in_frame: false,
            inv: false,
            frame_lock: false,
            frame_bits: 0,
            misses: 0,
            since_frame: 0,
            frame: vec![0; CODED_BYTES],
            streams: BTreeMap::new(),
            imgs: BTreeMap::new(),
            inst_stat: BTreeMap::new(),
            vc_frames: BTreeMap::new(),
            frames_ok: 0,
            frames_bad: 0,
            rs_corrected: 0,
            asm_hits: 0,
            lines: 0,
            scid: None,
            last_vcdu: None,
            onboard_ms: None,
            n_in: 0,
            next_pub: 0,
            next_sup: 0,
            last_good: None,
            rail_at: 0,
            start: 0,
            last_acq: 0,
            pending: Vec::new(),
        };
        r.restart();
        r
    }

    // ---- accessors (tests)
    pub fn frames_ok(&self) -> u64 {
        self.frames_ok
    }
    pub fn frames_bad(&self) -> u64 {
        self.frames_bad
    }
    pub fn symbol_rate(&self) -> f64 {
        self.rs
    }
    pub fn measured_rate(&self) -> f64 {
        self.rs_measured
    }
    pub fn satellite(&self) -> Option<&'static str> {
        self.scid.and_then(sat_index_by_scid).map(|i| SATS[i].name)
    }
    pub fn picture(&self, inst: Inst) -> Option<&Picture> {
        self.imgs.get(&inst).map(|i| &i.pic)
    }
    pub fn rail_arrangement(&self) -> Option<usize> {
        self.rail_locked.then_some(self.hyp)
    }

    fn sec(&self, s: f64) -> u64 {
        (s * self.rate) as u64
    }

    // ---- set-up
    fn pick_rate(&mut self) {
        let ps = presets(self.product);
        if self.rs_user > 0.0 {
            self.rs = self.rs_user;
            self.alpha = ps
                .iter()
                .find(|p| (p.rs - self.rs).abs() < 0.01 * self.rs)
                .map(|p| p.alpha)
                .unwrap_or(if self.rs < 10e6 { 0.5 } else { 0.35 });
        } else if self.preset > 0 {
            let p = &ps[(self.preset - 1).min(ps.len() - 1)];
            self.rs = p.rs;
            self.alpha = p.alpha;
        } else {
            let c = candidates(self.product, self.rate);
            let (r, a) = if c.is_empty() {
                (ps[0].rs, ps[0].alpha)
            } else {
                c[self.auto_idx % c.len()]
            };
            self.rs = r;
            self.alpha = a;
        }
    }

    fn want_rate_search(&self) -> bool {
        if self.rs_user > 0.0 || self.preset > 0 {
            return false;
        }
        candidates(self.product, self.rate)
            .iter()
            .filter(|c| self.rate >= 1.1 * c.0)
            .count()
            >= 2
    }

    fn rate_fits(&self) -> bool {
        self.rate >= work_rate(self.rs) - 1.0
    }

    /// Back to the start: the symbol rate (measured or picked), a new demodulator, a new code search.
    fn restart(&mut self) {
        self.pick_rate();
        self.rs_measured = 0.0;
        self.meter = self.want_rate_search().then(RateMeter::new);
        self.new_demod();
    }

    fn new_demod(&mut self) {
        self.dem = Demod::new(self.rate, self.rs, Mod::Qpsk, self.alpha);
        self.start = self.n_in;
        self.last_acq = self.n_in;
        self.reset_chain();
    }

    fn reset_chain(&mut self) {
        self.sb_i.clear();
        self.sb_q.clear();
        self.hold = 0;
        self.rail_locked = false;
        self.first = None;
        self.vit[0].reset();
        self.vit[1].reset();
        self.sr = 0;
        self.in_frame = false;
        self.frame_lock = false;
        self.frame_bits = 0;
        self.misses = 0;
        self.since_frame = 0;
        self.rail_q = [0.0; 2];
    }

    fn rate_done(&mut self) {
        let cands = candidates(self.product, self.rate);
        let res = self
            .meter
            .as_ref()
            .and_then(|m| m.result(self.rate, &cands));
        self.meter = None;
        match res {
            Some((rs, a, _)) => {
                self.rs = rs;
                self.alpha = a;
                self.rs_measured = rs;
            }
            None => {
                self.auto_idx += 1;
                self.pick_rate();
            }
        }
        self.new_demod();
    }

    // ---- the two-rail code
    fn soft(&mut self, i: i8, q: i8) {
        self.sym_abs += 1;
        if self.rail_locked {
            self.live_symbol(i, q);
            return;
        }
        if self.hold > 0 {
            self.hold -= 1;
            return;
        }
        if self.sb_i.is_empty() {
            self.buf_start = self.sym_abs - 1;
        }
        self.sb_i.push(i);
        self.sb_q.push(q);
        if self.sb_i.len() >= SEARCH_SYMS {
            self.rail_search();
            self.sb_i.clear();
            self.sb_q.clear();
            if !self.rail_locked {
                self.hold = (self.rs * 0.15) as u64;
            }
        }
    }

    /// The pairing and polarity of each rail's code from the path metrics, then the arrangement of the
    /// rails from the sync word in the decoded bits.
    fn rail_search(&mut self) {
        // pairings a half turn apart decode the same code complemented (the differential decoder takes
        // that out): of the 8 symmetries 4 differ, with 2 alignments 8 hypotheses a rail
        const KT: [usize; 4] = [0, 1, 4, 5];
        let n = self.sb_i.len();
        let rails = [&self.sb_i, &self.sb_q];
        let mut sc = [[0f64; 8]; 2];
        for r in 0..2 {
            let rail = rails[r];
            for a in 0..2 {
                let mut s = 0f64;
                let mut k = a;
                while k + 1 < n {
                    s += (rail[k] as f64).abs() + (rail[k + 1] as f64).abs();
                    k += 2;
                }
                let nrm = s.max(1.0);
                for (ti, &t) in KT.iter().enumerate() {
                    let mut v = Viterbi::new();
                    let mut k = a;
                    while k + 1 < n {
                        let (oa, ob) = xform(t, rail[k] as i32, rail[k + 1] as i32);
                        v.push(oa, ob);
                        if v.out().len() > 8192 {
                            v.out().clear();
                        }
                        k += 2;
                    }
                    sc[r][a * 4 + ti] = v.score() / nrm;
                }
            }
        }
        // the alignment where both rails have a code
        let (mut best_tot, mut ba, mut bti) = (f64::MIN, 0usize, [0usize; 2]);
        for a in 0..2 {
            let mut t = [0usize; 2];
            for (r, tr) in t.iter_mut().enumerate() {
                for k in 1..4 {
                    if sc[r][a * 4 + k] > sc[r][a * 4 + *tr] {
                        *tr = k;
                    }
                }
            }
            let tot = sc[0][a * 4 + t[0]] + sc[1][a * 4 + t[1]];
            if tot > best_tot {
                best_tot = tot;
                ba = a;
                bti = t;
            }
        }
        let bt = [KT[bti[0]], KT[bti[1]]];
        let mut found = true;
        for r in 0..2 {
            let me = ba * 4 + bti[r];
            let q = sc[r][me];
            // the wrong pairings all decode noise and score alike; the right one must stand clear
            let others: Vec<f64> = (0..8).filter(|&i| i != me).map(|i| sc[r][i]).collect();
            let mean = others.iter().sum::<f64>() / 7.0;
            let mx = others.iter().copied().fold(f64::MIN, f64::max);
            let var = others.iter().map(|v| (v - mean) * (v - mean)).sum::<f64>() / 6.0;
            let sd = var.sqrt().max(0.0015);
            self.rail_q[r] = ((q - mean) / 0.25).clamp(0.0, 1.0) as f32;
            if !(q - mx > 3.0 * sd && q - mean > 8.0 * sd) {
                found = false;
            }
        }
        if !found {
            return;
        }
        // decode the window with the pairing found; the sync word under the 8 arrangements
        let mut bits: [Vec<u8>; 2] = [Vec::new(), Vec::new()];
        for r in 0..2 {
            let rail = rails[r];
            let mut v = Viterbi::new();
            let mut k = ba;
            while k + 1 < n {
                let (oa, ob) = xform(bt[r], rail[k] as i32, rail[k + 1] as i32);
                v.push(oa, ob);
                k += 2;
            }
            v.flush();
            bits[r] = std::mem::take(v.out());
        }
        let m = bits[0].len().min(bits[1].len());
        let (mut best_h, mut best_pairs) = (None, 0usize);
        for h in 0..8 {
            let mut dd = DiffDecoder::default();
            let mut hits = Vec::new();
            let mut w = 0u32;
            let mut i = 0usize;
            for k in 0..m {
                let (hi, lo) = arrange(h, &mut dd, bits[0][k], bits[1][k]);
                for b in [hi, lo] {
                    w = w << 1 | b as u32;
                    if i >= 31 {
                        let e = (w ^ ASM).count_ones();
                        if e <= 4 || 32 - e <= 4 {
                            hits.push(i);
                        }
                    }
                    i += 1;
                }
            }
            let mut pairs = 0;
            for x in 0..hits.len() {
                for y in x + 1..hits.len() {
                    if hits[y] - hits[x] == CADU_BYTES * 8 {
                        pairs += 1;
                    }
                }
            }
            if pairs > best_pairs {
                best_pairs = pairs;
                best_h = Some(h);
            }
        }
        let Some(h) = best_h else { return };
        self.rail_locked = true;
        self.rail_t = bt;
        self.hyp = h;
        self.phase_abs = (self.buf_start + ba as u64) & 1;
        self.first = None;
        self.vit[0].reset();
        self.vit[1].reset();
        self.dd = [DiffDecoder::default(); 8];
        self.sr_w = [0; 8];
        self.confirm = [0; 8];
        self.last_hit = [0; 8];
        self.bit_cnt = 0;
        self.sr = 0;
        self.in_frame = false;
        self.frame_lock = false;
        self.misses = 0;
        self.since_frame = 0;
        self.rail_at = self.n_in;
    }

    fn live_symbol(&mut self, i: i8, q: i8) {
        let k = self.sym_abs - 1;
        if k & 1 == self.phase_abs {
            self.first = Some((i, q));
            return;
        }
        let Some((fi, fq)) = self.first.take() else {
            return;
        };
        let (a, b) = xform(self.rail_t[0], fi as i32, i as i32);
        self.vit[0].push(a, b);
        let (a, b) = xform(self.rail_t[1], fq as i32, q as i32);
        self.vit[1].push(a, b);
        let n = self.vit[0].out().len().min(self.vit[1].out().len());
        if n == 0 {
            return;
        }
        let o0: Vec<u8> = self.vit[0].out().drain(..n).collect();
        let o1: Vec<u8> = self.vit[1].out().drain(..n).collect();
        for m in 0..n {
            // all eight arrangements run side by side: the one in use feeds the frames, the others
            // watch for the sync word
            for h in 0..8 {
                let (hi, lo) = arrange(h, &mut self.dd[h], o0[m], o1[m]);
                if h == self.hyp {
                    self.frame_bit(hi);
                    self.frame_bit(lo);
                    self.sr_w[h] = self.sr_w[h] << 2 | (hi as u32) << 1 | lo as u32;
                } else {
                    self.watch_bit(h, hi);
                    self.watch_bit(h, lo);
                }
            }
            self.bit_cnt += 2;
        }
    }

    fn watch_bit(&mut self, h: usize, bit: u8) {
        self.sr_w[h] = self.sr_w[h] << 1 | bit as u32;
        let e = (self.sr_w[h] ^ ASM).count_ones();
        if e.min(32 - e) > 4 {
            return;
        }
        let at = self.bit_cnt;
        let frame = (CADU_BYTES * 8) as i64;
        if self.last_hit[h] > 0 && at - self.last_hit[h] > frame + 4 {
            self.confirm[h] = 0;
        }
        if self.last_hit[h] > 0 && (at - self.last_hit[h] - frame).abs() <= 1 {
            self.confirm[h] += 1;
        }
        self.last_hit[h] = at;
        // the arrangement in use has lost its frames and this one finds them: take it
        let stale = self
            .last_good
            .is_none_or(|g| self.n_in.saturating_sub(g) > self.sec(0.15));
        if self.confirm[h] >= 2 && (!self.frame_lock || stale) {
            self.hyp = h;
            self.sr = self.sr_w[h];
            self.in_frame = false;
            self.frame_lock = false;
            self.misses = 0;
            self.since_frame = 0;
            self.confirm = [0; 8];
        }
    }

    // ---- frames
    fn frame_bit(&mut self, bit: u8) {
        self.sr = self.sr << 1 | bit as u32;
        self.since_frame += 1;
        if self.in_frame {
            let v = bit ^ self.inv as u8;
            let by = &mut self.frame[self.frame_bits >> 3];
            *by = *by << 1 | v;
            self.frame_bits += 1;
            if self.frame_bits == CODED_BITS {
                self.in_frame = false;
                self.got_frame();
                self.since_frame = 0;
            }
            return;
        }
        let e = (self.sr ^ ASM).count_ones();
        let ei = 32 - e;
        if self.frame_lock {
            if self.since_frame < 32 {
                return;
            }
            if e.min(ei) <= 10 {
                self.misses = 0;
            } else {
                self.misses += 1;
            }
            if self.misses > 4 {
                self.frame_lock = false;
            } else {
                if e.min(ei) <= 10 {
                    self.inv = ei < e;
                }
                self.start_frame();
                return;
            }
        }
        if e <= 3 || ei <= 3 {
            self.inv = ei < e;
            self.start_frame();
            self.frame_lock = true;
            self.misses = 0;
        }
    }

    fn start_frame(&mut self) {
        self.in_frame = true;
        self.frame_bits = 0;
        self.frame.fill(0);
        self.asm_hits += 1;
    }

    fn got_frame(&mut self) {
        let Some(c) = decode_cadu(&self.frame) else {
            self.frames_bad += 1;
            return;
        };
        self.frames_ok += 1;
        self.rs_corrected += c.rs_errors as u64;
        self.last_good = Some(self.n_in);
        self.on_cadu(c);
    }

    // ---- virtual channels and instruments
    fn img(&mut self, inst: Inst) -> &mut Img {
        if !self.imgs.contains_key(&inst) {
            let sat = self.satellite().unwrap_or("FY-3");
            self.pending.push(
                Decode::new(self.id, format!("{sat} {}: picture started", inst.name()))
                    .field("satellite", sat)
                    .field("instrument", inst.name())
                    .field("channels", inst.channels())
                    .field("width", inst.width()),
            );
        }
        self.imgs.entry(inst).or_insert_with(|| Img::new(inst))
    }

    fn place_virr(&mut self, l: &VirrLine) {
        let im = self.img(Inst::Virr);
        let idx = if im.have_line {
            let mut d = l.ms as f64 - im.last_ms as f64;
            if d < -43_200_000.0 {
                d += 86_400_000.0;
            }
            let n = (d / VIRR_LINE_MS).round() as i64;
            if n < 0 {
                return;
            }
            if n > 20000 {
                im.last_idx + 1
            } else {
                im.last_idx + n as usize
            }
        } else {
            0
        };
        im.have_line = true;
        im.last_ms = l.ms;
        im.last_idx = idx;
        im.pic.set_line16(idx, &l.px, 2);
        self.lines += 1;
        self.onboard_ms = Some(l.ms);
        self.inst_stat.entry(Inst::Virr).or_default().units += 1;
    }

    fn place_mersi(&mut self, inst: Inst, r: &MersiRow) {
        let im = self.img(inst);
        let seg = match im.cur_scan {
            Some((s, seg)) if s == r.scan => seg,
            _ => {
                let seg = im.place_by_time(r.time, MERSI_SCAN_SEC);
                im.cur_scan = Some((r.scan, seg));
                seg
            }
        };
        let w = im.pic.width;
        let kept = im.pic.channels;
        if r.ch < kept {
            if let Some(l) = im.pic.line_mut(seg as usize * 10 + r.row) {
                let n = w.min(r.px.len());
                l[r.ch * w..r.ch * w + n].copy_from_slice(&r.px[..n]);
            }
        }
        if r.ch == 0 && r.time > 0.0 {
            self.onboard_ms = Some(((r.time % 86400.0) * 1000.0) as u32);
        }
    }

    fn place_mwri(&mut self, inst: Inst, l: &MwriLine) {
        let period = mwri_cfg(inst).period_sec;
        let im = self.img(inst);
        let idx = im.place_by_time(l.time, period);
        im.pic.set_line16(idx as usize, &l.px, 8);
        self.lines += 1;
        if l.time > 0.0 {
            self.onboard_ms = Some(((l.time % 86400.0) * 1000.0) as u32);
        }
        self.inst_stat.entry(inst).or_default().units += 1;
    }

    fn on_cadu(&mut self, c: Cadu) {
        self.scid = Some(c.scid);
        self.last_vcdu = Some((c.scid, c.vcid, c.counter));
        *self.vc_frames.entry(c.vcid).or_default() += 1;
        if c.vcid == FILL_VCID {
            return;
        }
        let inst = inst_for_vcid(c.scid, c.vcid, self.product);
        let s = self.streams.entry(c.vcid).or_insert_with(|| Stream {
            sync: None,
            mersi: None,
            last_counter: None,
            demux: PacketDemux::default(),
        });
        let gap = s
            .last_counter
            .map(|l| (c.counter.wrapping_sub(l).wrapping_sub(1) & 0xFF_FFFF) as usize)
            .filter(|&g| g > 0 && g < 5000);
        s.last_counter = Some(c.counter);
        if let Some(i) = inst {
            self.inst_stat.entry(i).or_default().frames += 1;
        }
        let mut frames: Vec<Vec<u8>> = Vec::new();
        let mut rows: Vec<MersiRow> = Vec::new();
        let mut collect = |f: &[u8]| frames.push(f.to_vec());
        match inst {
            Some(Inst::Virr) => {
                let fs = s
                    .sync
                    .get_or_insert_with(|| FrameSync::new(VIRR_SYNC, 60, VIRR_FRAME_BYTES * 8));
                if let Some(g) = gap {
                    fs.gap(g * ZONE, &mut collect);
                }
                fs.push(&c.data, &mut collect);
                for f in frames {
                    if let Some(l) = decode_virr_frame(&f) {
                        self.place_virr(&l);
                    }
                }
            }
            Some(i) if i.is_mersi() => {
                let r = s.mersi.get_or_insert_with(|| MersiReader::new(i));
                if let Some(g) = gap {
                    r.gap(g * ZONE, &mut rows);
                }
                let before = r.lines;
                r.push(&c.data, &mut rows);
                let added = r.lines - before;
                self.lines += added;
                self.inst_stat.entry(i).or_default().units += added;
                for row in &rows {
                    self.place_mersi(i, row);
                }
            }
            Some(i) if i.is_mwri() => {
                let mc = mwri_cfg(i);
                let fs = s.sync.get_or_insert_with(|| {
                    FrameSync::new(mc.sync, mc.sync_bits, mc.frame_bytes * 8)
                });
                if let Some(g) = gap {
                    fs.gap(g * ZONE, &mut collect);
                }
                fs.push(&c.data, &mut collect);
                for f in frames {
                    if let Some(l) = decode_mwri_frame(i, &f) {
                        self.place_mwri(i, &l);
                    }
                }
            }
            _ if c.vcid == 12 => {
                let mut pk = Vec::new();
                if c.fhp == 0x7FF || c.fhp < ZONE {
                    s.demux.push(c.counter, 1 << 24, c.fhp, &c.data, &mut pk);
                }
                for p in pk {
                    if let Some(i) = packet_inst(p.apid) {
                        self.inst_stat.entry(i).or_default().units += 1;
                    }
                }
            }
            _ => {}
        }
    }

    // ---- supervision
    fn supervise(&mut self) {
        let now = self.n_in;
        if self.meter.is_some() {
            return;
        }
        let last_good = self.last_good.unwrap_or(0);
        if self.rail_locked && now.saturating_sub(last_good.max(self.rail_at)) > self.sec(0.6) {
            // no frames: search the code again
            self.reset_chain();
        }
        let since = now.saturating_sub(last_good.max(self.start));
        if !self.rail_locked && since > self.sec(12.0) {
            // nothing for a long time: the next symbol rate, the rate measured again
            self.auto_idx += 1;
            self.restart();
            return;
        }
        if !self.rail_locked
            && now.saturating_sub(self.last_acq) > self.sec(2.5)
            && now.saturating_sub(last_good) > self.sec(2.5)
        {
            // the carrier may have been taken from a wrong line: look again
            self.dem.reacquire();
            self.last_acq = now;
        }
    }

    fn state(&self) -> u8 {
        let good = self
            .last_good
            .is_some_and(|g| self.n_in.saturating_sub(g) < self.sec(2.0));
        if good {
            3
        } else if self.frame_lock {
            2
        } else if self.dem.acquired && self.dem.carrier_lock > 0.5 {
            1
        } else {
            0
        }
    }

    fn why_not(&self) -> &'static str {
        if !self.rate_fits() {
            return "the sample rate is too low for this symbol rate";
        }
        if self.meter.is_some() {
            return "measuring the symbol rate";
        }
        if !self.dem.acquired {
            return "looking for the carrier";
        }
        match self.state() {
            3 => "",
            _ if !self.rail_locked => {
                "convolutional code not found (too weak, or the symbol rate is not right)"
            }
            _ if !self.frame_lock => "code locked, no frame sync word",
            _ if self.frames_bad > self.frames_ok => "frames found, Reed-Solomon failing",
            _ => "frames decode only now and then",
        }
    }

    // ---- output
    fn view_image(&self, im: &Img) -> ImageOut {
        let pic = &im.pic;
        let mut out = match (self.view.as_str(), im.inst.colour()) {
            ("colour", Some(ch)) => pic.composite(ch, [false; 3], "colour", "colour"),
            ("colour", None) => pic.channel_image(0, &im.inst.channel_name(0)),
            (v, _) => {
                let c = v
                    .parse::<usize>()
                    .unwrap_or(1)
                    .clamp(1, pic.channels.max(1))
                    - 1;
                pic.channel_image(c, &im.inst.channel_name(c))
            }
        };
        let sat = self.satellite().unwrap_or("FY-3");
        out.title = format!("{sat} {}", out.title);
        out.key = format!("fy3_{}", im.inst.key());
        out
    }

    fn tables(&self) -> Vec<TableOut> {
        let kv = |k: &str, v: String| vec![k.to_string(), v];
        let state = [
            "searching",
            "carrier and symbols",
            "frame sync",
            "frames good",
        ][self.state() as usize];
        let mut rows = vec![
            kv("state", state.into()),
            kv(
                "satellite",
                match (self.satellite(), self.scid) {
                    (Some(s), Some(id)) => format!("{s} (spacecraft {id})"),
                    (None, Some(id)) => format!("unknown (spacecraft {id})"),
                    _ => "-".into(),
                },
            ),
            kv(
                "symbol rate",
                format!(
                    "{:.4} Msym/s{}",
                    self.rs / 1e6,
                    if self.rs_measured > 0.0 {
                        " (measured)"
                    } else if self.rs_user > 0.0 || self.preset > 0 {
                        " (set)"
                    } else {
                        " (first that fits)"
                    }
                ),
            ),
            kv(
                "carrier offset",
                format!("{:+.0} Hz", self.dem.current_cfo()),
            ),
            kv("Es/N0", format!("{:.1} dB", self.dem.snr_db())),
            kv("carrier lock", format!("{:.2}", self.dem.carrier_lock)),
            kv(
                "code",
                if self.rail_locked {
                    format!(
                        "locked (rails {} / {}, arrangement {}, metrics {:.2} / {:.2})",
                        self.rail_t[0], self.rail_t[1], self.hyp, self.rail_q[0], self.rail_q[1]
                    )
                } else {
                    "searching".into()
                },
            ),
            kv(
                "frame sync",
                if self.frame_lock { "yes" } else { "no" }.into(),
            ),
            kv("sync words", self.asm_hits.to_string()),
            kv("frames good", self.frames_ok.to_string()),
            kv("frames failed", self.frames_bad.to_string()),
            kv("RS bytes corrected", self.rs_corrected.to_string()),
            kv("picture rows", self.lines.to_string()),
        ];
        if let Some((s, v, c)) = self.last_vcdu {
            rows.push(kv(
                "last VCDU",
                format!("spacecraft {s}, virtual channel {v}, counter {c}"),
            ));
        }
        if let Some(ms) = self.onboard_ms {
            let s = ms / 1000;
            rows.push(kv(
                "on board",
                format!("{:02}:{:02}:{:02}", s / 3600 % 24, s / 60 % 60, s % 60),
            ));
        }
        let why = self.why_not();
        if !why.is_empty() {
            rows.push(kv("why no frames", why.into()));
        }
        let link = TableOut {
            key: "fy3_link".into(),
            title: format!(
                "{} link",
                if self.product == 1 {
                    "FY-3 MPT"
                } else {
                    "FY-3 AHRPT"
                }
            ),
            columns: vec!["item".into(), "value".into()],
            rows,
        };
        let vc = TableOut {
            key: "fy3_vcid".into(),
            title: "Virtual channels".into(),
            columns: vec!["virtual channel".into(), "frames".into(), "carries".into()],
            rows: self
                .vc_frames
                .iter()
                .map(|(&v, &n)| {
                    let what = if v == FILL_VCID {
                        "fill".to_string()
                    } else {
                        self.scid
                            .and_then(|s| inst_for_vcid(s, v, self.product))
                            .map(|i| i.name().to_string())
                            .unwrap_or_else(|| {
                                if v == 12 {
                                    "packets (MWHS, MWTS, ERM)"
                                } else {
                                    "-"
                                }
                                .into()
                            })
                    };
                    vec![v.to_string(), n.to_string(), what]
                })
                .collect(),
        };
        let inst = TableOut {
            key: "fy3_instruments".into(),
            title: "Instruments".into(),
            columns: vec![
                "instrument".into(),
                "frames".into(),
                "lines / packets".into(),
                "picture".into(),
            ],
            rows: self
                .inst_stat
                .iter()
                .map(|(i, s)| {
                    vec![
                        i.name().into(),
                        s.frames.to_string(),
                        s.units.to_string(),
                        self.imgs
                            .get(i)
                            .map(|m| format!("{} rows", m.pic.height()))
                            .unwrap_or_else(|| "-".into()),
                    ]
                })
                .collect(),
        };
        vec![link, vc, inst]
    }

    fn publish(&mut self, out: &mut RxOutput) {
        out.decodes.append(&mut self.pending);
        let ims: Vec<ImageOut> = self
            .imgs
            .values()
            .filter(|i| i.pic.dirty && i.pic.height() > 0)
            .map(|i| self.view_image(i))
            .collect();
        for i in self.imgs.values_mut() {
            i.pic.dirty = false;
        }
        out.images.extend(ims);
        out.tables.extend(self.tables());
    }

    /// Everything received so far into `out` (tests, end of a recording).
    pub fn flush(&mut self, out: &mut RxOutput) {
        self.publish(out);
    }

    fn feed_block(&mut self, iq: &[Complex32], syms: &mut Vec<(f32, f32)>) {
        syms.clear();
        self.dem.feed(iq, &mut |i, q| syms.push((i, q)));
        for &(i, q) in syms.iter() {
            self.soft(sat8(i * 40.0), sat8(q * 40.0));
        }
    }
}

/// The rails (x, y) of one decoded step under arrangement `h` (bit 0: exchanged, bit 1: y inverted,
/// bit 2: the data pair exchanged), through that arrangement's differential decoder.
#[inline]
fn arrange(h: usize, dd: &mut DiffDecoder, b0: u8, b1: u8) -> (u8, u8) {
    let (x, mut y) = if h & 1 != 0 { (b1, b0) } else { (b0, b1) };
    if h & 2 != 0 {
        y ^= 1;
    }
    let (hi, lo) = dd.push(x, y);
    if h & 4 != 0 { (lo, hi) } else { (hi, lo) }
}

impl Receiver for Fy3Receiver {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !self.rate_fits() {
            self.n_in += iq.len() as u64;
            return;
        }
        let mut syms = Vec::new();
        let step = self.sec(SUP_SEC).clamp(1, 1 << 16) as usize;
        let mut at = 0;
        while at < iq.len() {
            // up to the next supervision point, so the result does not depend on the block size
            let to_sup = (self.next_sup.saturating_sub(self.n_in) as usize).max(1);
            let k = to_sup.min(iq.len() - at);
            let n0 = self.n_in;
            // the rate meter may finish inside the chunk: the rest goes to the demodulator
            if self.meter.is_some() {
                let mut used = 0;
                if let Some(m) = &mut self.meter {
                    for &x in &iq[at..at + k] {
                        used += 1;
                        if m.push(crate::util::finite(x)) {
                            break;
                        }
                    }
                }
                self.n_in = n0 + used as u64;
                if self.meter.as_ref().is_some_and(|m| m.blocks >= RATE_BLOCKS) {
                    self.rate_done();
                }
                at += used;
            } else {
                self.feed_block(&iq[at..at + k], &mut syms);
                self.n_in = n0 + k as u64;
                at += k;
            }
            if self.n_in >= self.next_sup {
                self.next_sup = self.n_in + step as u64;
                self.supervise();
            }
            if self.n_in >= self.next_pub {
                self.next_pub = self.n_in + self.sec(PUB_SEC).max(1);
                self.publish(out);
            }
        }
    }
    fn status(&self) -> RxStatus {
        let name = if self.product == 1 {
            "FY-3 MPT"
        } else {
            "FY-3 AHRPT"
        };
        let sat = self.satellite().unwrap_or("FY-3");
        let text = match self.state() {
            3 => format!(
                "{sat} {}: {} rows, {} frames ({} failed)",
                if self.product == 1 { "MPT" } else { "AHRPT" },
                self.lines,
                self.frames_ok,
                self.frames_bad
            ),
            2 => format!("{name}: frame sync, frames failing"),
            1 => format!(
                "{name}: carrier, {}",
                if self.rail_locked {
                    "code locked, no frame sync"
                } else {
                    "no code lock"
                }
            ),
            _ => format!("searching ({name}): {}", self.why_not()),
        };
        RxStatus {
            locked: self.frame_lock,
            level_db: 20.0 * self.dem.agc.max(1e-6).log10(),
            snr_db: self.dem.acquired.then(|| self.dem.snr_db()),
            text,
            decodes: self.frames_ok,
        }
    }
    fn reset(&mut self) {
        self.n_in = 0;
        self.next_pub = 0;
        self.next_sup = 0;
        self.last_good = None;
        self.auto_idx = 0;
        self.streams.clear();
        self.restart();
    }
    fn params(&self) -> Vec<Param> {
        let ps = presets(self.product);
        let mut opts = vec!["Automatic".to_string()];
        opts.extend(ps.iter().map(|p| p.label.to_string()));
        let refs: Vec<&str> = opts.iter().map(|s| s.as_str()).collect();
        let mut views = vec!["colour".to_string()];
        let maxch = self
            .imgs
            .values()
            .map(|i| i.pic.channels)
            .max()
            .unwrap_or(10)
            .max(10);
        views.extend((1..=maxch).map(|c| c.to_string()));
        let vrefs: Vec<&str> = views.iter().map(|s| s.as_str()).collect();
        let view = if views.contains(&self.view) {
            self.view.clone()
        } else {
            "colour".into()
        };
        vec![
            Param::choice(
                "satellite",
                "Satellite",
                &opts[self.preset.min(ps.len())],
                &refs,
            ),
            Param::float(
                "symbol_rate",
                "Symbol rate (Hz, 0: the preset's or measured)",
                self.rs_user,
                0.0,
                100e6,
            ),
            Param::choice("view", "Picture view (colour or a channel)", &view, &vrefs),
            Param::bool("clear", "New pictures", false),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "satellite" => {
                let ps = presets(self.product);
                let i = if value == "Automatic" {
                    0
                } else {
                    ps.iter()
                        .position(|p| p.label == value)
                        .map(|i| i + 1)
                        .ok_or_else(|| Error::Format(format!("unknown satellite \"{value}\"")))?
                };
                if i != self.preset {
                    self.preset = i;
                    self.auto_idx = 0;
                    self.restart();
                }
                Ok(())
            }
            "symbol_rate" => {
                let v: f64 = value
                    .trim()
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{value}\": not a number")))?;
                if !v.is_finite() || !(0.0..=100e6).contains(&v) {
                    return Err(Error::Format(format!("{v}: 0 .. 100e6")));
                }
                if v != self.rs_user {
                    self.rs_user = v;
                    self.restart();
                }
                Ok(())
            }
            "view" => {
                let ok = value == "colour"
                    || value.parse::<usize>().is_ok_and(|c| (1..=32).contains(&c));
                if !ok {
                    return Err(Error::Format(format!(
                        "\"{value}\": colour or a channel number"
                    )));
                }
                self.view = value.into();
                for i in self.imgs.values_mut() {
                    i.pic.dirty = true;
                }
                Ok(())
            }
            "clear" => {
                if crate::util::parse_bool(value)? {
                    self.imgs.clear();
                    self.lines = 0;
                    for s in self.streams.values_mut() {
                        s.mersi = None;
                        s.sync = None;
                    }
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}
