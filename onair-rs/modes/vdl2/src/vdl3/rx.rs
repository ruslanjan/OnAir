// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! VDL Mode 3 receiver: one 25 kHz VHF channel, the D8PSK bursts of ICAO Annex 10 Vol III 6.4.4.
//!
//! The channel comes in at 0 Hz and 16 samples per symbol; it is low-pass filtered (+-13.5 kHz) and taken at 8 samples per symbol.
//! Two differential correlators look for the S1 and S2 training sequences; the sign of the correlation tells S1 from S1* and S2 from
//! S2* (their phase changes are 180 degrees apart), which holds for carrier offsets up to +-2.6 kHz. A found burst gets its carrier
//! offset and phase from the training, a decision-directed phase loop and differential decoding of the D8PSK decisions. S2* bursts
//! come in four lengths (poll response 16, M uplink 32, handoff check 40, 3T M uplink 128 symbols): the length is where the burst's
//! power ends, before the next training sequence. Then descrambling, Golay (24,12) and, for V/D bursts, the Reed-Solomon (72,62) word:
//! a good word is a data burst, anything else a voice burst (the Mode 3 vocoder is not decoded).

use super::proto::*;
use crate::d8psk::SYMBOL_RATE;
use onair_core::{Complex32, Decode, Param, Receiver, Result, RxOutput, RxStatus, TableOut};
use std::collections::VecDeque;
use std::f64::consts::PI;

/// The receiver's input rate: 16 samples per symbol.
pub const RATE: f64 = 16.0 * SYMBOL_RATE;
pub const DEFAULT_CENTER: f64 = 136.9e6;
/// Samples per symbol after the filter.
const SPS: i64 = 8;
const TAPS: usize = 63;
const CUT_HZ: f64 = 10_000.0;
/// Normalised differential correlation over the 15 phase changes (random D8PSK symbols pass 0.6 several hundred times a second,
/// 0.8 a few times, and those are masked by the burst around them).
const SYNC_THR: f32 = 0.8;
/// Samples after the first crossing in which the peak is looked for.
const WIN: i32 = 12;
const MAX_PAYLOAD: usize = 200;
/// Rms phase error of the decisions in symbol steps (pi/4): above this the burst is noise.
const EVM_MAX: f64 = 0.3;
/// Above this the Golay words may be miscorrected: the burst is shown as weak.
const EVM_GOOD: f64 = 0.25;
/// Noise floor: the quietest 128-sample block of the last 0.3 s.
const FLOOR_BLOCK: usize = 128;
const FLOOR_BLOCKS: usize = 200;
const Z_MAX: usize = 65_536;
const RECENT_MAX: usize = 200;

#[derive(Clone, Copy)]
struct Pend {
    sync_end: i64,
    mu: f64,
    d: Complex32,
    fam: usize,
    m: f32,
}

/// One burst as shown in the table.
#[derive(Clone, Debug)]
pub struct Burst {
    pub time: f64,
    pub kind: Kind,
    pub sync: Sync,
    pub symbols: usize,
    pub info: String,
    pub data: String,
    pub snr_db: f32,
    pub cfo_hz: f32,
    pub evm_pct: f32,
    pub good: bool,
}

fn fir_taps() -> [f32; TAPS] {
    let fc = CUT_HZ / RATE;
    let mut h = [0f32; TAPS];
    let mut s = 0.0;
    for (i, t) in h.iter_mut().enumerate() {
        let x = i as f64 - (TAPS - 1) as f64 / 2.0;
        let sinc = if x.abs() < 1e-9 {
            2.0 * fc
        } else {
            (2.0 * PI * fc * x).sin() / (PI * x)
        };
        let w = 0.54 - 0.46 * (2.0 * PI * i as f64 / (TAPS - 1) as f64).cos();
        *t = (sinc * w) as f32;
        s += sinc * w;
    }
    h.iter_mut().for_each(|t| *t /= s as f32);
    h
}

fn polar(a: f64) -> Complex32 {
    Complex32::new(a.cos() as f32, a.sin() as f32)
}

pub struct Vdl3Rx {
    h: [f32; TAPS],
    /// The filter's noise bandwidth over the symbol rate (SNR as Es/N0).
    noise_bw_ratio: f64,
    hist: [Complex32; 2 * TAPS],
    hpos: usize,
    dec2: bool,
    /// 8 samples per symbol; `z[0]` is sample `z_base`.
    z: Vec<Complex32>,
    z_base: i64,
    floor: f32,
    blk_sum: f32,
    blk_n: usize,
    blk_means: VecDeque<f32>,
    win_left: i32,
    best_m: f32,
    best_idx: i64,
    best_d: Complex32,
    best_fam: usize,
    /// The last symbol of the last good burst: training sequences starting inside it are its own data.
    busy_until: i64,
    pend: VecDeque<Pend>,
    /// Recent training ends (absolute) and their correlation, for the S2* length.
    syncs: VecDeque<(i64, f32)>,
    n_in: u64,
    next_table: u64,
    syncs_found: u64,
    good: u64,
    bad: u64,
    counts: [u64; 8],
    recent: VecDeque<Burst>,
    last_good: f64,
    last_snr: f32,
    last_cfo: f32,
}

impl Default for Vdl3Rx {
    fn default() -> Self {
        Self::new()
    }
}

impl Vdl3Rx {
    pub fn new() -> Vdl3Rx {
        let h = fir_taps();
        Vdl3Rx {
            noise_bw_ratio: h.iter().map(|&t| (t as f64).powi(2)).sum::<f64>() * RATE / SYMBOL_RATE,
            h,
            hist: [Complex32::default(); 2 * TAPS],
            hpos: 0,
            dec2: false,
            z: Vec::new(),
            z_base: 0,
            floor: 0.0,
            blk_sum: 0.0,
            blk_n: 0,
            blk_means: VecDeque::new(),
            win_left: 0,
            best_m: 0.0,
            best_idx: 0,
            best_d: Complex32::default(),
            best_fam: 0,
            busy_until: -1,
            pend: VecDeque::new(),
            syncs: VecDeque::new(),
            n_in: 0,
            next_table: 0,
            syncs_found: 0,
            good: 0,
            bad: 0,
            counts: [0; 8],
            recent: VecDeque::new(),
            last_good: -1e9,
            last_snr: 0.0,
            last_cfo: 0.0,
        }
    }

    fn now(&self) -> f64 {
        self.n_in as f64 / RATE
    }

    /// Linear interpolation, `rel` relative to `z[0]`.
    fn z_at(&self, rel: f64) -> Complex32 {
        let rel = rel.max(0.0);
        let i = rel as usize;
        if i + 1 >= self.z.len() {
            return self.z.last().copied().unwrap_or_default();
        }
        let f = (rel - i as f64) as f32;
        self.z[i] * (1.0 - f) + self.z[i + 1] * f
    }

    /// Differential correlation of the training ending at relative index `r` against S1 (fam 0) or S2 (fam 1).
    fn corr(&self, r: i64, fam: usize) -> (f32, Complex32) {
        let mut d = Complex32::default();
        let n = SYNC_SYMS as i64;
        if r < SPS * (n - 1) || r >= self.z.len() as i64 {
            return (0.0, d);
        }
        let p = sync_phases(if fam == 1 { Sync::S2 } else { Sync::S1 });
        let at = |q: i64| self.z[(r - SPS * (n - 1 - q)) as usize];
        let mut e = 0f32;
        for q in 0..n {
            e += at(q).norm_sqr();
        }
        for q in 0..n - 1 {
            let (a, b) = (at(q), at(q + 1));
            let dp = (p[q as usize + 1] as f64 - p[q as usize] as f64) * PI / 4.0;
            d += b * a.conj() * polar(-dp);
        }
        let m = if e > 0.0 {
            d.norm() / (e * (n - 1) as f32 / n as f32)
        } else {
            0.0
        };
        (if m.is_finite() { m } else { 0.0 }, d)
    }

    fn decode(&mut self, p: Pend, out: &mut RxOutput) {
        let neg = p.d.re < 0.0;
        let sy = match (p.fam, neg) {
            (1, false) => Sync::S2,
            (1, true) => Sync::S2Star,
            (_, false) => Sync::S1,
            (_, true) => Sync::S1Star,
        };
        let ds = if neg { -p.d } else { p.d };
        let fs = (ds.im as f64).atan2(ds.re as f64) / (2.0 * PI); // cycles per symbol
        let ph = sync_phases(sy);
        let lmax = match sy {
            Sync::S2 => MAX_PAYLOAD,
            Sync::S2Star => 128,
            _ => 16,
        };
        let nsym = SYNC_SYMS + lmax + 8;
        let r0 = (p.sync_end - self.z_base - SPS * (SYNC_SYMS as i64 - 1)) as f64 + p.mu;
        let s: Vec<Complex32> = (0..nsym)
            .map(|j| self.z_at(r0 + (SPS as usize * j) as f64) * polar(-2.0 * PI * fs * j as f64))
            .collect();
        let mut rf = Complex32::default();
        let mut e_tr = 0f64;
        for q in 0..SYNC_SYMS {
            rf += s[q] * polar(-(ph[q] as f64) * PI / 4.0);
            e_tr += s[q].norm_sqr() as f64;
        }
        e_tr /= SYNC_SYMS as f64;
        let ph0 = (rf.im as f64).atan2(rf.re as f64);
        // decision-directed loop over the training (known phases) and the payload
        let (mut th, mut om) = (0f64, 0f64);
        let mut d = vec![0u8; nsym];
        let mut err = vec![0f64; nsym];
        for j in 0..nsym {
            let r = s[j] * polar(-(ph0 + th));
            let a = (r.im as f64).atan2(r.re as f64);
            let dj = if j < SYNC_SYMS {
                ph[j]
            } else {
                ((a / (PI / 4.0)).round() as i64).rem_euclid(8) as u8
            };
            let e = (a - dj as f64 * PI / 4.0 + PI).rem_euclid(2.0 * PI) - PI;
            d[j] = dj;
            err[j] = e;
            th += om + 0.2 * e;
            om += 0.02 * e;
        }
        // mean power of payload symbols [a, b), relative to the training
        let pw = |a: usize, b: usize| {
            let (mut v, mut n) = (0f64, 0);
            for k in a..b {
                if let Some(x) = s.get(SYNC_SYMS + k) {
                    v += x.norm_sqr() as f64;
                    n += 1;
                }
            }
            if n > 0 && e_tr > 0.0 {
                v / n as f64 / e_tr
            } else {
                0.0
            }
        };
        let mut l = lmax;
        if sy == Sync::S2Star {
            // only clear training sequences limit the length: a find of 0.8 - 0.9 inside the payload is the payload's own data
            let next_start = self
                .syncs
                .iter()
                .filter(|(q, m)| *m >= 0.9 && *q > p.sync_end + SPS * 4)
                .map(|(q, _)| q - SPS * (SYNC_SYMS as i64 - 1))
                .min()
                .unwrap_or(i64::MAX);
            l = [128usize, 40, 32, 16]
                .into_iter()
                .find(|&c| {
                    p.sync_end + SPS * c as i64 <= next_start && {
                        let (inside, after) = (pw(c - 4, c), pw(c + 2, c + 5));
                        inside > 0.4 && after < 0.5 * inside
                    }
                })
                .unwrap_or(16);
        }
        let mut bits = Vec::with_capacity(3 * l);
        let mut ev = 0f64;
        for k in 0..l {
            let j = SYNC_SYMS + k;
            let b = step_bits((d[j] + 8 - d[j - 1]) % 8);
            bits.extend([(b >> 2) & 1, (b >> 1) & 1, b & 1]);
            ev += err[j] * err[j];
        }
        let evm = (ev / l.max(1) as f64).sqrt() / (PI / 4.0);
        if evm.is_nan() || evm > EVM_MAX {
            return; // noise that looked like a training sequence
        }
        scramble(&mut bits);
        let Some(dec) = decode_payload(sy, l, &bits) else {
            return;
        };
        let Some(kind) = dec.kind else {
            return;
        };
        if dec.golay_ok {
            self.busy_until = p.sync_end + SPS * l as i64; // its last payload symbol
        }
        let time = p.sync_end as f64 / (SPS as f64 * SYMBOL_RATE);
        let level_db = 10.0 * e_tr.max(1e-15).log10();
        let snr_db = (10.0
            * (e_tr / (self.floor as f64).max(1e-15) - 1.0)
                .max(1e-3)
                .log10()
            + 10.0 * self.noise_bw_ratio.log10()) as f32;
        let cfo_hz = (fs * SYMBOL_RATE) as f32;
        let info = info_hex(&dec.info);
        let text = if dec.rs_ok {
            printable_text(&dec.data)
        } else {
            None
        };
        let data_hex = crate::common::hex(if dec.rs_ok { &dec.data } else { &dec.raw });
        let good = dec.golay_ok && evm < EVM_GOOD && (kind != Kind::VdData || dec.rs_ok);
        let what = match kind {
            Kind::VdData => format!(
                "header {info}, data {}",
                text.as_ref()
                    .map(|t| format!("\"{t}\""))
                    .unwrap_or_else(|| "(binary)".into())
            ),
            Kind::VdVoice => format!("header {info}, vocoder frames (not decoded)"),
            Kind::Handoff => format!("handoff {info}"),
            _ => format!("system data {info}"),
        };
        let b = Burst {
            time,
            kind,
            sync: sy,
            symbols: l,
            info: info.clone(),
            data: text.clone().unwrap_or_else(|| data_hex.clone()),
            snr_db,
            cfo_hz,
            evm_pct: (100.0 * evm) as f32,
            good,
        };
        self.recent.push_front(b);
        self.recent.truncate(RECENT_MAX);
        if !good {
            self.bad += 1;
            return;
        }
        self.good += 1;
        if let Some(i) = KINDS.iter().position(|k| *k == kind) {
            self.counts[i] += 1;
        }
        self.last_good = time;
        self.last_snr = snr_db;
        self.last_cfo = cfo_hz;
        let mut dd = Decode::new(
            super::ID,
            format!("{} ({}): {what}", kind.name(), sy.name()),
        )
        .field("kind", kind.name())
        .field("sync", sy.name())
        .field("symbols", l)
        .field("info", &info)
        .field("golay_fixed", dec.golay_fixed)
        .field("level_db", format!("{level_db:.1}"))
        .field("snr_db", format!("{snr_db:.1}"))
        .field("cfo_hz", format!("{cfo_hz:.0}"))
        .field("evm_pct", format!("{:.0}", 100.0 * evm))
        .field("time_s", format!("{time:.4}"));
        if kind == Kind::VdData {
            dd = dd
                .field("rs_fixed", dec.rs_fixed)
                .field("data_hex", &data_hex);
            if let Some(t) = &text {
                dd = dd.field("data_text", t);
            }
        } else if kind == Kind::VdVoice {
            dd = dd.field("raw_hex", &data_hex);
        }
        out.decodes.push(dd);
    }

    fn on_z(&mut self, v: Complex32, out: &mut RxOutput) {
        self.z.push(v);
        self.blk_sum += v.norm_sqr();
        self.blk_n += 1;
        if self.blk_n >= FLOOR_BLOCK {
            self.blk_means.push_back(self.blk_sum / self.blk_n as f32);
            if self.blk_means.len() > FLOOR_BLOCKS {
                self.blk_means.pop_front();
            }
            // digital silence between bursts would keep the squelch shut for ever: the floor is never below 1e-10 (-100 dB)
            self.floor = self
                .blk_means
                .iter()
                .copied()
                .fold(f32::MAX, f32::min)
                .max(1e-10);
            self.blk_sum = 0.0;
            self.blk_n = 0;
        }
        let r = self.z.len() as i64 - 1;
        let a = self.z_base + r;
        let n = SYNC_SYMS as i64;
        if r >= SPS * (n - 1) {
            let (m0, d0) = self.corr(r, 0);
            let (m1, d1) = self.corr(r, 1);
            let fam = (m1 > m0) as usize;
            let (m, dm) = if fam == 1 { (m1, d1) } else { (m0, d0) };
            if self.win_left > 0 {
                if m > self.best_m {
                    (self.best_m, self.best_idx, self.best_d, self.best_fam) = (m, a, dm, fam);
                }
                self.win_left -= 1;
                if self.win_left == 0 {
                    self.found();
                }
            } else if m > SYNC_THR && self.floor > 0.0 {
                let e: f32 = (0..n)
                    .map(|q| self.z[(r - SPS * q) as usize].norm_sqr())
                    .sum();
                if e / n as f32 > 4.0 * self.floor {
                    // squelch: noise alone must not start a burst
                    self.win_left = WIN;
                    (self.best_m, self.best_idx, self.best_d, self.best_fam) = (m, a, dm, fam);
                }
            }
        }
        // in the order found, all with the lookahead of the longest burst, so a good burst masks the finds inside it
        while let Some(&p) = self.pend.front() {
            if a < p.sync_end + SPS * (MAX_PAYLOAD as i64 + 10) + 2
                || (self.pend.len() == 1 && self.win_left > 0)
            {
                break;
            }
            self.pend.pop_front();
            // a training sequence that starts inside the last good burst is that burst's own data
            if p.sync_end - SPS * (n - 1) > self.busy_until {
                self.decode(p, out);
            }
        }
        if self.z.len() > Z_MAX {
            let mut keep = self.z.len() as i64 - SPS * 40;
            for p in &self.pend {
                keep = keep.min(p.sync_end - self.z_base - SPS * (n + 4));
            }
            if keep > 0 {
                self.z.drain(..keep as usize);
                self.z_base += keep;
            }
            let zb = self.z_base;
            self.syncs.retain(|q| q.0 >= zb);
        }
    }

    /// The end of a peak search: the training's end refined to a fraction of a sample.
    fn found(&mut self) {
        let br = self.best_idx - self.z_base;
        let (mm, _) = self.corr(br - 1, self.best_fam);
        let (mp, _) = self.corr(br + 1, self.best_fam);
        let den = (mm - 2.0 * self.best_m + mp) as f64;
        let mu = if den.abs() > 1e-12 {
            (0.5 * (mm - mp) as f64 / den).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        let np = Pend {
            sync_end: self.best_idx,
            mu,
            d: self.best_d,
            fam: self.best_fam,
            m: self.best_m,
        };
        // two finds within 8 symbols are one training sequence: keep the better
        match self.pend.back_mut() {
            Some(b) if self.best_idx - b.sync_end < SPS * 8 => {
                if self.best_m > b.m {
                    *b = np;
                }
            }
            _ => {
                self.pend.push_back(np);
                self.syncs_found += 1;
                if self.pend.len() > 64 {
                    self.pend.pop_front();
                }
            }
        }
        match self.syncs.back_mut() {
            Some(s) if self.best_idx - s.0 < SPS * 8 => {
                if self.best_m > s.1 {
                    *s = (self.best_idx, self.best_m);
                }
            }
            _ => {
                self.syncs.push_back((self.best_idx, self.best_m));
                if self.syncs.len() > 256 {
                    self.syncs.pop_front();
                }
            }
        }
    }

    fn tables(&self, out: &mut RxOutput) {
        let now = self.now();
        let cols = |v: &[&str]| v.iter().map(|s| s.to_string()).collect();
        out.tables.push(TableOut {
            key: "vdl3_bursts".into(),
            title: "VDL3 bursts".into(),
            columns: cols(&[
                "Age s", "Kind", "Sync", "Symbols", "Info", "Data", "SNR dB", "CFO Hz", "EVM %",
                "State",
            ]),
            rows: self
                .recent
                .iter()
                .take(100)
                .map(|b| {
                    vec![
                        format!("{:.1}", now - b.time),
                        b.kind.name().into(),
                        b.sync.name().into(),
                        b.symbols.to_string(),
                        b.info.clone(),
                        crate::common::one_line(&b.data, 64),
                        format!("{:.1}", b.snr_db),
                        format!("{:.0}", b.cfo_hz),
                        format!("{:.0}", b.evm_pct),
                        if b.good { "good" } else { "weak" }.into(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "vdl3_kinds".into(),
            title: "VDL3 burst kinds".into(),
            columns: cols(&["Kind", "Training", "Symbols", "Good"]),
            rows: KINDS
                .iter()
                .zip(self.counts)
                .map(|(k, c)| {
                    vec![
                        k.name().into(),
                        k.sync().name().into(),
                        k.payload_symbols().to_string(),
                        c.to_string(),
                    ]
                })
                .collect(),
        });
    }
}

impl Receiver for Vdl3Rx {
    fn mode(&self) -> onair_core::ModeId {
        super::ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            let x = if x.re.is_finite() && x.im.is_finite() && x.norm_sqr() < 1e12 {
                x
            } else {
                Complex32::default()
            };
            self.hist[self.hpos] = x;
            self.hist[self.hpos + TAPS] = x;
            self.hpos = (self.hpos + 1) % TAPS;
            self.n_in += 1;
            self.dec2 = !self.dec2;
            if self.dec2 {
                continue;
            }
            let mut y = Complex32::default();
            for (v, h) in self.hist[self.hpos..self.hpos + TAPS].iter().zip(&self.h) {
                y += v * h;
            }
            self.on_z(y, out);
            if self.n_in >= self.next_table {
                self.next_table = self.n_in + RATE as u64;
                self.tables(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let locked = self.now() - self.last_good < 30.0;
        RxStatus {
            locked,
            level_db: 10.0 * self.floor.max(1e-15).log10(),
            snr_db: (self.good > 0).then_some(self.last_snr),
            text: format!(
                "{}, {} training sequences, {} good, {} bad bursts{}",
                if locked { "receiving" } else { "listening" },
                self.syncs_found,
                self.good,
                self.bad,
                if self.good > 0 {
                    format!(", CFO {:.0} Hz", self.last_cfo)
                } else {
                    String::new()
                }
            ),
            decodes: self.good,
        }
    }

    fn reset(&mut self) {
        let (good, bad, counts, recent, syncs_found) = (
            self.good,
            self.bad,
            self.counts,
            std::mem::take(&mut self.recent),
            self.syncs_found,
        );
        *self = Vdl3Rx::new();
        (
            self.good,
            self.bad,
            self.counts,
            self.recent,
            self.syncs_found,
        ) = (good, bad, counts, recent, syncs_found);
    }

    fn params(&self) -> Vec<Param> {
        Vec::new()
    }

    fn set_param(&mut self, key: &str, _value: &str) -> Result<()> {
        Err(onair_core::Error::Unsupported(format!(
            "no setting \"{key}\""
        )))
    }
}
