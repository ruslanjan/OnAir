// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! FST4 and FST4W: 160 symbols of nsps / 12000 s (T/R 15 .. 1800 s), 4-GFSK (BT 2.0) with tone spacing = symbol rate, five
//! 8-symbol sync words, 120 data symbols = 240 bits of an LDPC code: FST4 (240,101) with the 77-bit message (scrambled with the
//! FT4 vector) and CRC-24; FST4W (240,74) with the 50-bit WSPR message and CRC-24. Decoder: audio resampled so that a symbol is
//! a power of two samples -> spectrogram -> sync words -> fine fit (and drift) -> coherent refinement on the sync words ->
//! complex tone amplitudes -> bit metrics of 1, 2, 4 and 8 coherently combined symbols -> BP, then OSD (order 2) -> CRC-24, then OSD of the code and
//! the CRC together.
//! Port of core/src/hfdig/hfdig_fst4.cpp (after WSJT-X lib/fst4/*.f90, K1JT / G4WJS, GPL-3).

use crate::common::{AUDIO_RATE, DecState, FtxDecode, Slot};
use crate::dsp::{self, Cand, tone_corr};
use crate::ldpc::{LDPC240_74, LDPC240_101, LdpcTab, crc24};
use crate::tables::FT4_RVEC;
use rusty_air_sdr_core::Complex32;
use std::collections::HashSet;

const SYNC1: [u8; 8] = [0, 1, 3, 2, 1, 0, 2, 3];
const SYNC2: [u8; 8] = [2, 3, 1, 0, 3, 2, 0, 1];
const GRAY: [u8; 4] = [0, 1, 3, 2];

fn nsps_of(period: f64) -> usize {
    let i = crate::wave::FST4_PERIODS
        .iter()
        .position(|p| (p - period).abs() < 0.5)
        .unwrap_or(2);
    crate::wave::FST4_NSPS[i]
}

fn sym_len(baud: f64) -> usize {
    1usize << (10000.0 / baud).log2().round() as u32
}

fn data_positions() -> Vec<usize> {
    (0..4)
        .flat_map(|g| (0..30).map(move |k| 8 + g * 38 + k))
        .collect()
}

fn sync_tones() -> Vec<i8> {
    let mut t = vec![-1i8; 160];
    for g in 0..5 {
        for k in 0..8 {
            t[g * 38 + k] = if g % 2 == 0 { SYNC1[k] } else { SYNC2[k] } as i8;
        }
    }
    t
}

fn tab(w: bool) -> &'static LdpcTab {
    if w { &LDPC240_74 } else { &LDPC240_101 }
}

/// Message text -> the data bits of the code (101 or 74, with the CRC).
fn message_bits(msg: &str, w: bool) -> Option<Vec<u8>> {
    if !w {
        let b = crate::msg77::pack77(msg)?;
        let mut bits = vec![0u8; 101];
        for i in 0..77 {
            bits[i] = (b[i] ^ FT4_RVEC[i]) & 1;
        }
        let c = crc24(&bits, 101);
        for i in 0..24 {
            bits[77 + i] = ((c >> (23 - i)) & 1) as u8;
        }
        Some(bits)
    } else {
        let d = crate::wsprmsg::pack(msg)?;
        let mut bits = vec![0u8; 74];
        for i in 0..50 {
            bits[i] = (d[i / 8] >> (7 - i % 8)) & 1;
        }
        let c = crc24(&bits, 74);
        for i in 0..24 {
            bits[50 + i] = ((c >> (23 - i)) & 1) as u8;
        }
        Some(bits)
    }
}

/// 160 tones 0 .. 3.
pub fn tones(msg: &str, w: bool) -> Option<Vec<u8>> {
    let bits = message_bits(msg, w)?;
    let cw = tab(w).encode(&bits);
    let sy = sync_tones();
    let mut t: Vec<u8> = sy.iter().map(|&v| v.max(0) as u8).collect();
    for (i, &p) in data_positions().iter().enumerate() {
        t[p] = GRAY[(cw[2 * i + 1] + 2 * cw[2 * i]) as usize];
    }
    Some(t)
}

struct Fst4<'a> {
    s: &'a Slot,
    w: bool,
    n: usize,
    baud: f64,
    r: f64,
    t0: f64,
}

/// The least sync score of a candidate and the most candidates tried. At the decoding limit (Es/N0 near 1 dB) the
/// sync score is about 1; a limit of 1 lost half of the signals that the code could still correct.
const MIN_SYNC: f32 = 0.5;
const MAX_CAND: usize = 24;
/// The least Es/N0 measured on the sync symbols for which decoding is tried, dB.
const MIN_ES_N0_DB: f64 = -0.5;
/// The fit that a codeword of [`LdpcTab::osd_crc`] must have (see `decode_bits`).
/// Alone, the codeword must be this much nearer than the next one. Noise, 38 400 tries: the largest margin was 0.044,
/// and the tail falls tenfold every 0.009, so 0.055 passes about once in a million tries (the CRC of the other
/// decoders: 1.5 times in a million, 25 codewords checked per try).
const OSD_MARGIN_ALONE: f32 = 0.055;
/// With this margin it is taken when another bit metric of the same candidate led to the same codeword (with at
/// least `OSD_MARGIN_SEEN`). Noise, 9600 candidates: no two metrics ever agreed on a codeword.
const OSD_MARGIN_TWICE: f32 = 0.02;
const OSD_MARGIN_SEEN: f32 = 0.005;
/// In both cases its distance from the soft bits is at most this (noise: under 0.11 once in 1000 tries).
const OSD_MAX_DIST: f32 = 0.115;
/// The least ones and the least zeros of the 240 bits of a codeword, and of the hard decisions it is sought from.
const MIN_ONES: usize = 80;
/// The least sync symbols (of 40) whose strongest tone is the sync tone; 10 by chance.
const MIN_NSYNC: usize = 14;

/// Decodes one slot of FST4 (`w` false) or FST4W.
pub fn decode(s: &Slot, w: bool, st: &mut DecState) -> Vec<FtxDecode> {
    let baud = 12000.0 / nsps_of(s.period) as f64;
    let n = sym_len(baud);
    let f = Fst4 {
        s,
        w,
        n,
        baud,
        r: baud * n as f64,
        t0: if s.period < 20.0 { 0.5 } else { 1.0 },
    };
    f.run(st)
}

impl Fst4<'_> {
    fn run(&self, st: &mut DecState) -> Vec<FtxDecode> {
        let mut res = Vec::new();
        let y = dsp::resample(&self.s.x, AUDIO_RATE, self.r);
        let hop = self.n / 4;
        let df = self.baud;
        let bin_lo = ((self.s.f_lo / df).floor() as i64).max(2);
        let f_max_bin = (self.s.f_hi / df).ceil() as i64;
        let bin_hi = (self.n as i64 / 2 - 2).min(f_max_bin + 6);
        let sg = dsp::spectrogram(&y, self.n, hop, bin_lo, bin_hi, false);
        if sg.frames < 4 * 159 + 1 {
            return res;
        }
        let lag_lo = ((self.t0 + self.s.dt_min - self.s.x0) * self.r / hop as f64)
            .floor()
            .max(0.0) as usize;
        let lag_hi = ((self.t0 + self.s.dt_max - self.s.x0) * self.r / hop as f64)
            .ceil()
            .min((sg.frames - 1 - 4 * 159) as f64);
        if lag_hi < lag_lo as f64 {
            return res;
        }
        let nb = (sg.n_bins as i64).min(f_max_bin - bin_lo + 1).max(0) as usize;
        let cands = dsp::sync_scan(
            &sg,
            &sync_tones(),
            1,
            4,
            lag_lo,
            lag_hi as usize,
            nb,
            MIN_SYNC,
            MAX_CAND,
            3,
        );
        let mut seen = HashSet::new();
        for c in cands {
            if let Some(d) = self.try_candidate(&y, &c, st)
                && seen.insert(d.msg.clone())
            {
                res.push(d);
            }
        }
        res
    }

    fn coh_score(&self, y: &[f32], start: i64, f0: f64) -> f64 {
        let sy = sync_tones();
        let mut tot = 0f64;
        for g in 0..5 {
            let mut acc = Complex32::default();
            for m in 0..8 {
                let sym = g * 38 + m;
                acc += tone_corr(
                    y,
                    self.r,
                    start + (sym * self.n) as i64,
                    self.n,
                    f0 + f64::from(sy[sym]) * self.baud,
                    start,
                );
            }
            tot += f64::from(acc.norm_sqr());
        }
        tot
    }

    fn try_candidate(&self, y: &[f32], c: &Cand, st: &mut DecState) -> Option<FtxDecode> {
        let (n, r, baud) = (self.n, self.r, self.baud);
        let sy = sync_tones();
        let mut bs = (c.lag * (n / 4)) as i64;
        let mut bf = c.bin as f64 * baud;
        dsp::fine_fit(y, r, n, &sy, baud, &mut bs, &mut bf, baud);
        let eps = dsp::drift_search(y, r, n, &sy, baud, bs, &mut bf, baud);
        let yw;
        let yy: &[f32] = if eps != 0.0 {
            yw = dsp::warp_drift(y, eps, bs as f64 + 0.5 * 160.0 * n as f64, r);
            dsp::fine_fit(&yw, r, n, &sy, baud, &mut bs, &mut bf, baud);
            &yw
        } else {
            y
        };
        {
            let mut best = -1.0;
            let (mut s0, mut f1) = (bs, bf);
            for pass in 0..2 {
                let fstep = baud / if pass == 1 { 128.0 } else { 32.0 };
                let sstep = ((n / if pass == 1 { 64 } else { 32 }) as i64).max(1);
                let fr = if pass == 1 { 2 } else { 6 };
                let (sc, fc) = (s0, f1);
                for k in -1..=1 {
                    for q in -fr..=fr {
                        let e = self.coh_score(yy, sc + k * sstep, fc + f64::from(q) * fstep);
                        if e > best {
                            best = e;
                            s0 = sc + k * sstep;
                            f1 = fc + f64::from(q) * fstep;
                        }
                    }
                }
            }
            bs = s0;
            bf = f1;
        }
        let cs: Vec<[Complex32; 4]> = (0..160)
            .map(|i| {
                let mut a = [Complex32::default(); 4];
                for (t, v) in a.iter_mut().enumerate() {
                    *v = tone_corr(yy, r, bs + (i * n) as i64, n, bf + t as f64 * baud, bs);
                }
                a
            })
            .collect();
        let (mut nsync, mut es, mut nn) = (0, 0f64, 0f64);
        for i in 0..160 {
            if sy[i] < 0 {
                continue;
            }
            let t0 = sy[i] as usize;
            let mut am = 0;
            for t in 1..4 {
                if cs[i][t].norm_sqr() > cs[i][am].norm_sqr() {
                    am = t;
                }
            }
            if am == t0 {
                nsync += 1;
            }
            es += f64::from(cs[i][t0].norm_sqr());
            for t in 0..4 {
                if t != t0 {
                    nn += f64::from(cs[i][t].norm_sqr()) / 3.0;
                }
            }
        }
        es /= 40.0;
        nn /= 40.0;
        if nsync < MIN_NSYNC || !(nn > 0.0) {
            return None;
        }
        let snr = 10.0 * ((es - nn).max(0.01 * nn) / nn * baud / 2500.0).log10();
        // No signal this weak decodes (the code needs an Es/N0 of 1 dB and more); a candidate that measures less is
        // noise, and four tries of the decoders on it only give the CRC chances to pass by accident.
        if snr < 10.0 * (baud / 2500.0).log10() + MIN_ES_N0_DB {
            return None;
        }
        let dp = data_positions();
        let mut unsure: Vec<Vec<u8>> = Vec::new();
        for (pass, ns) in [1usize, 2, 4, 8].into_iter().enumerate() {
            let bm = bit_metrics(&cs, ns);
            let mut llr = vec![0f32; 240];
            for i in 0..120 {
                llr[2 * i] = bm[2 * dp[i]];
                llr[2 * i + 1] = bm[2 * dp[i] + 1];
            }
            let mean: f64 = llr.iter().map(|&v| f64::from(v)).sum::<f64>() / 240.0;
            let var: f64 = llr
                .iter()
                .map(|&v| (f64::from(v) - mean).powi(2))
                .sum::<f64>()
                / 240.0;
            let sd = (var + 1e-30).sqrt();
            for v in &mut llr {
                *v = (2.83 * f64::from(*v) / sd) as f32;
            }
            if let Some(mut d) = self.decode_bits(&llr, st, &mut unsure) {
                d.hz = bf as f32;
                d.dt = (bs as f64 / r + self.s.x0 - self.t0) as f32;
                d.snr_db = snr.round() as f32;
                d.pass = pass as u32;
                return Some(d);
            }
        }
        None
    }

    /// The message of the soft bits `llr`. `unsure`: the codewords of the earlier bit metrics of this candidate that
    /// the last decoder found and could not accept alone.
    fn decode_bits(
        &self,
        llr: &[f32],
        st: &mut DecState,
        unsure: &mut Vec<Vec<u8>>,
    ) -> Option<FtxDecode> {
        let t = tab(self.w);
        let mut cw = vec![0u8; 240];
        let mut ok = (t.bp(llr, 50, &mut cw) == 0 && crc24(&cw, t.k) == 0)
            || t.osd(llr, 2, &mut cw, &|c: &[u8]| crc24(c, t.k) == 0);
        // The last resort: the nearest codeword of the code and the CRC together. No CRC is left to check it, so it
        // is taken only when it fits far better than the next one, or when two different bit metrics of the same
        // candidate lead to the same codeword and one of them fits well. See docs/WEAK_SIGNAL_SENSITIVITY.md for
        // how often noise passes each rule.
        // (Soft bits of mostly one sign are not a codeword in noise: they come from steady tones, and their nearest
        // codeword is the all-zero one.)
        let ones = llr.iter().filter(|v| **v > 0.0).count();
        let balanced = (MIN_ONES..=llr.len() - MIN_ONES).contains(&ones);
        if !ok
            && balanced
            && let Some(f) = t.osd_crc(llr, &mut cw)
        {
            let good_crc = crc24(&cw, t.k) == 0;
            let alone = f.margin > OSD_MARGIN_ALONE && f.dist < OSD_MAX_DIST;
            let twice =
                f.margin > OSD_MARGIN_TWICE && f.dist < OSD_MAX_DIST && unsure.contains(&cw);
            ok = good_crc && (alone || twice);
            if !ok && good_crc && f.margin > OSD_MARGIN_SEEN {
                unsure.push(cw.clone());
            }
        }
        // A codeword of the scrambled message and its parity bits has about as many ones as zeros (120 of 240, 8 more
        // or less). The all-zero word passes every check of the code and the CRC, and it is what steady tones of
        // another mode decode to.
        let weight = cw.iter().filter(|&&b| b != 0).count();
        if !ok || !(MIN_ONES..=cw.len() - MIN_ONES).contains(&weight) {
            return None;
        }
        let mut d = FtxDecode::default();
        if !self.w {
            let mut b = [0u8; 77];
            for i in 0..77 {
                b[i] = (cw[i] ^ FT4_RVEC[i]) & 1;
            }
            d.msg = crate::msg77::unpack77(&b, Some(&mut st.hash));
            if d.msg.is_empty() {
                return None;
            }
            d.fill_call_grid();
        } else {
            let mut db = [0u8; 7];
            for i in 0..50 {
                if cw[i] != 0 {
                    db[i / 8] |= 0x80 >> (i % 8);
                }
            }
            let (msg, dbm) = crate::wsprmsg::unpack(&db, &mut st.wspr_hash)?;
            let (c, g) = crate::wsprmsg::call_grid(&msg);
            d.msg = msg;
            d.dbm = Some(dbm);
            d.call = c;
            d.grid = g;
            d.cq = true;
        }
        Some(d)
    }
}

/// The metric of every bit of the frame (2 per symbol) from groups of ns symbols combined coherently.
fn bit_metrics(cs: &[[Complex32; 4]], ns: usize) -> Vec<f32> {
    let combos = 1usize << (2 * ns);
    let mut bm = vec![0f32; 320];
    let mut mag = vec![0f32; combos];
    let mut g = 0;
    while g + ns <= 160 {
        for (v, mg) in mag.iter_mut().enumerate() {
            let mut acc = Complex32::default();
            for m in 0..ns {
                let is = (v >> (2 * (ns - 1 - m))) & 3;
                acc += cs[g + m][GRAY[is] as usize];
            }
            *mg = acc.norm();
        }
        for ib in 0..2 * ns {
            let bit = 2 * ns - 1 - ib;
            let (mut m1, mut m0) = (-1e30f32, -1e30f32);
            for (v, &mg) in mag.iter().enumerate() {
                if (v >> bit) & 1 != 0 {
                    m1 = m1.max(mg);
                } else {
                    m0 = m0.max(mg);
                }
            }
            bm[2 * g + ib] = m1 - m0;
        }
        g += ns;
    }
    bm
}
