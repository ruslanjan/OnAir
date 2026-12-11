// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! cdma2000 / IS-95 pilot search and Sync Channel decoding. The pilots are found by a segmented FFT correlation
//! against the complex pilot PN sequence (32 coherent segments of 1024 chips summed in power, carrier offset
//! hypotheses by shifting the spectrum); each pilot is then tracked over the block (timing and sample clock from one
//! correlation per PN period, the carrier from the pilot's phase), the Sync Channel (Walsh 32) is demodulated
//! against the pilot, de-interleaved, Viterbi decoded and its capsules reassembled.

use super::phy::{
    CHIP_RATE, FS, OFFSET_UNIT, PN_LEN, SyncMsg, SyncReassembler, interleave_addr, parse_sync_pdu,
    pn_i, pn_q, viterbi_k9,
};
use crate::util::{Cd, FftPair, filter_centred, polar, remainder, rrc_taps};
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

const SEG: usize = 1024;
const NSEG: usize = PN_LEN / SEG;
/// The acquisition FFT: two PN periods at one sample per chip.
const ACQ_N: usize = 2 * PN_LEN;
/// 18.75 Hz.
const BIN_HZ: f64 = CHIP_RATE / ACQ_N as f64;

/// One base station found.
#[derive(Clone, Debug, Default)]
pub struct Found {
    /// Where this pilot's PN period (and Sync Channel frame) starts in the block, samples at `FS`.
    pub delay_samples: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub ec_io_db: f64,
    pub pilot_dbfs: f64,
    /// Sync Channel frames decoded in the block.
    pub frames: usize,
    pub msgs: u32,
    pub crc_fails: u32,
    /// The last good message.
    pub msg: Option<SyncMsg>,
    /// PN offset relative to the first pilot of the block, 64 chip units.
    pub rel_offset: u32,
}

/// Search options.
#[derive(Clone, Copy, Debug)]
pub struct SearchOpts {
    pub max_cfo_hz: f64,
    pub max_cells: usize,
    pub thresh: f64,
}

impl Default for SearchOpts {
    fn default() -> Self {
        SearchOpts {
            max_cfo_hz: 5000.0,
            max_cells: 6,
            thresh: 2.4,
        }
    }
}

/// The FFT plans and the reference spectra (about 17 MB), made at the first search.
pub struct Searcher {
    fft: FftPair,
    /// conj of the chip values, (I - jQ)
    pn_c: Vec<Complex32>,
    /// The FFT of each zero padded segment of the reference, conjugated.
    seg_refs: Vec<Vec<Complex32>>,
}

impl Default for Searcher {
    fn default() -> Self {
        Self::new()
    }
}

impl Searcher {
    pub fn new() -> Searcher {
        let fft = FftPair::new(ACQ_N);
        let (pi, pq) = (pn_i(), pn_q());
        let pn_c: Vec<Complex32> = (0..PN_LEN)
            .map(|i| {
                Complex32::new(
                    if pi[i] != 0 { -1.0 } else { 1.0 },
                    if pq[i] != 0 { 1.0 } else { -1.0 },
                )
            })
            .collect();
        let seg_refs = (0..NSEG)
            .map(|s| {
                let mut r = vec![Complex32::new(0.0, 0.0); ACQ_N];
                for i in 0..SEG {
                    r[s * SEG + i] = pn_c[s * SEG + i].conj(); // the chip values
                }
                fft.fwd.process(&mut r);
                for z in r.iter_mut() {
                    *z = z.conj();
                }
                r
            })
            .collect();
        Searcher {
            fft,
            pn_c,
            seg_refs,
        }
    }

    /// Non-coherent pilot energy at sample position `pos` (start of a PN period), carrier `w` (rad / sample).
    fn period_energy(&self, y: &[Complex32], pos: f64, w: f64) -> f64 {
        let r = &self.pn_c;
        let mut e = 0.0;
        if pos < 0.0 {
            return 0.0;
        }
        let step = polar(-w * 2.0);
        for s in 0..NSEG {
            let mut acc = Cd::new(0.0, 0.0);
            let t0 = pos + 2.0 * (s * SEG) as f64;
            let mut rot = polar(-w * t0);
            for i in 0..SEG {
                let t = t0 + 2.0 * i as f64;
                let k = t as usize;
                if k + 1 >= y.len() {
                    return e;
                }
                let f = (t - k as f64) as f32;
                let v = (y[k] * (1.0 - f) + y[k + 1] * f) * r[s * SEG + i];
                acc += Cd::new(f64::from(v.re), f64::from(v.im)) * rot;
                rot *= step;
            }
            e += acc.norm_sqr();
        }
        e
    }

    /// Finds the base stations in a block at `FS` (about one second is the usual block).
    pub fn search(&self, x: &[Complex32], o: &SearchOpts) -> Vec<Found> {
        let mut out: Vec<Found> = Vec::new();
        let n = x.len();
        if n < 2 * ACQ_N + 4096 {
            return out;
        }
        // matched filter (root raised cosine 0.2, 2 samples per chip)
        let y = filter_centred(x, &rrc_taps(12, 0.2, 0.5), 1.0);
        let io: f64 = y.iter().map(|v| f64::from(v.norm_sqr())).sum::<f64>() / n as f64;
        if io.is_nan() || io <= 0.0 {
            return out;
        }
        // ---- acquisition: one sample per chip (the even samples), two PN periods, all delays of one period
        let mut a: Vec<Complex32> = (0..ACQ_N).map(|i| y[2 * i]).collect();
        self.fft.fwd.process(&mut a);
        let mut best = vec![0f32; PN_LEN];
        let mut best_cfo = vec![0f32; PN_LEN];
        let mut acc = vec![0f32; PN_LEN];
        let mut p = vec![Complex32::new(0.0, 0.0); ACQ_N];
        let bin_step = 27i64; // 506 Hz
        let nb = (o.max_cfo_hz / (bin_step as f64 * BIN_HZ))
            .ceil()
            .clamp(0.0, 40.0) as i64;
        for b in -nb..=nb {
            let sh = b * bin_step;
            acc.fill(0.0);
            for rs in &self.seg_refs {
                for k in 0..ACQ_N {
                    p[k] = a[(k as i64 + sh).rem_euclid(ACQ_N as i64) as usize] * rs[k];
                }
                self.fft.inv.process(&mut p);
                for d in 0..PN_LEN {
                    acc[d] += p[d].norm_sqr();
                }
            }
            for d in 0..PN_LEN {
                if acc[d] > best[d] {
                    best[d] = acc[d];
                    best_cfo[d] = (sh as f64 * BIN_HZ) as f32;
                }
            }
        }
        let mut srt = best.clone();
        srt.select_nth_unstable_by(PN_LEN / 2, f32::total_cmp);
        let med = f64::from(srt[PN_LEN / 2]);
        let mut cands: Vec<(usize, f64, f64)> = Vec::new();
        for d in 0..PN_LEN {
            let v = best[d];
            if f64::from(v) < o.thresh * med || v <= 0.0 {
                continue;
            }
            let peak = (-4i64..=4)
                .all(|k| k == 0 || best[(d as i64 + k).rem_euclid(PN_LEN as i64) as usize] <= v);
            if peak {
                cands.push((d, f64::from(v), f64::from(best_cfo[d])));
            }
        }
        cands.sort_by(|a, b| b.1.total_cmp(&a.1));
        cands.truncate(o.max_cells + 2);

        let periods = (n - 4096) / (2 * PN_LEN);
        for &(cd, _, cfo) in &cands {
            let mut w = 2.0 * PI * cfo / FS;
            // ---- timing over the block: one correlation per PN period
            let (mut px, mut py, mut pw) = (Vec::new(), Vec::new(), Vec::new());
            let mut pos = 2.0 * cd as f64;
            let mut per = 2.0 * PN_LEN as f64;
            for pi in 0..periods {
                let pred = pos + per * pi as f64;
                if pred + per + 8.0 > n as f64 {
                    break;
                }
                let mut e = [0f64; 9];
                for k in 0..9 {
                    e[k] = self.period_energy(&y, pred + k as f64 - 4.0, w);
                }
                let mut bk = 0;
                for k in 1..9 {
                    if e[k] > e[bk] {
                        bk = k;
                    }
                }
                let mut frac = 0.0;
                if bk > 0 && bk < 8 {
                    let (a, b, c) = (e[bk - 1], e[bk], e[bk + 1]);
                    let den = a - 2.0 * b + c;
                    if den < 0.0 {
                        frac = 0.5 * (a - c) / den;
                    }
                }
                px.push(pi as f64);
                py.push(pred + bk as f64 - 4.0 + frac);
                pw.push(e[bk]);
                if px.len() >= 2 {
                    // refit for the next prediction
                    let (mut sw, mut sx, mut sy, mut sxx, mut sxy) = (0.0, 0.0, 0.0, 0.0, 0.0);
                    for i in 0..px.len() {
                        sw += pw[i];
                        sx += pw[i] * px[i];
                        sy += pw[i] * py[i];
                        sxx += pw[i] * px[i] * px[i];
                        sxy += pw[i] * px[i] * py[i];
                    }
                    let den = sw * sxx - sx * sx;
                    if den > 0.0 {
                        per = (sw * sxy - sx * sy) / den;
                        pos = (sy - per * sx) / sw;
                    }
                } else {
                    pos = py[0];
                }
            }
            if px.len() < 4
                || !pos.is_finite()
                || !per.is_finite()
                || (per / (2.0 * PN_LEN as f64) - 1.0).abs() > 1e-3
            {
                continue;
            }
            let mut fd = Found {
                clock_ppm: (per / (2.0 * PN_LEN as f64) - 1.0) * 1e6,
                ..Found::default()
            };
            let scale = per / (2.0 * PN_LEN as f64); // samples per half chip
            // ---- despread the pilot and the Sync Channel per Walsh period (64 chips)
            let nw = px.len() * (PN_LEN / 64);
            let mut zp = vec![Cd::new(0.0, 0.0); nw];
            let mut zs = vec![Cd::new(0.0, 0.0); nw];
            let mut pyr = 0.0;
            for k in 0..nw {
                let (mut a, mut b) = (Cd::new(0.0, 0.0), Cd::new(0.0, 0.0));
                for ww in 0..64 {
                    let ch = k * 64 + ww;
                    let t = pos + 2.0 * scale * ch as f64;
                    let s = interp(&y, t);
                    let v0 = s * self.pn_c[ch % PN_LEN];
                    let v = Cd::new(f64::from(v0.re), f64::from(v0.im)) * polar(-w * t);
                    a += v;
                    b += if ww & 32 != 0 { -v } else { v }; // W32 of 64
                    if k & 15 == 0 {
                        pyr += f64::from(s.norm_sqr());
                    }
                }
                zp[k] = a;
                zs[k] = b;
            }
            // carrier: the pilot's phase advance over 8, then 64 Walsh periods
            for lag in [8usize, 64] {
                let mut d = Cd::new(0.0, 0.0);
                for k in 0..nw.saturating_sub(lag) {
                    d += zp[k + lag] * zp[k].conj();
                }
                let dw = d.arg() / lag as f64; // rad per Walsh period
                for k in 0..nw {
                    let rr = polar(-dw * k as f64);
                    zp[k] *= rr;
                    zs[k] *= rr;
                }
                w += dw / (64.0 * 2.0 * scale);
            }
            fd.cfo_hz = w * FS / (2.0 * PI);
            // ---- Sync Channel symbols (4 Walsh periods each) against the pilot
            let nsym = nw / 4;
            let mut soft = vec![0f32; nsym];
            let mut ep = 0.0;
            for m in 0..nsym {
                let mut pr = Cd::new(0.0, 0.0);
                for k in (4 * m as i64 - 6)..(4 * m as i64 + 10) {
                    if k >= 0 && (k as usize) < nw {
                        pr += zp[k as usize];
                    }
                }
                let s: Cd = zs[4 * m..4 * m + 4].iter().sum();
                let ap = pr.norm();
                soft[m] = if ap > 0.0 {
                    ((s * pr.conj()).re / ap) as f32
                } else {
                    0.0
                };
                ep += pr.norm_sqr() / (16.0 * 16.0 * 64.0 * 64.0 * 2.0); // |chip|^2 = 2
            }
            ep /= nsym.max(1) as f64;
            let iod = pyr / (nw.div_ceil(16) as f64 * 64.0).max(1.0);
            fd.ec_io_db = 10.0 * (ep / iod.max(1e-20)).max(1e-12).log10();
            fd.pilot_dbfs = 10.0 * ep.max(1e-20).log10();
            // the noise scale of the soft values: the Sync Channel is weak, so normalise by the spread
            let sv =
                (soft.iter().map(|v| f64::from(v * v)).sum::<f64>() / nsym.max(1) as f64).sqrt();
            // ---- de-interleave, combine the repeats, decode
            let nfr = nsym / 128;
            let mut llr = Vec::with_capacity(nfr * 64);
            for f in 0..nfr {
                let mut inp = [0f32; 128];
                for i in 0..128 {
                    inp[interleave_addr(i, 7, 1)] = soft[f * 128 + i];
                }
                for q in 0..64 {
                    llr.push(if sv > 0.0 {
                        ((inp[2 * q] + inp[2 * q + 1]) as f64 / sv) as f32
                    } else {
                        0.0
                    });
                }
            }
            let bits = viterbi_k9(&llr);
            let mut ra = SyncReassembler::default();
            for f in 0..nfr {
                let mut pdus = Vec::new();
                ra.frame(&bits[f * 32..f * 32 + 32], &mut pdus);
                for pdu in pdus {
                    if let Some(m) = parse_sync_pdu(&pdu) {
                        fd.msg = Some(m);
                        fd.msgs += 1;
                    }
                }
            }
            fd.crc_fails = ra.crc_fails;
            fd.frames = nfr;
            fd.delay_samples = pos;
            let dup = out.iter().any(|e| {
                let dd = remainder(e.delay_samples - pos, 2.0 * PN_LEN as f64).abs();
                dd < 8.0
                    || matches!((&fd.msg, &e.msg), (Some(a), Some(b)) if a.pilot_pn == b.pilot_pn)
            });
            if dup || (fd.msg.is_none() && fd.ec_io_db < -24.0) {
                continue;
            }
            out.push(fd);
            if out.len() >= o.max_cells {
                break;
            }
        }
        if let Some(r0) = out.first().map(|f| f.delay_samples) {
            for f in out.iter_mut() {
                let d = (f.delay_samples - r0).rem_euclid(2.0 * PN_LEN as f64);
                f.rel_offset = ((d / 2.0 / OFFSET_UNIT as f64).round() as u32) % 512;
            }
        }
        out
    }
}

/// Linear interpolation, zero outside.
fn interp(y: &[Complex32], t: f64) -> Complex32 {
    if t.is_nan() || t < 0.0 {
        return Complex32::new(0.0, 0.0);
    }
    let i = t as usize;
    if i + 1 >= y.len() {
        return Complex32::new(0.0, 0.0);
    }
    let f = (t - i as f64) as f32;
    y[i] * (1.0 - f) + y[i + 1] * f
}
