// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Burst assembly and reception (chirp profiles): [lattice units at the front][block: segments with lattice midambles between][more blocks][closing weave].

use super::{
    chirp_energies, chirp_values, decode_chirp_em, decode_ofdm_iter, encode_block, modulate_chirp, Segment, INNER_ITER, OFDM_ROUNDS,
    OUTER_ITER,
};
use crate::cplx::C;
use crate::lattice;
use crate::mathf;
use crate::profile::{Kind, Profile};
use alloc::vec;
use alloc::vec::Vec;

/// Where everything sits in a burst (sample indices from the burst start, 2400/s).
#[derive(Clone, Debug)]
pub struct Layout {
    pub unit_offsets: Vec<usize>,
    /// Per block: its segments (absolute start of the first symbol of a segment, symbol count).
    pub blocks: Vec<Vec<Segment>>,
    pub closing: usize,
    pub total: usize,
}

/// Number of lattice units at the front of the burst for a profile (P0 2, others 1).
pub fn front_units(p: &Profile) -> usize {
    if p.id == 0 {
        2
    } else {
        1
    }
}

/// The burst layout of a profile for `nblocks` data blocks (chirp profiles only; midambles apply to the first block, which for P0 and P1 is the only one).
pub fn layout(p: &Profile, nblocks: usize) -> Layout {
    if let Kind::Ofdm { .. } = p.kind {
        let mut blocks = Vec::new();
        let mut t = lattice::UNIT_LEN;
        for _ in 0..nblocks {
            blocks.push(vec![Segment { start: t, nsym: p.block_symbols() }]);
            t += p.block_symbols() * crate::ofdm::SYM;
        }
        return Layout { unit_offsets: vec![0], blocks, closing: t, total: t + lattice::CLOSING_LEN };
    }
    let sym_len = p.symbol_samples();
    let total_syms = p.block_symbols() * p.reps;
    let front = front_units(p);
    let mids = p.units.saturating_sub(front);
    let nseg = mids + 1;
    let mut unit_offsets = Vec::new();
    let mut t = 0usize;
    for _ in 0..front {
        unit_offsets.push(t);
        t += lattice::UNIT_LEN;
    }
    let mut blocks = Vec::new();
    for b in 0..nblocks {
        let mut segs = Vec::new();
        let ns = if b == 0 { nseg } else { 1 };
        let mut done = 0usize;
        for s in 0..ns {
            if s > 0 {
                unit_offsets.push(t);
                t += lattice::UNIT_LEN;
            }
            let cnt = (total_syms * (s + 1)) / ns - done;
            segs.push(Segment { start: t, nsym: cnt });
            t += cnt * sym_len;
            done += cnt;
        }
        blocks.push(segs);
    }
    Layout { unit_offsets, blocks, closing: t, total: t + lattice::CLOSING_LEN }
}

/// Build the burst for `infos.len()` blocks (each k information bits). The burst has mean power ~1.
pub fn build_burst(p: &Profile, infos: &[Vec<u8>]) -> Option<Vec<C>> {
    let lay = layout(p, infos.len());
    let unit = lattice::unit();
    let mut out: Vec<C> = Vec::with_capacity(lay.total);
    let mut ui = 0usize;
    let mut sections: Vec<(usize, Vec<C>)> = Vec::new(); // (start, samples)
    for (b, info) in infos.iter().enumerate() {
        let coded = encode_block(p, info)?;
        let data = match p.kind {
            Kind::Chirp { .. } => modulate_chirp(p, &chirp_values(p, &coded)),
            Kind::Ofdm { .. } => crate::ofdm::modulate_block(p, &coded),
        };
        let sym_len = p.symbol_samples();
        let mut at = 0usize;
        for seg in &lay.blocks[b] {
            let n = seg.nsym * sym_len;
            sections.push((seg.start, data[at..at + n].to_vec()));
            at += n;
        }
    }
    let _ = &mut ui;
    for &o in &lay.unit_offsets {
        sections.push((o, unit.clone()));
    }
    sections.push((lay.closing, lattice::closing()));
    sections.sort_by_key(|s| s.0);
    for (start, v) in sections {
        debug_assert_eq!(out.len(), start);
        out.extend_from_slice(&v);
    }
    Some(out)
}

/// Shift a stream so that its sample `a` (real, >= 0) becomes sample 0.
pub fn advance(x: &[C], a: f64) -> Vec<C> {
    let i0 = mathf::floor(a) as usize;
    let f = a - i0 as f64;
    if i0 >= x.len() {
        return Vec::new();
    }
    let xs = &x[i0..];
    if f < 1e-6 {
        return xs.to_vec();
    }
    crate::watterson::delay(xs, -f, xs.len())
}

/// Remove a time varying frequency offset: `pts` = (sample index, offset Hz); linear in between, constant outside.
pub fn derotate(x: &mut [C], pts: &[(f64, f64)]) {
    // linear between the points, constant before the first and after the last
    let mut phase = 0f64;
    let mut j = 0usize;
    for i in 0..x.len() {
        let t = i as f64;
        while j + 1 < pts.len() && pts[j + 1].0 < t {
            j += 1;
        }
        let d = if pts.is_empty() {
            0.0
        } else if pts.len() == 1 || t <= pts[0].0 {
            pts[0].1
        } else if j + 1 >= pts.len() {
            pts[pts.len() - 1].1
        } else {
            let (t0, d0, t1, d1) = (pts[j].0, pts[j].1, pts[j + 1].0, pts[j + 1].1);
            d0 + (d1 - d0) * ((t - t0) / (t1 - t0)).clamp(0.0, 1.0)
        };
        phase += 2.0 * mathf::PI * d / lattice::FS;
        x[i] = x[i] * C::polar(1.0, -phase);
    }
}

#[derive(Clone, Debug, Default)]
pub struct RxResult {
    pub sync: bool,
    pub stat: f64,
    pub tau: f64,
    pub delta_hz: f64,
    /// SNR in 2.4 kHz estimated from the burst power against the noise outside it (dB; reliable down to about -25 dB).
    pub snr_db: f64,
    /// Frequency drift in Hz/s from the first lattice unit and the closing weave (0 when the closing weave was not found).
    pub drift_hz_s: f64,
    /// Per block: decoded information bits and the LDPC iterations (-1 = not decoded).
    pub blocks: Vec<(Vec<u8>, i32)>,
}

/// Detection threshold on `Detection::stat` (set from the noise-only measurement in KAWS-MEASURED-v0.1.md).
pub fn detect_threshold(units: usize) -> f64 {
    if units >= 3 {
        9.5
    } else if units == 2 {
        10.5
    } else {
        16.0
    }
}
/// Noise power per sample from the samples outside the burst when there are enough of them, else the detector's median estimate.
fn noise_estimate(rx: &[C], tau: f64, total: usize, fallback: f32) -> f32 {
    let a = (tau - 60.0).max(0.0) as usize;
    let b = ((tau + total as f64 + 60.0) as usize).min(rx.len());
    let mut s = 0f64;
    let mut n = 0usize;
    for v in rx[..a.min(rx.len())].iter().chain(rx[b..].iter()) {
        s += v.norm_sqr() as f64;
        n += 1;
    }
    if n >= 1500 {
        (s / n as f64) as f32
    } else {
        fallback
    }
}

/// Receive a chirp burst: detect the lattice in `rx[search_lo..=search_hi]`, align, remove the offset, demodulate and decode every block.
pub fn rx_burst(p: &Profile, nblocks: usize, rx: &[C], search_lo: usize, search_hi: usize, design_snr_db: f64) -> RxResult {
    let lay = layout(p, nblocks);
    let det = lattice::detect(rx, &lay.unit_offsets, search_lo, search_hi);
    let mut res = RxResult { stat: det.stat, tau: det.tau, ..Default::default() };
    if det.stat < detect_threshold(lay.unit_offsets.len()) {
        return res;
    }
    res.sync = true;
    let noise = noise_estimate(rx, det.tau, lay.total, det.noise_power);
    let mut al = advance(rx, det.tau);
    {
        let from = (det.tau.max(0.0) as usize).min(rx.len());
        let end = (from + lay.total).min(rx.len());
        let pw = crate::cplx::mean_power(&rx[from..end]) as f64;
        res.snr_db = 10.0 * mathf::log10(((pw / noise as f64) - 1.0).max(1e-4));
    }
    // frequency estimate: a line through the per-unit offsets (single unit: constant), weighted equally
    let pts: Vec<(f64, f64)> =
        lay.unit_offsets.iter().zip(det.delta_hz.iter()).map(|(&o, &d)| (o as f64 + lattice::UNIT_LEN as f64 / 2.0, d)).collect();
    let mean_d = det.delta_hz.iter().sum::<f64>() / det.delta_hz.len().max(1) as f64;
    res.delta_hz = mean_d;
    let mut pts2: Vec<(f64, f64)> = pts;
    // the closing weave gives the offset at the end of the burst: with it the drift is a line through all points
    if let Some((_, dc, _)) = lattice::closing_estimate(rx, det.tau + lay.closing as f64, noise) {
        if (dc - mean_d).abs() < 100.0 {
            pts2.push((lay.closing as f64 + lattice::CLOSING_LEN as f64 / 2.0, dc));
            res.drift_hz_s = (dc - det.delta_hz[0]) / ((lay.closing as f64) / lattice::FS);
        }
    }
    if pts2.len() < 2 {
        pts2 = vec![(0.0, mean_d)];
    }
    derotate(&mut al, &pts2);
    for b in 0..nblocks {
        if let Kind::Ofdm { .. } = p.kind {
            let seg = lay.blocks[b][0];
            let from = seg.start.min(al.len());
            match decode_ofdm_iter(p, &al[from..], noise, OFDM_ROUNDS) {
                Some((info, it)) => res.blocks.push((info, it)),
                None => res.blocks.push((Vec::new(), -1)),
            }
            continue;
        }
        let ce = chirp_energies(p, &al, &lay.blocks[b]);
        match ce.and_then(|c| decode_chirp_em(p, &c, &det.pdp, design_snr_db, OUTER_ITER, INNER_ITER, true)) {
            Some((info, it)) => res.blocks.push((info, it)),
            None => res.blocks.push((Vec::new(), -1)),
        }
    }
    res
}
