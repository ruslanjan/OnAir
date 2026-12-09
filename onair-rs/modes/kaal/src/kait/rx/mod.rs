// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAIT burst receiver, ported from `core/src/kait/kait_rx.cpp`.
//!
//! FFT correlation with the up and down sweeps gives the burst start and the carrier offset; derotation and the matched RRC filter give the slots;
//! the pilots track phase, gain and noise; the header (16 soft-combined copies, Viterbi, CRC-16) gives the layer table; the end sweep gives the
//! sample clock; then every block is demapped, LDPC decoded and checked with its CRC-16. A failed block ends the usable stream (the picture code is
//! sequential). Carrier offsets within +-15 kHz; no multipath equalisation.

use super::codec::{self, Image};
use super::frame::*;
use crate::kris::{self, Demapper, Mod};
use num_complex::Complex32;
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::{Arc, OnceLock};

const CHIRP_RATE: f64 = 2.0 * SWEEP_HALF_BAND_HZ / (SWEEP_SAMPLES as f64 / RATE);
const MAX_CFO_HZ: f64 = 15_000.0;
const FFT_N: usize = 65_536;
pub const DETECT_RATIO: f32 = 40.0;

#[derive(Clone, Debug, Default)]
pub struct LayerResult {
    pub blocks: usize,
    pub attempted: usize,
    pub blocks_ok: usize,
}

impl LayerResult {
    pub fn complete(&self) -> bool {
        self.blocks > 0 && self.blocks_ok == self.blocks
    }
}

#[derive(Clone, Debug, Default)]
pub struct RxResult {
    pub synced: bool,
    pub header_ok: bool,
    pub end_sweep: bool,
    pub hdr: Header,
    pub esn0_db: f64,
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub layers: Vec<LayerResult>,
    pub layers_complete: usize,
    pub bytes_good: usize,
    pub stream: Vec<u8>,
    pub image: Image,
}

/// Decodes one burst in `x` (632 ksps). `header_only`: stop after the header (to learn the burst length).
pub fn decode_burst(x: &[Complex32], header_only: bool, make_image: bool) -> RxResult {
    let mut res = RxResult::default();
    if x.len() < 4 * SWEEP_SAMPLES {
        return res;
    }
    let cu = corr_power(x, true);
    let cd = corr_power(x, false);
    let mean = cu.iter().map(|&v| f64::from(v)).sum::<f64>() / cu.len() as f64;
    if mean.is_nan() || mean <= 0.0 || !mean.is_finite() {
        return res;
    }
    let p1 = argmax_in(&cu, 0, cu.len() as i64 - 1);
    if f64::from(cu[p1]) < f64::from(DETECT_RATIO) * mean {
        return res;
    }
    // the earlier of the two strongest, well separated peaks is the start (the end sweep is as strong). The C++ looks 0.5 s around and 2 s
    // back (10 s bursts); a burst can be as short as its header (0.2 s), so this looks 2 sweeps around and the shortest burst back.
    let mut start_idx = p1;
    {
        let excl = 2 * SWEEP_SAMPLES;
        let min_sep = Header::default().end_sweep_offset() as f64;
        let mut best = 0usize;
        let mut best_v = -1f32;
        for (i, &v) in cu.iter().enumerate() {
            if (i + excl > p1 && i < p1 + excl) || v <= best_v {
                continue;
            }
            best = i;
            best_v = v;
        }
        if best_v > 0.3 * cu[p1] && best < p1 && (p1 - best) as f64 >= 0.95 * min_sep {
            start_idx = best;
        }
    }
    let sw = locate_sweep(&cu, &cd, start_idx as i64, 2, mean, DETECT_RATIO);
    if !sw.found {
        return res;
    }
    res.synced = true;
    res.cfo_hz = sw.cfo_hz;
    let s0 = (sw.start as i64 - 1000).max(0) as usize;
    let w = -2.0 * PI * sw.cfo_hz / RATE;
    let max_burst = (10.6 * RATE) as i64;
    let lo = sw.start as i64 + 2 * SWEEP_SAMPLES as i64 - 200;
    let hi = (sw.start as i64 + max_burst).min(x.len() as i64);
    let mut xd = vec![Complex32::new(0.0, 0.0); hi.max(0) as usize + 64];
    for n in s0..(hi.max(0) as usize).min(x.len()) {
        let ph = w * n as f64;
        xd[n] = x[n] * Complex32::new(ph.cos() as f32, ph.sin() as f32);
    }
    let mf = matched_filter(&xd, lo, hi);
    drop(xd);
    // header, with a few timing and sample clock guesses
    let hdr_slots = HEADER_DATA_SYMS + HEADER_DATA_SYMS / PILOT_GROUP;
    let mut tr = Tracked::default();
    let (mut s1, mut hdr_ratio) = (sw.start, 1.0);
    'outer: for dc in [0.0, 30e-6, -30e-6, 60e-6, -60e-6, 90e-6, -90e-6] {
        for dt in [0.0, 0.25, -0.25, 0.5, -0.5, 0.75, -0.75] {
            tr = track_pilots(extract_slots(&mf, sw.start + dt, 1.0 + dc, hdr_slots), 64);
            if let Some(h) = decode_header(&tr.y, tr.nv_norm) {
                res.hdr = h;
                res.header_ok = true;
                s1 = sw.start + dt;
                hdr_ratio = 1.0 + dc;
                break 'outer;
            }
        }
    }
    res.esn0_db = 10.0 * tr.esn0.max(1e-6).log10();
    res.snr_db = res.esn0_db - 10.0 * (BANDWIDTH_HZ / SYM_RATE).log10();
    if !res.header_ok || header_only {
        return res;
    }
    let hd = res.hdr.clone();
    res.cfo_hz = sw.cfo_hz + tr.cfo_res_hz;
    // end sweep: the sample clock
    let mut ratio = hdr_ratio;
    {
        let e0 = hd.end_sweep_offset() as f64;
        let win = (3e-4 * e0) as i64 + 40;
        // the up sweep's peak sits early by the carrier offset (the C++ leaves that to the window, which is wide enough only for long bursts)
        let up_at = s1 + e0 - sw.cfo_hz * RATE / CHIRP_RATE;
        let se = locate_sweep(
            &cu,
            &cd,
            up_at.round() as i64,
            win,
            mean,
            DETECT_RATIO * 0.5,
        );
        if se.found {
            let rr = (se.start - s1) / e0;
            if (rr - 1.0).abs() < 3e-4 {
                ratio = rr;
                res.end_sweep = true;
                res.clock_ppm = (rr - 1.0) * 1e6;
            }
        }
    }
    // fine timing: the symbol phase with the best pilot SNR
    {
        let probe = hd.slots().min(60_000);
        let mut best = (-1e9, 0.0);
        for i in 0..25 {
            let dt = -1.5 + 0.125 * f64::from(i);
            let es = track_pilots(extract_slots(&mf, s1 + dt, ratio, probe), 128).esn0;
            if es > best.0 {
                best = (es, dt);
            }
        }
        s1 += best.1;
    }
    let r = extract_slots(&mf, s1, ratio, hd.slots());
    drop(mf);
    let tr = track_pilots(r, 256);
    res.esn0_db = 10.0 * tr.esn0.max(1e-6).log10();
    res.snr_db = res.esn0_db - 10.0 * (BANDWIDTH_HZ / SYM_RATE).log10();
    res.cfo_hz = sw.cfo_hz + tr.cfo_res_hz;
    let data = data_of(&tr.y);
    drop(tr.y);
    // layers
    res.stream = vec![0; hd.stream_bytes()];
    res.layers = vec![LayerResult::default(); hd.layers.len()];
    let mut dpos = HEADER_DATA_SYMS;
    let mut byte_off = 0;
    let mut gb = 0u32;
    let mut broken = false;
    let mut llr = Vec::new();
    let mut sum = vec![0f32; LDPC_N];
    for (li, l) in hd.layers.iter().enumerate() {
        let k = info_bits_per_block(l.rate);
        let pb = payload_bytes_per_block(l.rate);
        let spc = LDPC_N / l.modulation.bits();
        let dm = Demapper::new(l.modulation);
        res.layers[li].blocks = l.blocks;
        let mut info = vec![0u8; k];
        for _ in 0..l.blocks {
            let start = dpos;
            dpos += spc * l.rep;
            let this_gb = gb;
            gb += 1;
            let off = byte_off;
            byte_off += pb;
            if broken {
                continue;
            }
            if dpos > data.len() {
                broken = true;
                continue;
            }
            sum.fill(0.0);
            for c in 0..l.rep {
                dm.demap(
                    &data[start + c * spc..start + (c + 1) * spc],
                    tr.nv_norm as f32,
                    &mut llr,
                );
                let pn = scramble(0x10000 + this_gb * 8 + c as u32, LDPC_N);
                for i in 0..LDPC_N.min(llr.len()) {
                    sum[i] += if pn[i] != 0 { -llr[i] } else { llr[i] };
                }
            }
            kris::ldpc_decode(LDPC_N, l.rate, &sum, &mut info, 50);
            let by = kris::pack_bits(&info[..pb * 8]);
            let crc = info[pb * 8..pb * 8 + 16]
                .iter()
                .fold(0u16, |a, &b| (a << 1) | u16::from(b & 1));
            res.layers[li].attempted += 1;
            if crc == kris::crc16(&by) {
                res.layers[li].blocks_ok += 1;
                res.stream[off..off + pb].copy_from_slice(&by);
                res.bytes_good = off + pb;
            } else {
                broken = true;
            }
        }
    }
    res.layers_complete = res.layers.iter().take_while(|l| l.complete()).count();
    if make_image && res.bytes_good > 0 {
        res.image = codec::decode_image(&res.stream[..res.bytes_good], &hd.stream_info());
    }
    res
}

/// The strongest up sweep in `x`: its first sample (fractional) and its peak over the mean correlation power.
pub fn find_start_sweep(x: &[Complex32], ratio: f32) -> Option<(f64, f64)> {
    if x.len() < 2 * SWEEP_SAMPLES {
        return None;
    }
    let cu = corr_power(x, true);
    let mean = cu.iter().map(|&v| f64::from(v)).sum::<f64>() / cu.len() as f64;
    if mean.is_nan() || mean <= 0.0 || !mean.is_finite() {
        return None;
    }
    let i = argmax_in(&cu, 0, cu.len() as i64 - 1);
    let pr = f64::from(cu[i]) / mean;
    (pr >= f64::from(ratio)).then(|| (refine_peak(&cu, i), pr))
}

mod slots;
mod sweep;

use slots::*;
use sweep::*;
