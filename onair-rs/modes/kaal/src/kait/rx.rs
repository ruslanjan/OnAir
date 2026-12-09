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

struct Templates {
    fft: Arc<dyn Fft<f32>>,
    ifft: Arc<dyn Fft<f32>>,
    up: Vec<Complex32>,
    dn: Vec<Complex32>,
}

fn templates() -> &'static Templates {
    static T: OnceLock<Templates> = OnceLock::new();
    T.get_or_init(|| {
        let mut planner = FftPlanner::new();
        let fft = planner.plan_fft_forward(FFT_N);
        let ifft = planner.plan_fft_inverse(FFT_N);
        let spec = |t: &[Complex32]| {
            let mut v = vec![Complex32::new(0.0, 0.0); FFT_N];
            v[..t.len()].copy_from_slice(t);
            fft.process(&mut v);
            v.iter().map(|c| c.conj()).collect::<Vec<_>>()
        };
        let (up, dn) = (spec(sweep_up()), spec(sweep_down()));
        Templates { fft, ifft, up, dn }
    })
}

/// |correlation|^2 of x with a sweep at every start index (zero where it does not fit).
fn corr_power(x: &[Complex32], up: bool) -> Vec<f32> {
    let t = templates();
    let tspec = if up { &t.up } else { &t.dn };
    let step = FFT_N - SWEEP_SAMPLES + 1;
    let mut out = vec![0f32; x.len()];
    let mut buf = vec![Complex32::new(0.0, 0.0); FFT_N];
    let norm = 1.0 / FFT_N as f32;
    let mut b = 0;
    while b + SWEEP_SAMPLES <= x.len() {
        let have = FFT_N.min(x.len() - b);
        buf[..have].copy_from_slice(&x[b..b + have]);
        buf[have..].fill(Complex32::new(0.0, 0.0));
        for v in buf[..have].iter_mut() {
            if !v.re.is_finite() || !v.im.is_finite() {
                *v = Complex32::new(0.0, 0.0);
            }
        }
        t.fft.process(&mut buf);
        for (v, s) in buf.iter_mut().zip(tspec) {
            *v *= s;
        }
        t.ifft.process(&mut buf);
        let valid = step.min(x.len() - b - SWEEP_SAMPLES + 1);
        for m in 0..valid {
            let p = buf[m].norm_sqr() * norm * norm;
            out[b + m] = if p.is_finite() { p } else { 0.0 };
        }
        b += step;
    }
    out
}

fn refine_peak(p: &[f32], i: usize) -> f64 {
    if i == 0 || i + 1 >= p.len() {
        return i as f64;
    }
    let (a, b, c) = (
        f64::from(p[i - 1]).sqrt(),
        f64::from(p[i]).sqrt(),
        f64::from(p[i + 1]).sqrt(),
    );
    let den = a - 2.0 * b + c;
    if den.abs() < 1e-12 {
        return i as f64;
    }
    i as f64 + (0.5 * (a - c) / den).clamp(-0.5, 0.5)
}

fn argmax_in(p: &[f32], lo: i64, hi: i64) -> usize {
    if p.is_empty() {
        return 0;
    }
    let lo = lo.max(0) as usize;
    let hi = (hi.min(p.len() as i64 - 1)).max(0) as usize;
    let mut best = lo.min(p.len() - 1);
    for i in lo..=hi {
        if p[i] > p[best] {
            best = i;
        }
    }
    best
}

#[derive(Default)]
struct Sweep {
    found: bool,
    start: f64,
    cfo_hz: f64,
}

fn locate_sweep(up: &[f32], dn: &[f32], expect: i64, win: i64, mean: f64, ratio: f32) -> Sweep {
    let mut s = Sweep::default();
    let iu = argmax_in(up, expect - win, expect + win);
    if f64::from(up[iu]) < f64::from(ratio) * mean {
        return s;
    }
    let nu = refine_peak(up, iu);
    let cfo_samples = (2.0 * MAX_CFO_HZ / CHIRP_RATE * RATE) as i64 + 8;
    let c = iu as i64 + SWEEP_SAMPLES as i64;
    let id = argmax_in(dn, c - cfo_samples, c + cfo_samples);
    if f64::from(dn[id]) < f64::from(ratio) * mean * 0.5 {
        return s;
    }
    let nd = refine_peak(dn, id);
    s.start = 0.5 * (nu + nd - SWEEP_SAMPLES as f64);
    s.cfo_hz = CHIRP_RATE * (nd - SWEEP_SAMPLES as f64 - nu) / (2.0 * RATE);
    s.found = s.cfo_hz.abs() <= MAX_CFO_HZ;
    s
}

fn interp(x: &[Complex32], pos: f64) -> Complex32 {
    if !pos.is_finite() {
        return Complex32::new(0.0, 0.0);
    }
    let i = pos.floor() as i64;
    let f = (pos - i as f64) as f32;
    if i < 1 || i + 2 >= x.len() as i64 {
        return Complex32::new(0.0, 0.0);
    }
    let i = i as usize;
    let (a, b, c, d) = (x[i - 1], x[i], x[i + 1], x[i + 2]);
    let w0 = -f * (f - 1.0) * (f - 2.0) / 6.0;
    let w1 = (f + 1.0) * (f - 1.0) * (f - 2.0) / 2.0;
    let w2 = -(f + 1.0) * f * (f - 2.0) / 2.0;
    let w3 = (f + 1.0) * f * (f - 1.0) / 6.0;
    a * w0 + b * w1 + c * w2 + d * w3
}

#[derive(Default)]
struct Tracked {
    y: Vec<Complex32>,
    nv_norm: f64,
    esn0: f64,
    cfo_res_hz: f64,
}

fn track_pilots(mut r: Vec<Complex32>, seg_pilots: usize) -> Tracked {
    let mut t = Tracked {
        nv_norm: 1.0,
        ..Tracked::default()
    };
    let n_slots = r.len();
    let n_p = n_slots / PILOT_PERIOD;
    if n_p < 8 {
        t.y = r;
        return t;
    }
    let refresh = |r: &[Complex32]| -> Vec<Complex32> {
        (0..n_p)
            .map(|i| r[i * PILOT_PERIOD + PILOT_GROUP] * pilot_sign(i))
            .collect()
    };
    let mut z = refresh(&r);
    for iter in 0..2 {
        let s = (seg_pilots >> iter).min(n_p / 3).max(4);
        let n_seg = n_p / s;
        if n_seg < 2 {
            break;
        }
        let c: Vec<Complex32> = (0..n_seg)
            .map(|k| z[k * s..k * s + s].iter().sum())
            .collect();
        let acc: Complex32 = (0..n_seg - 1).map(|k| c[k + 1] * c[k].conj()).sum();
        let f_per_slot = f64::from(acc.arg()) / (2.0 * PI * (s * PILOT_PERIOD) as f64);
        t.cfo_res_hz += f_per_slot * SYM_RATE;
        for (k, v) in r.iter_mut().enumerate() {
            let ph = -2.0 * PI * f_per_slot * k as f64;
            *v *= Complex32::new(ph.cos() as f32, ph.sin() as f32);
        }
        z = refresh(&r);
    }
    let smooth = |w: usize| -> Vec<Complex32> {
        let mut pre = vec![Complex32::new(0.0, 0.0); n_p + 1];
        for i in 0..n_p {
            pre[i + 1] = pre[i] + z[i];
        }
        (0..n_p)
            .map(|i| {
                let lo = i.saturating_sub(w / 2);
                let hi = (i + w / 2 + 1).min(n_p);
                (pre[hi] - pre[lo]) / (hi - lo) as f32
            })
            .collect()
    };
    let stats = |h: &[Complex32]| {
        let (mut pw, mut nv) = (0f64, 0f64);
        for i in 0..n_p {
            pw += f64::from(h[i].norm_sqr());
            nv += f64::from((z[i] - h[i]).norm_sqr());
        }
        (pw / n_p as f64, nv / n_p as f64)
    };
    let h = smooth(257.min(n_p));
    let (pw, nv) = stats(&h);
    let snr_p = pw / nv.max(1e-9);
    let w = ((30.0 / snr_p.max(1e-3)).round().min(1e6) as usize | 1)
        .clamp(5, 401)
        .min(n_p | 1);
    let h = smooth(w);
    let (pw, nv) = stats(&h);
    let nv = nv * (w as f64 / (w as f64 - 1.0).max(1.0));
    t.esn0 = pw / nv.max(1e-9);
    t.nv_norm = nv / pw.max(1e-12);
    t.y = (0..n_slots)
        .map(|k| {
            let fi = (k as f64 - PILOT_GROUP as f64) / PILOT_PERIOD as f64;
            let mut i0 = fi.floor() as i64;
            let mut a = fi - i0 as f64;
            let mut i1 = i0 + 1;
            if i0 < 0 {
                i0 = 0;
                i1 = 0;
                a = 0.0;
            }
            if i1 >= n_p as i64 {
                i1 = n_p as i64 - 1;
                i0 = i0.min(i1);
                a = 0.0;
            }
            let g = h[i0 as usize] * (1.0 - a) as f32 + h[i1 as usize] * a as f32;
            r[k] / if g.norm() > 1e-9 {
                g
            } else {
                Complex32::new(1e-9, 0.0)
            }
        })
        .collect();
    t
}

fn data_of(y: &[Complex32]) -> Vec<Complex32> {
    y.iter()
        .enumerate()
        .filter(|(k, _)| !is_pilot_slot(*k))
        .map(|(_, v)| *v)
        .collect()
}

fn matched_filter(x: &[Complex32], lo: i64, hi: i64) -> Vec<Complex32> {
    let taps = rrc_taps();
    let half = (taps.len() - 1) / 2;
    let mut mf = vec![Complex32::new(0.0, 0.0); x.len()];
    let lo = lo.max(half as i64) as usize;
    let hi = hi.min(x.len() as i64 - half as i64 - 1);
    if hi < lo as i64 {
        return mf;
    }
    for n in lo..=hi as usize {
        let p = &x[n - half..n - half + taps.len()];
        let mut acc = Complex32::new(0.0, 0.0);
        for (v, &t) in p.iter().zip(taps) {
            acc += v * t;
        }
        mf[n] = acc;
    }
    mf
}

fn extract_slots(mf: &[Complex32], s1: f64, ratio: f64, n: usize) -> Vec<Complex32> {
    let base = s1 + (2.0 * SWEEP_SAMPLES as f64 + GUARD_SAMPLES as f64) * ratio;
    (0..n)
        .map(|k| interp(mf, base + (k * SPS) as f64 * ratio))
        .collect()
}

fn decode_header(y: &[Complex32], nv_norm: f64) -> Option<Header> {
    let d = data_of(y);
    if d.len() < HEADER_DATA_SYMS {
        return None;
    }
    let dm = Demapper::new(Mod::Bpsk);
    let mut acc = vec![0f32; HEADER_CODED_BITS];
    let mut llr = Vec::new();
    for c in 0..HEADER_REPEAT {
        dm.demap(
            &d[c * HEADER_CODED_BITS..(c + 1) * HEADER_CODED_BITS],
            nv_norm as f32,
            &mut llr,
        );
        let pn = scramble(0x4000 + c as u32, HEADER_CODED_BITS);
        for i in 0..HEADER_CODED_BITS {
            acc[i] += if pn[i] != 0 { -llr[i] } else { llr[i] };
        }
    }
    parse_header_bits(&kris::viterbi(1, &acc, true))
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
