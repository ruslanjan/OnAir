// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The AIS physical layer, one copy for the AIS receiver (`rusty-air-sdr-modes`) and for the ASM channels of VDES
//! (`modes/marine`), which use the same GMSK 9.6 kbit/s, NRZI, HDLC and CRC-16. The modulator of one burst is at the
//! end of the file.
//!
//! AIS physical layer for one burst: complex samples at 48 kHz (5 per bit) of
//! one channel in, HDLC payloads with a good FCS out.
//!
//! Port of `core/src/ais/ais_phy.cpp`: the receiver cuts each burst out of a
//! ring of samples and decodes it offline. The burst's own frequency is
//! measured, the burst is shifted to 0 Hz and filtered again with a narrow
//! filter; then several timing phases (best eye opening first) are tried with
//! integrate-and-dump bit decisions on the unwrapped phase, a decision-directed
//! slicer, and when that fails a four-state Viterbi search over the Gaussian
//! pulse's intersymbol interference (MLSE). The coherent third stage of the C++
//! code is not ported.

use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_dsp::fir::lowpass_taps;
use rusty_air_sdr_proto::frame::{hdlc_frames, nrzi_decode};
use std::f64::consts::PI;

/// Samples per second after the channel filter.
pub const WORK_RATE: f64 = 48_000.0;
/// Samples per bit.
pub const SPS: f64 = 5.0;

const INT_WIDTH: f64 = 5.0;
const HYPOTHESES: usize = 4;
const REFINE: usize = 2;
const NARROW_PASS_HZ: f64 = 3500.0;
const NARROW_STOP_HZ: f64 = 8500.0;

/// What one burst gave.
#[derive(Debug, Default)]
pub struct BurstResult {
    /// Payloads (bits in message order, without FCS) whose FCS was right.
    pub frames: Vec<Vec<u8>>,
    /// Framed stretches that failed the FCS.
    pub bad: i32,
    /// Carrier offset of the burst, Hz.
    pub cfo_hz: f64,
}

/// NRZI decode and HDLC frame search over a sequence of line levels.
pub fn frames_of(line: &[u8]) -> (Vec<Vec<u8>>, i32) {
    if line.is_empty() {
        return (Vec::new(), 0);
    }
    let mut dec = vec![0u8; line.len()];
    let n = nrzi_decode(line, line[0] as i32, &mut dec).unwrap_or(0);
    let dec = &dec[..n];
    let mut out = vec![0u8; dec.len()];
    let mut lens = vec![0usize; dec.len() / 64 + 2];
    let (good, bad) = hdlc_frames(dec, &mut out, &mut lens);
    let mut frames = Vec::with_capacity(good);
    let mut at = 0;
    for &l in &lens[..good] {
        frames.push(out[at..at + l].to_vec());
        at += l;
    }
    (frames, bad)
}

struct PhaseTrack {
    ph: Vec<f64>,
}

impl PhaseTrack {
    fn at(&self, t: f64) -> f64 {
        let (first, last) = (self.ph[0], self.ph[self.ph.len() - 1]);
        if t <= 0.0 {
            return first;
        }
        let lim = (self.ph.len() - 1) as f64;
        if t >= lim {
            return last;
        }
        let i = t as usize;
        let f = t - i as f64;
        self.ph[i] * (1.0 - f) + self.ph[i + 1] * f
    }
}

struct Slice {
    m: Vec<f64>,
    first: i64,
}

/// Integrate and dump: the frequency over each bit, as the phase change across
/// a window of `w` samples centred on the bit.
fn slice_bits(pt: &PhaseTrack, tau: f64, f0: f64, w: f64, n: usize) -> Slice {
    let half = w / 2.0;
    let k0 = ((half - tau) / SPS).ceil() as i64;
    let k1 = ((n as f64 - 1.0 - half - tau) / SPS).floor() as i64;
    let mut m = Vec::with_capacity((k1 - k0 + 1).max(0) as usize);
    for k in k0..=k1 {
        let t = tau + SPS * k as f64;
        m.push(pt.at(t + half) - pt.at(t - half) - f0 * w);
    }
    Slice { m, first: k0 }
}

/// Four-state Viterbi over the line bits: the integral over bit k is
/// `al * a[k] + be * (a[k-1] + a[k+1])` with a = +-1.
fn mlse_bits(y: &[f64], al: f64, be: f64) -> Vec<u8> {
    let k = y.len();
    let mut out = vec![0u8; k];
    if k < 3 {
        return out;
    }
    let mut back = vec![[0u8; 4]; k + 1];
    let mut cost = [0.0f64; 4];
    for (i, &yk) in y.iter().enumerate() {
        let mut nc = [f64::INFINITY; 4];
        for (st, &cst) in cost.iter().enumerate() {
            let pm = if st >> 1 != 0 { 1.0 } else { -1.0 };
            let cu = if st & 1 != 0 { 1.0 } else { -1.0 };
            for nb in 0..2usize {
                let nx = if nb != 0 { 1.0 } else { -1.0 };
                let e = yk - (al * cu + be * (pm + nx));
                let c = cst + e * e;
                let to = ((st & 1) << 1) | nb;
                if c < nc[to] {
                    nc[to] = c;
                    back[i + 1][to] = st as u8;
                }
            }
        }
        cost = nc;
    }
    let mut st = (0..4).fold(0usize, |b, i| if cost[i] < cost[b] { i } else { b });
    for i in (1..=k).rev() {
        st = back[i][st] as usize;
        out[i - 1] = (st & 1) as u8;
    }
    out
}

fn decode_once(x: &[Complex32], core0: usize, core1: usize) -> BurstResult {
    let mut res = BurstResult::default();
    let n = x.len();
    if n < 100 {
        return res;
    }
    let mut ph = vec![0.0f64; n];
    let mut step = vec![0.0f64; n];
    for i in 1..n {
        let p = x[i] * x[i - 1].conj();
        let s = (p.im as f64).atan2(p.re as f64);
        step[i] = if s.is_finite() { s } else { 0.0 };
        ph[i] = ph[i - 1] + step[i];
    }
    let pt = PhaseTrack { ph };
    let margin = 24;
    let mut a = (core0 + margin).min(n - 1);
    let mut b = if core1 > margin {
        (core1 - margin).min(n)
    } else {
        0
    };
    if b <= a + 20 {
        a = core0.min(n - 1);
        b = core1.min(n);
    }
    if b <= a + 20 {
        return res;
    }
    let f0 = step[a..b].iter().sum::<f64>() / (b - a) as f64;
    let inside = |tau: f64, first: i64, i: usize| {
        let t = tau + SPS * (first + i as i64) as f64;
        t >= a as f64 && t <= b as f64
    };

    // eye opening for each timing phase
    let mut hyp: Vec<(f64, f64)> = (0..10)
        .map(|ti| {
            let tau = 0.5 * ti as f64;
            let s = slice_bits(&pt, tau, f0, INT_WIDTH, n);
            let (mut sum, mut cnt) = (0.0, 0);
            for (i, &m) in s.m.iter().enumerate() {
                if inside(tau, s.first, i) {
                    sum += m.abs();
                    cnt += 1;
                }
            }
            (tau, if cnt > 0 { sum / cnt as f64 } else { 0.0 })
        })
        .collect();
    hyp.sort_by(|p, q| q.1.total_cmp(&p.1));

    for (h, &(tau, _)) in hyp.iter().take(HYPOTHESES).enumerate() {
        let mut off = f0;
        let mut s = slice_bits(&pt, tau, off, INT_WIDTH, n);
        for _ in 0..REFINE {
            // the two levels (marks and spaces); their middle is the slicer
            let (mut hi, mut lo, mut nh, mut nl) = (0.0, 0.0, 0, 0);
            for (i, &m) in s.m.iter().enumerate() {
                if !inside(tau, s.first, i) {
                    continue;
                }
                if m > 0.0 {
                    hi += m;
                    nh += 1;
                } else {
                    lo += m;
                    nl += 1;
                }
            }
            if nh == 0 || nl == 0 {
                break;
            }
            let mid = 0.5 * (hi / nh as f64 + lo / nl as f64) / INT_WIDTH;
            if mid.abs() < 1e-6 {
                break;
            }
            off += mid;
            s = slice_bits(&pt, tau, off, INT_WIDTH, n);
        }
        let line: Vec<u8> = s.m.iter().map(|&m| (m > 0.0) as u8).collect();
        let (mut good, mut bad) = frames_of(&line);
        if good.is_empty() && s.m.len() > 40 {
            // fit alpha and beta to the hard decisions, then search for the best sequence
            let y: Vec<f64> = s.m.iter().map(|&m| m / (PI / 2.0)).collect();
            let mut cur = line;
            for _ in 0..2 {
                let (mut saa, mut sab, mut sbb, mut sya, mut syb) = (0.0, 0.0, 0.0, 0.0, 0.0);
                for i in 1..cur.len().saturating_sub(1) {
                    if !inside(tau, s.first, i) {
                        continue;
                    }
                    let lv = |v: u8| if v != 0 { 1.0 } else { -1.0 };
                    let ak = lv(cur[i]);
                    let nb = lv(cur[i - 1]) + lv(cur[i + 1]);
                    saa += ak * ak;
                    sab += ak * nb;
                    sbb += nb * nb;
                    sya += y[i] * ak;
                    syb += y[i] * nb;
                }
                let det = saa * sbb - sab * sab;
                if det.abs() < 1e-9 {
                    break;
                }
                let al = (sya * sbb - syb * sab) / det;
                let be = (syb * saa - sya * sab) / det;
                if al.is_nan() || al < 0.2 || !be.is_finite() {
                    break;
                }
                let ml = mlse_bits(&y, al, be);
                let (g2, _) = frames_of(&ml);
                if !g2.is_empty() {
                    good = g2;
                    bad = 0;
                    break;
                }
                if ml == cur {
                    break;
                }
                cur = ml;
            }
        }
        if h == 0 {
            res.bad = bad;
        }
        if !good.is_empty() {
            res.frames = good;
            res.bad = 0;
            res.cfo_hz = off * WORK_RATE / (2.0 * PI);
            return res;
        }
    }
    res.cfo_hz = f0 * WORK_RATE / (2.0 * PI);
    res
}

/// The burst shifted down by `w` radians per sample and filtered (zero phase)
/// with the narrow filter.
fn narrow_at(x: &[Complex32], w: f64, taps: &[f32]) -> Vec<Complex32> {
    let n = x.len();
    let m = taps.len() / 2;
    let rot: Vec<Complex32> = x
        .iter()
        .enumerate()
        .map(|(i, &v)| {
            let a = -w * i as f64;
            v * Complex32::new(a.cos() as f32, a.sin() as f32)
        })
        .collect();
    (0..n)
        .map(|i| {
            let lo = i.saturating_sub(m);
            let hi = (i + m).min(n - 1);
            let mut acc = Complex32::default();
            for k in lo..=hi {
                acc += rot[k] * taps[k + m - i];
            }
            acc
        })
        .collect()
}

/// Narrow low-pass taps for the second pass.
pub fn narrow_taps() -> Vec<f32> {
    let cut = ((NARROW_PASS_HZ + NARROW_STOP_HZ) / 2.0 / WORK_RATE) as f32;
    let tr = ((NARROW_STOP_HZ - NARROW_PASS_HZ) / WORK_RATE) as f32;
    lowpass_taps(cut, tr)
}

/// Decode one burst. `x` holds samples around it; `[core0, core1)` is where
/// the power detector saw the signal.
pub fn decode_burst(x: &[Complex32], core0: usize, core1: usize, taps: &[f32]) -> BurstResult {
    let n = x.len();
    if n > 200 && core1 > core0 + 40 {
        let margin = 24;
        let a = (core0 + margin).min(n - 2).max(1);
        let b = if core1 > margin {
            (core1 - margin).min(n)
        } else {
            0
        };
        if b > a + 20 {
            let mut sum = Complex32::default();
            for i in a..b {
                sum += x[i] * x[i - 1].conj();
            }
            let w = (sum.im as f64).atan2(sum.re as f64);
            let w = if w.is_finite() { w } else { 0.0 };
            let y = narrow_at(x, w, taps);
            let mut r = decode_once(&y, core0, core1);
            r.cfo_hz += w * WORK_RATE / (2.0 * PI);
            if !r.frames.is_empty() {
                return r;
            }
            let wide = decode_once(x, core0, core1);
            if !wide.frames.is_empty() || r.bad <= wide.bad {
                return wide;
            }
            return r;
        }
    }
    decode_once(x, core0, core1)
}

/// Decode one burst at a given carrier offset (Hz) through the narrow filter: the frequency candidates of the collision search.
pub fn decode_burst_at(
    x: &[Complex32],
    core0: usize,
    core1: usize,
    hz: f64,
    taps: &[f32],
) -> BurstResult {
    if x.len() < 200 {
        return BurstResult::default();
    }
    let w = 2.0 * PI * hz / WORK_RATE;
    let y = narrow_at(x, w, taps);
    let mut r = decode_once(&y, core0, core1);
    r.cfo_hz += hz;
    r
}

// ---- the transmit side (from ais/tx.rs)

const BT: f64 = 0.4;
const FLAG: [u8; 8] = [0, 1, 1, 1, 1, 1, 1, 0];

/// The line levels of one burst: 24 bits of training sequence, then NRZI of flag, stuffed payload + FCS, flag and 8
/// bits of ramp-down.
pub fn burst_line_bits(payload: &[u8]) -> Vec<u8> {
    use rusty_air_sdr_proto::frame::{fcs_register, nrzi_encode, reverse_octets, stuff};
    let mut fr = payload.to_vec();
    reverse_octets(&mut fr); // octets are sent LSB first
    let crc = !fcs_register(&fr);
    for i in 0..16 {
        fr.push(((crc >> i) & 1) as u8);
    }
    let mut d = FLAG.to_vec();
    let mut st = vec![0u8; fr.len() + fr.len() / 5 + 2];
    let n = stuff(&fr, &mut st).unwrap_or(0);
    d.extend_from_slice(&st[..n]);
    d.extend_from_slice(&FLAG);
    d.extend_from_slice(&[0; 8]);
    let mut line: Vec<u8> = (0..24).map(|i| (i & 1) as u8).collect();
    let mut rest = vec![0u8; d.len()];
    let m = nrzi_encode(&d, 1, &mut rest).unwrap_or(0);
    line.extend_from_slice(&rest[..m]);
    line
}

/// erf, Abramowitz and Stegun 7.1.26 (|error| < 1.5e-7).
fn erf(x: f64) -> f64 {
    let s = if x < 0.0 { -1.0 } else { 1.0 };
    let x = x.abs();
    let t = 1.0 / (1.0 + 0.327_591_1 * x);
    let y = 1.0
        - (((((1.061_405_429 * t - 1.453_152_027) * t) + 1.421_413_741) * t - 0.284_496_736) * t
            + 0.254_829_592)
            * t
            * (-x * x).exp();
    s * y
}

/// Frequency pulse of GMSK: a one bit rectangle through the Gaussian filter (time in bits from the bit centre).
fn freq_pulse(x: f64) -> f64 {
    let a = PI * BT * (2.0 / 2f64.ln()).sqrt();
    0.5 * (erf(a * (x + 0.5)) - erf(a * (x - 0.5)))
}

/// One GMSK burst (BT 0.4, modulation index 0.5, 4 bit ramps) of line levels at `rate`, `bit_rate`, on `fc` Hz, added
/// to `out` from sample `start`.
#[allow(clippy::too_many_arguments)]
pub fn add_burst(
    out: &mut [Complex32],
    start: usize,
    line: &[u8],
    rate: f64,
    bit_rate: f64,
    fc: f64,
    amp: f32,
    phi0: f64,
) {
    let nbits = line.len() as f64;
    let du = bit_rate / rate;
    let w = 2.0 * PI * fc / rate;
    let (mut phi, mut u) = (phi0, 0.0f64);
    let mut i = start;
    while u <= nbits && i < out.len() {
        let kc = u.floor() as i64;
        let mut f = 0.0;
        for kk in (kc - 3)..=(kc + 3) {
            if kk < 0 || kk >= line.len() as i64 {
                continue;
            }
            let a = if line[kk as usize] != 0 { 1.0 } else { -1.0 };
            f += a * freq_pulse(u - kk as f64 - 0.5);
        }
        let env = if u < 4.0 {
            0.5 * (1.0 - (PI * u / 4.0).cos())
        } else if u > nbits - 4.0 {
            0.5 * (1.0 - (PI * (nbits - u) / 4.0).cos())
        } else {
            1.0
        };
        let ang = w * (i - start) as f64 + phi;
        out[i] += Complex32::new((env * ang.cos()) as f32, (env * ang.sin()) as f32) * amp;
        phi += PI / 2.0 * f * du;
        u += du;
        i += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn burst_round_trip() {
        let payload: Vec<u8> = (0..168).map(|i| ((i * 7 + 3) % 5 == 0) as u8).collect();
        let line = burst_line_bits(&payload);
        let mut x = vec![Complex32::default(); 4000];
        add_burst(&mut x, 300, &line, WORK_RATE, 9600.0, 1200.0, 0.5, 0.3);
        let end = 300 + (line.len() as f64 * SPS) as usize;
        let r = decode_burst(&x, 300, end, &narrow_taps());
        assert_eq!(r.frames, vec![payload]);
        assert!((r.cfo_hz - 1200.0).abs() < 250.0, "{}", r.cfo_hz);
    }
}
