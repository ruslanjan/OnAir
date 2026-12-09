// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DJI DroneID (the OcuSync 2 broadcast burst), the parts a receiver needs (port of `core/src/dji/dji_proto.cpp`). Written from
// the public description in Schiller et al., "Drone Security and the Mysterious Case of DJI's DroneID", NDSS 2023 (the OFDM
// parameters, the cyclic prefixes, the ZC roots 600 and 147, the LTE turbo code and Gold sequence, the packet structure of
// the appendix), and the MIT-licensed notes and scripts of proto17/dji_droneid (the 7200-bit frame, K = 1408 with a CRC-24,
// the scrambler seed, the carrier mapping). No code of the AGPL-licensed RUB-SysSec/DroneSecurity receiver was used.
//
// A burst: 9 OFDM symbols at 15.36 Msps (FFT 1024, 15 kHz spacing, 600 carriers around an empty DC bin), cyclic prefix 80
// samples for the first and last symbol and 72 for the others (9880 samples, 643 us); symbols 4 and 6 (1-based) are
// Zadoff-Chu sequences (roots 600 and 147), the other seven carry QPSK. Some drones leave out the first symbol. The six data
// symbols after the first carry 6 x 600 x 2 = 7200 bits: Gold-scrambled (LTE sequence, seed 0x12345678), the rate-matched
// output (rv 0) of the LTE turbo code (K = 1408, QPP interleaver) of 176 bytes: the DroneID packet (91 bytes), padding and a
// CRC-24A.

use super::*;

// ---- the burst on the air

/// The 9 (or 8: no first symbol) symbols of a burst at 15.36 Msps with cyclic prefixes, from 7200 scrambled coded bits.
pub fn build_burst(bits: &[u8], with_first: bool) -> Vec<Complex32> {
    let mut fft = Fft::new(FFT);
    let sc = 1.0 / (CARRIERS as f32).sqrt();
    let z1 = zc_freq(ZC_ROOT[0]);
    let z2 = zc_freq(ZC_ROOT[1]);
    let mut out = Vec::with_capacity(BURST_SAMPLES);
    let mut bi = 0;
    let mut lf: u32 = 0xACE1; // the first symbol: a fixed pattern (its content is not published)
    for s in 0..SYMS {
        if s == 0 && !with_first {
            continue;
        }
        let mut f = vec![Complex32::default(); FFT];
        for k in 0..CARRIERS {
            let v = if s == ZC_SYM[0] {
                z1[k]
            } else if s == ZC_SYM[1] {
                z2[k]
            } else if s == 0 {
                lf = lf.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                qpsk(((lf >> 20) & 1) as u8, ((lf >> 21) & 1) as u8)
            } else {
                let b0 = bits.get(bi).copied().unwrap_or(0);
                let b1 = bits.get(bi + 1).copied().unwrap_or(0);
                bi += 2;
                qpsk(b0, b1)
            };
            f[carrier_bin(k)] = v;
        }
        fft.inverse(&mut f);
        f.iter_mut().for_each(|v| *v *= sc);
        let cp = cp_len(s);
        out.extend_from_slice(&f[FFT - cp..]);
        out.extend_from_slice(&f);
    }
    out
}

/// What receiving one burst gave.
#[derive(Clone, Debug, Default)]
pub struct BurstResult {
    /// Both Zadoff-Chu symbols found.
    pub zc: bool,
    pub zc1: f32,
    pub zc2: f32,
    pub timing: i64,
    pub cfo_hz: f64,
    pub snr_db: f32,
    pub id: Option<DroneId>,
}

/// How well carriers (in carrier order) carry a Zadoff-Chu sequence whatever the timing error: the phase steps of
/// Y x conj(Z) between neighbouring carriers add up when they match. About 0.04 for noise, 1 for a clean symbol.
pub(super) fn zc_coherence(y: &[Complex32], z: &[Complex32]) -> f32 {
    let mut acc = Complex32::default();
    let mut den = 0.0f64;
    let mut prev = y[0] * z[0].conj();
    for k in 1..CARRIERS {
        let h = y[k] * z[k].conj();
        if k != 300 {
            acc += h * prev.conj();
            den += f64::from(h.norm()) * f64::from(prev.norm());
        }
        prev = h;
    }
    (f64::from(acc.norm()) / (den + 1e-12)) as f32
}

pub(super) fn carriers_of(spec: &[Complex32]) -> Vec<Complex32> {
    (0..CARRIERS).map(|k| spec[carrier_bin(k)]).collect()
}

pub(super) fn derot(x: &[Complex32], f: f64, y: &mut [Complex32]) {
    let step = -2.0 * PI * f / FS;
    for (n, (o, &v)) in y.iter_mut().zip(x).enumerate() {
        let ph = (step * n as f64) % (2.0 * PI);
        *o = v * Complex32::new(ph.cos() as f32, ph.sin() as f32);
    }
}

/// Receives one burst: `x` at 15.36 Msps, centred on DC (frequency offset up to about +-100 kHz), with a margin of a few
/// hundred samples on both sides.
pub fn receive_burst(x: &[Complex32]) -> BurstResult {
    let mut r = BurstResult {
        timing: -1,
        ..BurstResult::default()
    };
    let n = x.len();
    let w = 72;
    let mut off = [0usize; 8];
    for j in 1..8 {
        off[j] = off[j - 1] + cp_len(j) + FFT;
    }
    let span = off[7] + w + FFT;
    if n < span + 8 || x.iter().any(|v| !v.re.is_finite() || !v.im.is_finite()) {
        return r;
    }
    // 1. the cyclic prefixes: the product of a sample and the one 1024 later, summed over the eight symbols, peaks at the start
    let mut pc = vec![Complex32::default(); n - FFT + 1];
    let mut pe = vec![0f32; n - FFT + 1];
    {
        let (mut a, mut e) = (num_complex::Complex64::default(), 0f64);
        for i in 0..n - FFT {
            let v = x[i] * x[i + FFT].conj();
            a += num_complex::Complex64::new(f64::from(v.re), f64::from(v.im));
            e += 0.5 * f64::from(x[i].norm_sqr() + x[i + FFT].norm_sqr());
            pc[i + 1] = Complex32::new(a.re as f32, a.im as f32);
            pe[i + 1] = e as f32;
        }
    }
    let cp_sum = |t: usize| -> (Complex32, f32) {
        let mut s = Complex32::default();
        let mut e = 0.0;
        for &o in &off {
            s += pc[t + o + w] - pc[t + o];
            e += pe[t + o + w] - pe[t + o];
        }
        (s, e)
    };
    let mut best = None;
    let mut best_m = 0.0f32;
    for t in 0..=n - span {
        let (s, e) = cp_sum(t);
        let m = s.norm() / (e + 1e-12);
        if m > best_m {
            best_m = m;
            best = Some(t);
        }
    }
    let Some(best) = best else {
        return r;
    };
    // eight cyclic prefixes in a row look the same when shifted by a symbol: the Zadoff-Chu symbol decides among the neighbours
    const EARLY: usize = 36;
    let mut fft = Fft::new(FFT);
    let mut y = vec![Complex32::default(); n];
    let symbol_at = |y: &[Complex32], t0: i64, i: usize, fft: &mut Fft| -> Option<Vec<Complex32>> {
        let st = t0 + body_start(i) as i64 - EARLY as i64;
        if st < 0 || st as usize + FFT > n {
            return None;
        }
        let mut v = y[st as usize..st as usize + FFT].to_vec();
        fft.forward(&mut v);
        Some(v)
    };
    let z1 = zc_freq(ZC_ROOT[0]);
    let z2 = zc_freq(ZC_ROOT[1]);
    let (mut t0, mut f1, mut best_c) = (0i64, 0.0f64, -1.0f32);
    for dt in [0i64, -8, 8, 1096, -1096, 1104, -1104, 2192, -2192] {
        let tau = best as i64 + dt;
        if tau < 0 || tau as usize + span > n {
            continue;
        }
        let (s, _) = cp_sum(tau as usize);
        let fc = -f64::from(s.arg()) / (2.0 * PI * FFT as f64) * FS;
        derot(x, fc, &mut y);
        let tt = tau - (80 + FFT) as i64;
        let Some(y1) = symbol_at(&y, tt, ZC_SYM[0], &mut fft) else {
            continue;
        };
        let c = zc_coherence(&carriers_of(&y1), &z1);
        if c > best_c {
            best_c = c;
            t0 = tt;
            f1 = fc;
        }
    }
    r.timing = t0;
    if best_c < 0.0 {
        return r;
    }
    // The whole carriers of offset: a Zadoff-Chu sequence shifted by s carriers is the same sequence delayed by
    // 1024 root s / 601 samples, which a timing error cannot tell from it, but the two symbols (roots 600 and 147) move by
    // different amounts: the difference of their delays gives s.
    derot(x, f1, &mut y);
    let (Some(a), Some(b)) = (
        symbol_at(&y, t0, ZC_SYM[0], &mut fft),
        symbol_at(&y, t0, ZC_SYM[1], &mut fft),
    ) else {
        return r;
    };
    let delay = |yv: &[Complex32], z: &[Complex32]| -> f64 {
        let mut acc = Complex32::default();
        let mut prev = yv[carrier_bin(0)] * z[0].conj();
        for k in 1..CARRIERS {
            let h = yv[carrier_bin(k)] * z[k].conj();
            if k != 300 {
                acc += h * prev.conj();
            }
            prev = h;
        }
        -f64::from(acc.arg()) * FFT as f64 / (2.0 * PI)
    };
    let wrap = |v: f64| {
        let mut v = v % 1024.0;
        if v > 512.0 {
            v -= 1024.0;
        }
        if v < -512.0 {
            v += 1024.0;
        }
        v
    };
    let (m1, m2) = (delay(&a, &z1), delay(&b, &z2));
    let (mut best_sh, mut best_d) = (0i32, 1e9);
    for sh in -12..=12i32 {
        let p1 = -1024.0 * f64::from(ZC_ROOT[0]) * f64::from(sh) / 601.0;
        let p2 = -1024.0 * f64::from(ZC_ROOT[1]) * f64::from(sh) / 601.0;
        let (e1, e2) = (wrap(m1 - p1), wrap(m2 - p2));
        let cost = wrap(e1 - e2).abs() + 0.05 * (e1 - EARLY as f64).abs();
        if cost < best_d {
            best_d = cost;
            best_sh = sh;
        }
    }
    r.cfo_hz = f1 + f64::from(best_sh) * SPACING_HZ;
    derot(x, r.cfo_hz, &mut y);
    let mut v: Vec<Vec<Complex32>> = vec![Vec::new(); SYMS];
    for s in 1..SYMS {
        let Some(f) = symbol_at(&y, t0, s, &mut fft) else {
            return r;
        };
        v[s] = carriers_of(&f);
    }
    r.zc1 = zc_coherence(&v[ZC_SYM[0]], &z1);
    r.zc2 = zc_coherence(&v[ZC_SYM[1]], &z2);
    r.zc = r.zc1 > 0.3 && r.zc2 > 0.3;
    if !r.zc {
        return r;
    }
    // 3. channel from the two Zadoff-Chu symbols; the common phase step between them carries any offset left
    let h1: Vec<Complex32> = (0..CARRIERS)
        .map(|k| v[ZC_SYM[0]][k] * z1[k].conj())
        .collect();
    let h2: Vec<Complex32> = (0..CARRIERS)
        .map(|k| v[ZC_SYM[1]][k] * z2[k].conj())
        .collect();
    let cross: Complex32 = (0..CARRIERS).map(|k| h2[k] * h1[k].conj()).sum();
    let phi = cross.arg();
    let rot = Complex32::from_polar(1.0, -phi);
    let hb: Vec<Complex32> = (0..CARRIERS).map(|k| (h1[k] + h2[k] * rot) * 0.5).collect();
    let sig = hb.iter().map(|h| f64::from(h.norm_sqr())).sum::<f64>() / CARRIERS as f64;
    let noi: f64 = (0..CARRIERS)
        .map(|k| f64::from((h1[k] - h2[k] * rot).norm_sqr()))
        .sum();
    let sigma2 = (noi / (2.0 * CARRIERS as f64)).max(sig * 1e-4).max(1e-30);
    r.snr_db = (10.0 * (sig / sigma2).log10()) as f32;
    // 4. soft bits of the six data symbols
    let gain = (2.0 * 2f64.sqrt() / sigma2) as f32;
    let mut eq = Vec::with_capacity(BURST_BITS / 2);
    for &s in &DATA_SYM {
        let g = Complex32::from_polar(1.0, phi * (s as f32 - ZC_SYM[0] as f32) / 2.0);
        for k in 0..CARRIERS {
            eq.push(v[s][k] * (hb[k] * g).conj() * gain);
        }
    }
    // 5. descramble and decode; the orientation of the constellation and the seed convention are tried until the CRC holds
    let mut llr = vec![0f32; BURST_BITS];
    for var in 0..2 {
        let scr = scrambler_bits(BURST_BITS, var);
        for rot4 in 0..4 {
            let q = Complex32::from_polar(1.0, -PI32 / 2.0 * rot4 as f32);
            for i in 0..BURST_BITS / 2 {
                let e = eq[i] * q;
                llr[2 * i] = if scr[2 * i] == 1 { -e.re } else { e.re };
                llr[2 * i + 1] = if scr[2 * i + 1] == 1 { -e.im } else { e.im };
            }
            if let Some(frame) = turbo_decode(&llr, 8) {
                r.id = parse_drone_id(&frame);
                return r;
            }
        }
    }
    r
}
