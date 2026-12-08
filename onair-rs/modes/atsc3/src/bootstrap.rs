// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ATSC 3.0 bootstrap (A/321): the short signal at the start of every frame that tells a receiver the version, the
//! bandwidth, the sample rate of the rest of the frame and what the Preamble looks like. Always 6.144 Msamples/s in a
//! 4.5 MHz band. The generator is for the test signal; the detector finds the bootstrap and reads the signalling.
//! After `core/src/atsc3/atsc3_bootstrap.cpp`.

use crate::fft::with_fft;
use crate::util::{C32, c32};
use std::f64::consts::PI;
use std::sync::OnceLock;

pub const BOOTSTRAP_RATE: f64 = 6_144_000.0;
pub const BOOTSTRAP_FFT: usize = 2048;
pub const BOOTSTRAP_SYMBOL: usize = 3072;
const NZC: usize = 1499;
const NH: i32 = 749;
const LEN_B: usize = 504;
const LEN_C: usize = 520;
const ZC_ROOT: f64 = 137.0;
const SEEDS: [u32; 8] = [
    0x019D, 0x00ED, 0x01E8, 0x00E8, 0x00FB, 0x0021, 0x0054, 0x00EC,
];
const MAX_SYMBOLS: usize = 8;

/// The bootstrap's signalling.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bootstrap {
    /// 0..7: selects the pseudo-noise seed (major version 0).
    pub minor_version: u32,
    /// Including the first (synchronisation) symbol.
    pub num_symbols: usize,
    pub ea_wake_up: u32,
    /// 0..30: see [`min_time_to_next_ms`].
    pub min_time_to_next: u32,
    /// 0 = 6 MHz, 1 = 7 MHz, 2 = 8 MHz.
    pub system_bandwidth: u32,
    /// 0..80: the rest of the frame runs at (N + 16) * 0.384 MHz.
    pub bsr_coefficient: u32,
    /// A/322 Annex H.
    pub preamble_structure: u32,
}

impl Default for Bootstrap {
    fn default() -> Self {
        Bootstrap {
            minor_version: 0,
            num_symbols: 4,
            ea_wake_up: 0,
            min_time_to_next: 0,
            system_bandwidth: 0,
            bsr_coefficient: 0,
            preamble_structure: 0,
        }
    }
}

/// Samples per second of the part after the bootstrap.
pub fn post_bootstrap_rate(b: &Bootstrap) -> f64 {
    (b.bsr_coefficient as f64 + 16.0) * 384_000.0
}

/// Lower bound of the time to the next frame, ms.
pub fn min_time_to_next_ms(x: u32) -> u32 {
    match x {
        0..=7 => 50 * x + 50,
        8..=15 => 100 * (x - 8) + 500,
        16..=23 => 200 * (x - 16) + 1300,
        _ => 400 * (x.min(31) - 24) + 2900,
    }
}

/// Pseudo-noise bits of A/321 5.2.2 (a Fibonacci register x^16 + x^15 + x^14 + x + 1, output before the first clock).
fn pn_bits(seed: u32, count: usize) -> Vec<u8> {
    let mut p = vec![0u8; count];
    let mut r = seed & 0xFFFF;
    for v in p.iter_mut() {
        *v = (r & 1) as u8;
        let fb = (r ^ (r >> 1) ^ (r >> 14) ^ (r >> 15)) & 1;
        r = (r >> 1) | (fb << 15);
    }
    p
}

fn pn_of(minor: u32) -> &'static [u8] {
    static T: OnceLock<Vec<Vec<u8>>> = OnceLock::new();
    &T.get_or_init(|| {
        SEEDS
            .iter()
            .map(|&s| pn_bits(s, (MAX_SYMBOLS + 1) * NH as usize))
            .collect()
    })[(minor & 7) as usize]
}

/// Frequency-domain values of bootstrap symbol n (Zadoff-Chu times PN, mirrored around DC), unit power per sample.
fn freq_symbol(pn: &[u8], n: usize) -> Vec<C32> {
    let mut x = vec![c32(0.0, 0.0); BOOTSTRAP_FFT];
    let sc = 1.0 / ((NZC - 1) as f64).sqrt();
    for k in -NH..=NH {
        if k == 0 {
            continue;
        }
        let idx = (k + NH) as f64;
        let ph = -PI * ZC_ROOT * idx * (idx + 1.0) / NZC as f64;
        let pi = if k < 0 {
            (n as i32 + 1) * NH + k
        } else {
            (n as i32 + 1) * NH - k
        };
        let c = if pn[pi as usize] != 0 { -sc } else { sc };
        x[((k + BOOTSTRAP_FFT as i32) % BOOTSTRAP_FFT as i32) as usize] =
            c32((ph.cos() * c) as f32, (ph.sin() * c) as f32);
    }
    x
}

/// Relative cyclic shift for 8 signalling bits (b[0] most significant), Gray code of A/321 5.3.2.
fn relative_shift(b: &[u32; 8], nb: usize) -> usize {
    let mut m = 0usize;
    for i in 0..=10usize {
        let bit = if i + nb > 10 {
            let mut s = 0;
            for v in b.iter().take(10 - i + 1) {
                s ^= v;
            }
            s & 1
        } else if i + nb == 10 {
            1
        } else {
            0
        };
        m |= (bit as usize) << i;
    }
    m
}

fn time_symbol(x: &[C32], shift: usize, negate: bool, cab: bool, out: &mut [C32]) {
    let mut a: Vec<C32> = x.iter().map(|&v| if negate { -v } else { v }).collect();
    with_fft(BOOTSTRAP_FFT, |f| f.inverse(&mut a));
    let n = BOOTSTRAP_FFT;
    let aa: Vec<C32> = (0..n).map(|t| a[(t + shift) % n]).collect();
    let rot = |turns: f64| crate::util::expj(2.0 * PI * turns);
    for (i, o) in out.iter_mut().enumerate().take(BOOTSTRAP_SYMBOL) {
        *o = if cab {
            if i < LEN_C {
                aa[i + 1528]
            } else if i < LEN_C + n {
                aa[i - LEN_C]
            } else {
                aa[i - 1024] * rot(i as f64 / n as f64)
            }
        } else if i < LEN_B {
            aa[i + 1528] * rot(-(i as f64 - LEN_C as f64) / n as f64)
        } else if i < 1024 {
            aa[i + 1024]
        } else {
            aa[i - 1024]
        };
    }
}

fn field_bits(b: &Bootstrap, symbol: usize) -> [u32; 8] {
    let mut v = [0u32; 8];
    let mut put = |from: usize, count: usize, value: u32| {
        for i in 0..count {
            v[from + i] = (value >> (count - 1 - i)) & 1;
        }
    };
    match symbol {
        1 => {
            put(0, 1, (b.ea_wake_up >> 1) & 1);
            put(1, 5, b.min_time_to_next);
            put(6, 2, b.system_bandwidth);
        }
        2 => {
            put(0, 1, b.ea_wake_up & 1);
            put(1, 7, b.bsr_coefficient);
        }
        3 => put(0, 8, b.preamble_structure),
        _ => {}
    }
    v
}

/// The bootstrap as 6.144 Msamples/s baseband: num_symbols * 3072 samples of unit power.
pub fn generate_bootstrap(b: &Bootstrap) -> Vec<C32> {
    let ns = b.num_symbols.clamp(1, MAX_SYMBOLS);
    let pn = pn_of(b.minor_version);
    let mut out = vec![c32(0.0, 0.0); ns * BOOTSTRAP_SYMBOL];
    let mut abs = 0usize;
    for n in 0..ns {
        let x = freq_symbol(pn, n);
        if n > 0 {
            let f = field_bits(b, n);
            let rel = relative_shift(&f, if n <= 3 { 8 } else { 0 });
            abs = (abs + rel) % BOOTSTRAP_FFT;
        }
        time_symbol(
            &x,
            abs,
            n == ns - 1,
            n == 0,
            &mut out[n * BOOTSTRAP_SYMBOL..(n + 1) * BOOTSTRAP_SYMBOL],
        );
    }
    out
}

/// A found bootstrap.
#[derive(Clone, Copy, Debug, Default)]
pub struct Detection {
    pub found: bool,
    /// First sample of the bootstrap in the input.
    pub start: usize,
    /// 0..1, how well the first symbol matches (noise: about 0.06).
    pub metric: f32,
    pub info: Bootstrap,
    /// The signalling was consistent.
    pub valid: bool,
}

/// The conjugated spectrum of the first symbol of a seed for correlation blocks of `f` samples, and its energy.
fn seed_template(seed: usize, f: usize) -> &'static (Vec<C32>, f64) {
    static T: OnceLock<Vec<(Vec<C32>, f64)>> = OnceLock::new();
    static T2: OnceLock<Vec<(Vec<C32>, f64)>> = OnceLock::new();
    let make = |f: usize| -> Vec<(Vec<C32>, f64)> {
        (0..8)
            .map(|s| {
                let x = freq_symbol(pn_of(s as u32), 0);
                let mut sym = vec![c32(0.0, 0.0); BOOTSTRAP_SYMBOL];
                time_symbol(&x, 0, false, true, &mut sym);
                let mut tf = vec![c32(0.0, 0.0); f];
                let mut e = 0.0;
                for (i, v) in sym.iter().enumerate() {
                    tf[i] = *v;
                    e += v.norm_sqr() as f64;
                }
                with_fft(f, |ff| ff.forward(&mut tf));
                for v in tf.iter_mut() {
                    *v = v.conj();
                }
                (tf, e)
            })
            .collect()
    };
    if f <= 32768 {
        &T.get_or_init(|| make(32768))[seed]
    } else {
        &T2.get_or_init(|| make(65536))[seed]
    }
}

/// Looks for a bootstrap in `x` (6.144 Msamples/s) and reads its signalling. Needs the whole bootstrap after the
/// start. `seed_only`: try only that minor version.
pub fn detect_bootstrap(x: &[C32], seed_only: Option<u32>) -> Detection {
    let mut d = Detection::default();
    let l = BOOTSTRAP_SYMBOL;
    let n = x.len();
    if n < 4 * l {
        return d;
    }
    let (s0, s1) = match seed_only {
        Some(s) if s < 8 => (s as usize, s as usize + 1),
        _ => (0, 8),
    };
    let f = if n <= 32768 { 32768 } else { 65536 };
    let mut csum = vec![0.0f64; n + 1];
    for i in 0..n {
        let v = x[i].norm_sqr() as f64;
        csum[i + 1] = csum[i] + if v.is_finite() { v } else { 0.0 };
    }
    let et = seed_template(s0, f).1;
    let last_start = n - 4 * l;
    let mut best_pos: Option<usize> = None;
    let mut best_seed = 0usize;
    let mut best2 = 0.0f64;
    let mut blk = vec![c32(0.0, 0.0); f];
    let mut prod = vec![c32(0.0, 0.0); f];
    let ff = (f as f64) * (f as f64);
    let mut p0 = 0usize;
    while p0 <= last_start {
        let m = f.min(n - p0);
        blk.fill(c32(0.0, 0.0));
        for i in 0..m {
            let v = x[p0 + i];
            blk[i] = if v.re.is_finite() && v.im.is_finite() {
                v
            } else {
                c32(0.0, 0.0)
            };
        }
        with_fft(f, |t| t.forward(&mut blk));
        for s in s0..s1 {
            let tf = &seed_template(s, f).0;
            for i in 0..f {
                prod[i] = blk[i] * tf[i];
            }
            with_fft(f, |t| t.inverse(&mut prod));
            let mut i = 0usize;
            while i + l <= m && i < f - l + 1 && p0 + i <= last_start {
                let ew = csum[p0 + i + l] - csum[p0 + i];
                if ew > 0.0 {
                    let m2 = prod[i].norm_sqr() as f64 / ff / (et * ew);
                    if m2 > best2 {
                        best2 = m2;
                        best_pos = Some(p0 + i);
                        best_seed = s;
                    }
                }
                i += 1;
            }
        }
        p0 += f - l;
    }
    let best_m = best2.sqrt();
    d.metric = best_m as f32;
    let Some(best_pos) = best_pos else {
        return d;
    };
    if best_m < 0.2 {
        return d;
    }
    d.found = true;
    d.start = best_pos;
    d.info.minor_version = best_seed as u32;
    // read the symbols: the cyclic shift of each from the correlation of its spectrum with the known one
    let pn = pn_of(best_seed as u32);
    let nfft = BOOTSTRAP_FFT;
    let mut prev_peak = c32(1.0, 0.0);
    let mut prev_shift = 0usize;
    let mut nsym = 0usize;
    let mut rel = [0usize; MAX_SYMBOLS];
    let mut ok = true;
    for s in 0..MAX_SYMBOLS {
        let base = best_pos + s * l;
        if base + l > n {
            ok = false;
            break;
        }
        let a_start = base + if s == 0 { LEN_C } else { 1024 };
        let mut y: Vec<C32> = x[a_start..a_start + nfft].to_vec();
        with_fft(nfft, |t| t.forward(&mut y));
        let xs = freq_symbol(pn, s);
        let mut z: Vec<C32> = y.iter().zip(&xs).map(|(a, b)| a * b.conj()).collect();
        with_fft(nfft, |t| t.forward(&mut z));
        let mut pk = 0usize;
        let mut pv = -1.0f32;
        for (t, v) in z.iter().enumerate() {
            let a = v.norm_sqr();
            if a > pv {
                pv = a;
                pk = t;
            }
        }
        let peak = z[pk];
        if s > 0 {
            rel[s] = (pk + nfft - prev_shift) % nfft;
            if (peak * prev_peak.conj()).re < 0.0 {
                nsym = s + 1; // the phase inversion marks the last symbol
                break;
            }
        }
        prev_shift = pk;
        prev_peak = peak;
    }
    if !ok || nsym < 4 {
        return d;
    }
    d.info.num_symbols = nsym;
    d.valid = true;
    let mut fields = [[0u32; 8]; 4];
    for s in 1..=3 {
        let r = rel[s] as i64;
        let q = (((r - 4) as f64 / 8.0).round() as i64) & 255;
        let diff = ((r - (q * 8 + 4)).rem_euclid(nfft as i64) + nfft as i64 / 2) % nfft as i64
            - nfft as i64 / 2;
        if diff.abs() > 3 {
            d.valid = false;
        }
        let mut m = [0u32; 8];
        for (i, mi) in m.iter_mut().enumerate() {
            *mi = ((q >> (7 - i)) & 1) as u32;
        }
        fields[s][0] = m[0];
        for k in 1..8 {
            fields[s][k] = m[k] ^ m[k - 1];
        }
    }
    let to_int = |b: &[u32]| b.iter().fold(0u32, |a, &v| (a << 1) | v);
    d.info.ea_wake_up = (fields[1][0] << 1) | fields[2][0];
    d.info.min_time_to_next = to_int(&fields[1][1..6]);
    d.info.system_bandwidth = to_int(&fields[1][6..8]);
    d.info.bsr_coefficient = to_int(&fields[2][1..8]);
    d.info.preamble_structure = to_int(&fields[3][..]);
    if d.info.bsr_coefficient > 80 {
        d.valid = false;
    }
    d
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn generate_and_detect() {
        let b = Bootstrap {
            minor_version: 3,
            num_symbols: 4,
            ea_wake_up: 2,
            min_time_to_next: 9,
            system_bandwidth: 0,
            bsr_coefficient: 2,
            preamble_structure: 77,
        };
        let s = generate_bootstrap(&b);
        let p: f64 = s.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / s.len() as f64;
        assert!((p - 1.0).abs() < 0.05, "power {p}");
        let mut x = vec![c32(0.0, 0.0); 1000];
        x.extend_from_slice(&s);
        x.extend(vec![c32(0.0, 0.0); 30000]);
        let d = detect_bootstrap(&x, None);
        assert!(d.found && d.valid, "{d:?}");
        assert_eq!(d.start, 1000);
        assert_eq!(d.info, b);
    }
}
