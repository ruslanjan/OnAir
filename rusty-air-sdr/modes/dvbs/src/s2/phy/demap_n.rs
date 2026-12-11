// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Table 12: MODCOD 1..28 -> (modulation, rate index); 0 is a dummy PLFRAME.
pub(super) const MODCODS: [(usize, usize); 28] = [
    (0, 0),
    (0, 1),
    (0, 2),
    (0, 3),
    (0, 4),
    (0, 5),
    (0, 6),
    (0, 7),
    (0, 8),
    (0, 9),
    (0, 10),
    (1, 4),
    (1, 5),
    (1, 6),
    (1, 8),
    (1, 9),
    (1, 10),
    (2, 5),
    (2, 6),
    (2, 7),
    (2, 8),
    (2, 9),
    (2, 10),
    (3, 6),
    (3, 7),
    (3, 8),
    (3, 9),
    (3, 10),
];

impl Dims {
    pub fn new(m: usize, rate: usize, short: bool) -> Option<Dims> {
        modcod(m, rate)?;
        let (n, k, kbch, t) = code_dims(rate, short)?;
        let bps = m + 2;
        let xs = n / bps;
        Some(Dims {
            modulation: m,
            rate,
            short,
            nldpc: n,
            kldpc: k,
            kbch,
            t,
            bits_per_symbol: bps,
            xfec_symbols: xs,
            slots: xs / 90,
        })
    }

    /// PLFRAME length in symbols (header, slots and pilot blocks, clause 5.5).
    pub fn frame_symbols(&self, pilots: bool) -> usize {
        frame_symbols_slots(self.slots, pilots)
    }

    /// Human name: "8PSK 3/5 short".
    pub fn name(&self) -> String {
        format!(
            "{} {}{}",
            MOD_NAMES[self.modulation],
            RATE_NAMES[self.rate],
            if self.short { " short" } else { "" }
        )
    }
}

/// Normalisation factor of the min-sum decoder per MODCOD (the C++ `s2LdpcAlpha` table, measured for its decoder with
/// a two-minimum correction; for the plain normalised min-sum here the factors are moved a little lower).
pub fn ldpc_alpha(m: usize, rate: usize, short: bool) -> f32 {
    const N: [[f32; RATES]; 4] = [
        [
            0.94, 0.94, 0.90, 0.86, 0.78, 0.90, 0.86, 0.86, 0.90, 0.86, 0.86,
        ],
        [0.0, 0.0, 0.0, 0.0, 0.88, 0.86, 0.86, 0.0, 0.82, 0.86, 0.86],
        [0.0, 0.0, 0.0, 0.0, 0.0, 0.88, 0.86, 0.86, 0.84, 0.84, 0.84],
        [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.84, 0.78, 0.80, 0.86, 0.86],
    ];
    const S: [[f32; RATES]; 4] = [
        [
            0.94, 0.94, 0.90, 0.86, 0.78, 0.92, 0.86, 0.86, 0.90, 0.86, 0.0,
        ],
        [0.0, 0.0, 0.0, 0.0, 0.88, 0.88, 0.86, 0.0, 0.86, 0.84, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, 0.86, 0.88, 0.86, 0.88, 0.86, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.90, 0.90, 0.88, 0.86, 0.0],
    ];
    if m > 3 || rate >= RATES {
        return 0.8;
    }
    let t = if short { &S } else { &N };
    let v = if t[m][rate] > 0.0 {
        t[m][rate]
    } else {
        t[0][rate]
    };
    // the plain normalised min-sum wants a smaller factor than the corrected one the table was measured for
    if v > 0.0 { v * 0.92 } else { 0.78 }
}

pub(super) const P32: [(u8, usize, f64); 32] = [
    (0b10001, 0, 45.0),
    (0b10101, 0, 135.0),
    (0b10111, 0, 225.0),
    (0b10011, 0, 315.0),
    (0b10000, 1, 15.0),
    (0b00000, 1, 45.0),
    (0b00001, 1, 75.0),
    (0b00101, 1, 105.0),
    (0b00100, 1, 135.0),
    (0b10100, 1, 165.0),
    (0b10110, 1, 195.0),
    (0b00110, 1, 225.0),
    (0b00111, 1, 255.0),
    (0b00011, 1, 285.0),
    (0b00010, 1, 315.0),
    (0b10010, 1, 345.0),
    (0b11000, 2, 0.0),
    (0b01000, 2, 22.5),
    (0b11001, 2, 45.0),
    (0b01001, 2, 67.5),
    (0b01101, 2, 90.0),
    (0b11101, 2, 112.5),
    (0b01100, 2, 135.0),
    (0b11100, 2, 157.5),
    (0b11110, 2, 180.0),
    (0b01110, 2, 202.5),
    (0b11111, 2, 225.0),
    (0b01111, 2, 247.5),
    (0b01011, 2, 270.0),
    (0b11011, 2, 292.5),
    (0b01010, 2, 315.0),
    (0b11010, 2, 337.5),
];

pub(super) fn build_constellation(m: usize, rate: usize) -> Vec<Complex32> {
    match m {
        QPSK => (0..4)
            .map(|l| {
                Complex32::new(
                    (1 - 2 * (l >> 1)) as f32 * FRAC_1_SQRT_2,
                    (1 - 2 * (l & 1)) as f32 * FRAC_1_SQRT_2,
                )
            })
            .collect(),
        PSK8 => {
            const ANG: [f64; 8] = [45.0, 0.0, 180.0, 225.0, 90.0, 315.0, 135.0, 270.0];
            ANG.iter().map(|&a| polar(1.0, a)).collect()
        }
        APSK16 => {
            let g = gamma16(rate);
            let r1 = 2.0 / (1.0 + 3.0 * g * g).sqrt();
            let rr = [r1, g * r1];
            let mut v = vec![Complex32::new(0.0, 0.0); 16];
            for &(l, ring, deg) in &P16 {
                v[l as usize] = polar(rr[ring], deg);
            }
            v
        }
        _ => {
            let (g1, g2) = gamma32(rate);
            let r1 = (8.0 / (1.0 + 3.0 * g1 * g1 + 4.0 * g2 * g2)).sqrt();
            let rr = [r1, g1 * r1, g2 * r1];
            let mut v = vec![Complex32::new(0.0, 0.0); 32];
            for &(l, ring, deg) in &P32 {
                v[l as usize] = polar(rr[ring], deg);
            }
            v
        }
    }
}

/// Max-log demapper. `sigma2` is the noise variance per real dimension; `llr[i * bps + b] > 0` means bit 0.
pub fn demap(sym: &[Complex32], m: usize, rate: usize, sigma2: f32, llr: &mut Vec<f32>) {
    let bps = m + 2;
    let w = 1.0 / (2.0 * sigma2.max(1e-6));
    llr.clear();
    llr.resize(sym.len() * bps, 0.0);
    if m == QPSK {
        let k = 4.0 * FRAC_1_SQRT_2 * w;
        for (i, s) in sym.iter().enumerate() {
            llr[2 * i] = k * s.re;
            llr[2 * i + 1] = k * s.im;
        }
        return;
    }
    let c = constellation(m, rate);
    let p = 1usize << bps;
    let mut cr = [0f32; 32];
    let mut ci = [0f32; 32];
    for k in 0..p {
        cr[k] = c[k].re;
        ci[k] = c[k].im;
    }
    match bps {
        3 => demap_n::<3, 8>(sym, &cr, &ci, w, llr),
        4 => demap_n::<4, 16>(sym, &cr, &ci, w, llr),
        _ => demap_n::<5, 32>(sym, &cr, &ci, w, llr),
    }
}

pub(super) fn demap_n<const M: usize, const P: usize>(
    sym: &[Complex32],
    cr: &[f32; 32],
    ci: &[f32; 32],
    w: f32,
    llr: &mut [f32],
) {
    const B: usize = 8;
    for (blk, out) in sym.chunks(B).zip(llr.chunks_mut(B * M)) {
        let cnt = blk.len();
        let mut yr = [0f32; B];
        let mut yi = [0f32; B];
        for l in 0..B {
            let v = blk[if l < cnt { l } else { 0 }];
            yr[l] = v.re;
            yi[l] = v.im;
        }
        let mut m0 = [[1e30f32; B]; M];
        let mut m1 = [[1e30f32; B]; M];
        for p in 0..P {
            let mut d = [0f32; B];
            for l in 0..B {
                let a = yr[l] - cr[p];
                let b = yi[l] - ci[p];
                d[l] = a * a + b * b;
            }
            for b in 0..M {
                if (p >> (M - 1 - b)) & 1 == 1 {
                    for l in 0..B {
                        m1[b][l] = m1[b][l].min(d[l]);
                    }
                } else {
                    for l in 0..B {
                        m0[b][l] = m0[b][l].min(d[l]);
                    }
                }
            }
        }
        for l in 0..cnt {
            for b in 0..M {
                out[l * M + b] = (m1[b][l] - m0[b][l]) * w;
            }
        }
    }
}

// ============================================================================ PL scrambling (clause 5.5.4)
/// R(i) in 0..3 of the Gold code number `n` (the symbol i is multiplied by exp(j R(i) pi/2)), 66420 values.
pub fn scrambling_rn(n: u32) -> std::sync::Arc<Vec<u8>> {
    use std::sync::{Arc, Mutex};
    static XY: OnceLock<(Vec<u8>, Vec<u8>)> = OnceLock::new();
    static CACHE: OnceLock<Mutex<Vec<(u32, Arc<Vec<u8>>)>>> = OnceLock::new();
    const NN: usize = (1 << 18) - 1;
    let n = n % NN as u32;
    let cache = CACHE.get_or_init(|| Mutex::new(Vec::new()));
    if let Ok(g) = cache.lock()
        && let Some(e) = g.iter().find(|e| e.0 == n)
    {
        return e.1.clone();
    }
    let (xs, ys) = XY.get_or_init(|| {
        let mut xs = vec![0u8; NN];
        let mut ys = vec![0u8; NN];
        xs[0] = 1;
        ys[..18].fill(1);
        for i in 0..NN - 18 {
            xs[i + 18] = xs[i + 7] ^ xs[i];
            ys[i + 18] = ys[i + 10] ^ ys[i + 7] ^ ys[i + 5] ^ ys[i];
        }
        (xs, ys)
    });
    let z = |i: usize| xs[(i + n as usize) % NN] ^ ys[i % NN];
    let v: Vec<u8> = (0..66420)
        .map(|i| 2 * z((i + 131072) % NN) + z(i))
        .collect();
    let v = Arc::new(v);
    if let Ok(mut g) = cache.lock() {
        if g.len() > 16 {
            g.remove(0);
        }
        g.push((n, v.clone()));
    }
    v
}
