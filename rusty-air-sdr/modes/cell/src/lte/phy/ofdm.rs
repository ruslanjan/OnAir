// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! QPSK, transmit diversity and the OFDM modulator and demodulator.

use super::*;

pub fn qpsk(b0: u8, b1: u8) -> Complex32 {
    Complex32::new(
        if b0 != 0 {
            -FRAC_1_SQRT_2
        } else {
            FRAC_1_SQRT_2
        },
        if b1 != 0 {
            -FRAC_1_SQRT_2
        } else {
            FRAC_1_SQRT_2
        },
    )
}

/// Transmit diversity (6.3.3.3 / 6.3.4.3): symbols to per-port symbols; padded to a multiple of the ports.
pub fn txd_encode(d0: &[Complex32], ports: usize) -> Vec<Vec<Complex32>> {
    let mut d = d0.to_vec();
    while !d.len().is_multiple_of(ports) {
        d.push(ZERO);
    }
    let s = FRAC_1_SQRT_2;
    let mut y = vec![vec![ZERO; d.len()]; ports];
    match ports {
        1 => y[0] = d,
        2 => {
            for i in (0..d.len()).step_by(2) {
                let (x0, x1) = (d[i], d[i + 1]);
                y[0][i] = x0 * s;
                y[1][i] = -x1.conj() * s;
                y[0][i + 1] = x1 * s;
                y[1][i + 1] = x0.conj() * s;
            }
        }
        _ => {
            for i in (0..d.len()).step_by(4) {
                let (x0, x1, x2, x3) = (d[i], d[i + 1], d[i + 2], d[i + 3]);
                y[0][i] = x0 * s;
                y[2][i] = -x1.conj() * s;
                y[0][i + 1] = x1 * s;
                y[2][i + 1] = x0.conj() * s;
                y[1][i + 2] = x2 * s;
                y[3][i + 2] = -x3.conj() * s;
                y[1][i + 3] = x3 * s;
                y[3][i + 3] = x2.conj() * s;
            }
        }
    }
    y
}

/// The inverse on received REs r with per-port channel h[p][j] and noise variance nv: 2 LLRs per symbol (positive = 0).
pub fn txd_decode(r: &[Complex32], h: &[Vec<Complex32>], ports: usize, nv: f32, o: &mut Vec<f32>) {
    let nv = nv.max(1e-9);
    let n = r.len();
    let push = |o: &mut Vec<f32>, z: Complex32, sc: f32| {
        o.push(sc * z.re);
        o.push(sc * z.im);
    };
    if ports == 1 {
        let sc = 2.0 * std::f32::consts::SQRT_2 / nv;
        for j in 0..n {
            push(o, r[j] * h[0][j].conj(), sc);
        }
        return;
    }
    let sc = 2.0 / nv;
    let pair = |o: &mut Vec<f32>, j: usize, pa: usize, pb: usize| {
        let ha = (h[pa][j] + h[pa][j + 1]) * 0.5;
        let hb = (h[pb][j] + h[pb][j + 1]) * 0.5;
        let (r0, r1) = (r[j], r[j + 1]);
        push(o, ha.conj() * r0 + hb * r1.conj(), sc);
        push(o, ha.conj() * r1 - hb * r0.conj(), sc);
    };
    if ports == 2 {
        let mut j = 0;
        while j + 1 < n {
            pair(o, j, 0, 1);
            j += 2;
        }
        if n % 2 == 1 {
            o.extend([0.0, 0.0]);
        }
        return;
    }
    let mut j = 0;
    while j + 3 < n {
        pair(o, j, 0, 2);
        pair(o, j + 2, 1, 3);
        j += 4;
    }
    for _ in n - n % 4..n {
        o.extend([0.0, 0.0]);
    }
}

/// OFDM: one subframe grid to 15 nfft time samples (appended).
pub fn ofdm_mod(g: &Grid, n_rb: usize, nfft: usize, out: &mut Vec<Complex32>) {
    let ifft = fft_plan(nfft, true);
    let mut b = vec![ZERO; nfft];
    for l in 0..14 {
        b.fill(ZERO);
        for k in 0..g.n_sc {
            b[bin(k, n_rb, nfft)] = g.at(l, k);
        }
        ifft.process(&mut b);
        let cp = cp_len(l, nfft);
        out.extend_from_slice(&b[nfft - cp..]);
        out.extend_from_slice(&b);
    }
}

/// And back: `x` holds the subframe (15 nfft samples); Y scaled so a subcarrier's amplitude is that of its tone.
pub fn ofdm_demod(x: &[Complex32], n_rb: usize, nfft: usize) -> Grid {
    let mut g = Grid::new(12 * n_rb);
    if x.len() < 15 * nfft {
        return g;
    }
    let fft = fft_plan(nfft, false);
    let mut b = vec![ZERO; nfft];
    for l in 0..14 {
        let cp = cp_len(l, nfft);
        let off = cp / 4;
        let s = sym_start(l, nfft) + cp - off;
        b.copy_from_slice(&x[s..s + nfft]);
        fft.process(&mut b);
        for k in 0..g.n_sc {
            let bi = bin(k, n_rb, nfft);
            let fb = if bi < nfft / 2 {
                bi as f64
            } else {
                bi as f64 - nfft as f64
            };
            let a = 2.0 * PI * fb * off as f64 / nfft as f64;
            g.set(
                l,
                k,
                b[bi] / nfft as f32 * Complex32::new(a.cos() as f32, a.sin() as f32),
            );
        }
    }
    g
}

/// Linear interpolation over 0..n from values at ascending positions, extrapolated at both ends.
pub(super) fn interp(pos: &[usize], val: &[Complex32], n: usize) -> Vec<Complex32> {
    match pos.len() {
        0 => vec![ZERO; n],
        1 => vec![val[0]; n],
        m => {
            let mut j = 0;
            (0..n)
                .map(|i| {
                    while j + 2 < m && pos[j + 1] <= i {
                        j += 1;
                    }
                    let t = (i as f32 - pos[j] as f32) / (pos[j + 1] as f32 - pos[j] as f32);
                    val[j] + (val[j + 1] - val[j]) * t
                })
                .collect()
        }
    }
}
