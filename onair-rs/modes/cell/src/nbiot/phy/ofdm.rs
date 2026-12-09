// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The resource grid, OFDM modulation, channel estimation and the NPBCH coding.

use super::*;

/// One subframe: 14 x 12.
pub type Grid = [[Complex32; SC]; SYMS];

pub fn empty_grid() -> Grid {
    [[ZERO; SC]; SYMS]
}

pub(super) fn half_tw(t: i64) -> Complex32 {
    let a = PI * t as f64 / NFFT as f64;
    Complex32::new(a.cos() as f32, a.sin() as f32)
}

/// One subframe grid to SUBFRAME samples.
pub fn modulate(g: &Grid, out: &mut [Complex32]) {
    let ifft = fft_plan(NFFT, true);
    let mut b = [ZERO; NFFT];
    for l in 0..SYMS {
        b.fill(ZERO);
        for k in 0..SC {
            b[(k + NFFT - 6) % NFFT] = g[l][k];
        }
        ifft.process(&mut b);
        let (cp, u) = (sym_cp(l) as i64, sym_useful(l) as i64);
        for n in -cp..NFFT as i64 {
            out[(u + n) as usize] = b[n.rem_euclid(NFFT as i64) as usize] * half_tw(n);
        }
    }
}

pub(super) const ADV: i64 = 3;

/// The demodulator: `x` holds the subframe's samples.
pub fn demod(x: &[Complex32]) -> Grid {
    let mut g = empty_grid();
    if x.len() < SUBFRAME {
        return g;
    }
    let fft = fft_plan(NFFT, false);
    let mut b = [ZERO; NFFT];
    for (l, row) in g.iter_mut().enumerate() {
        let u = sym_useful(l) as i64 - ADV;
        for (n, v) in b.iter_mut().enumerate() {
            *v = x[(u + n as i64) as usize] * half_tw(n as i64 - ADV).conj();
        }
        fft.process(&mut b);
        for (k, y) in row.iter_mut().enumerate() {
            let m = k as i64 - 6;
            let a = 2.0 * PI * m as f64 * ADV as f64 / NFFT as f64;
            *y = b[m.rem_euclid(NFFT as i64) as usize]
                * Complex32::new(a.cos() as f32, a.sin() as f32)
                / NFFT as f32;
        }
    }
    g
}

pub struct Chan {
    /// Per port, per symbol (flat over the 180 kHz).
    pub h: [[Complex32; SYMS]; 2],
    pub nv: f32,
    pub rsrp: f32,
}

/// The channel from the NRS of a subframe; None when it has no pilot energy.
pub fn estimate_channel(y: &Grid, pci: usize, sf: usize, ports: usize) -> Option<Chan> {
    let mut c = Chan {
        h: [[ZERO; SYMS]; 2],
        nv: 1e-3,
        rsrp: 0.0,
    };
    let (mut resid, mut pw, mut nres, mut npw) = (0f64, 0f64, 0, 0);
    for p in 0..ports.min(2) {
        let mut hs = [ZERO; 2];
        for (s, hv) in hs.iter_mut().enumerate() {
            let mut z = [ZERO; 4];
            for li in 0..2 {
                let l = 7 * s + 5 + li;
                let base = nrs_base(p, l, pci)?;
                for m in 0..2 {
                    z[2 * li + m] = y[l][base + 6 * m] * nrs_value(pci, sf, l, m).conj();
                }
            }
            *hv = z.iter().sum::<Complex32>() * 0.25;
            for v in z {
                resid += (v - *hv).norm_sqr() as f64;
                nres += 1;
                if p == 0 {
                    pw += v.norm_sqr() as f64;
                    npw += 1;
                }
            }
        }
        let (m0, m1) = (hs[0].norm(), hs[1].norm());
        let (p0, dp) = (hs[0].arg(), (hs[1] * hs[0].conj()).arg());
        for l in 0..SYMS {
            let t = (l as f32 - 5.5) / 7.0;
            c.h[p][l] = Complex32::from_polar((m0 + (m1 - m0) * t).max(0.0), p0 + dp * t);
        }
    }
    c.rsrp = if npw > 0 {
        (pw / npw as f64) as f32
    } else {
        0.0
    };
    c.nv = if nres > 0 {
        (resid / nres as f64 * 4.0 / 3.0) as f32
    } else {
        1e-3
    };
    c.nv = c.nv.max(1e-4 * c.rsrp.max(1e-12));
    (c.rsrp.is_finite() && c.rsrp > 0.0).then_some(c)
}

/// LLRs (positive = 0) of the QPSK symbols on the REs; `rot` derotates each RE first (the Rel-14 NPBCH rotation).
pub fn demap(
    y: &Grid,
    c: &Chan,
    res: &[(usize, usize)],
    ports: usize,
    rot: Option<&[Complex32]>,
    out: &mut Vec<f32>,
) {
    let r: Vec<Complex32> = res
        .iter()
        .enumerate()
        .map(|(j, &(l, k))| y[l][k] * rot.map_or(Complex32::new(1.0, 0.0), |t| t[j].conj()))
        .collect();
    let h: Vec<Vec<Complex32>> = (0..ports)
        .map(|p| res.iter().map(|&(l, _)| c.h[p][l]).collect())
        .collect();
    txd_decode(&r, &h, ports, c.nv, out);
}

/// The coded NPBCH of a 640 ms period, scrambled: 1600 bits.
pub fn npbch_code(m: &Mib, ports: usize, pci: usize) -> Bits {
    let mut b = mib_encode(m);
    append_crc(&mut b, CRC16, 16, if ports == 2 { 0xFFFF } else { 0 });
    let mut e = conv_rate_match(&conv_encode(&b), 1600);
    for (x, s) in e.iter_mut().zip(gold(pci as u32, 1600)) {
        *x ^= s;
    }
    e
}

/// The Rel-14 NPBCH symbol rotation of frame n_f (36.211 10.2.4.4): 100 unit values.
pub fn npbch_rotation(pci: usize, nf: usize) -> Vec<Complex32> {
    let f = (nf % 8 + 1) as u32;
    let c = gold((pci as u32 + 1) * f * f * f * 512 + pci as u32, 200);
    (0..100)
        .map(|i| match (c[2 * i], c[2 * i + 1]) {
            (0, 0) => Complex32::new(1.0, 0.0),
            (1, 0) => Complex32::new(-1.0, 0.0),
            (0, _) => Complex32::new(0.0, 1.0),
            _ => Complex32::new(0.0, -1.0),
        })
        .collect()
}
