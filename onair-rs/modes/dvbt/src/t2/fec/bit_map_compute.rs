// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn bit_map_compute(f: &PlpFec) -> Vec<u32> {
    let Some(d) = dims(f) else { return Vec::new() };
    let (n, nbch, q) = (d.n_ldpc, d.k_ldpc, d.q);
    let mut tu: Vec<u32> = (0..n as u32).collect();
    for t in 0..q {
        for s in 0..360 {
            tu[nbch + 360 * t + s] = (nbch + q * s + t) as u32;
        }
    }
    if f.modulation == 0 {
        if f.short && (f.rate == 6 || f.rate == 7) {
            return tu;
        }
        return (0..n as u32).collect();
    }
    let sh = f.short;
    let (twist, mux, cols): (&[u16], &[u16], usize) = match f.modulation {
        1 => (
            if sh { &TWIST_16S } else { &TWIST_16N },
            if !sh && f.rate == 1 {
                &MUX_16_35
            } else if sh && f.rate == 6 {
                &MUX_16_13
            } else if sh && f.rate == 7 {
                &MUX_16_25
            } else {
                &MUX_16
            },
            8,
        ),
        2 => (
            if sh { &TWIST_64S } else { &TWIST_64N },
            if !sh && f.rate == 1 {
                &MUX_64_35
            } else if sh && f.rate == 6 {
                &MUX_64_13
            } else if sh && f.rate == 7 {
                &MUX_64_25
            } else {
                &MUX_64
            },
            12,
        ),
        _ if !sh => (
            &TWIST_256N,
            if f.rate == 1 {
                &MUX_256_35
            } else if f.rate == 2 {
                &MUX_256_23
            } else {
                &MUX_256
            },
            16,
        ),
        _ => (
            &TWIST_256S,
            if f.rate == 6 {
                &MUX_256S_13
            } else if f.rate == 7 {
                &MUX_256S_25
            } else {
                &MUX_256S
            },
            8,
        ),
    };
    let rows = n / cols;
    let mut tv = vec![0u32; n];
    let mut idx = 0;
    for col in 0..cols {
        let mut off = twist[col] as usize;
        for _ in 0..rows {
            tv[off + rows * col] = tu[idx];
            idx += 1;
            off = (off + 1) % rows;
        }
    }
    idx = 0;
    for j in 0..rows {
        for c in 0..cols {
            tu[idx] = tv[rows * c + j];
            idx += 1;
        }
    }
    let mut out = vec![0u32; n];
    let mut o = 0;
    for g in 0..n / cols {
        for e in 0..cols {
            out[o] = tu[g * cols + mux[e] as usize];
            o += 1;
        }
    }
    out
}

pub(super) fn axis_map(m: u8) -> &'static AxisMap {
    static MAPS: OnceLock<Vec<AxisMap>> = OnceLock::new();
    let maps = MAPS.get_or_init(|| {
        (0..4u8)
            .map(|m| {
                let bits = 2 * (m as usize + 1);
                let p = 1usize << bits;
                let pts: Vec<Complex32> = (0..p).map(|l| qam_point(m, false, l)).collect();
                let mut re_bits = Vec::new();
                let mut im_bits = Vec::new();
                for b in 0..bits {
                    let sh = bits - 1 - b;
                    let moves_re = (0..p).any(|x| (pts[x].re - pts[x ^ (1 << sh)].re).abs() > 1e-6);
                    if moves_re {
                        re_bits.push(b);
                    } else {
                        im_bits.push(b);
                    }
                }
                let nb = bits / 2;
                let mut re_level = vec![0f32; 1 << nb];
                let mut im_level = vec![0f32; 1 << nb];
                for x in 0..p {
                    let mut ri = 0;
                    let mut ii = 0;
                    for &b in &re_bits {
                        ri = (ri << 1) | ((x >> (bits - 1 - b)) & 1);
                    }
                    for &b in &im_bits {
                        ii = (ii << 1) | ((x >> (bits - 1 - b)) & 1);
                    }
                    if ri < re_level.len() {
                        re_level[ri] = pts[x].re;
                    }
                    if ii < im_level.len() {
                        im_level[ii] = pts[x].im;
                    }
                }
                let mut sets0 = vec![[0u8; 8]; nb];
                let mut sets1 = vec![[0u8; 8]; nb];
                for b in 0..nb {
                    let sh = nb - 1 - b;
                    let (mut i0, mut i1) = (0, 0);
                    for i in 0..(1usize << nb) {
                        if (i >> sh) & 1 == 1 {
                            sets1[b][i1] = i as u8;
                            i1 += 1;
                        } else {
                            sets0[b][i0] = i as u8;
                            i0 += 1;
                        }
                    }
                }
                AxisMap {
                    nb,
                    re_bits,
                    im_bits,
                    re_level,
                    im_level,
                    sets0,
                    sets1,
                }
            })
            .collect()
    });
    &maps[m as usize % 4]
}

#[allow(clippy::too_many_arguments)]
pub(super) fn demap_generic<const L: usize, const NB: usize>(
    f: &PlpFec,
    a: &AxisMap,
    cells: &[Complex32],
    n0: &[f32],
    n: usize,
    llr: &mut [f32],
    map: Option<&[u32]>,
) {
    let m = 2 * NB;
    let mut re_l = [0f32; L];
    let mut im_l = [0f32; L];
    re_l.copy_from_slice(&a.re_level[..L]);
    im_l.copy_from_slice(&a.im_level[..L]);
    let mut s0 = [[0u8; 8]; NB];
    let mut s1 = [[0u8; 8]; NB];
    s0.copy_from_slice(&a.sets0[..NB]);
    s1.copy_from_slice(&a.sets1[..NB]);
    let (sr, cr) = if f.rotation {
        ROT_DEG[f.modulation as usize % 4].to_radians().sin_cos()
    } else {
        (0.0, 1.0)
    };
    let (sr, cr) = (sr as f32, cr as f32);
    let mut o_re = [0f32; 4];
    let mut o_im = [0f32; 4];
    for s in 0..n {
        let (yi, yq, nvi, nvq);
        if f.rotation {
            let s1i = if s + 1 < n { s + 1 } else { 0 };
            let ai = cells[s].re;
            let aq = cells[s1i].im;
            yi = ai * cr + aq * sr;
            yq = aq * cr - ai * sr;
            nvi = cr * cr * n0[s] + sr * sr * n0[s1i];
            nvq = cr * cr * n0[s1i] + sr * sr * n0[s];
        } else {
            yi = cells[s].re;
            yq = cells[s].im;
            nvi = n0[s];
            nvq = n0[s];
        }
        let wi = 1.0 / (2.0 * nvi).max(1e-9);
        let wq = 1.0 / (2.0 * nvq).max(1e-9);
        let yi = if yi.is_finite() { yi } else { 0.0 };
        let yq = if yq.is_finite() { yq } else { 0.0 };
        axis_llr::<L, NB>(yi, wi, &re_l, &s0, &s1, &mut o_re);
        axis_llr::<L, NB>(yq, wq, &im_l, &s0, &s1, &mut o_im);
        let o = s * m;
        match map {
            Some(mp) => {
                for b in 0..NB {
                    llr[mp[o + a.re_bits[b]] as usize] = o_re[b];
                    llr[mp[o + a.im_bits[b]] as usize] = o_im[b];
                }
            }
            None => {
                for b in 0..NB {
                    llr[o + a.re_bits[b]] = o_re[b];
                    llr[o + a.im_bits[b]] = o_im[b];
                }
            }
        }
    }
}
