// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The LTE turbo code: QPP interleaver, encoder, rate matching and the iterative BCJR decoder.

use super::*;

pub fn turbo_size_ok(k: usize) -> bool {
    QPP.iter().any(|q| q[0] as usize == k)
}

pub fn turbo_size_for(b: usize) -> usize {
    QPP.iter()
        .find(|q| q[0] as usize >= b)
        .map_or(0, |q| q[0] as usize)
}

pub(super) fn qpp(k: usize) -> Vec<usize> {
    let (f1, f2) = QPP
        .iter()
        .find(|q| q[0] as usize == k)
        .map_or((1, 0), |q| (q[1] as u64, q[2] as u64));
    let k64 = k as u64;
    (0..k64)
        .map(|i| ((f1 * i + f2 * i % k64 * i) % k64) as usize)
        .collect()
}

pub(super) fn rsc_encode(c: &[u8], z: &mut [u8]) -> ([u8; 3], [u8; 3]) {
    let (mut s1, mut s2, mut s3) = (0u8, 0u8, 0u8);
    for (k, &b) in c.iter().enumerate() {
        let a = b ^ s2 ^ s3;
        z[k] = a ^ s1 ^ s3;
        s3 = s2;
        s2 = s1;
        s1 = a;
    }
    let (mut tx, mut tz) = ([0u8; 3], [0u8; 3]);
    for k in 0..3 {
        let u = s2 ^ s3;
        tx[k] = u;
        tz[k] = s1 ^ s3;
        s3 = s2;
        s2 = s1;
        s1 = 0;
    }
    (tx, tz)
}

/// d0, d1, d2 of K + 4 bits each, the 12 tail bits placed as in 5.1.3.2.2.
pub fn turbo_encode(c: &[u8]) -> Bits {
    let k = c.len();
    let pi = qpp(k);
    let ci: Vec<u8> = pi.iter().map(|&p| c[p]).collect();
    let mut z = vec![0u8; k];
    let mut zi = vec![0u8; k];
    let (x1, z1) = rsc_encode(c, &mut z);
    let (x2, z2) = rsc_encode(&ci, &mut zi);
    let l = k + 4;
    let mut d = vec![0u8; 3 * l];
    d[..k].copy_from_slice(c);
    d[l..l + k].copy_from_slice(&z);
    d[2 * l..2 * l + k].copy_from_slice(&zi);
    d[k..k + 4].copy_from_slice(&[x1[0], z1[1], x2[0], z2[1]]);
    d[l + k..l + k + 4].copy_from_slice(&[z1[0], x1[2], z2[0], x2[2]]);
    d[2 * l + k..2 * l + k + 4].copy_from_slice(&[x1[1], z1[2], x2[1], z2[2]]);
    d
}

pub(super) fn turbo_buffer(k: usize, f: usize, rv: usize) -> (Vec<i64>, usize) {
    let d = k + 4;
    let r = d.div_ceil(32);
    let kpi = 32 * r;
    let m01 = subblock_map(d, false, &SUBBLOCK_PERM);
    let m2 = subblock_map(d, true, &SUBBLOCK_PERM);
    let mut w = vec![-1i64; 3 * kpi];
    for k2 in 0..kpi {
        let v = m01[k2];
        let null = v < 0 || v < f as i64;
        w[k2] = if null { -1 } else { v };
        w[kpi + 2 * k2] = if null { -1 } else { d as i64 + v };
        let v2 = m2[k2];
        w[kpi + 2 * k2 + 1] = if v2 < 0 { -1 } else { 2 * d as i64 + v2 };
    }
    let ncb = 3 * kpi;
    let k0 = r * (2 * ncb.div_ceil(8 * r) * rv + 2);
    (w, k0)
}

pub fn turbo_rate_match(d: &[u8], k: usize, f: usize, e_len: usize, rv: usize) -> Bits {
    let (w, k0) = turbo_buffer(k, f, rv);
    let mut e = Vec::with_capacity(e_len);
    let mut j = 0;
    while e.len() < e_len {
        let p = w[(k0 + j) % w.len()];
        if p >= 0 {
            e.push(d[p as usize]);
        }
        j += 1;
    }
    e
}

/// Adds the soft values of the received bits into d0, d1, d2 (3 * (K+4) values).
pub fn turbo_rate_recover(e: &[f32], k: usize, f: usize, rv: usize, d: &mut Vec<f32>) {
    let (w, k0) = turbo_buffer(k, f, rv);
    if d.len() != 3 * (k + 4) {
        *d = vec![0.0; 3 * (k + 4)];
    }
    let mut j = 0;
    let mut i = 0;
    while i < e.len() {
        let p = w[(k0 + j) % w.len()];
        if p >= 0 {
            d[p as usize] += e[i];
            i += 1;
        }
        j += 1;
    }
}

pub(super) fn bcjr(
    sys: &[f32],
    par_: &[f32],
    la: &[f32],
    tx: [f32; 3],
    tz: [f32; 3],
    k: usize,
    out: &mut [f32],
) {
    let n = k + 3;
    const NI: f32 = -1e30;
    let mut a = vec![NI; (n + 1) * 8];
    let mut b = vec![NI; (n + 1) * 8];
    a[0] = 0.0;
    let mut ns_t = [[0usize; 2]; 8];
    let mut z_t = [[0u8; 2]; 8];
    for s in 0..8 {
        for u in 0..2 {
            let (s1, s2, s3) = ((s >> 2) & 1, (s >> 1) & 1, s & 1);
            let aa = u ^ s2 ^ s3;
            z_t[s][u] = (aa ^ s1 ^ s3) as u8;
            ns_t[s][u] = (aa << 2) | (s1 << 1) | s2;
        }
    }
    let sg = |b: bool| if b { -1.0f32 } else { 1.0 };
    let gam = |kk: usize, s: usize, u: usize| -> Option<f32> {
        if kk < k {
            return Some(0.5 * ((sys[kk] + la[kk]) * sg(u != 0) + par_[kk] * sg(z_t[s][u] != 0)));
        }
        let (s2, s3) = ((s >> 1) & 1, s & 1);
        if u != (s2 ^ s3) {
            return None;
        }
        Some(0.5 * (tx[kk - k] * sg(u != 0) + tz[kk - k] * sg(z_t[s][u] != 0)))
    };
    for kk in 0..n {
        for s in 0..8 {
            let av = a[kk * 8 + s];
            if av < -1e29 {
                continue;
            }
            for u in 0..2 {
                if let Some(g) = gam(kk, s, u) {
                    let ns = ns_t[s][u];
                    let t = &mut a[(kk + 1) * 8 + ns];
                    *t = t.max(av + g);
                }
            }
        }
        let mx = a[(kk + 1) * 8..(kk + 2) * 8]
            .iter()
            .cloned()
            .fold(NI, f32::max);
        a[(kk + 1) * 8..(kk + 2) * 8]
            .iter_mut()
            .for_each(|v| *v -= mx);
    }
    b[n * 8] = 0.0;
    for kk in (0..n).rev() {
        for s in 0..8 {
            let mut best = NI;
            for u in 0..2 {
                if let Some(g) = gam(kk, s, u) {
                    let bn = b[(kk + 1) * 8 + ns_t[s][u]];
                    if bn >= -1e29 {
                        best = best.max(bn + g);
                    }
                }
            }
            b[kk * 8 + s] = best;
        }
        let mx = b[kk * 8..kk * 8 + 8].iter().cloned().fold(NI, f32::max);
        b[kk * 8..kk * 8 + 8].iter_mut().for_each(|v| *v -= mx);
        if kk < k {
            let (mut m0, mut m1) = (NI, NI);
            for s in 0..8 {
                let av = a[kk * 8 + s];
                if av < -1e29 {
                    continue;
                }
                for u in 0..2 {
                    if let Some(g) = gam(kk, s, u) {
                        let v = av + g + b[(kk + 1) * 8 + ns_t[s][u]];
                        if u == 1 {
                            m1 = m1.max(v);
                        } else {
                            m0 = m0.max(v);
                        }
                    }
                }
            }
            out[kk] = m0 - m1;
        }
    }
}

/// Max-log-MAP turbo decoder: `d` as from `turbo_rate_recover`; F filler bits are known zeros. `check` (when given) is
/// called after each iteration on the hard decisions and stops the iterations when it returns true.
pub fn turbo_decode(
    d: &[f32],
    k: usize,
    f: usize,
    iterations: usize,
    check: Option<Check>,
) -> Option<Bits> {
    let l = k + 4;
    if d.len() < 3 * l || !turbo_size_ok(k) {
        return None;
    }
    let (d0, d1, d2) = (&d[..l], &d[l..2 * l], &d[2 * l..3 * l]);
    let pi = qpp(k);
    let mut sys = d0[..k].to_vec();
    sys[..f.min(k)].iter_mut().for_each(|v| *v = 50.0);
    let sys_i: Vec<f32> = pi.iter().map(|&p| sys[p]).collect();
    let mut la = vec![0f32; k];
    let mut le = vec![0f32; k];
    let mut la_i = vec![0f32; k];
    let mut tot = vec![0f32; k];
    let tx1 = [d0[k], d2[k], d1[k + 1]];
    let tz1 = [d1[k], d0[k + 1], d2[k + 1]];
    let tx2 = [d0[k + 2], d2[k + 2], d1[k + 3]];
    let tz2 = [d1[k + 2], d0[k + 3], d2[k + 3]];
    let mut out = vec![0u8; k];
    let sc = 0.75f32;
    for _ in 0..iterations {
        bcjr(&sys, &d1[..k], &la, tx1, tz1, k, &mut tot);
        for kk in 0..k {
            le[kk] = sc * (tot[kk] - sys[kk] - la[kk]);
        }
        for i in 0..k {
            la_i[i] = le[pi[i]];
        }
        bcjr(&sys_i, &d2[..k], &la_i, tx2, tz2, k, &mut tot);
        for i in 0..k {
            let kk = pi[i];
            la[kk] = sc * (tot[i] - sys_i[i] - la_i[i]);
            out[kk] = u8::from(tot[i] < 0.0);
        }
        if let Some(c) = check
            && c(&out)
        {
            return Some(out);
        }
    }
    if check.is_some() { None } else { Some(out) }
}
