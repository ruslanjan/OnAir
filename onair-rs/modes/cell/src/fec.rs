// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The channel coding of the LTE / NB-IoT / NR broadcast channels (3GPP TS 36.212, 38.211 5.2.1), written from the
//! specifications: CRCs, the Gold sequence, the tail-biting convolutional code with its rate matching and a wrap-around
//! Viterbi decoder, and the turbo code with its rate matching and a max-log-MAP decoder. Bits are u8 0/1; soft values
//! are LLRs, positive = bit 0 more likely.

pub type Bits = Vec<u8>;
/// A check of a decoded block (a CRC), for early stopping.
pub type Check<'a> = &'a dyn Fn(&[u8]) -> bool;

pub const CRC24A: u32 = 0x864CFB;
pub const CRC24B: u32 = 0x800063;
pub const CRC16: u32 = 0x1021;
pub const CRC8: u32 = 0x9B;
pub const CRC24C: u32 = 0xB2B117;

pub const SUBBLOCK_PERM: [usize; 32] = [
    0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30, 1, 17, 9, 25, 5, 21, 13, 29, 3, 19,
    11, 27, 7, 23, 15, 31,
];
pub const SUBBLOCK_PERM_CONV: [usize; 32] = [
    1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31, 0, 16, 8, 24, 4, 20, 12, 28, 2, 18,
    10, 26, 6, 22, 14, 30,
];

/// CRC (36.212 5.1.1), MSB first: the parity of `a`.
pub fn crc(a: &[u8], poly: u32, len: u32) -> u32 {
    let top = 1u32 << (len - 1);
    let mask = if len == 32 {
        u32::MAX
    } else {
        (1u32 << len) - 1
    };
    let mut r = 0u32;
    for &b in a {
        let fb = ((r & top) != 0) ^ (b & 1 != 0);
        r = (r << 1) & mask;
        if fb {
            r ^= poly;
        }
    }
    r & mask
}

pub fn append_crc(b: &mut Bits, poly: u32, len: u32, xor_mask: u32) {
    let p = crc(b, poly, len) ^ xor_mask;
    for i in (0..len).rev() {
        b.push(((p >> i) & 1) as u8);
    }
}

pub fn check_crc(b: &[u8], poly: u32, len: u32, xor_mask: u32) -> bool {
    let len_u = len as usize;
    if b.len() < len_u {
        return false;
    }
    let n = b.len() - len_u;
    let p = b[n..].iter().fold(0u32, |p, &x| (p << 1) | (x & 1) as u32);
    (crc(&b[..n], poly, len) ^ xor_mask) == p
}

/// Gold sequence c(n) of 36.211 7.2 / 38.211 5.2.1, n = 0 .. len-1.
pub fn gold(cinit: u32, len: usize) -> Bits {
    const NC: usize = 1600;
    let n = len + NC + 31;
    let mut x1 = vec![0u8; n];
    let mut x2 = vec![0u8; n];
    x1[0] = 1;
    for i in 0..31 {
        x2[i] = ((cinit >> i) & 1) as u8;
    }
    for i in 0..n - 31 {
        x1[i + 31] = x1[i + 3] ^ x1[i];
        x2[i + 31] = x2[i + 3] ^ x2[i + 2] ^ x2[i + 1] ^ x2[i];
    }
    (0..len).map(|i| x1[i + NC] ^ x2[i + NC]).collect()
}

#[inline]
fn par(v: u32) -> u8 {
    (v.count_ones() & 1) as u8
}

/// Tail-biting convolutional code, rate 1/3, K = 7, G = 133, 171, 165 (octal): out is d0, d1, d2 of K bits each.
pub fn conv_encode(inp: &[u8]) -> Bits {
    let k = inp.len();
    let mut out = vec![0u8; 3 * k];
    let mut reg = 0u32;
    for j in 0..6.min(k) {
        reg |= ((inp[k - 1 - j] & 1) as u32) << (5 - j);
    }
    for i in 0..k {
        let w = (((inp[i] & 1) as u32) << 6) | reg;
        out[i] = par(w & 0o133);
        out[k + i] = par(w & 0o171);
        out[2 * k + i] = par(w & 0o165);
        reg = w >> 1;
    }
    out
}

/// The 32-column sub-block interleaver: v index -> d index (negative: a dummy bit).
fn subblock_map(d: usize, turbo_stream2: bool, perm: &[usize; 32]) -> Vec<i64> {
    let r = d.div_ceil(32);
    let kpi = 32 * r;
    let nd = (kpi - d) as i64;
    (0..kpi)
        .map(|k| {
            let y = if turbo_stream2 {
                (SUBBLOCK_PERM[k / r] + 32 * (k % r) + 1) % kpi
            } else {
                (k % r) * 32 + perm[k / r]
            };
            y as i64 - nd
        })
        .collect()
}

fn conv_buffer(k: usize) -> Vec<i64> {
    let m = subblock_map(k, false, &SUBBLOCK_PERM_CONV);
    let mut w = Vec::with_capacity(3 * m.len());
    for s in 0..3 {
        for &v in &m {
            w.push(if v < 0 { -1 } else { (s * k) as i64 + v });
        }
    }
    w
}

pub fn conv_rate_match(d: &[u8], e_len: usize) -> Bits {
    let k = d.len() / 3;
    let w = conv_buffer(k);
    let mut e = Vec::with_capacity(e_len);
    let mut j = 0;
    while e.len() < e_len && !w.is_empty() {
        let p = w[j % w.len()];
        if p >= 0 {
            e.push(d[p as usize]);
        }
        j += 1;
    }
    e
}

pub fn conv_rate_recover(e: &[f32], k: usize) -> Vec<f32> {
    let w = conv_buffer(k);
    let mut d = vec![0f32; 3 * k];
    let mut j = 0;
    let mut i = 0;
    while i < e.len() && !w.is_empty() {
        let p = w[j % w.len()];
        if p >= 0 {
            d[p as usize] += e[i];
            i += 1;
        }
        j += 1;
    }
    d
}

/// Wrap-around Viterbi decoder of the tail-biting code; llr holds d0, d1, d2 of K values each.
pub fn viterbi_tb(llr: &[f32], k: usize) -> Bits {
    if k == 0 || llr.len() < 3 * k {
        return Vec::new();
    }
    let n = 3 * k;
    let mut pm = [0f32; 64];
    let mut dec = vec![0u8; n * 64];
    for t in 0..n {
        let kk = t % k;
        let (l0, l1, l2) = (llr[kk], llr[k + kk], llr[2 * k + kk]);
        let mut nm = [0f32; 64];
        for ns in 0..64u32 {
            let u = ns >> 5;
            let (mut best, mut bb) = (-1e30f32, 0u8);
            for b in 0..2u32 {
                let reg = ((ns & 31) << 1) | b;
                let w = (u << 6) | reg;
                let m = pm[reg as usize]
                    + if par(w & 0o133) != 0 { -l0 } else { l0 }
                    + if par(w & 0o171) != 0 { -l1 } else { l1 }
                    + if par(w & 0o165) != 0 { -l2 } else { l2 };
                if m > best {
                    best = m;
                    bb = b as u8;
                }
            }
            nm[ns as usize] = best;
            dec[t * 64 + ns as usize] = bb;
        }
        let mx = nm.iter().cloned().fold(f32::MIN, f32::max);
        for s in 0..64 {
            pm[s] = if mx.is_finite() { nm[s] - mx } else { 0.0 };
        }
    }
    let mut s = (0..64)
        .max_by(|&a, &b| {
            pm[a]
                .partial_cmp(&pm[b])
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .unwrap_or(0);
    let mut all = vec![0u8; n];
    for t in (0..n).rev() {
        all[t] = (s >> 5) as u8;
        s = ((s & 31) << 1) | dec[t * 64 + s] as usize;
    }
    all[k..2 * k].to_vec()
}

// ---------------------------------------------------------------- turbo code

/// 36.212 Table 5.1.3-3: K, f1, f2.
#[rustfmt::skip]
const QPP: [[u32; 3]; 188] = [
[40,3,10],
[48,7,12],
[56,19,42],
[64,7,16],
[72,7,18],
[80,11,20],
[88,5,22],
[96,11,24],
[104,7,26],
[112,41,84],
[120,103,90],
[128,15,32],
[136,9,34],
[144,17,108],
[152,9,38],
[160,21,120],
[168,101,84],
[176,21,44],
[184,57,46],
[192,23,48],
[200,13,50],
[208,27,52],
[216,11,36],
[224,27,56],
[232,85,58],
[240,29,60],
[248,33,62],
[256,15,32],
[264,17,198],
[272,33,68],
[280,103,210],
[288,19,36],
[296,19,74],
[304,37,76],
[312,19,78],
[320,21,120],
[328,21,82],
[336,115,84],
[344,193,86],
[352,21,44],
[360,133,90],
[368,81,46],
[376,45,94],
[384,23,48],
[392,243,98],
[400,151,40],
[408,155,102],
[416,25,52],
[424,51,106],
[432,47,72],
[440,91,110],
[448,29,168],
[456,29,114],
[464,247,58],
[472,29,118],
[480,89,180],
[488,91,122],
[496,157,62],
[504,55,84],
[512,31,64],
[528,17,66],
[544,35,68],
[560,227,420],
[576,65,96],
[592,19,74],
[608,37,76],
[624,41,234],
[640,39,80],
[656,185,82],
[672,43,252],
[688,21,86],
[704,155,44],
[720,79,120],
[736,139,92],
[752,23,94],
[768,217,48],
[784,25,98],
[800,17,80],
[816,127,102],
[832,25,52],
[848,239,106],
[864,17,48],
[880,137,110],
[896,215,112],
[912,29,114],
[928,15,58],
[944,147,118],
[960,29,60],
[976,59,122],
[992,65,124],
[1008,55,84],
[1024,31,64],
[1056,17,66],
[1088,171,204],
[1120,67,140],
[1152,35,72],
[1184,19,74],
[1216,39,76],
[1248,19,78],
[1280,199,240],
[1312,21,82],
[1344,211,252],
[1376,21,86],
[1408,43,88],
[1440,149,60],
[1472,45,92],
[1504,49,846],
[1536,71,48],
[1568,13,28],
[1600,17,80],
[1632,25,102],
[1664,183,104],
[1696,55,954],
[1728,127,96],
[1760,27,110],
[1792,29,112],
[1824,29,114],
[1856,57,116],
[1888,45,354],
[1920,31,120],
[1952,59,610],
[1984,185,124],
[2016,113,420],
[2048,31,64],
[2112,17,66],
[2176,171,136],
[2240,209,420],
[2304,253,216],
[2368,367,444],
[2432,265,456],
[2496,181,468],
[2560,39,80],
[2624,27,164],
[2688,127,504],
[2752,143,172],
[2816,43,88],
[2880,29,300],
[2944,45,92],
[3008,157,188],
[3072,47,96],
[3136,13,28],
[3200,111,240],
[3264,443,204],
[3328,51,104],
[3392,51,212],
[3456,451,192],
[3520,257,220],
[3584,57,336],
[3648,313,228],
[3712,271,232],
[3776,179,236],
[3840,331,120],
[3904,363,244],
[3968,375,248],
[4032,127,168],
[4096,31,64],
[4160,33,130],
[4224,43,264],
[4288,33,134],
[4352,477,408],
[4416,35,138],
[4480,233,280],
[4544,357,142],
[4608,337,480],
[4672,37,146],
[4736,71,444],
[4800,71,120],
[4864,37,152],
[4928,39,462],
[4992,127,234],
[5056,39,158],
[5120,39,80],
[5184,31,96],
[5248,113,902],
[5312,41,166],
[5376,251,336],
[5440,43,170],
[5504,21,86],
[5568,43,174],
[5632,45,176],
[5696,45,178],
[5760,161,120],
[5824,89,182],
[5888,323,184],
[5952,47,186],
[6016,23,94],
[6080,47,190],
[6144,263,480]
];

pub fn turbo_size_ok(k: usize) -> bool {
    QPP.iter().any(|q| q[0] as usize == k)
}

pub fn turbo_size_for(b: usize) -> usize {
    QPP.iter()
        .find(|q| q[0] as usize >= b)
        .map_or(0, |q| q[0] as usize)
}

fn qpp(k: usize) -> Vec<usize> {
    let (f1, f2) = QPP
        .iter()
        .find(|q| q[0] as usize == k)
        .map_or((1, 0), |q| (q[1] as u64, q[2] as u64));
    let k64 = k as u64;
    (0..k64)
        .map(|i| ((f1 * i + f2 * i % k64 * i) % k64) as usize)
        .collect()
}

fn rsc_encode(c: &[u8], z: &mut [u8]) -> ([u8; 3], [u8; 3]) {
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

fn turbo_buffer(k: usize, f: usize, rv: usize) -> (Vec<i64>, usize) {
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

fn bcjr(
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_round_trip() {
        let mut rng = crate::util::Rng::new(4);
        let bits: Bits = (0..40).map(|_| (rng.next_u32() & 1) as u8).collect();
        let e = conv_rate_match(&conv_encode(&bits), 120);
        let soft: Vec<f32> = e.iter().map(|&b| if b != 0 { -1.0 } else { 1.0 }).collect();
        assert_eq!(viterbi_tb(&conv_rate_recover(&soft, 40), 40), bits);
        let mut b: Bits = (0..96).map(|_| (rng.next_u32() & 1) as u8).collect();
        append_crc(&mut b, CRC24A, 24, 0);
        assert!(check_crc(&b, CRC24A, 24, 0));
        let k = turbo_size_for(b.len());
        let f = k - b.len();
        let mut c = vec![0u8; f];
        c.extend_from_slice(&b);
        let e = turbo_rate_match(&turbo_encode(&c), k, f, 400, 0);
        let soft: Vec<f32> = e.iter().map(|&x| if x != 0 { -2.0 } else { 2.0 }).collect();
        let mut d = Vec::new();
        turbo_rate_recover(&soft, k, f, 0, &mut d);
        let chk = |o: &[u8]| check_crc(&o[f..], CRC24A, 24, 0);
        assert_eq!(turbo_decode(&d, k, f, 8, Some(&chk)).unwrap()[f..], b[..]);
    }
}
