// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The 68 TPS bits of frame `frame` (0..3 in the super-frame).
pub fn tps_bits(p: &Params, frame: usize) -> [u8; 68] {
    let mut s = [0u8; 68];
    s[0] = prbs_w()[0];
    let odd = frame & 1 == 1;
    put_bits(&mut s, 1, 16, if odd { 0xCA11 } else { 0x35EE });
    put_bits(
        &mut s,
        17,
        22,
        if p.dvbh {
            0x21
        } else if p.cell_id_length {
            0x1F
        } else {
            0x17
        },
    );
    put_bits(&mut s, 23, 24, (frame & 3) as u32);
    put_bits(&mut s, 25, 26, p.modulation as u32);
    put_bits(&mut s, 27, 27, (p.indepth && p.mode != MODE_8K) as u32);
    put_bits(&mut s, 28, 29, p.hier as u32);
    put_bits(&mut s, 30, 32, p.cr_hp as u32);
    put_bits(&mut s, 33, 35, p.cr_lp as u32);
    put_bits(&mut s, 36, 37, p.guard as u32);
    put_bits(&mut s, 38, 39, p.mode as u32);
    put_bits(
        &mut s,
        40,
        47,
        if odd {
            (p.cell_id & 0xFF) as u32
        } else {
            (p.cell_id >> 8) as u32
        },
    );
    put_bits(&mut s, 48, 48, (p.dvbh && p.time_slicing) as u32);
    put_bits(&mut s, 49, 49, (p.dvbh && p.mpe_fec) as u32);
    put_bits(&mut s, 50, 53, 0);
    tps_bch(&mut s);
    s
}

/// Checks a 68-bit block (sync word, BCH, allowing `max_fix` bit errors) and reads it.
pub fn tps_decode(bits: &[u8], max_fix: usize) -> Option<Tps> {
    if bits.len() < 68 {
        return None;
    }
    let mut s = [0u8; 68];
    for i in 0..68 {
        s[i] = bits[i] & 1;
    }
    let valid = |s: &[u8; 68]| -> bool {
        if tps_sync(&s[1..17]).is_none() {
            return false;
        }
        let mut c = *s;
        tps_bch(&mut c);
        c[54..] == s[54..]
    };
    let mut ok = valid(&s);
    let mut i = 1;
    while !ok && max_fix >= 1 && i < 68 {
        s[i] ^= 1;
        ok = valid(&s);
        let mut j = i + 1;
        while !ok && max_fix >= 2 && j < 68 {
            s[j] ^= 1;
            ok = valid(&s);
            if !ok {
                s[j] ^= 1;
            }
            j += 1;
        }
        if !ok {
            s[i] ^= 1;
        }
        i += 1;
    }
    if !ok {
        return None;
    }
    let odd = tps_sync(&s[1..17])?;
    let get = |a: usize, b: usize| s[a..=b].iter().fold(0u32, |v, &x| (v << 1) | x as u32);
    let len = get(17, 22);
    let mut p = Params {
        cell_id_length: len == 0x1F || len == 0x21,
        dvbh: len == 0x21,
        ..Params::default()
    };
    let frame = get(23, 24) as usize;
    if odd != (frame & 1 == 1) {
        return None;
    }
    p.modulation = get(25, 26) as u8;
    p.indepth = get(27, 27) != 0;
    p.hier = get(28, 29) as u8;
    p.cr_hp = get(30, 32) as u8;
    p.cr_lp = get(33, 35) as u8;
    p.guard = get(36, 37) as u8;
    p.mode = get(38, 39) as u8;
    p.time_slicing = p.dvbh && get(48, 48) != 0;
    p.mpe_fec = p.dvbh && get(49, 49) != 0;
    // without hierarchy the LP rate field may hold anything (a reserved value on some transmitters): take the HP rate
    if p.hier == 0 && p.cr_lp > 4 {
        p.cr_lp = p.cr_hp;
    }
    if p.modulation > 2
        || p.cr_hp > 4
        || p.cr_lp > 4
        || p.mode > 2
        || (p.indepth && p.mode == MODE_8K)
    {
        return None;
    }
    if !p.indepth || p.mode == MODE_8K {
        p.indepth = false;
    }
    Some(Tps {
        params: p,
        frame,
        cell_byte: get(40, 47) as u8,
    })
}

// ============================================================================ constellation (4.3.5)
/// Label -> point for `modulation` and `hier` (unit mean power for alpha 1).
pub fn constellation(modulation: u8, hier: u8) -> Vec<Complex32> {
    let m = bits_per_cell(modulation);
    let size = 1usize << m;
    let alpha = alpha_of(hier);
    let norm: f32 = match (m, alpha) {
        (2, _) => 1.0 / 2f32.sqrt(),
        (4, 1) => 1.0 / 10f32.sqrt(),
        (4, 2) => 1.0 / 20f32.sqrt(),
        (4, _) => 1.0 / 52f32.sqrt(),
        (_, 1) => 1.0 / 42f32.sqrt(),
        (_, 2) => 1.0 / 60f32.sqrt(),
        _ => 1.0 / 108f32.sqrt(),
    };
    let bpa = m / 2;
    let spa = ((size as f64).sqrt().round() as i32) / 2 - 1;
    let mut pts = vec![Complex32::new(0.0, 0.0); size];
    let low = (1usize << (bpa - 1)) - 1;
    for i in 0..size {
        let q = (i >> (2 * (bpa - 1))) & 3;
        let sign0 = if q >> 1 != 0 { -1 } else { 1 };
        let sign1 = if q & 1 != 0 { -1 } else { 1 };
        let mut x = (i >> (bpa - 1)) & low;
        let mut y = i & low;
        let xval = alpha + (spa - x as i32) * 2;
        let yval = alpha + (spa - y as i32) * 2;
        let val = (((x >> 1) ^ x) << (bpa - 1)) | ((y >> 1) ^ y);
        x = 0;
        y = 0;
        for j in 0..bpa - 1 {
            x += ((val >> (1 + 2 * j)) & 1) << j;
            y += ((val >> (2 * j)) & 1) << j;
        }
        let v = (q << (2 * (bpa - 1))) + (x << (bpa - 1)) + y;
        pts[v] = Complex32::new((sign0 * xval) as f32 * norm, (sign1 * yval) as f32 * norm);
    }
    pts
}

impl ConvInterleaver {
    pub fn new(inverse: bool) -> Self {
        let fifo = (0..12)
            .map(|j| vec![0u8; 17 * if inverse { 11 - j } else { j }])
            .collect();
        ConvInterleaver {
            fifo,
            pos: vec![0; 12],
            branch: 0,
        }
    }
    /// One byte through the current branch.
    #[inline]
    pub fn push(&mut self, b: u8) -> u8 {
        let j = self.branch;
        self.branch = if j == 11 { 0 } else { j + 1 };
        let f = &mut self.fifo[j];
        if f.is_empty() {
            return b;
        }
        let p = self.pos[j];
        let out = f[p];
        f[p] = b;
        self.pos[j] = if p + 1 == f.len() { 0 } else { p + 1 };
        out
    }
    pub fn process(&mut self, data: &mut [u8]) {
        for b in data.iter_mut() {
            *b = self.push(*b);
        }
    }
}

impl InnerEncoder {
    pub fn new(rate: u8) -> Self {
        InnerEncoder {
            rate: (rate as usize).min(4),
            reg: 0,
            step: 0,
        }
    }
    /// Start inside the puncturing pattern.
    pub fn set_phase(&mut self, step: usize) {
        self.step = step;
    }
    /// Info bits (one per byte) -> punctured coded bits (appended).
    pub fn encode(&mut self, bits: &[u8], coded: &mut Vec<u8>) {
        let k = PUNCT_LEN[self.rate];
        for &b in bits {
            self.reg |= ((b & 1) as u32) << 7;
            self.reg >>= 1;
            let x = ((self.reg & 0x79).count_ones() & 1) as u8;
            let y = ((self.reg & 0x5B).count_ones() & 1) as u8;
            let pat = PUNCT[self.rate][self.step % k];
            self.step = (self.step + 1) % k;
            if pat & 1 != 0 {
                coded.push(x);
            }
            if pat & 2 != 0 {
                coded.push(y);
            }
        }
    }
}

/// The symbol interleaver permutation H(q) (4K: table F.1).
pub fn symbol_permutation(mode: u8) -> &'static [u32] {
    static H: [OnceLock<Vec<u32>>; 3] = [OnceLock::new(), OnceLock::new(), OnceLock::new()];
    let mode = mode.min(2);
    H[mode as usize].get_or_init(|| {
        const P2K: [usize; 10] = [4, 3, 9, 6, 2, 8, 1, 5, 7, 0];
        const P4K: [usize; 11] = [6, 3, 0, 9, 4, 2, 1, 8, 5, 10, 7];
        const P8K: [usize; 12] = [7, 1, 4, 2, 9, 6, 8, 10, 0, 3, 11, 5];
        let mmax = fft_n(mode);
        let nmax = data_carriers(mode);
        let nr = match mode {
            MODE_8K => 13,
            MODE_4K => 12,
            _ => 11,
        };
        let bp: &[usize] = match mode {
            MODE_8K => &P8K,
            MODE_4K => &P4K,
            _ => &P2K,
        };
        let mask = (1u32 << nr) - 1;
        let mut reg: u32 = 1;
        let mut h = Vec::with_capacity(nmax);
        for i in 0..mmax {
            let mut r = 0;
            if i >= 2 {
                if i > 2 {
                    let nb = match mode {
                        MODE_8K => (reg ^ (reg >> 1) ^ (reg >> 4) ^ (reg >> 6)) & 1,
                        MODE_4K => (reg ^ (reg >> 2)) & 1,
                        _ => (reg ^ (reg >> 3)) & 1,
                    };
                    reg = ((reg >> 1) | (nb << (nr - 2))) & mask;
                }
                r = reg;
            }
            let mut nrv = 0u32;
            for (k, &b) in bp.iter().enumerate().take(nr - 1) {
                nrv |= ((r >> k) & 1) << b;
            }
            let v = (((i % 2) as u32) << (nr - 1)) + nrv;
            if (v as usize) < nmax {
                h.push(v);
            }
        }
        h
    })
}

impl Demapper {
    pub fn new(pts: &[Complex32]) -> Demapper {
        let size = pts.len().max(2);
        let m = size.trailing_zeros() as usize;
        let mx = pts
            .iter()
            .map(|p| p.re.abs().max(p.im.abs()))
            .fold(0.0f32, f32::max);
        let r = mx + 1.2;
        let scale = GRID as f32 / (2.0 * r);
        let mut axis = [0u8; 6];
        let mut lut = Vec::new();
        for j in 0..m {
            let sh = m - 1 - j;
            let moves_re = (0..size).any(|i| (pts[i].re - pts[i ^ (1 << sh)].re).abs() > 1e-6);
            axis[j] = if moves_re { 0 } else { 1 };
            let t: Vec<f32> = (0..=GRID + 1)
                .map(|g| {
                    let y = -r + g as f32 / scale;
                    let (mut m0, mut m1) = (f32::MAX, f32::MAX);
                    for (i, p) in pts.iter().enumerate() {
                        let c = if moves_re { p.re } else { p.im };
                        let e = (y - c) * (y - c);
                        if (i >> sh) & 1 == 1 {
                            m1 = m1.min(e);
                        } else {
                            m0 = m0.min(e);
                        }
                    }
                    m1 - m0
                })
                .collect();
            lut.push(t);
        }
        Demapper {
            nbits: m,
            axis,
            lut,
            r,
            scale,
        }
    }

    /// LLRs (> 0: bit 0) of `count` cells, `llr[c * m + j]`, j = 0 the MSB; `n0` the noise variance per cell.
    pub fn demap(&self, cells: &[Complex32], n0: &[f32], llr: &mut [f32]) {
        let m = self.nbits;
        let hi = GRID as f32 - 0.001;
        for (c, (y, &nz)) in cells.iter().zip(n0.iter()).enumerate() {
            let w = 1.0 / (2.0 * nz).max(1e-9);
            let yy = [y.re, y.im];
            for j in 0..m {
                let v = yy[self.axis[j] as usize];
                let mut t = (v + self.r) * self.scale;
                t = if t.is_finite() { t.clamp(0.0, hi) } else { 0.0 };
                let i = t as usize;
                let fr = t - i as f32;
                let l = &self.lut[j];
                llr[c * m + j] = w * (l[i] + fr * (l[i + 1] - l[i]));
            }
        }
    }
}

/// Depuncture LLRs for a code rate (`phase` rotates the pattern); soft pairs (x, y) per step, 0 where punctured.
/// Values are `llr * scale` rounded and limited to +-127. Only whole steps are written; returns the LLRs used.
pub fn depuncture(llr: &[f32], rate: u8, phase: usize, scale: f32, soft: &mut Vec<i8>) -> usize {
    let r = (rate as usize).min(4);
    let k = PUNCT_LEN[r];
    let q = |v: f32| -> i8 {
        let x = v * scale;
        if x.is_finite() {
            x.round().clamp(-127.0, 127.0) as i8
        } else {
            0
        }
    };
    let mut i = 0;
    let mut step = phase % k;
    soft.clear();
    loop {
        let pat = PUNCT[r][step];
        let need = (pat & 1) as usize + ((pat >> 1) & 1) as usize;
        if i + need > llr.len() {
            break;
        }
        let mut x = 0;
        let mut y = 0;
        if pat & 1 != 0 {
            x = q(llr[i]);
            i += 1;
        }
        if pat & 2 != 0 {
            y = q(llr[i]);
            i += 1;
        }
        soft.push(x);
        soft.push(y);
        step = (step + 1) % k;
    }
    i
}

/// Viterbi decode of soft pairs in chunks of 16384 steps (192 steps of overlap each way), in parallel.
/// Returns the decoded bits (one per step) and the summed path metric.
pub fn viterbi(soft: &[i8], bits: &mut Vec<u8>) -> i64 {
    const C: usize = 16384;
    const L: usize = 192;
    let steps = soft.len() / 2;
    bits.clear();
    bits.resize(steps, 0);
    if steps == 0 {
        return 0;
    }
    let metrics: Vec<i64> = bits
        .par_chunks_mut(C)
        .enumerate()
        .map(|(ci, out)| {
            let a = ci * C;
            let b = a + out.len();
            let lo = a.saturating_sub(L);
            let hi = (b + L).min(steps);
            let n = hi - lo;
            let mut tmp = vec![0u8; n];
            let mut dec = Vec::new();
            let m = crate::viterbi::decode(&soft[2 * lo..2 * hi], &mut tmp, &mut dec);
            out.copy_from_slice(&tmp[a - lo..b - lo]);
            m
        })
        .collect();
    metrics.iter().sum()
}
