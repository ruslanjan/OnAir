// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Validates the sync word and the BCH code (up to `max_fix` errors corrected) and splits the fields.
pub fn tps_decode(bits: &[u8], max_fix: usize) -> Option<TpsFrame> {
    if bits.len() < 68 {
        return None;
    }
    let mut s = [0u8; 68];
    for i in 0..68 {
        s[i] = bits[i] & 1;
    }
    let valid = |s: &[u8; 68]| {
        let sync = get(s, 1, 16);
        if sync != 0x35EE && sync != 0xCA11 {
            return false;
        }
        let mut c = *s;
        bch(&mut c);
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
    let f = TpsFrame {
        frame_idx: get(&s, 23, 24) as usize,
        length: get(&s, 17, 22),
        modulation: get(&s, 25, 26) as u8,
        hier: get(&s, 27, 29) as u8,
        s30_33: get(&s, 30, 33),
        s34: get(&s, 34, 34),
        s35: get(&s, 35, 35),
        guard: get(&s, 36, 37) as u8,
        mode: get(&s, 38, 39) as u8,
        cell_byte: get(&s, 40, 47),
        s48_52: get(&s, 48, 52),
        sh: get(&s, 53, 53) != 0,
    };
    if ((f.frame_idx & 1) != 0) != (get(&s, 1, 16) == 0xCA11) {
        return None;
    }
    Some(f)
}

/// Assembles a super-frame's four TPS frames (indexed by frame number) into the parameters and the super-frame number.
pub fn tps_combine(f: &[TpsFrame; 4]) -> Option<(Params, usize)> {
    for (i, t) in f.iter().enumerate() {
        if t.frame_idx != i || !t.sh {
            return None;
        }
        if t.mode != f[0].mode
            || t.guard != f[0].guard
            || t.modulation != f[0].modulation
            || t.hier != f[0].hier
        {
            return None;
        }
    }
    if f[0].modulation > 1 || f[0].hier > 3 || (f[0].hier != 0 && f[0].modulation != QAM16) {
        return None;
    }
    let mut p = Params {
        mode: f[0].mode,
        guard: f[0].guard,
        modulation: f[0].modulation,
        hier: f[0].hier,
        pat_hp: f[0].s30_33 as usize,
        ..Default::default()
    };
    p.pat_lp = if p.hier != 0 {
        f[2].s30_33 as usize
    } else {
        p.pat_hp
    };
    if p.pat_hp >= NUM_PATTERNS || p.pat_lp >= NUM_PATTERNS {
        return None;
    }
    let mut w: u32 = 0;
    let mut add = |v: u32, n: u32| w = (w << n) | v;
    add(f[0].s34, 1);
    add(f[0].s48_52, 5);
    add(f[1].s30_33, 4);
    add(f[1].s34, 1);
    add(f[1].s48_52, 5);
    add(f[2].s34, 1);
    add(f[2].s48_52, 5);
    add(f[3].s30_33, 4);
    add(f[3].s34, 1);
    add(f[3].s48_52, 5);
    p.ti = TiConfig {
        common_multiplier: bits_b(w, 1, 6),
        late_taps: bits_b(w, 7, 6),
        slices: bits_b(w, 13, 6),
        slice_distance: bits_b(w, 19, 8),
        non_late_increment: bits_b(w, 27, 6),
    };
    p.cell_id = ((f[0].cell_byte << 8) | f[1].cell_byte) as u16;
    let sf = (f[0].s35 * 2 + f[1].s35) as usize;
    ti_delays(&p.ti, SH_FRAME_CU)?;
    Some((p, sf))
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
