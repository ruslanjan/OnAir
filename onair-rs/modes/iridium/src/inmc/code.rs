// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Inmarsat-C TDM frame coding (port of inmc_code.cpp): unique word, scrambler, rate 1/2 K = 7 convolutional code, interleaver and
//! the packet check bytes. A frame is 640 bytes (the last is a flush byte), 8.64 s at 1200 symbols/s: 10240 coded symbols plus
//! 128 unique-word symbols. The facts follow the open "inmarsatc" decoder (Scytale-C).

pub const FRAME_BYTES: usize = 640;
pub const ROWS: usize = 64;
pub const COLS: usize = 162;
pub const DATA_COLS: usize = 160;
pub const FRAME_SYMS: usize = ROWS * COLS;
pub const CODED_SYMS: usize = ROWS * DATA_COLS;
pub const SYMBOL_RATE: f64 = 1200.0;
pub const FRAME_SECONDS: f64 = 8.64;

/// Unique word: one bit per row, sent twice at the start of each row, rows in transmission order.
pub const UW: [u8; ROWS] = [
    0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 0, 1, 0, 1, 0, 1, 1, 0, 0, 1, 1, 0, 1, 1, 1, 0, 1, 1, 0, 1, 0,
    0, 1, 0, 0, 1, 1, 1, 0, 0, 0, 1, 0, 1, 1, 1, 1, 0, 0, 1, 0, 1, 0, 0, 0, 1, 1, 0, 0, 0, 0, 1, 0,
];

/// Row j of the transmitted block carries row (39 j) mod 64 of the interleaver matrix.
pub fn matrix_row(j: usize) -> usize {
    (j * 39) & 63
}

fn flags() -> [bool; 160] {
    let mut f = [false; 160];
    let mut r: u32 = 0x80;
    for g in f.iter_mut() {
        *g = r & 1 != 0;
        let fb = (r & 1) ^ ((r >> 2) & 1) ^ ((r >> 3) & 1) ^ ((r >> 4) & 1);
        r = (r >> 1) | (fb << 7);
    }
    f
}

/// Complements the flagged groups of 4 bytes; the same call descrambles.
pub fn scramble(b: &mut [u8]) {
    for (g, &f) in flags().iter().enumerate() {
        if f && b.len() >= g * 4 + 4 {
            for v in &mut b[g * 4..g * 4 + 4] {
                *v = !*v;
            }
        }
    }
}

/// bit 1 = first symbol (polynomial 0x6d), bit 0 = second (0x4f)
pub fn conv_output(reg7: u32) -> u8 {
    let a = (reg7 & 0x6d).count_ones() & 1;
    let b = (reg7 & 0x4f).count_ones() & 1;
    ((a << 1) | b) as u8
}

/// Frame bytes to the 10368 symbols (0 or 1) in transmission order.
pub fn encode_frame(info: &[u8]) -> Vec<u8> {
    let mut b = [0u8; FRAME_BYTES];
    let n = info.len().min(FRAME_BYTES);
    b[..n].copy_from_slice(&info[..n]);
    scramble(&mut b);
    b[FRAME_BYTES - 1] = 0;
    let mut coded = vec![0u8; CODED_SYMS];
    let mut reg = 0u32;
    let mut k = 0;
    for &byte in b.iter() {
        for bit in 0..8 {
            reg = ((reg << 1) | ((byte >> bit) & 1) as u32) & 127;
            let o = conv_output(reg);
            coded[k] = o >> 1;
            coded[k + 1] = o & 1;
            k += 2;
        }
    }
    let mut sym = vec![0u8; FRAME_SYMS];
    for j in 0..ROWS {
        let i = matrix_row(j);
        let p = &mut sym[j * COLS..(j + 1) * COLS];
        p[0] = UW[j];
        p[1] = UW[j];
        for c in 0..DATA_COLS {
            p[2 + c] = coded[c * ROWS + i];
        }
    }
    sym
}

pub struct FrameDecode {
    pub bytes: Vec<u8>,
    pub uw_errors: usize,
    pub symbol_errors: usize,
}

/// soft: 10368 values in transmission order, positive for symbol 1, polarity already right.
pub fn decode_frame(soft: &[f32]) -> FrameDecode {
    let mut coded = vec![0f32; CODED_SYMS];
    let mut uw_err = 0;
    for j in 0..ROWS.min(soft.len() / COLS) {
        let i = matrix_row(j);
        let p = &soft[j * COLS..(j + 1) * COLS];
        uw_err += ((p[0] > 0.0) != (UW[j] != 0)) as usize + ((p[1] > 0.0) != (UW[j] != 0)) as usize;
        for c in 0..DATA_COLS {
            let v = p[2 + c];
            coded[c * ROWS + i] = if v.is_finite() { v } else { 0.0 };
        }
    }
    let out_tab: Vec<u8> = (0..128).map(conv_output).collect();
    let nb = CODED_SYMS / 2;
    let mut dec = vec![0u64; nb];
    let mut pm = [-1e30f32; 64];
    pm[0] = 0.0;
    let mut nm = [0f32; 64];
    for t in 0..nb {
        let (s0, s1) = (coded[2 * t], coded[2 * t + 1]);
        let bm = [-s0 - s1, -s0 + s1, s0 - s1, s0 + s1];
        let mut d = 0u64;
        for ns in 0..64 {
            let bit = ns & 1;
            let p0 = ns >> 1;
            let p1 = p0 | 32;
            let m0 = pm[p0] + bm[out_tab[(p0 << 1) | bit] as usize];
            let m1 = pm[p1] + bm[out_tab[(p1 << 1) | bit] as usize];
            if m1 > m0 {
                nm[ns] = m1;
                d |= 1 << ns;
            } else {
                nm[ns] = m0;
            }
        }
        dec[t] = d;
        pm = nm;
        if t & 63 == 63 {
            let mx = pm.iter().cloned().fold(f32::NEG_INFINITY, f32::max);
            pm.iter_mut().for_each(|v| *v -= mx);
        }
    }
    let mut bits = vec![0u8; nb];
    let mut st = 0usize;
    for t in (0..nb).rev() {
        bits[t] = (st & 1) as u8;
        let p0 = st >> 1;
        st = if (dec[t] >> st) & 1 != 0 { p0 | 32 } else { p0 };
    }
    let mut bytes = vec![0u8; FRAME_BYTES];
    for (n, b) in bytes.iter_mut().enumerate() {
        *b = (0..8).fold(0u8, |v, k| v | (bits[n * 8 + k] << k));
    }
    let mut se = 0;
    let mut reg = 0u32;
    for t in 0..nb {
        reg = ((reg << 1) | bits[t] as u32) & 127;
        let o = out_tab[reg as usize];
        se += (((o >> 1) & 1) != (coded[2 * t] > 0.0) as u8) as usize
            + ((o & 1) != (coded[2 * t + 1] > 0.0) as u8) as usize;
    }
    scramble(&mut bytes);
    FrameDecode {
        bytes,
        uw_errors: uw_err,
        symbol_errors: se,
    }
}

/// Unique-word fit that allows one polarity flip inside the frame (a cycle slip): d[r] = UW symbols of row r that disagree with
/// the normal polarity. Returns (wrong symbols, starts reversed, flip row; ROWS when none). A flip must save 8 symbols.
pub fn uw_fit(d: &[u8; ROWS]) -> (usize, bool, usize) {
    let all: usize = d.iter().map(|&v| v as usize).sum();
    let mut start_rev = all > ROWS;
    let mut slip = ROWS;
    let mut best = if start_rev { 2 * ROWS - all } else { all };
    let plain = best;
    for rev in [false, true] {
        let mut c = 0usize;
        let mut tail: usize = d
            .iter()
            .map(|&v| if rev { v as usize } else { 2 - v as usize })
            .sum();
        for k in 1..ROWS {
            let v = d[k - 1] as usize;
            c += if rev { 2 - v } else { v };
            tail -= if rev { v } else { 2 - v };
            if c + tail + 8 <= plain && c + tail < best {
                best = c + tail;
                slip = k;
                start_rev = rev;
            }
        }
    }
    (best, start_rev, slip)
}

fn sums(p: &[u8]) -> (u32, u32) {
    let len = p.len();
    let (mut c0, mut c1) = (0u32, 0u32);
    for (i, &b) in p.iter().enumerate() {
        c0 = (c0 + if i < len - 2 { b as u32 } else { 0 }) & 0xffff;
        c1 = (c1 + c0) & 0xffff;
    }
    (c0, c1)
}

pub fn packet_check_set(p: &mut [u8]) {
    let len = p.len();
    if len < 3 {
        return;
    }
    let (c0, c1) = sums(p);
    p[len - 2] = c0.wrapping_sub(c1) as u8;
    p[len - 1] = c1.wrapping_sub(2 * c0) as u8;
}

pub fn packet_check_ok(p: &[u8]) -> bool {
    let len = p.len();
    if len < 3 {
        return false;
    }
    let (c0, c1) = sums(p);
    p[len - 2] == c0.wrapping_sub(c1) as u8 && p[len - 1] == c1.wrapping_sub(2 * c0) as u8
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::Noise;

    #[test]
    fn frame_round_trip_with_noise() {
        let mut nz = Noise::new(2);
        let info: Vec<u8> = (0..FRAME_BYTES).map(|i| (i * 13 + 5) as u8).collect();
        let sym = encode_frame(&info);
        let soft: Vec<f32> = sym
            .iter()
            .map(|&s| if s != 0 { 1.0 } else { -1.0 } + 0.6 * nz.gauss() as f32)
            .collect();
        let d = decode_frame(&soft);
        assert_eq!(d.bytes[..FRAME_BYTES - 1], info[..FRAME_BYTES - 1]);
        assert!(d.uw_errors < 30);
        assert!(d.symbol_errors > 100);
    }

    #[test]
    fn checks_and_uw_fit() {
        let mut p = vec![1u8, 2, 3, 4, 5, 0, 0];
        packet_check_set(&mut p);
        assert!(packet_check_ok(&p));
        p[1] ^= 4;
        assert!(!packet_check_ok(&p));
        let mut d = [0u8; ROWS];
        for v in d.iter_mut().skip(20) {
            *v = 2;
        }
        assert_eq!(uw_fit(&d), (0, false, 20));
    }
}
