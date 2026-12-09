// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Ported from Rivet (FSK2001000.java, F06a.java, CRC.java):
//   Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later, <https://github.com/priyom/Rivet>
//   This program comes with ABSOLUTELY NO WARRANTY.

//! The generator: F06 blocks and messages.

use super::*;

/// The 288 bits of a block: the 16 data bytes and the CRC spread over the nibbles of bytes 6 - 23 as Rivet unpacks them.
pub fn f06_block(index: i32, d: &[u8; 16], seed: u64) -> Vec<u8> {
    let mut f = [0u8; 36];
    f[..4].copy_from_slice(&SYNC.to_be_bytes());
    f[4] = (index >> 3) as u8;
    f[5] = ((index & 7) << 5) as u8;
    let crc = crc16x25(d);
    let hi = |f: &mut [u8; 36], b: usize, v: u32| f[b] = (f[b] & 0x0f) | (((v & 15) as u8) << 4);
    let lo = |f: &mut [u8; 36], b: usize, v: u32| f[b] = (f[b] & 0xf0) | (v & 15) as u8;
    let d: Vec<u32> = d.iter().map(|&v| v as u32).collect();
    let c = crc as u32;
    for (b, v) in [
        (6, d[0] >> 4),
        (8, d[0]),
        (10, d[1] >> 4),
        (12, d[1]),
        (14, d[2] >> 4),
        (16, d[2]),
        (18, d[3] >> 4),
        (20, d[3]),
        (22, d[4] >> 4),
    ] {
        hi(&mut f, b, v);
    }
    for (b, v) in [
        (6, d[4]),
        (8, d[5] >> 4),
        (10, d[5]),
        (12, d[6] >> 4),
        (14, d[6]),
        (16, d[7] >> 4),
        (18, d[7]),
        (20, d[8] >> 4),
        (22, d[8]),
    ] {
        lo(&mut f, b, v);
    }
    for (b, v) in [
        (7, d[9] >> 4),
        (9, d[9]),
        (11, d[10] >> 4),
        (13, d[10]),
        (15, d[11] >> 4),
        (17, d[11]),
        (19, d[12] >> 4),
        (21, d[12]),
        (23, d[13] >> 4),
    ] {
        hi(&mut f, b, v);
    }
    for (b, v) in [
        (7, d[13]),
        (9, d[14] >> 4),
        (11, d[14]),
        (13, d[15] >> 4),
        (15, d[15]),
        (17, c >> 12),
        (19, c >> 8),
        (21, c >> 4),
        (23, c),
    ] {
        lo(&mut f, b, v);
    }
    let mut r = Rng::new(seed);
    for v in f[24..].iter_mut() {
        *v = r.next_u64() as u8; // not used by Rivet: random here
    }
    (0..BLOCK_BITS)
        .map(|i| (f[i >> 3] >> (7 - (i & 7))) & 1)
        .collect()
}

/// Twelve 3-figure numbers and two figures, packed as Rivet unpacks them (10 bits each, then 4 + 4).
pub fn f06_digits(g: &[i32; 14]) -> [u8; 16] {
    let mut b = Vec::with_capacity(128);
    let mut put = |v: i32, w: i32| {
        for i in (0..w).rev() {
            b.push(((v >> i) & 1) as u8);
        }
    };
    for &v in &g[..12] {
        put(v, 10);
    }
    put(g[12], 4);
    put(g[13], 4);
    let mut d = [0u8; 16];
    for (i, v) in d.iter_mut().enumerate() {
        *v = b[i * 8..i * 8 + 8].iter().fold(0, |a, &x| (a << 1) | x);
    }
    d
}

pub fn f06_signal(blocks: &[Vec<u8>], centre: f64, fs: f64, p: &Path, reversed: bool) -> Vec<C32> {
    let one = centre + if reversed { -500.0 } else { 500.0 };
    let zero = centre + if reversed { 500.0 } else { -500.0 };
    let t = 1.0 / BAUD;
    let mut seg: Vec<(f64, f64)> = (0..200)
        .map(|i| (if i % 2 == 1 { one } else { zero }, t))
        .collect();
    for blk in blocks {
        seg.extend(blk.iter().map(|&b| (if b != 0 { one } else { zero }, t)));
    }
    seg.extend((0..20).map(|i| (if i % 2 == 1 { one } else { zero }, t)));
    tone_seq(&seg, fs, p)
}

/// An F06 message: header block 0, block 1 (0x1b: figure traffic), then n figure blocks (a header block every 16); the
/// figure text of each block.
pub fn f06_message(seed: u64, n: usize) -> (Vec<Vec<u8>>, Vec<String>) {
    let mut r = Rng::new(seed);
    let (mut blocks, mut text) = (Vec::new(), Vec::new());
    let count = n as i32 + 3;
    let mut h = [0u8; 16];
    h[0] = (count >> 3) as u8;
    h[1] = (((count & 7) << 5) | 1) as u8;
    h[3] = 2 << 5; // one message, at block #2
    blocks.push(f06_block(0, &h, seed));
    text.push(String::new());
    let mut b1 = [0u8; 16];
    b1[0] = 0x1b;
    blocks.push(f06_block(1, &b1, seed + 1));
    text.push(String::new());
    let mut i = 0;
    let mut left = n;
    while left > 0 {
        let idx = 2 + i;
        if idx % 16 == 0 {
            blocks.push(f06_block(idx, &h, seed + 99));
            text.push(String::new());
        } else {
            let mut g = [0i32; 14];
            for v in g[..12].iter_mut() {
                *v = (r.next_u64() % 1000) as i32;
            }
            g[12] = (r.next_u64() % 10) as i32;
            g[13] = (r.next_u64() % 10) as i32;
            let t = g[..12]
                .iter()
                .map(|v| format!("{v:03}"))
                .collect::<String>()
                + &format!("{}{}", g[12], g[13]);
            blocks.push(f06_block(idx, &f06_digits(&g), seed + 10 + i as u64));
            text.push(t);
            left -= 1;
        }
        i += 1;
    }
    (blocks, text)
}

pub fn generator() -> Box<dyn Generator> {
    let (b, _) = f06_message(1, 20);
    let x = f06_signal(&b, 1500.0, RATE, &Path::default(), false);
    Box::new(LoopGen::new(ID, x, sigma_3k(15.0, RATE), 1))
}
