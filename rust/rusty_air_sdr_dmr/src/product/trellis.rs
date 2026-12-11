// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The rate 3/4 trellis code of DMR data blocks (ETSI TS 102 361-1 clause B.2.4): tables, the dibit and symbol mapping, the encoder and the soft decoder.

use crate::bits::{bits_to_bytes, get_bits, Out};

const TRELLIS_NEXT: [[u8; 8]; 8] = [
    // table B.7: state, input tribit -> constellation point
    [0, 8, 4, 12, 2, 10, 6, 14],
    [4, 12, 2, 10, 6, 14, 0, 8],
    [1, 9, 5, 13, 3, 11, 7, 15],
    [5, 13, 3, 11, 7, 15, 1, 9],
    [3, 11, 7, 15, 1, 9, 5, 13],
    [7, 15, 1, 9, 5, 13, 3, 11],
    [2, 10, 6, 14, 0, 8, 4, 12],
    [6, 14, 0, 8, 4, 12, 2, 10],
];
const CONSTELLATION: [[i8; 2]; 16] = [
    // table B.8: point -> first and second dibit as 4FSK symbols
    [1, -1],
    [-1, -1],
    [3, -3],
    [-3, -3],
    [-3, -1],
    [3, -1],
    [-1, -3],
    [1, -3],
    [-3, 3],
    [3, 3],
    [-1, 1],
    [1, 1],
    [1, 3],
    [-1, 3],
    [3, 1],
    [-3, 1],
];

/// Table B.9: transmit position k carries encoder dibit f(k): four runs of 26, 24, 24 and 24 positions.
fn trellis_interleave(k: usize) -> usize {
    let (base, j) = if k < 26 {
        (0, k)
    } else if k < 50 {
        (2, k - 26)
    } else if k < 74 {
        (4, k - 50)
    } else {
        (6, k - 74)
    };
    base + 8 * (j / 2) + (j & 1)
}

/// 4FSK symbol (+3, +1, -1, -3) to dibit (table 10.3).
pub fn symbol_to_dibit(s: i32) -> u32 {
    match s {
        3 => 1,
        1 => 0,
        -1 => 2,
        _ => 3,
    }
}
/// Dibit to 4FSK symbol: 01 -> +3, 00 -> +1, 10 -> -1, 11 -> -3.
pub fn dibit_to_symbol(d: u32) -> i32 {
    match d {
        1 => 3,
        0 => 1,
        2 => -1,
        _ => -3,
    }
}

/// Rate 3/4 trellis encoder (B.2.4): 18 data bytes -> 98 dibits (196 bits) in transmit order.
pub fn trellis34_encode(data: &[u8; 18]) -> [u8; 196] {
    let mut bits = [0u8; 144];
    Out::new(&mut bits).put_bytes(data);
    let mut sym = [0i32; 98];
    let mut state = 0usize;
    for i in 0..49usize {
        let t = if i < 48 { get_bits(&bits, i * 3, 3) as usize } else { 0 }; // 48 tribits, then the flushing tribit 000
        let pt = TRELLIS_NEXT[state][t] as usize;
        state = t;
        sym[2 * i] = i32::from(CONSTELLATION[pt][0]);
        sym[2 * i + 1] = i32::from(CONSTELLATION[pt][1]);
    }
    let mut tx = [0u8; 196];
    let mut o = Out::new(&mut tx);
    for k in 0..98 {
        o.put(u64::from(symbol_to_dibit(sym[trellis_interleave(k)])), 2);
    }
    tx
}

/// Rate 3/4 trellis decoder: `symbols` are the 98 received 4-level amplitudes in transmit order (soft values fine). Returns the number of dibits that
/// differ from the best path's re-encoding, or -1 when no path ends in the zero state (`data` untouched then).
pub fn trellis34_decode(symbols: &[f32; 98], data: &mut [u8; 18]) -> i32 {
    let mut enc = [0f32; 98];
    for k in 0..98 {
        enc[trellis_interleave(k)] = symbols[k];
    }
    let mut metric = [0f32; 8];
    let mut from = [[0u8; 8]; 49];
    for (s, m) in metric.iter_mut().enumerate() {
        *m = if s == 0 { 0.0 } else { 1e30 };
    }
    for i in 0..49usize {
        let mut nm = [1e30f32; 8];
        for s in 0..8usize {
            if metric[s] > 1e29 {
                continue;
            }
            for t in 0..8usize {
                if i == 48 && t != 0 {
                    continue; // the last tribit is the zero flush
                }
                let pt = TRELLIS_NEXT[s][t] as usize;
                let a = enc[2 * i] - f32::from(CONSTELLATION[pt][0]);
                let b = enc[2 * i + 1] - f32::from(CONSTELLATION[pt][1]);
                let m = metric[s] + a * a + b * b;
                if m < nm[t] {
                    nm[t] = m;
                    from[i][t] = s as u8;
                }
            }
        }
        metric = nm;
    }
    if metric[0] > 1e29 {
        return -1;
    }
    let mut tri = [0u8; 49];
    let mut st = 0usize;
    for i in (0..49).rev() {
        tri[i] = st as u8;
        st = from[i][st] as usize;
    }
    let mut bits = [0u8; 144];
    let mut o = Out::new(&mut bits);
    for &t in tri.iter().take(48) {
        o.put(u64::from(t), 3);
    }
    bits_to_bytes(&bits, 0, 144, data);
    // how many dibits the winning path disagrees with, as a measure of the damage
    let re = trellis34_encode(data);
    let mut bad = 0;
    for k in 0..98 {
        let v = symbols[k];
        let hard = if v >= 2.0 {
            3
        } else if v >= 0.0 {
            1
        } else if v >= -2.0 {
            -1
        } else {
            -3
        };
        if symbol_to_dibit(hard) != (u32::from(re[2 * k]) << 1 | u32::from(re[2 * k + 1])) {
            bad += 1;
        }
    }
    bad
}
