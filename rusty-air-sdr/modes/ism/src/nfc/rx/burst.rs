// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Bits, Miller and Manchester coding, and the decoding of one burst.

use super::*;

/// Bits, least significant first, with an odd parity bit after each byte (a 7-bit short frame has none).
pub fn bytes_to_bits(bytes: &[u8], bits: usize) -> Vec<u8> {
    if bits == 7 && bytes.len() == 1 {
        return (0..7).map(|i| (bytes[0] >> i) & 1).collect();
    }
    let mut out = Vec::with_capacity(bytes.len() * 9);
    for &b in bytes {
        for i in 0..8 {
            out.push((b >> i) & 1);
        }
        out.push(u8::from(b.count_ones() % 2 == 0));
    }
    out
}

/// Bytes from 9-bit groups (or one 7-bit short frame); the bit count and whether every parity bit was right.
pub fn bits_to_bytes(bits: &[u8]) -> (Vec<u8>, usize, bool) {
    if bits.len() == 7 {
        let b = bits.iter().enumerate().fold(0u8, |a, (i, &x)| a | (x << i));
        return (vec![b], 7, true);
    }
    let mut ok = true;
    let mut out = Vec::with_capacity(bits.len() / 9);
    for g in bits.chunks_exact(9) {
        let b = g[..8]
            .iter()
            .enumerate()
            .fold(0u8, |a, (i, &x)| a | (x << i));
        if (b.count_ones() + g[8] as u32).is_multiple_of(2) {
            ok = false;
        }
        out.push(b);
    }
    let n = out.len() * 8;
    (out, n, ok)
}

/// Modified Miller symbols (0 = Y, 1 = X, 2 = Z) of a reader frame, with the start and the end of communication.
pub fn bytes_to_miller(bytes: &[u8], bits: usize) -> Vec<u8> {
    let mut seq = vec![2];
    let mut prev = 0;
    for b in bytes_to_bits(bytes, bits) {
        if b == 1 {
            seq.push(1);
            prev = 1;
        } else {
            seq.push(if prev == 1 { 0 } else { 2 });
            prev = 0;
        }
    }
    seq.push(if prev == 1 { 0 } else { 2 });
    seq.push(0);
    seq
}

/// The run of a subcarrier envelope as Manchester bits (subcarrier in the first half: 1), after a full-on start etu; and how
/// clearly the halves differ (0..1).
pub(super) fn manchester_bits(e: &[f32], sp_etu: f64) -> (Vec<u8>, f32) {
    let peak = e.iter().fold(0f32, |a, &v| a.max(v));
    if peak <= 0.0 || sp_etu < 2.0 {
        return (Vec::new(), 0.0);
    }
    let th = peak * 0.3;
    let sum = |a: usize, b: usize| -> f64 {
        e[a.min(e.len())..b.min(e.len())]
            .iter()
            .map(|&v| v as f64)
            .sum()
    };
    let mut start = e.iter().position(|&v| v >= th).unwrap_or(e.len());
    {
        let h = (start as f64 + sp_etu / 2.0) as usize;
        let (first, second) = (sum(start, h), sum(h, (start as f64 + sp_etu) as usize));
        let on = th as f64 * (sp_etu / 2.0) * 0.5;
        if first > on && second > on {
            start += sp_etu as usize; // the start of frame
        }
    }
    let mut bits = Vec::new();
    let (mut c_sum, mut c_n) = (0f64, 0);
    let mut c = start as f64;
    while c + sp_etu <= e.len() as f64 {
        let h = (c + sp_etu / 2.0) as usize;
        let (first, second) = (sum(c as usize, h), sum(h, (c + sp_etu) as usize));
        let low = th as f64 * sp_etu * 0.25;
        if first < low && second < low {
            break; // end of frame: no subcarrier in either half
        }
        bits.push(u8::from(first > second));
        c_sum += (first - second).abs() / (first + second + 1e-12);
        c_n += 1;
        c += sp_etu;
    }
    let contrast = if c_n > 0 {
        (c_sum / c_n as f64) as f32
    } else {
        0.0
    };
    (bits, contrast)
}

/// Does a decoded Type A tag answer have the shape of one? (Noise and pause leakage decode to a byte or two.)
pub(super) fn tag_frame_plausible(b: &[u8], parity_ok: bool, parity_errors: usize) -> bool {
    match b.len() {
        0 => false,
        n if n >= 3 && proto::crc_a_ok(b) => true,
        5 => b.iter().fold(0, |a, &v| a ^ v) == 0,
        2 => parity_ok && (b[0] >> 6) != 3 && b[0] & 0x20 == 0 && b[1] & 0xF0 == 0,
        n if n <= 4 => false,
        n => parity_ok || (n >= 8 && parity_errors <= (n / 16).max(1)),
    }
}

pub(super) fn db(lin: f32) -> f32 {
    if lin > 0.0 {
        20.0 * lin.log10()
    } else {
        -200.0
    }
}

/// One captured burst: the frames in it.
#[allow(clippy::too_many_arguments)]
pub(super) fn decode_burst(
    fs: f64,
    env: &[f32],
    sub_a: &[f32],
    sub_v: &[f32],
    t0: f64,
    field: f32,
    noise_a: f32,
    noise_v: f32,
) -> Option<RawFrame> {
    let sp = fs * ETU;
    if sp < 4.0 || field < MIN_FIELD {
        return None;
    }
    let pk_a = sub_a.iter().fold(0f32, |a, &v| a.max(v));
    let pk_v = sub_v.iter().fold(0f32, |a, &v| a.max(v));
    let env_min = env.iter().fold(field, |a, &v| a.min(v));
    let has_pause = env_min < field * PAUSE_FRAC;
    let frame = |proto, from_reader, bits, parity_ok, bytes, level| RawFrame {
        proto,
        from_reader,
        bits,
        parity_ok,
        bytes,
        time_sec: t0,
        level_db: db(level),
    };
    if !has_pause {
        // a tag answer: it must stand clear of the detectors' own noise
        let gate_a = (field * 0.05).max(noise_a * 10.0);
        let gate_v = (field * 0.05).max(noise_v * 10.0);
        if pk_a > gate_a && pk_a >= pk_v {
            let (bits, contrast) = manchester_bits(sub_a, sp);
            let (bytes, nb, par) = bits_to_bytes(&bits);
            let perr = bits
                .chunks_exact(9)
                .filter(|g| g.iter().map(|&x| x as u32).sum::<u32>() % 2 == 0)
                .count();
            if contrast < 0.2 || !tag_frame_plausible(&bytes, par, perr) {
                return None;
            }
            return Some(frame(Proto::TypeA, false, nb, par, bytes, pk_a));
        } else if pk_v > gate_v {
            // ISO 15693 high data rate: 4 etu a bit, no parity
            let (bits, contrast) = manchester_bits(sub_v, sp * 4.0);
            let bytes: Vec<u8> = bits
                .chunks_exact(8)
                .map(|g| g.iter().enumerate().fold(0u8, |a, (k, &x)| a | (x << k)))
                .collect();
            if contrast < 0.2 || bytes.len() < 3 {
                return None;
            }
            let n = bytes.len() * 8;
            return Some(frame(Proto::V15693, false, n, true, bytes, pk_v));
        }
        return None;
    }
    // a reader burst: the pauses
    let th = field * PAUSE_FRAC;
    let mut pauses: Vec<usize> = Vec::new();
    let (mut below, mut start) = (false, 0);
    for (i, &v) in env.iter().enumerate() {
        if v < th && !below {
            below = true;
            start = i;
        } else if v >= th && below {
            below = false;
            pauses.push((start + i) / 2);
        }
    }
    if pauses.is_empty() {
        return None;
    }
    if pauses.len() >= 2 {
        let mean_gap = (pauses[pauses.len() - 1] - pauses[0]) as f64 / (pauses.len() - 1) as f64;
        if mean_gap > sp * 4.0 {
            // ISO 15693 1 of 4: a symbol is 8 etu; the pause position in it carries 2 bits. The first pause starts the grid
            // (the C++ took it as the first data symbol, which lost two bits; here it is a start pause one symbol ahead)
            let sym = sp * 8.0;
            let sof = pauses[0] as f64;
            let mut bits = Vec::new();
            let mut c = sof + sym;
            while c + sym <= env.len() as f64 {
                let mut best = -1.0;
                for &p in &pauses {
                    let p = p as f64;
                    if p >= c - sp && p < c + sym {
                        best = p - c;
                    }
                }
                if best < 0.0 {
                    break;
                }
                let slot = ((best - sp) / (sp * 2.0)).round().clamp(0.0, 3.0) as u8;
                bits.push(slot & 1);
                bits.push((slot >> 1) & 1);
                c += sym;
            }
            let bytes: Vec<u8> = bits
                .chunks_exact(8)
                .map(|g| g.iter().enumerate().fold(0u8, |a, (k, &x)| a | (x << k)))
                .collect();
            if bytes.is_empty() {
                return None;
            }
            let n = bytes.len() * 8;
            return Some(frame(Proto::V15693, true, n, true, bytes, field));
        }
    }
    // Type A: every pause sits on the half-etu grid from the first one (whole etu: Z, half: X); the last ends the frame
    let c0 = pauses[0] as f64;
    let mut half: Vec<i64> = Vec::new();
    let mut on_grid = true;
    for &p in &pauses[1..] {
        let h = 2.0 * (p as f64 - c0) / sp;
        let hi = h.round() as i64;
        if (h - hi as f64).abs() > 0.45 {
            on_grid = false;
        }
        if hi > 0 && half.last() != Some(&hi) {
            half.push(hi);
        }
    }
    let last = *half.last()?;
    if last > 2 * 4096 {
        return None;
    }
    let data_etus = if last % 2 == 0 {
        last / 2 - 1
    } else {
        (last - 1) / 2
    };
    if data_etus < 7 {
        return None;
    }
    let mut bits = vec![0u8; data_etus as usize];
    let mut legal = on_grid;
    for &h in &half {
        let etu = h / 2;
        if h % 2 == 1 {
            if (1..=data_etus).contains(&etu) {
                bits[etu as usize - 1] = 1;
            }
        } else if (2..=data_etus).contains(&etu) && bits[etu as usize - 2] == 1 {
            legal = false; // a Z straight after an X cannot happen
        }
    }
    let mut use_bits = bits.clone();
    if use_bits.len() != 7 && !use_bits.len().is_multiple_of(9) {
        use_bits.truncate(use_bits.len() / 9 * 9);
    }
    let (bytes, nb, par) = bits_to_bytes(&use_bits);
    if bytes.is_empty() || (!par && bytes.len() <= 2) {
        return None;
    }
    let ok = par && legal && use_bits.len() == bits.len();
    Some(frame(Proto::TypeA, true, nb, ok, bytes, field))
}
