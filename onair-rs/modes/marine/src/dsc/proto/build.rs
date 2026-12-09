// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Digital Selective Calling (ITU-R M.493, operation M.541): 10-bit symbols, DX/RX time diversity, phasing, call
// parsing and builders. Port of core/src/marine/marine_dsc.cpp. The decoder works on bits (100 Bd FSK on MF/HF,
// 1200 Bd AFSK on VHF channel 70), so it is tested without the radio layer.

use super::*;

pub fn frequency_to_symbols(v: i64) -> [i32; 3] {
    if v < 0 {
        return [126; 3];
    }
    [
        ((v / 10000) % 100) as i32,
        ((v / 100) % 100) as i32,
        (v % 100) as i32,
    ]
}

// ---- builders. Body = the information symbols from the format specifier to the last message symbol, without the
// repeated format specifier, EOS and ECC.

pub(super) fn put_mmsi(v: &mut Vec<i32>, m: &str) {
    v.extend(mmsi_to_symbols(m).unwrap_or([126; 5]));
}

pub(super) fn put_distress_block(
    v: &mut Vec<i32>,
    nature: i32,
    pos: Option<(f64, f64)>,
    time: Option<(i32, i32)>,
    sub: i32,
) {
    v.push(nature);
    match pos {
        Some((la, lo)) => v.extend(position_to_symbols(la, lo)),
        None => v.extend([99; 5]),
    }
    match time {
        Some((h, m)) => v.extend([h, m]),
        None => v.extend([88, 88]),
    }
    v.push(sub);
}

pub fn build_distress(
    mmsi: &str,
    nature: i32,
    pos: Option<(f64, f64)>,
    time: Option<(i32, i32)>,
    sub: i32,
) -> Vec<i32> {
    let mut v = vec![112];
    put_mmsi(&mut v, mmsi);
    put_distress_block(&mut v, nature, pos, time, sub);
    v
}

pub fn build_all_ships(mmsi: &str, cat: i32, tc1: i32, tc2: i32, rx: i64, tx: i64) -> Vec<i32> {
    let mut v = vec![116, cat];
    put_mmsi(&mut v, mmsi);
    v.extend([tc1, tc2]);
    v.extend(frequency_to_symbols(rx));
    v.extend(frequency_to_symbols(tx));
    v
}

#[allow(clippy::too_many_arguments)]
pub fn build_individual(
    to: &str,
    cat: i32,
    from: &str,
    tc1: i32,
    tc2: i32,
    rx: i64,
    tx: i64,
) -> Vec<i32> {
    let mut v = vec![120];
    put_mmsi(&mut v, to);
    v.push(cat);
    put_mmsi(&mut v, from);
    v.extend([tc1, tc2]);
    v.extend(frequency_to_symbols(rx));
    v.extend(frequency_to_symbols(tx));
    v
}

pub fn build_distress_ack(
    from: &str,
    distress_mmsi: &str,
    nature: i32,
    pos: Option<(f64, f64)>,
    time: Option<(i32, i32)>,
    sub: i32,
) -> Vec<i32> {
    let mut v = vec![116, 112];
    put_mmsi(&mut v, from);
    v.push(110);
    put_mmsi(&mut v, distress_mmsi);
    put_distress_block(&mut v, nature, pos, time, sub);
    v
}

/// Even parity over the information symbols.
pub fn ecc(body: &[i32], eos: i32) -> i32 {
    body.iter().fold(eos & 127, |e, &s| e ^ (s & 127))
}

/// The symbols of a whole call in the order of the slots (DX at even places).
pub fn frame_symbols(body: &[i32], eos: i32) -> Vec<i32> {
    if body.is_empty() {
        return Vec::new();
    }
    let mut dx = vec![body[0], body[0]];
    dx.extend_from_slice(&body[1..]);
    dx.extend([eos, ecc(body, eos), eos, eos]);
    let last = 12 + 2 * (dx.len() - 3) + 5; // the last place: the retransmission of the ECC
    let mut slots = vec![126; last + 1];
    for s in 0..16 {
        let p = phasing_at(s);
        if p >= 0 {
            slots[s as usize] = p;
        }
    }
    for (i, &d) in dx.iter().enumerate() {
        slots[12 + 2 * i] = d;
        let rx = 12 + 2 * i + 5;
        if rx <= last && rx >= 16 {
            slots[rx] = d;
        }
    }
    slots
}

/// The bits of a whole call: dot pattern, phasing, format specifier twice, the body, EOS ECC EOS EOS, each symbol
/// again five places later (RX). One entry per bit, 1 = Y.
pub fn frame_bits(body: &[i32], eos: i32, dot_bits: usize) -> Vec<u8> {
    let mut bits: Vec<u8> = (0..dot_bits).map(|i| u8::from(i % 2 == 0)).collect();
    for s in frame_symbols(body, eos) {
        let b = symbol_bits(s);
        for i in (0..10).rev() {
            bits.push(((b >> i) & 1) as u8);
        }
    }
    bits
}
