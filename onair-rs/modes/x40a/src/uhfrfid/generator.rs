// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The generator: reader commands (Gen2 PIE).

use super::*;

// ---- generator: reader commands ----

pub(super) fn put(b: &mut Vec<u8>, v: u32, n: usize) {
    for i in (0..n).rev() {
        b.push(((v >> i) & 1) as u8);
    }
}
pub(super) fn add_crc5(b: &mut Vec<u8>) {
    let mut c = 0x09u32;
    for &x in b.iter() {
        let f = ((c >> 4) & 1) ^ x as u32;
        c = (c << 1) & 0x1F;
        if f != 0 {
            c ^= 0x09;
        }
    }
    put(b, c, 5);
}
pub(super) fn add_crc16(b: &mut Vec<u8>) {
    let mut c = 0xFFFFu32;
    for &x in b.iter() {
        let f = ((c >> 15) & 1) ^ x as u32;
        c = (c << 1) & 0xFFFF;
        if f != 0 {
            c ^= 0x1021;
        }
    }
    put(b, !c & 0xFFFF, 16);
}
pub fn query(q: u32, session: u32, sel: u32, m: u32, trext: u32, target: u32, dr: u32) -> Vec<u8> {
    let mut b = Vec::new();
    for (v, n) in [
        (8, 4),
        (dr, 1),
        (m, 2),
        (trext, 1),
        (sel, 2),
        (session, 2),
        (target, 1),
        (q, 4),
    ] {
        put(&mut b, v, n);
    }
    add_crc5(&mut b);
    b
}
pub fn qrep(session: u32) -> Vec<u8> {
    let mut b = Vec::new();
    put(&mut b, 0, 2);
    put(&mut b, session, 2);
    b
}
pub fn qadj(session: u32, updn: u32) -> Vec<u8> {
    let mut b = Vec::new();
    put(&mut b, 9, 4);
    put(&mut b, session, 2);
    put(&mut b, updn, 3);
    b
}
pub fn ack(rn: u32) -> Vec<u8> {
    let mut b = Vec::new();
    put(&mut b, 1, 2);
    put(&mut b, rn, 16);
    b
}
pub fn nak() -> Vec<u8> {
    let mut b = Vec::new();
    put(&mut b, 0xC0, 8);
    b
}
pub fn req_rn(rn: u32) -> Vec<u8> {
    let mut b = Vec::new();
    put(&mut b, 0xC1, 8);
    put(&mut b, rn, 16);
    add_crc16(&mut b);
    b
}
pub fn read(bank: u32, ptr: u32, count: u32, rn: u32) -> Vec<u8> {
    let mut b = Vec::new();
    for (v, n) in [(0xC2, 8), (bank, 2), (ptr & 0x7F, 8), (count, 8), (rn, 16)] {
        put(&mut b, v, n);
    }
    add_crc16(&mut b);
    b
}
pub fn select(target: u32, action: u32, bank: u32, ptr: u32, mask: &str) -> Vec<u8> {
    let mut b = Vec::new();
    for (v, n) in [
        (10, 4),
        (target, 3),
        (action, 3),
        (bank, 2),
        (ptr & 0x7F, 8),
        (mask.len() as u32, 8),
    ] {
        put(&mut b, v, n);
    }
    b.extend(mask.bytes().map(|c| (c == b'1') as u8));
    b.push(0);
    add_crc16(&mut b);
    b
}

#[derive(Clone, Copy)]
pub struct Uhf {
    pub tari: f64,
    pub one: f64,
    pub pw: f64,
    pub depth: f64,
    pub trcal_rt: f64,
    pub tari_ppm: f64,
}
impl Default for Uhf {
    fn default() -> Self {
        Uhf {
            tari: 12.5e-6,
            one: 1.75,
            pw: 0.45,
            depth: 0.9,
            trcal_rt: 2.0,
            tari_ppm: 0.0,
        }
    }
}

/// A reader sending the commands in order (bool: the frame carries TRcal) with carrier gaps; carrier amplitude 1.
pub fn uhf_reader(u: Uhf, cmds: &[(Vec<u8>, bool)], fs: f64, gap: f64) -> Vec<C32> {
    let k = 1.0 + u.tari_ppm * 1e-6;
    let tt = u.tari * k;
    let pw = u.pw * tt;
    let low = (1.0 - u.depth) as f32;
    let mut seg: Vec<(f64, f32)> = vec![(0.002, 1.0)];
    let sym = |seg: &mut Vec<(f64, f32)>, len: f64| {
        seg.push((len - pw, 1.0));
        seg.push((pw, low));
    };
    for (bits, tr) in cmds {
        seg.push((12.5e-6 * k, low));
        sym(&mut seg, tt);
        let rtcal = tt + u.one * tt;
        sym(&mut seg, rtcal);
        if *tr {
            sym(&mut seg, rtcal * u.trcal_rt);
        }
        for &b in bits {
            sym(&mut seg, if b != 0 { u.one * tt } else { tt });
        }
        seg.push((gap, 1.0));
    }
    seg.push((0.3, 1.0));
    let total: f64 = seg.iter().map(|s| s.0).sum();
    let mut x = vec![C32::new(1.0, 0.0); (total * fs) as usize + 1];
    let a = (1.0 - (-2.0 * PI * 500000.0 / fs).exp()) as f32;
    let mut y = 1f32;
    let (mut i, mut acc) = (0usize, 0f64);
    for (d, l) in seg {
        acc += d;
        let end = x.len().min((acc * fs) as usize);
        while i < end {
            y += a * (l - y);
            x[i] = C32::new(y, 0.0);
            i += 1;
        }
    }
    x
}

pub fn sequence() -> Vec<(Vec<u8>, bool)> {
    vec![
        (query(4, 2, 3, 2, 1, 1, 0), true),
        (ack(0xBEEF), false),
        (qrep(2), false),
        (qadj(1, 6), false),
        (nak(), false),
        (select(4, 0, 1, 32, "1010011100110101"), false),
        (req_rn(0x1234), false),
        (read(3, 5, 4, 0xA5A5), false),
    ]
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(LoopGen::new(
        ID,
        uhf_reader(Uhf::default(), &sequence(), RATE, 0.02),
        0.01,
        7,
    ))
}
