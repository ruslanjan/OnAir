// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The generator: RTCM3 messages in a GMSK / FSK data link.

use super::*;

// ---- generator: a base station sending RTCM 3 ----

#[derive(Default)]
pub(super) struct BitW(pub(super) Vec<u8>);
impl BitW {
    pub(super) fn put(&mut self, v: u64, n: usize) {
        for i in (0..n).rev() {
            self.0.push(((v >> i) & 1) as u8);
        }
    }
    pub(super) fn put_s(&mut self, v: i64, n: usize) {
        self.put(v as u64 & ((1u64 << n) - 1), n);
    }
    pub(super) fn bytes(&self) -> Vec<u8> {
        let mut o = vec![0u8; self.0.len().div_ceil(8)];
        for (i, &b) in self.0.iter().enumerate() {
            if b != 0 {
                o[i >> 3] |= 0x80 >> (i & 7);
            }
        }
        o
    }
}

pub fn rtcm_frame(pl: &[u8]) -> Vec<u8> {
    let mut f = vec![0xD3, ((pl.len() >> 8) & 3) as u8, pl.len() as u8];
    f.extend_from_slice(pl);
    let c = crc24q(&f);
    f.extend_from_slice(&[(c >> 16) as u8, (c >> 8) as u8, c as u8]);
    f
}

pub fn ecef(lat: f64, lon: f64, h: f64) -> [f64; 3] {
    let a = 6378137.0;
    let f = 1.0 / 298.257223563;
    let e2 = f * (2.0 - f);
    let (la, lo) = (lat.to_radians(), lon.to_radians());
    let n = a / (1.0 - e2 * la.sin() * la.sin()).sqrt();
    [
        (n + h) * la.cos() * lo.cos(),
        (n + h) * la.cos() * lo.sin(),
        (n * (1.0 - e2) + h) * la.sin(),
    ]
}

pub const BASE: (f64, f64, f64) = (25.2048, 55.2708, 12.5);

pub fn msg1005(stn: u64) -> Vec<u8> {
    let [x, y, z] = ecef(BASE.0, BASE.1, BASE.2);
    let mut w = BitW::default();
    for (v, n) in [
        (1005, 12),
        (stn, 12),
        (0, 6),
        (1, 1),
        (1, 1),
        (1, 1),
        (0, 1),
    ] {
        w.put(v, n);
    }
    w.put_s((x * 1e4).round() as i64, 38);
    w.put(0, 2);
    w.put_s((y * 1e4).round() as i64, 38);
    w.put(0, 2);
    w.put_s((z * 1e4).round() as i64, 38);
    rtcm_frame(&w.bytes())
}

pub fn msm4(ty: u64, stn: u64, sats: usize, sigs: usize) -> Vec<u8> {
    let mut w = BitW::default();
    for (v, n) in [
        (ty, 12),
        (stn, 12),
        (123456, 30),
        (0, 1),
        (0, 3),
        (0, 7),
        (0, 2),
        (0, 2),
        (0, 1),
        (0, 3),
    ] {
        w.put(v, n);
    }
    let sm = (0..sats).fold(0u64, |a, i| a | 1u64 << (63 - 3 * i));
    w.put(sm, 64);
    let gm = (0..sigs).fold(0u64, |a, i| a | 1u64 << (31 - 2 * i));
    w.put(gm, 32);
    for _ in 0..sats * sigs {
        w.put(1, 1);
    }
    for i in 0..160u64 {
        w.put((i * 7) & 1, 1);
    }
    rtcm_frame(&w.bytes())
}

pub fn msg1008(stn: u64) -> Vec<u8> {
    let (a, sn) = ("TRM57971.00", "SN12345");
    let mut w = BitW::default();
    w.put(1008, 12);
    w.put(stn, 12);
    w.put(a.len() as u64, 8);
    a.bytes().for_each(|c| w.put(c as u64, 8));
    w.put(0, 8);
    w.put(sn.len() as u64, 8);
    sn.bytes().for_each(|c| w.put(c as u64, 8));
    rtcm_frame(&w.bytes())
}

#[derive(Clone, Copy, PartialEq)]
pub enum Coding {
    Nrz,
    Nrzi,
    G3ruh,
}

pub(super) fn coded(d: &[u8], c: Coding) -> Vec<u8> {
    let (mut h, mut prev) = (0u32, 0u8);
    d.iter()
        .map(|&b| match c {
            Coding::Nrz => b,
            Coding::Nrzi => {
                prev = if b != 0 { prev } else { 1 - prev };
                prev
            }
            Coding::G3ruh => {
                let s = b ^ ((h >> 11) & 1) as u8 ^ ((h >> 16) & 1) as u8;
                h = h << 1 | s as u32;
                s
            }
        })
        .collect()
}

/// Random idle, then the four frames (1005, MSM4 GPS, 1008, MSM4 BeiDou) `rounds` times with idle between.
pub fn stream(rounds: usize, idle: usize, seed: u64) -> Vec<u8> {
    let mut r = Rng::new(seed);
    let mut d: Vec<u8> = (0..idle * 2).map(|_| r.bit()).collect();
    for _ in 0..rounds {
        for fr in [
            msg1005(1234),
            msm4(1074, 1234, 5, 2),
            msg1008(1234),
            msm4(1124, 1234, 3, 2),
        ] {
            for b in fr {
                for k in (0..8).rev() {
                    d.push((b >> k) & 1);
                }
            }
        }
        d.extend((0..idle).map(|_| r.bit()));
    }
    if d.len() % 2 == 1 {
        d.push(0);
    }
    d
}

/// FM of the coded bits: 2-level (±1) or 4-level (dibits 01 00 10 11 -> +3 +1 -1 -3), Gaussian pulses of the given BT.
pub fn rtk_signal(
    bits: &[u8],
    c: Coding,
    four: bool,
    baud: f64,
    dev: f64,
    bt: f64,
    off: f64,
    fs: f64,
) -> Vec<C32> {
    let d = coded(bits, c);
    let sym: Vec<f32> = if four {
        d.chunks_exact(2)
            .map(|p| match p[0] * 2 + p[1] {
                1 => 3.0,
                0 => 1.0,
                2 => -1.0,
                _ => -3.0,
            })
            .collect()
    } else {
        d.iter().map(|&b| if b != 0 { 1.0 } else { -1.0 }).collect()
    };
    if sym.is_empty() {
        return Vec::new();
    }
    let n = (sym.len() as f64 * fs / baud) as usize;
    let f: Vec<f32> = (0..n)
        .map(|i| sym[((i as f64 * baud / fs) as usize).min(sym.len() - 1)])
        .collect();
    let sigma = 2f64.ln().sqrt() / (2.0 * PI * bt) * fs / baud;
    let hw = (3.0 * sigma).ceil() as i64;
    let k: Vec<f64> = (-hw..=hw)
        .map(|i| (-0.5 * (i * i) as f64 / (sigma * sigma)).exp())
        .collect();
    let ks: f64 = k.iter().sum();
    let mut m = FmMod::default();
    (0..n as i64)
        .map(|i| {
            let mut a = 0.0;
            for j in -hw..=hw {
                let q = i + j;
                if q >= 0 && q < n as i64 {
                    a += f[q as usize] as f64 * k[(j + hw) as usize];
                }
            }
            m.step(off + dev * a / ks, fs)
        })
        .collect()
}

pub fn generator() -> Box<dyn Generator> {
    let bits = stream(1, 3000, 9);
    Box::new(LoopGen::new(
        ID,
        rtk_signal(&bits, Coding::G3ruh, false, 9600.0, 2400.0, 0.5, 0.0, RATE),
        0.01,
        9,
    ))
}
