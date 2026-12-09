// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Throb and ThrobX (fldigi, after gmfsk): 9 tones 8 Hz apart (Throb1 / Throb2, symbols of 1.024 / 0.512 s) or 16 Hz
//! apart (Throb4, 0.256 s); 11 tones 7.8125 / 15.625 Hz apart for ThrobX. A symbol is one or two tones under a
//! raised-cosine pulse; the character is the pair. The tone pair tables are from fldigi's throb.cxx (W1HKJ, GPL-3.0,
//! after gmfsk by OH2BNS and ThrobX by KD8ATU). Port of core/src/hamsci/hamsci_throb.cpp: the tone comb is found in
//! the averaged spectrum, every variant and timing is tried, and the two strongest tones per symbol are read.

use crate::util::{Cd, PI, fft, next_pow2};

const PAIRS: [[usize; 2]; 45] = [
    [5, 5],
    [4, 5],
    [1, 2],
    [1, 3],
    [1, 4],
    [4, 6],
    [1, 5],
    [1, 6],
    [1, 7],
    [3, 7],
    [1, 8],
    [2, 3],
    [2, 4],
    [2, 8],
    [2, 5],
    [5, 6],
    [2, 6],
    [2, 9],
    [3, 4],
    [3, 5],
    [1, 9],
    [3, 6],
    [8, 9],
    [3, 8],
    [3, 3],
    [2, 2],
    [1, 1],
    [3, 9],
    [4, 7],
    [4, 8],
    [4, 9],
    [5, 7],
    [5, 8],
    [5, 9],
    [6, 7],
    [6, 8],
    [6, 9],
    [7, 8],
    [7, 9],
    [8, 8],
    [7, 7],
    [6, 6],
    [4, 4],
    [9, 9],
    [2, 7],
];
const XPAIRS: [[usize; 2]; 55] = [
    [6, 11],
    [1, 6],
    [2, 6],
    [2, 5],
    [2, 7],
    [2, 8],
    [5, 6],
    [2, 9],
    [2, 10],
    [4, 8],
    [4, 6],
    [2, 11],
    [3, 4],
    [3, 5],
    [3, 6],
    [6, 9],
    [6, 10],
    [3, 7],
    [3, 8],
    [3, 9],
    [6, 8],
    [6, 7],
    [3, 10],
    [3, 11],
    [4, 5],
    [4, 7],
    [4, 9],
    [4, 10],
    [1, 2],
    [1, 3],
    [1, 4],
    [1, 5],
    [1, 7],
    [1, 8],
    [1, 9],
    [1, 10],
    [2, 3],
    [2, 4],
    [4, 11],
    [5, 7],
    [5, 8],
    [5, 9],
    [5, 10],
    [5, 11],
    [7, 8],
    [7, 9],
    [7, 10],
    [7, 11],
    [8, 9],
    [8, 10],
    [8, 11],
    [9, 10],
    [9, 11],
    [10, 11],
    [1, 11],
];
const CHARS: &[u8; 45] = b"\0ABCD\0FGHIJKLMNOPQRSTUVWXYZ1234567890,.'/)(E ";
const XCHARS: &[u8; 55] = b"\0 ABCDEFGHIJKLMNOPQRSTUVWXYZ1234567890,.'/)(#\"+-;:?!@=\n";

#[derive(Clone, Copy)]
struct Var {
    nt: usize,
    sym: f64,
    sp: f64,
    x: bool,
    full: bool,
}
const VARS: [Var; 6] = [
    Var {
        nt: 9,
        sym: 1.024,
        sp: 8.0,
        x: false,
        full: false,
    },
    Var {
        nt: 9,
        sym: 0.512,
        sp: 8.0,
        x: false,
        full: false,
    },
    Var {
        nt: 9,
        sym: 0.256,
        sp: 16.0,
        x: false,
        full: true,
    },
    Var {
        nt: 11,
        sym: 1.024,
        sp: 7.8125,
        x: true,
        full: false,
    },
    Var {
        nt: 11,
        sym: 0.512,
        sp: 7.8125,
        x: true,
        full: false,
    },
    Var {
        nt: 11,
        sym: 0.256,
        sp: 15.625,
        x: true,
        full: true,
    },
];
pub const NAMES: [&str; 6] = [
    "Throb1", "Throb2", "Throb4", "ThrobX1", "ThrobX2", "ThrobX4",
];

pub fn name(v: usize) -> &'static str {
    NAMES.get(v).copied().unwrap_or("?")
}

fn tone_hz(v: &Var, k: f64) -> f64 {
    (k - (v.nt as f64 - 1.0) / 2.0) * v.sp
}

fn pulse(v: &Var, u: f64) -> f64 {
    if v.full {
        return 0.5 * (1.0 - (2.0 * PI * u).cos());
    }
    if u < 0.2 {
        0.5 * (1.0 - (PI * u / 0.2).cos())
    } else if u >= 0.8 {
        0.5 * (1.0 + (PI * (u - 0.8) / 0.2).cos())
    } else {
        1.0
    }
}

fn pair(v: &Var, i: usize) -> (usize, usize) {
    let p = if v.x { XPAIRS[i] } else { PAIRS[i] };
    (p[0] - 1, p[1] - 1)
}

fn find_symbol(v: &Var, t1: usize, t2: usize) -> Option<usize> {
    let n = if v.x { 55 } else { 45 };
    (0..n).find(|&i| pair(v, i) == (t1, t2))
}

fn char_symbol(v: &Var, c: char) -> Option<usize> {
    let c = c.to_ascii_uppercase();
    if c == '\0' {
        return None;
    }
    let n = if v.x { 55 } else { 45 };
    (0..n).find(|&i| {
        let t = if v.x { XCHARS[i] } else { CHARS[i] } as char;
        t == c && !(!v.x && i == 5)
    })
}

pub fn generate(
    text: &str,
    variant: usize,
    fs: f64,
    centre_hz: f64,
    amp: f64,
    preamble: usize,
) -> Vec<f32> {
    let v = VARS[variant.min(5)];
    let mut syms: Vec<(usize, usize)> = Vec::new();
    let (mut idle, mut space) = (0usize, if v.x { 1 } else { 44 });
    let flip = |idle: &mut usize, space: &mut usize| {
        if v.x {
            std::mem::swap(idle, space);
        }
    };
    for _ in 0..preamble {
        syms.push(pair(&v, idle));
        flip(&mut idle, &mut space);
    }
    for ch in text.chars() {
        let c = ch.to_ascii_uppercase();
        if !v.x {
            let shifted = match c {
                '?' => Some(20),
                '@' => Some(13),
                '=' => Some(9),
                '\n' => Some(0),
                _ => None,
            };
            if let Some(s) = shifted {
                syms.push(pair(&v, 5));
                syms.push(pair(&v, s));
                continue;
            }
            if c == '\r' {
                continue;
            }
        }
        if c == ' ' {
            syms.push(pair(&v, space));
            flip(&mut idle, &mut space);
            continue;
        }
        match char_symbol(&v, c) {
            Some(s) => syms.push(pair(&v, s)),
            None => {
                syms.push(pair(&v, space));
                flip(&mut idle, &mut space);
            }
        }
    }
    syms.push(pair(&v, idle));
    let s = v.sym * fs;
    let n = (syms.len() as f64 * s).ceil() as usize;
    let mut y = vec![0f32; n];
    for (k, &(t1, t2)) in syms.iter().enumerate() {
        let a = (k as f64 * s).round() as usize;
        let b = n.min(((k + 1) as f64 * s).round() as usize);
        let w1 = 2.0 * PI * (centre_hz + tone_hz(&v, t1 as f64)) / fs;
        let w2 = 2.0 * PI * (centre_hz + tone_hz(&v, t2 as f64)) / fs;
        for i in a..b {
            let u = (i - a) as f64 / (b - a) as f64;
            y[i] =
                (amp * pulse(&v, u) * ((w1 * i as f64).sin() + (w2 * i as f64).sin()) / 2.0) as f32;
        }
    }
    y
}

#[derive(Clone, Debug, Default)]
struct Dec {
    valid: f64,
    usage: usize,
    score: f64,
    snr: f64,
    text: String,
    symbols: usize,
    dup: f64,
    centre: f64,
}

struct Base {
    y: Vec<Cd>,
    rate: f64,
}

fn baseband(x: &[f32], fs: f64, centre: f64) -> Base {
    let d = ((fs / 480.0).floor() as usize).max(1);
    let m = x.len() / d;
    let w = 2.0 * PI * centre / fs;
    let step = Cd::new(w.cos(), -w.sin());
    let mut osc = Cd::new(1.0, 0.0);
    let mut y = Vec::with_capacity(m);
    for k in 0..m {
        let mut acc = Cd::new(0.0, 0.0);
        if k % 64 == 0 {
            let ph = w * (k * d) as f64;
            osc = Cd::new(ph.cos(), -ph.sin());
        }
        for i in 0..d {
            acc += osc * f64::from(x[k * d + i]);
            osc *= step;
        }
        y.push(acc / d as f64);
    }
    Base {
        y,
        rate: fs / d as f64,
    }
}

fn symbol_energies(b: &Base, v: &Var, t0_sec: f64, extra: usize, e: &mut Vec<Vec<f32>>) {
    e.clear();
    let s_len = v.sym * b.rate;
    let mut s = t0_sec * b.rate;
    let nt = v.nt + 2 * extra;
    let rots: Vec<(f64, Cd)> = (0..nt)
        .map(|j| {
            let w = 2.0 * PI * tone_hz(v, j as f64 - extra as f64) / b.rate;
            (w, Cd::new(w.cos(), -w.sin()))
        })
        .collect();
    while s + s_len <= b.y.len() as f64 {
        let a = (s + 0.2 * s_len).floor() as usize;
        let en_ = ((s + 0.8 * s_len).floor() as usize).min(b.y.len());
        let mut en = vec![0f32; nt];
        for (j, &(w, r)) in rots.iter().enumerate() {
            let mut z = Cd::new(0.0, 0.0);
            let mut p = Cd::new((w * a as f64).cos(), -(w * a as f64).sin());
            for &yy in &b.y[a..en_] {
                z += yy * p;
                p *= r;
            }
            en[j] = z.norm_sqr() as f32;
        }
        e.push(en);
        s += s_len;
    }
}

fn total(e: &[Vec<f32>]) -> f64 {
    e.iter().flat_map(|r| r.iter()).map(|&f| f64::from(f)).sum()
}

mod decode_variant;

pub use decode_variant::*;

#[cfg(test)]
mod tests;
