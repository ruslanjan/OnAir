// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! CP16 ("Chinese Pattern 16", CRAC group standard T/RAC 019-2019), port of core/src/cp16/cp16_proto.cpp: a
//! character is a 16 x 16 dot matrix scanned row by row, top row first; 16 audio carriers (one per column, the lowest
//! audio frequency the left column) are keyed on and off; one blank row follows each character
//! (row = character time / 17). Carriers 10 .. 20 Hz apart (5 .. 30 accepted), 1 .. 4 s a character.
//! The glyphs here are the built-in Latin ones (the Feld font in the middle of the cell); the GB2312 fonts of the C++
//! (HZK16 files, TrueType, the bundled Noto Sans CJK subset) are not ported.

use super::font::HELL_FONT;
use std::f64::consts::PI;

pub const CARRIERS: usize = 16;
pub const ROWS: usize = 16;
pub const CELL_ROWS: usize = ROWS + 1;
pub const MIN_ROW_SEC: f64 = 0.025;
pub const MAX_ROW_SEC: f64 = 0.5;

#[derive(Debug, Clone, Copy)]
pub struct Params {
    /// audio frequency of column 0 (the left column)
    pub base_hz: f64,
    pub spacing_hz: f64,
    /// seconds a character including its blank row
    pub char_sec: f64,
    /// lower sideband: the carriers at -(base + i x spacing) in the complex baseband
    pub lsb: bool,
}

impl Default for Params {
    fn default() -> Self {
        Params {
            base_hz: 1000.0,
            spacing_hz: 15.0,
            char_sec: 2.0,
            lsb: false,
        }
    }
}

impl Params {
    pub fn row_sec(&self) -> f64 {
        self.char_sec / CELL_ROWS as f64
    }
    pub fn carrier_hz(&self, col: usize) -> f64 {
        let a = self.base_hz + self.spacing_hz * col as f64;
        if self.lsb { -a } else { a }
    }
}

/// One cell: row 0 the top, bit 15 of a row the left column.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Glyph(pub [u16; ROWS]);

impl Glyph {
    pub fn ink(&self) -> u32 {
        self.0.iter().map(|r| r.count_ones()).sum()
    }
}

/// ASCII 0x21 .. 0x7E -> the full-width forms, space -> U+3000.
pub fn full_width(c: char) -> char {
    match c {
        '!'..='~' => char::from_u32(c as u32 - 0x21 + 0xFF01).unwrap_or(c),
        ' ' => '\u{3000}',
        _ => c,
    }
}

/// The built-in glyph of a character (ASCII or its full-width form), None when there is none.
pub fn glyph_for(c: char) -> Option<Glyph> {
    let mut u = c as u32;
    if (0xFF01..=0xFF5E).contains(&u) {
        u = u - 0xFF01 + 0x21;
    }
    if u == 0x3000 {
        u = 0x20;
    }
    if !(0x20..=0x7E).contains(&u) {
        return None;
    }
    let f = &HELL_FONT[(u - 0x20) as usize];
    let mut g = Glyph::default();
    for i in 0..14 {
        g.0[i + 1] = f[i] >> 4;
    }
    Some(g)
}

/// The cells a text is sent as: full-width forms, a space a blank cell, controls dropped.
pub fn text_cells(s: &str) -> Vec<char> {
    s.chars()
        .filter(|c| !c.is_control())
        .map(full_width)
        .collect()
}

/// The rows of a message: CELL_ROWS per character, each a 16-bit column mask (bit 15 = column 0).
pub fn message_rows(cells: &[char]) -> Vec<u16> {
    let mut v = Vec::new();
    for &c in cells {
        let g = glyph_for(c).unwrap_or(Glyph([
            0xFFFF, 0x8001, 0x8001, 0x8001, 0x8001, 0x8001, 0x8001, 0x8001, 0x8001, 0x8001, 0x8001,
            0x8001, 0x8001, 0x8001, 0x8001, 0xFFFF,
        ]));
        v.extend_from_slice(&g.0);
        v.push(0);
    }
    v
}

/// The signal of a run of rows: each carrier's phase runs on, edges raised cosine (6 % of a row, at most 8 ms).
pub struct Modulator {
    p: Params,
    rate: f64,
    amp: f64,
    spr: f64,
    rows: Vec<u16>,
    next: usize,
    pos: f64,
    ph: [f64; CARRIERS],
    dph: [f64; CARRIERS],
    prev: u16,
}

impl Modulator {
    pub fn new(p: Params, rate: f64, amp: f64, seed: u32) -> Modulator {
        let mut x = seed.max(1);
        let mut ph = [0.0; CARRIERS];
        let mut dph = [0.0; CARRIERS];
        for c in 0..CARRIERS {
            x = x.wrapping_mul(1664525).wrapping_add(1013904223);
            ph[c] = 2.0 * PI * (x >> 8) as f64 / 16777216.0;
            dph[c] = 2.0 * PI * p.carrier_hz(c) / rate;
        }
        Modulator {
            p,
            rate,
            amp,
            spr: p.row_sec() * rate,
            rows: Vec::new(),
            next: 0,
            pos: 0.0,
            ph,
            dph,
            prev: 0,
        }
    }
    pub fn push(&mut self, row: u16) {
        self.rows.push(row);
    }
    pub fn pending(&self) -> usize {
        self.rows.len() - self.next
    }
    pub fn params(&self) -> Params {
        self.p
    }
    /// Up to out.len() samples; returns how many were made (fewer when the rows ran out).
    pub fn generate(&mut self, out: &mut [rusty_air_sdr_core::Complex32]) -> usize {
        let edge = (0.06 * self.spr).min(0.008 * self.rate).max(1.0);
        let n = out.len();
        let mut k = 0;
        while k < n && self.next < self.rows.len() {
            let cur = self.rows[self.next];
            let chg = cur ^ self.prev;
            let left = self.spr - self.pos;
            let run = ((left - 1e-9).ceil().max(1.0) as usize).min(n - k);
            for i in 0..run {
                let t = self.pos + i as f64;
                let ramp = if t < edge {
                    0.5 - 0.5 * (PI * (t + 0.5) / edge).cos()
                } else {
                    1.0
                };
                let (mut re, mut im) = (0f64, 0f64);
                for c in 0..CARRIERS {
                    let m = 0x8000u16 >> c;
                    let a = if chg & m != 0 {
                        if cur & m != 0 { ramp } else { 1.0 - ramp }
                    } else if cur & m != 0 {
                        1.0
                    } else {
                        0.0
                    };
                    if a > 0.0 {
                        let ph = self.ph[c] + self.dph[c] * i as f64;
                        re += a * ph.cos();
                        im += a * ph.sin();
                    }
                }
                out[k + i] =
                    rusty_air_sdr_core::Complex32::new((re * self.amp) as f32, (im * self.amp) as f32);
            }
            for c in 0..CARRIERS {
                self.ph[c] = (self.ph[c] + self.dph[c] * run as f64) % (2.0 * PI);
            }
            self.pos += run as f64;
            k += run;
            if self.pos >= self.spr - 1e-9 {
                self.pos -= self.spr;
                self.prev = cur;
                self.next += 1;
            }
        }
        if self.next > 4096 {
            self.rows.drain(..self.next);
            self.next = 0;
        }
        k
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Match {
    pub ch: char,
    pub score: f32,
    pub second: f32,
}

struct Cand {
    ch: char,
    bits: [[f32; CARRIERS]; ROWS],
    norm: f32,
}

fn library() -> &'static [Cand] {
    static L: std::sync::OnceLock<Vec<Cand>> = std::sync::OnceLock::new();
    L.get_or_init(|| {
        (0x21u32..=0x7E)
            .filter_map(|u| {
                let c = char::from_u32(u)?;
                let g = glyph_for(c)?;
                if g.ink() < 3 {
                    return None;
                }
                let mean = g.ink() as f32 / 256.0;
                let mut bits = [[0f32; CARRIERS]; ROWS];
                let mut norm = 0f32;
                for r in 0..ROWS {
                    for col in 0..CARRIERS {
                        let b = if (g.0[r] >> (15 - col)) & 1 == 1 {
                            1.0 - mean
                        } else {
                            -mean
                        };
                        bits[r][col] = b;
                        norm += b * b;
                    }
                }
                Some(Cand {
                    ch: c,
                    bits,
                    norm: norm.sqrt(),
                })
            })
            .collect()
    })
}

/// The best character for 16 received rows (soft dots 0 .. 1): normalised correlation with every glyph.
pub fn recognise(dots: &[[f32; CARRIERS]; ROWS]) -> Match {
    let mut best = Match {
        ch: '?',
        score: 0.0,
        second: 0.0,
    };
    let mean: f32 = dots.iter().flatten().sum::<f32>() / 256.0;
    let var: f32 = dots.iter().flatten().map(|d| (d - mean) * (d - mean)).sum();
    if !(var >= 1e-6) {
        return best;
    }
    let vn = var.sqrt();
    for c in library() {
        let mut s = 0f32;
        for r in 0..ROWS {
            for col in 0..CARRIERS {
                s += c.bits[r][col] * (dots[r][col] - mean);
            }
        }
        let ncc = s / (c.norm * vn);
        if ncc > best.score {
            best.second = best.score;
            best.score = ncc;
            best.ch = c.ch;
        } else if ncc > best.second {
            best.second = ncc;
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn glyphs_recognised() {
        for c in "CQDEBG1ABC73?".chars() {
            let g = glyph_for(full_width(c)).unwrap();
            let dots: [[f32; CARRIERS]; ROWS] = std::array::from_fn(|r| {
                std::array::from_fn(|col| ((g.0[r] >> (15 - col)) & 1) as f32)
            });
            let m = recognise(&dots);
            assert_eq!(m.ch, c);
            assert!(m.score > 0.99);
        }
        assert_eq!(message_rows(&text_cells("AB")).len(), 2 * CELL_ROWS);
    }
}
