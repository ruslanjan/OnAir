// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Hellschreiber (fldigi's src/feld/feld.cxx), after core/src/hfdig/hfdig_kbd_hell.cpp: characters as columns of 14 pixels
//! (the 7 x 7 Feld font, every pixel twice in height), sent bottom row first, on / off keying of one tone (Feld Hell, Slow
//! Hell, HellX5, HellX9) or a frequency shift (Hell 80, FSK Hell 245 / 105). Nothing is decoded to text: the receiver draws
//! what it hears. The column boundary comes from the blank rows of the font (0, 1, 12, 13 are never inked).

use super::tables::HELL_FONT;
use super::{Engine, EngineOut, FS, KbdConfig, Modulator, TextSrc};
use std::f64::consts::PI;

#[derive(Clone, Copy)]
struct HellP {
    col_rate: f64,
    fsk: bool,
    shift: f64,
}

fn params(v: usize) -> HellP {
    let (col_rate, fsk, shift) = match v {
        0 => (17.5, false, 0.0),
        1 => (2.1875, false, 0.0),
        2 => (35.0, true, 300.0),
        3 => (87.5, false, 0.0),
        4 => (157.5, false, 0.0),
        5 => (17.5, true, 122.5),
        _ => (17.5, true, 55.0),
    };
    HellP {
        col_rate,
        fsk,
        shift,
    }
}

/// Cyrillic and Greek capitals drawn as the Latin letter they look like.
const LOOK: [(u32, u8); 27] = [
    (0x410, b'A'),
    (0x412, b'B'),
    (0x415, b'E'),
    (0x41A, b'K'),
    (0x41C, b'M'),
    (0x41D, b'H'),
    (0x41E, b'O'),
    (0x420, b'P'),
    (0x421, b'C'),
    (0x422, b'T'),
    (0x425, b'X'),
    (0x423, b'Y'),
    (0x391, b'A'),
    (0x392, b'B'),
    (0x395, b'E'),
    (0x396, b'Z'),
    (0x397, b'H'),
    (0x399, b'I'),
    (0x39A, b'K'),
    (0x39C, b'M'),
    (0x39D, b'N'),
    (0x39F, b'O'),
    (0x3A1, b'P'),
    (0x3A4, b'T'),
    (0x3A5, b'Y'),
    (0x3A7, b'X'),
    (0x406, b'I'),
];
/// ... or as five rows of five pixels.
const DRAW: [(u32, [u8; 5]); 29] = [
    (0x411, [31, 16, 30, 17, 30]),
    (0x413, [31, 16, 16, 16, 16]),
    (0x414, [14, 10, 10, 31, 17]),
    (0x416, [21, 14, 4, 14, 21]),
    (0x417, [30, 1, 14, 1, 30]),
    (0x418, [17, 19, 21, 25, 17]),
    (0x41B, [15, 9, 9, 9, 25]),
    (0x41F, [31, 17, 17, 17, 17]),
    (0x424, [4, 14, 21, 14, 4]),
    (0x426, [18, 18, 18, 31, 1]),
    (0x427, [17, 17, 15, 1, 1]),
    (0x428, [21, 21, 21, 21, 31]),
    (0x429, [21, 21, 21, 31, 1]),
    (0x42A, [24, 8, 14, 9, 14]),
    (0x42B, [17, 17, 25, 21, 25]),
    (0x42C, [16, 16, 30, 17, 30]),
    (0x42D, [30, 1, 15, 1, 30]),
    (0x42E, [18, 21, 29, 21, 18]),
    (0x42F, [15, 17, 15, 5, 9]),
    (0x393, [31, 16, 16, 16, 16]),
    (0x394, [4, 10, 10, 17, 31]),
    (0x398, [14, 17, 31, 17, 14]),
    (0x39B, [4, 10, 10, 17, 17]),
    (0x39E, [31, 0, 14, 0, 31]),
    (0x3A0, [31, 17, 17, 17, 17]),
    (0x3A3, [31, 16, 8, 16, 31]),
    (0x3A6, [4, 14, 21, 14, 4]),
    (0x3A8, [21, 21, 14, 4, 4]),
    (0x3A9, [14, 17, 17, 10, 27]),
];

/// The 14 rows of a code point: ASCII as the Feld font, Latin-1 letters with an accent on top, Cyrillic and Greek capitals;
/// anything else '?'. False when there was no glyph.
pub fn hell_glyph(cp: u32, out: &mut [u16; 14]) -> bool {
    const BASE: &[u8] = b"AAAAAAACEEEEIIIIDNOOOOO*OUUUUYTsaaaaaaaceeeeiiiidnooooo/ouuuuyty";
    const ACC: &[u8] = b"gactdr--gacdgacd-tgactd--gacda--gactdr--gacdgacd-tgactd--gacda-d";
    let mut base: u32;
    let mut acc = b'-';
    let mut ok = true;
    if (0xC0..=0xFF).contains(&cp) {
        base = BASE[(cp - 0xC0) as usize] as u32;
        acc = ACC[(cp - 0xC0) as usize];
        base = match base as u8 {
            b's' => b'B' as u32,
            b'T' | b't' => b'P' as u32,
            b'*' => b'x' as u32,
            _ => base,
        };
        if cp == 0xFE {
            base = b'p' as u32;
        }
    } else if cp == 0xA0 || cp == 9 {
        base = b' ' as u32;
    } else if (0x20..=0x7E).contains(&cp) {
        base = cp;
    } else {
        let mut u = cp;
        if (0x430..=0x44F).contains(&u) {
            u -= 0x20;
        } else if u == 0x451 || u == 0x401 {
            u = 0x415;
            acc = b'd';
        } else if u == 0x419 || u == 0x439 {
            u = 0x418;
            acc = b'r';
        } else if (0x3B1..=0x3C9).contains(&u) && u != 0x3C2 {
            u -= 0x20;
        } else if u == 0x3C2 {
            u = 0x3A3;
        } else if (0x3AC..=0x3CE).contains(&u) {
            u = 0;
        }
        base = b'?' as u32;
        ok = false;
        if let Some(l) = LOOK.iter().find(|l| l.0 == u) {
            base = l.1 as u32;
            ok = true;
        }
        if !ok && let Some(d) = DRAW.iter().find(|d| d.0 == u) {
            *out = [0; 14];
            for i in 0..5 {
                out[2 + 2 * i] = (d.1[i] as u16) << 11;
                out[3 + 2 * i] = (d.1[i] as u16) << 11;
            }
            let m = match acc {
                b'd' => 0x5000,
                b'r' => 0x6000,
                _ => 0,
            };
            out[0] |= m;
            out[1] |= m;
            return true;
        }
    }
    let idx = (base.clamp(0x20, 0x7E) - 0x20) as usize;
    *out = HELL_FONT[idx];
    let m: u16 = match acc {
        b'g' => 0x4000,
        b'a' => 0x2000,
        b'c' | b'd' => 0x5000,
        b't' => 0x6800,
        b'r' => 0x6000,
        _ => 0,
    };
    out[0] |= m;
    out[1] |= m;
    ok
}

/// The bits of column `col` of a glyph (bit k: pixel k in the order sent, bottom row first), None when it has ended.
fn font_column(g: &[u16; 14], col: usize) -> Option<u32> {
    if col > 15 {
        return None;
    }
    let ord = g.iter().fold(0u32, |a, &v| a | v as u32);
    let mask = 1u32 << (15 - col);
    let mut bits = 0;
    for k in 0..14 {
        if g[13 - k] as u32 & mask != 0 {
            bits |= 1 << k;
        }
    }
    let test = (1u32 << (15 - col)) - 1;
    if bits == 0 && ord & test == 0 {
        return None;
    }
    Some(bits)
}

pub struct HellMod {
    p: HellP,
    centre: f64,
    pix_rate: f64,
    ph: f64,
    cnt: f64,
    prev: u8,
    pix: std::collections::VecDeque<u8>,
}

impl HellMod {
    pub fn new(c: &KbdConfig, centre: f64) -> Self {
        let p = params(c.variant.min(6));
        let mut m = HellMod {
            p,
            centre,
            pix_rate: 14.0 * p.col_rate,
            ph: 0.0,
            cnt: 0.0,
            prev: 0,
            pix: Default::default(),
        };
        for _ in 0..3 {
            m.pend_char(b'.' as u32);
        }
        m
    }
    fn null_column(&mut self) {
        self.pix.extend([0u8; 14]);
    }
    fn pend_char(&mut self, c: u32) {
        self.null_column();
        if c == b' ' as u32 {
            for _ in 0..3 {
                self.null_column();
            }
        } else {
            let mut g = [0u16; 14];
            hell_glyph(c, &mut g);
            let mut col = 0;
            while let Some(bits) = font_column(&g, col) {
                for i in 0..14 {
                    self.pix.push_back(((bits >> i) & 1) as u8);
                }
                col += 1;
            }
        }
        self.null_column();
    }
    fn send_pixel(&mut self, cur: u8, next: u8, out: &mut Vec<f32>) {
        let step = self.pix_rate / FS;
        let mut tone = self.centre;
        if self.p.fsk {
            tone += if cur != 0 { -1.0 } else { 1.0 } * self.p.shift / 2.0;
        }
        let mut len = 0usize;
        let mut c = self.cnt;
        loop {
            len += 1;
            c += step;
            if c >= 1.0 {
                break;
            }
        }
        let shaped = !self.p.fsk && self.p.col_rate <= 50.0 && cur == 1;
        let ramp = len.min(32);
        for n in 0..len {
            let mut amp = if self.p.fsk { 1.0 } else { cur as f64 };
            if shaped {
                if self.prev == 0 && n < ramp {
                    amp = amp.min(0.5 * (1.0 - (PI * (n + 1) as f64 / (ramp + 1) as f64).cos()));
                }
                if next == 0 && len - 1 - n < ramp {
                    amp = amp.min(0.5 * (1.0 - (PI * (len - n) as f64 / (ramp + 1) as f64).cos()));
                }
            }
            out.push((amp * self.ph.sin()) as f32);
            self.ph += 2.0 * PI * tone / FS;
            if self.ph > 2.0 * PI {
                self.ph -= 2.0 * PI;
            }
        }
        self.cnt += len as f64 * step - 1.0;
        self.prev = cur;
    }
}

impl Modulator for HellMod {
    fn next(&mut self, out: &mut Vec<f32>, src: &mut TextSrc) {
        if self.pix.is_empty() {
            let mut c = src.next_char();
            if c >= 0x80 {
                let n = if c >= 0xF0 {
                    3
                } else if c >= 0xE0 {
                    2
                } else if c >= 0xC0 {
                    1
                } else {
                    0
                };
                let mut cp = match n {
                    3 => c & 7,
                    2 => c & 15,
                    _ => c & 31,
                };
                for _ in 0..n {
                    cp = (cp << 6) | (src.next_char() & 63);
                }
                c = if n > 0 { cp } else { b'?' as u32 };
            }
            if c == 13 || c == 10 {
                c = b' ' as u32;
            }
            self.pend_char(c);
        }
        for _ in 0..14 {
            let Some(cur) = self.pix.pop_front() else {
                break;
            };
            let next = self.pix.front().copied().unwrap_or(0);
            self.send_pixel(cur, next, out);
        }
    }
}

const TAPS: usize = 129;

pub struct HellEngine {
    p: HellP,
    st: EngineOut,
    pix_rate: f64,
    filt_bw: f64,
    centre: f64,
    h: [f64; TAPS],
    hr: [f64; TAPS],
    hi: [f64; TAPS],
    ph: f64,
    cnt: f64,
    acc: f64,
    pr: f64,
    pi: f64,
    fsm: f64,
    peak: f64,
    p_tot: f64,
    p_filt: f64,
    prof: [f64; 14],
    alpha: f64,
    lock_ratio: f64,
    warm: f64,
    noise_frac: f64,
    hp: usize,
    acc_n: usize,
    start: usize,
    blank_start: usize,
    count: u64,
    col: Vec<u8>,
    pend: Vec<u8>,
}

mod engine;
