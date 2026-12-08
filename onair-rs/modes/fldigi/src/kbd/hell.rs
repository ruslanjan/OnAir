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
    let mut base = cp;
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
        if !ok {
            if let Some(d) = DRAW.iter().find(|d| d.0 == u) {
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
            let mut c = src.next();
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
                    cp = (cp << 6) | (src.next() & 63);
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

impl HellEngine {
    pub fn new(c: &KbdConfig) -> Self {
        let p = params(c.variant.min(6));
        let pix_rate = 14.0 * p.col_rate;
        let mut filt_bw = if p.fsk {
            5.0 * (4.0 * p.shift / 5.0).round()
        } else {
            5.0 * (1.2 * pix_rate / 5.0).round()
        };
        if !p.fsk {
            filt_bw = filt_bw.max(2.0 * pix_rate * 0.6);
        }
        let mut e = HellEngine {
            p,
            st: EngineOut::default(),
            pix_rate,
            filt_bw,
            centre: c.centre_hz,
            h: [0.0; TAPS],
            hr: [0.0; TAPS],
            hi: [0.0; TAPS],
            ph: 0.0,
            cnt: 0.0,
            acc: 0.0,
            pr: 1.0,
            pi: 0.0,
            fsm: 0.0,
            peak: 1e-9,
            p_tot: 0.0,
            p_filt: 0.0,
            prof: [0.0; 14],
            alpha: 1e-4,
            lock_ratio: 1.5,
            warm: 0.0,
            noise_frac: 0.01,
            hp: 0,
            acc_n: 0,
            start: 0,
            blank_start: 12,
            count: 0,
            col: Vec::new(),
            pend: Vec::new(),
        };
        e.build();
        e
    }

    fn build(&mut self) {
        let tau = (150.0 / self.filt_bw).clamp(0.5, 8.0);
        self.alpha = 1.0 / (tau * FS);
        let fc = self.filt_bw / 2.0 / FS;
        let mut sum = 0.0;
        for k in 0..TAPS {
            let m = k as f64 - (TAPS - 1) as f64 / 2.0;
            let a = 2.0 * PI * fc * m;
            let w = 0.54 + 0.46 * (2.0 * PI * m / (TAPS - 1) as f64).cos();
            self.h[k] = (if a.abs() < 1e-9 { 1.0 } else { a.sin() / a }) * w;
            sum += self.h[k];
        }
        self.h.iter_mut().for_each(|v| *v /= sum);
        self.noise_frac = self.h.iter().map(|v| v * v).sum();
        self.lock_ratio = 1.0 + 6.0 / (self.noise_frac * FS * tau).sqrt();
        self.hr = [0.0; TAPS];
        self.hi = [0.0; TAPS];
        self.hp = 0;
        self.ph = 0.0;
        self.cnt = 0.0;
        self.acc = 0.0;
        self.acc_n = 0;
        self.pr = 1.0;
        self.pi = 0.0;
        self.fsm = 0.0;
        self.peak = 1e-9;
        self.p_tot = 0.0;
        self.p_filt = 0.0;
        self.warm = 0.0;
        self.count = 0;
        // the column starts two phases after the blank window (the C++ began with 2 against a window at 12, which is 0:
        // a signal whose columns fell where the start guess put them was drawn with its rows rotated by two)
        self.blank_start = 12;
        self.start = 0;
        self.col.clear();
        self.pend.clear();
        self.prof = [0.0; 14];
        self.st.locked = false;
        self.st.snr_db = 0.0;
    }

    fn pixel(&mut self, v: f64) {
        let ink = if self.p.fsk {
            v
        } else {
            self.peak = v.max(self.peak * (1.0 - 0.02 / 14.0));
            (v / self.peak).clamp(0.0, 1.0)
        };
        let ink = if ink.is_finite() { ink } else { 0.0 };
        let ratio = if self.p_tot > 1e-12 {
            (self.p_filt / self.p_tot) / self.noise_frac
        } else {
            0.0
        };
        self.st.locked = ratio > self.lock_ratio && self.warm > 3.0 / self.alpha;
        self.st.snr_db = (10.0 * ratio.max(1.0).log10()) as f32;
        let m = (self.count % 14) as usize;
        self.count += 1;
        self.prof[m] += (ink - self.prof[m]) * 0.02;
        if self.count % 14 == 0 {
            self.realign();
        }
        self.col.push((ink * 255.0).round() as u8);
        if (self.count % 14) as usize == self.start {
            if self.col.len() == 14 {
                let mut c14 = [0u8; 14];
                for (r, c) in c14.iter_mut().enumerate() {
                    *c = self.col[self.col.len() - 1 - r];
                }
                if self.st.locked {
                    if !self.pend.is_empty() {
                        let p = std::mem::take(&mut self.pend);
                        self.st.hell.extend_from_slice(&p);
                    }
                    self.st.hell.extend_from_slice(&c14);
                } else {
                    self.pend.extend_from_slice(&c14);
                    let keep = 14 * (self.p.col_rate * 3.2 / (self.alpha * FS) + 2.0) as usize;
                    if self.pend.len() > keep {
                        let d = self.pend.len() - keep;
                        self.pend.drain(..d);
                    }
                }
            }
            self.col.clear();
        }
        if self.col.len() > 28 {
            self.col.clear();
        }
    }

    fn realign(&mut self) {
        let (mut bw, mut bs) = (0, 1e9);
        for w in 0..14 {
            let s: f64 = (0..4).map(|k| self.prof[(w + k) % 14]).sum();
            if s < bs {
                bs = s;
                bw = w;
            }
        }
        let cur: f64 = (0..4).map(|k| self.prof[(self.blank_start + k) % 14]).sum();
        if bs < cur * 0.7 - 1e-6 {
            self.blank_start = bw;
            self.start = (bw + 2) % 14;
            self.col.clear();
        }
    }
}

impl Engine for HellEngine {
    fn feed(&mut self, x: &[f32]) {
        for &xv in x {
            let xv = if xv.is_finite() {
                xv.clamp(-1e3, 1e3) as f64
            } else {
                0.0
            };
            let (c, s) = (self.ph.cos(), self.ph.sin());
            self.ph -= 2.0 * PI * self.centre / FS;
            if self.ph < -2.0 * PI {
                self.ph += 2.0 * PI;
            }
            let (zr, zi) = (xv * c, xv * s);
            self.p_tot += (xv * xv - self.p_tot) * self.alpha;
            self.hr[self.hp] = zr;
            self.hi[self.hp] = zi;
            let (mut ar, mut ai) = (0.0, 0.0);
            for k in 0..TAPS {
                let j = (self.hp + TAPS - k) % TAPS;
                ar += self.h[k] * self.hr[j];
                ai += self.h[k] * self.hi[j];
            }
            self.hp = (self.hp + 1) % TAPS;
            let env = ar.hypot(ai);
            self.p_filt += (env * env - self.p_filt) * self.alpha;
            self.warm += 1.0;
            let v = if self.p.fsk {
                let dr = ar * self.pr + ai * self.pi;
                let di = ai * self.pr - ar * self.pi;
                self.pr = ar;
                self.pi = ai;
                let f = di.atan2(dr) * FS / (2.0 * PI);
                self.fsm += (f - self.fsm) * 0.25;
                (0.5 - self.fsm / self.p.shift).clamp(0.0, 1.0) * if env > 1e-9 { 1.0 } else { 0.0 }
            } else {
                env
            };
            self.acc += v;
            self.acc_n += 1;
            self.cnt += self.pix_rate / FS;
            if self.cnt >= 1.0 {
                self.cnt -= 1.0;
                let a = self.acc / self.acc_n.max(1) as f64;
                self.acc = 0.0;
                self.acc_n = 0;
                self.pixel(a);
            }
        }
    }
    fn reset(&mut self) {
        self.build();
    }
    fn set_centre(&mut self, hz: f64) {
        self.centre = hz;
        self.build();
    }
    fn bandwidth(&self) -> f64 {
        if self.p.fsk {
            self.p.shift * 1.5
        } else {
            self.filt_bw
        }
    }
    fn st(&mut self) -> &mut EngineOut {
        &mut self.st
    }
    fn st_ref(&self) -> &EngineOut {
        &self.st
    }
}
