// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Decoding uses the `hayro-jpeg2000` crate (pure safe Rust, Apache-2.0 OR MIT, built without its SIMD
// feature, so no `unsafe` anywhere). The C++ app decodes GK-2A with its own decoder
// (core/src/image/j2k.cpp) and FY-4 with OpenJPEG; both are replaced by the crate here.
//
// The test encoder is a port of `encodeLossless` in core/src/image/j2k.cpp (written from the standard):
// one tile, one component, reversible 5/3, 64 x 64 code-blocks, one layer, LRCP. The test signals of
// GK-2A and FY-4 send their pictures with it.

use super::*;

/// Offset of the codestream (the SOC and SIZ markers) in `d`, or of a JP2 signature.
pub fn find_codestream(d: &[u8]) -> Option<usize> {
    if d.len() >= 12 && d[4..8] == *b"jP  " {
        return Some(0);
    }
    d.windows(4).position(|w| w == [0xFF, 0x4F, 0xFF, 0x51])
}

/// Decodes component 0 of a JPEG 2000 codestream or JP2 file (searched for in `d`). None when damaged.
pub fn decode(d: &[u8]) -> Option<Picture> {
    let off = find_codestream(d)?;
    let d = &d[off..];
    // the crate is memory safe, but a panic on a damaged stream must not take the receiver with it
    std::panic::catch_unwind(|| decode_inner(d)).ok().flatten()
}

pub(super) fn decode_inner(d: &[u8]) -> Option<Picture> {
    let settings = hayro_jpeg2000::DecodeSettings {
        resolve_palette_indices: false,
        ..Default::default()
    };
    let img = hayro_jpeg2000::Image::new(d, &settings).ok()?;
    let (w, h) = (img.width() as u64, img.height() as u64);
    if w == 0 || h == 0 || w * h > MAX_PIXELS {
        return None;
    }
    let mut ctx = hayro_jpeg2000::DecoderContext::default();
    let dec = img.decode(&mut ctx).ok()?;
    let c = dec.components().first()?;
    let prec = c.bit_depth().clamp(1, 16) as u32;
    let s = c.samples();
    if (s.len() as u64) < w * h {
        return None;
    }
    let mx = ((1u32 << prec) - 1) as f32;
    let pix = s[..(w * h) as usize]
        .iter()
        .map(|&v| {
            if v.is_finite() {
                v.round().clamp(0.0, mx) as u16
            } else {
                0
            }
        })
        .collect();
    Some(Picture {
        width: w as usize,
        height: h as usize,
        precision: prec,
        pix,
    })
}

impl MqEnc {
    pub(super) fn new() -> Self {
        let mut st = [0u8; 19];
        st[0] = 4;
        st[17] = 3;
        st[18] = 46;
        MqEnc {
            out: vec![0],
            bp: 0,
            a: 0x8000,
            c: 0,
            ct: 12,
            st,
            mps: [0; 19],
        }
    }
    pub(super) fn put(&mut self, v: u8) {
        self.bp += 1;
        if self.bp >= self.out.len() {
            self.out.resize(self.bp + 1, 0);
        }
        self.out[self.bp] = v;
    }
    pub(super) fn byteout(&mut self) {
        if self.out[self.bp] == 0xFF {
            self.put((self.c >> 20) as u8);
            self.c &= 0xFFFFF;
            self.ct = 7;
        } else if self.c & 0x800_0000 == 0 {
            self.put((self.c >> 19) as u8);
            self.c &= 0x7FFFF;
            self.ct = 8;
        } else {
            self.out[self.bp] = self.out[self.bp].wrapping_add(1);
            if self.out[self.bp] == 0xFF {
                self.c &= 0x7FF_FFFF;
                self.put((self.c >> 20) as u8);
                self.c &= 0xFFFFF;
                self.ct = 7;
            } else {
                self.put((self.c >> 19) as u8);
                self.c &= 0x7FFFF;
                self.ct = 8;
            }
        }
    }
    pub(super) fn renorm(&mut self) {
        loop {
            self.a <<= 1;
            self.c <<= 1;
            self.ct -= 1;
            if self.ct == 0 {
                self.byteout();
            }
            if self.a & 0x8000 != 0 {
                break;
            }
        }
    }
    pub(super) fn code(&mut self, cx: usize, d: u8) -> u8 {
        let (qe, nmps, nlps, sw) = QE[self.st[cx] as usize];
        let qe = qe as u32;
        if d == self.mps[cx] {
            self.a -= qe;
            if self.a & 0x8000 == 0 {
                if self.a < qe {
                    self.a = qe;
                } else {
                    self.c += qe;
                }
                self.st[cx] = nmps;
                self.renorm();
            } else {
                self.c += qe;
            }
        } else {
            self.a -= qe;
            if self.a < qe {
                self.c += qe;
            } else {
                self.a = qe;
            }
            if sw != 0 {
                self.mps[cx] ^= 1;
            }
            self.st[cx] = nlps;
            self.renorm();
        }
        d
    }
    pub(super) fn flush(mut self) -> Vec<u8> {
        let tempc = self.c + self.a;
        self.c |= 0xFFFF;
        if self.c >= tempc {
            self.c -= 0x8000;
        }
        self.c <<= self.ct;
        self.byteout();
        self.c <<= self.ct;
        self.byteout();
        let end = if self.out[self.bp] == 0xFF {
            self.bp
        } else {
            self.bp + 1
        };
        self.out[1..end.max(1)].to_vec()
    }
}

impl T1<'_> {
    pub(super) fn fi(&self, x: usize, y: usize) -> usize {
        (y + 1) * self.s + x + 1
    }
    pub(super) fn nb(&self, x: usize, y: usize) -> (u32, u32, u32) {
        let i = self.fi(x, y);
        let (s, p) = (self.s, &self.fl);
        let g = |k: usize| (p[k] & 1) as u32;
        let hh = g(i - 1) + g(i + 1);
        let vv = g(i - s) + g(i + s);
        let dd = g(i - s - 1) + g(i - s + 1) + g(i + s - 1) + g(i + s + 1);
        (hh, vv, dd)
    }
    pub(super) fn zc(&self, mut hh: u32, mut vv: u32, dd: u32) -> usize {
        if self.orient == 1 {
            std::mem::swap(&mut hh, &mut vv);
        }
        if self.orient == 3 {
            let hv = hh + vv;
            return match dd {
                3.. => 8,
                2 => {
                    if hv >= 1 {
                        7
                    } else {
                        6
                    }
                }
                1 => match hv {
                    2.. => 5,
                    1 => 4,
                    _ => 3,
                },
                _ => {
                    if hv >= 2 {
                        2
                    } else {
                        hv as usize
                    }
                }
            };
        }
        if hh == 2 {
            8
        } else if hh == 1 {
            if vv >= 1 {
                7
            } else if dd >= 1 {
                6
            } else {
                5
            }
        } else if vv == 2 {
            4
        } else if vv == 1 {
            3
        } else if dd >= 2 {
            2
        } else {
            dd as usize
        }
    }
    pub(super) fn bit_at(&self, x: usize, y: usize, bp: u32) -> u8 {
        ((self.src[y * self.w + x].unsigned_abs() >> bp) & 1) as u8
    }
    pub(super) fn set_sig(&mut self, x: usize, y: usize) {
        let i = self.fi(x, y);
        let s = self.s;
        let contrib = |f: u8| -> i32 {
            if f & 1 != 0 {
                if f & 2 != 0 { -1 } else { 1 }
            } else {
                0
            }
        };
        let p = &self.fl;
        let hc = (contrib(p[i - 1]) + contrib(p[i + 1])).clamp(-1, 1);
        let vc = (contrib(p[i - s]) + contrib(p[i + s])).clamp(-1, 1);
        const TCX: [[usize; 3]; 3] = [[13, 12, 11], [10, 9, 10], [11, 12, 13]];
        let cx = TCX[(hc + 1) as usize][(vc + 1) as usize];
        let xr = (hc < 0 || (hc == 0 && vc < 0)) as u8;
        let neg = (self.src[y * self.w + x] < 0) as u8;
        let neg = self.mq.code(cx, neg ^ xr) ^ xr;
        self.fl[i] |= 1 | if neg != 0 { 2 } else { 0 };
    }
    pub(super) fn sig_prop(&mut self, bp: u32) {
        for y0 in (0..self.h).step_by(4) {
            for x in 0..self.w {
                for y in y0..self.h.min(y0 + 4) {
                    let i = self.fi(x, y);
                    if self.fl[i] & 1 != 0 {
                        continue;
                    }
                    let (hh, vv, dd) = self.nb(x, y);
                    if hh + vv + dd == 0 {
                        continue;
                    }
                    self.fl[i] |= 8;
                    let cx = self.zc(hh, vv, dd);
                    let b = self.bit_at(x, y, bp);
                    if self.mq.code(cx, b) != 0 {
                        self.set_sig(x, y);
                    }
                }
            }
        }
    }
    pub(super) fn mag_ref(&mut self, bp: u32) {
        for y0 in (0..self.h).step_by(4) {
            for x in 0..self.w {
                for y in y0..self.h.min(y0 + 4) {
                    let i = self.fi(x, y);
                    let f = self.fl[i];
                    if f & 1 == 0 || f & 8 != 0 {
                        continue;
                    }
                    let cx = if f & 4 == 0 {
                        let (hh, vv, dd) = self.nb(x, y);
                        if hh + vv + dd > 0 { 15 } else { 14 }
                    } else {
                        16
                    };
                    let b = self.bit_at(x, y, bp);
                    self.mq.code(cx, b);
                    self.fl[i] |= 4;
                }
            }
        }
    }
    pub(super) fn cleanup(&mut self, bp: u32) {
        for y0 in (0..self.h).step_by(4) {
            for x in 0..self.w {
                let mut y = y0;
                let ye = self.h.min(y0 + 4);
                if y0 + 4 <= self.h {
                    let quiet = (0..4).all(|k| {
                        let f = self.fl[self.fi(x, y0 + k)];
                        let (hh, vv, dd) = self.nb(x, y0 + k);
                        f & 9 == 0 && hh + vv + dd == 0
                    });
                    if quiet {
                        let first = (0..4).find(|&k| self.bit_at(x, y0 + k, bp) != 0);
                        if self.mq.code(17, first.is_some() as u8) == 0 {
                            continue;
                        }
                        let r = first.unwrap_or(0);
                        self.mq.code(18, (r >> 1 & 1) as u8);
                        self.mq.code(18, (r & 1) as u8);
                        y = y0 + r;
                        self.set_sig(x, y);
                        y += 1;
                    }
                }
                while y < ye {
                    let i = self.fi(x, y);
                    if self.fl[i] & 9 == 0 {
                        let (hh, vv, dd) = self.nb(x, y);
                        let cx = self.zc(hh, vv, dd);
                        let b = self.bit_at(x, y, bp);
                        if self.mq.code(cx, b) != 0 {
                            self.set_sig(x, y);
                        }
                    }
                    y += 1;
                }
            }
        }
        for f in &mut self.fl {
            *f &= !8;
        }
    }
}

impl BitWriter {
    pub(super) fn new() -> Self {
        BitWriter {
            limit: 8,
            ..Default::default()
        }
    }
    pub(super) fn bit(&mut self, b: u32) {
        self.cur = self.cur << 1 | (b & 1);
        self.nbits += 1;
        if self.nbits == self.limit {
            self.out.push(self.cur as u8);
            self.limit = if self.cur == 0xFF { 7 } else { 8 };
            self.cur = 0;
            self.nbits = 0;
        }
    }
    pub(super) fn bits(&mut self, v: u32, n: u32) {
        for i in (0..n).rev() {
            self.bit(v >> i & 1);
        }
    }
    pub(super) fn flush(&mut self) {
        if self.nbits > 0 {
            self.cur <<= self.limit - self.nbits;
            self.out.push(self.cur as u8);
            self.limit = if self.cur == 0xFF { 7 } else { 8 };
            self.cur = 0;
            self.nbits = 0;
        }
        if self.out.last() == Some(&0xFF) {
            self.out.push(0);
        }
    }
}
