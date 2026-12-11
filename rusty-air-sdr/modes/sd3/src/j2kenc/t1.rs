// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A lossless JPEG 2000 codestream writer for the test signals (port of `j2k::encodeLossless` in core/src/image/j2k.cpp, written
// from ISO 15444-1): one tile, one component, reversible 5/3 with `levels` decomposition levels, 64 x 64 code-blocks, one
// layer, LRCP. The MQ coder (Annex C), the bit-plane coding passes (Annex D), tag trees and packet headers (Annex B).

use super::*;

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

impl BitWriter {
    pub(super) fn new() -> Self {
        BitWriter {
            limit: 8,
            ..Default::default()
        }
    }
    pub(super) fn bit(&mut self, b: u32) {
        self.cur = (self.cur << 1) | (b & 1);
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
            self.bit((v >> i) & 1);
        }
    }
    pub(super) fn flush(&mut self) {
        if self.nbits > 0 {
            self.cur <<= self.limit - self.nbits;
            self.out.push(self.cur as u8);
            self.cur = 0;
            self.nbits = 0;
        }
        if self.out.last() == Some(&0xFF) {
            self.out.push(0);
        }
    }
}

impl TagEnc {
    pub(super) fn new(w: usize, h: usize) -> Self {
        let (mut lw, mut lh) = (vec![w], vec![h]);
        while *lw.last().unwrap() > 1 || *lh.last().unwrap() > 1 {
            lw.push(lw.last().unwrap().div_ceil(2));
            lh.push(lh.last().unwrap().div_ceil(2));
        }
        let mut off = vec![0usize; lw.len()];
        let mut tot = 0;
        for i in 0..lw.len() {
            off[i] = tot;
            tot += lw[i] * lh[i];
        }
        let mut n = vec![
            TagNode {
                value: i32::MAX,
                low: 0,
                parent: -1,
                known: false
            };
            tot
        ];
        for l in 0..lw.len() - 1 {
            for y in 0..lh[l] {
                for x in 0..lw[l] {
                    n[off[l] + y * lw[l] + x].parent =
                        (off[l + 1] + (y / 2) * lw[l + 1] + x / 2) as i32;
                }
            }
        }
        TagEnc { n }
    }
    pub(super) fn set_value(&mut self, leaf: usize, v: i32) {
        let mut i = leaf as i32;
        while i >= 0 && self.n[i as usize].value > v {
            self.n[i as usize].value = v;
            i = self.n[i as usize].parent;
        }
    }
    pub(super) fn encode(&mut self, bw: &mut BitWriter, leaf: usize, threshold: i32) {
        let mut stk = Vec::new();
        let mut i = leaf as i32;
        while i >= 0 && stk.len() < 32 {
            stk.push(i as usize);
            i = self.n[i as usize].parent;
        }
        let mut low = 0;
        while let Some(k) = stk.pop() {
            let nd = &mut self.n[k];
            if low > nd.low {
                nd.low = low;
            } else {
                low = nd.low;
            }
            while low < threshold {
                if low >= nd.value {
                    if !nd.known {
                        bw.bit(1);
                        nd.known = true;
                    }
                    break;
                }
                bw.bit(0);
                low += 1;
            }
            nd.low = low;
        }
    }
}

impl T1<'_> {
    pub(super) fn at(&self, x: usize, y: usize) -> usize {
        (y + 1) * self.s + x + 1
    }
    pub(super) fn nb(&self, x: usize, y: usize) -> (u32, u32, u32) {
        let p = self.at(x, y);
        let s = self.s;
        let f = &self.fl;
        let hh = (f[p - 1] & 1) as u32 + (f[p + 1] & 1) as u32;
        let vv = (f[p - s] & 1) as u32 + (f[p + s] & 1) as u32;
        let dd = (f[p - s - 1] & 1) as u32
            + (f[p - s + 1] & 1) as u32
            + (f[p + s - 1] & 1) as u32
            + (f[p + s + 1] & 1) as u32;
        (hh, vv, dd)
    }
    pub(super) fn zc(&self, hh: u32, vv: u32, dd: u32) -> usize {
        let (hh, vv) = if self.orient == 1 { (vv, hh) } else { (hh, vv) };
        if self.orient == 3 {
            let hv = hh + vv;
            return match dd {
                d if d >= 3 => 8,
                2 => {
                    if hv >= 1 {
                        7
                    } else {
                        6
                    }
                }
                1 => {
                    if hv >= 2 {
                        5
                    } else if hv == 1 {
                        4
                    } else {
                        3
                    }
                }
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
        let p = self.at(x, y);
        let s = self.s;
        let contrib = |f: u8| -> i32 {
            if f & 1 != 0 {
                if f & 2 != 0 { -1 } else { 1 }
            } else {
                0
            }
        };
        let hc = (contrib(self.fl[p - 1]) + contrib(self.fl[p + 1])).clamp(-1, 1);
        let vc = (contrib(self.fl[p - s]) + contrib(self.fl[p + s])).clamp(-1, 1);
        const TCX: [[usize; 3]; 3] = [[13, 12, 11], [10, 9, 10], [11, 12, 13]];
        let cx = TCX[(hc + 1) as usize][(vc + 1) as usize];
        let xr = (hc < 0 || (hc == 0 && vc < 0)) as u8;
        let neg = (self.src[y * self.w + x] < 0) as u8;
        self.mq.code(cx, neg ^ xr);
        self.fl[p] |= 1 | if neg != 0 { 2 } else { 0 };
    }
    pub(super) fn sig_prop(&mut self, bp: u32) {
        for y0 in (0..self.h).step_by(4) {
            for x in 0..self.w {
                for y in y0..self.h.min(y0 + 4) {
                    let p = self.at(x, y);
                    if self.fl[p] & 1 != 0 {
                        continue;
                    }
                    let (hh, vv, dd) = self.nb(x, y);
                    if hh + vv + dd == 0 {
                        continue;
                    }
                    self.fl[p] |= 8;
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
                    let p = self.at(x, y);
                    let f = self.fl[p];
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
                    self.fl[p] |= 4;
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
                    let mut quiet = true;
                    for k in 0..4 {
                        let f = self.fl[self.at(x, y0 + k)];
                        let (hh, vv, dd) = self.nb(x, y0 + k);
                        if f & 9 != 0 || hh + vv + dd != 0 {
                            quiet = false;
                            break;
                        }
                    }
                    if quiet {
                        let first = (0..4).find(|&k| self.bit_at(x, y0 + k, bp) != 0);
                        if self.mq.code(17, first.is_some() as u8) == 0 {
                            continue;
                        }
                        let r = first.unwrap_or(0);
                        self.mq.code(18, (r >> 1) as u8 & 1);
                        self.mq.code(18, r as u8 & 1);
                        y = y0 + r;
                        self.set_sig(x, y);
                        y += 1;
                    }
                }
                while y < ye {
                    let p = self.at(x, y);
                    if self.fl[p] & 9 == 0 {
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
