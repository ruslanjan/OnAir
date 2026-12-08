// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A lossless JPEG 2000 codestream writer for the test signals (port of `j2k::encodeLossless` in core/src/image/j2k.cpp, written
//! from ISO 15444-1): one tile, one component, reversible 5/3 with `levels` decomposition levels, 64 x 64 code-blocks, one
//! layer, LRCP. The MQ coder (Annex C), the bit-plane coding passes (Annex D), tag trees and packet headers (Annex B).

const QE: [(u16, u8, u8, u8); 47] = [
    (0x5601, 1, 1, 1),
    (0x3401, 2, 6, 0),
    (0x1801, 3, 9, 0),
    (0x0AC1, 4, 12, 0),
    (0x0521, 5, 29, 0),
    (0x0221, 38, 33, 0),
    (0x5601, 7, 6, 1),
    (0x5401, 8, 14, 0),
    (0x4801, 9, 14, 0),
    (0x3801, 10, 14, 0),
    (0x3001, 11, 17, 0),
    (0x2401, 12, 18, 0),
    (0x1C01, 13, 20, 0),
    (0x1601, 29, 21, 0),
    (0x5601, 15, 14, 1),
    (0x5401, 16, 14, 0),
    (0x5101, 17, 15, 0),
    (0x4801, 18, 16, 0),
    (0x3801, 19, 17, 0),
    (0x3401, 20, 18, 0),
    (0x3001, 21, 19, 0),
    (0x2801, 22, 19, 0),
    (0x2401, 23, 20, 0),
    (0x2201, 24, 21, 0),
    (0x1C01, 25, 22, 0),
    (0x1801, 26, 23, 0),
    (0x1601, 27, 24, 0),
    (0x1401, 28, 25, 0),
    (0x1201, 29, 26, 0),
    (0x1101, 30, 27, 0),
    (0x0AC1, 31, 28, 0),
    (0x09C1, 32, 29, 0),
    (0x08A1, 33, 30, 0),
    (0x0521, 34, 31, 0),
    (0x0441, 35, 32, 0),
    (0x02A1, 36, 33, 0),
    (0x0221, 37, 34, 0),
    (0x0141, 38, 35, 0),
    (0x0111, 39, 36, 0),
    (0x0085, 40, 37, 0),
    (0x0049, 41, 38, 0),
    (0x0025, 42, 39, 0),
    (0x0015, 43, 40, 0),
    (0x0009, 44, 41, 0),
    (0x0005, 45, 42, 0),
    (0x0001, 45, 43, 0),
    (0x5601, 46, 46, 0),
];

struct MqEnc {
    out: Vec<u8>,
    bp: usize,
    a: u32,
    c: u32,
    ct: i32,
    st: [u8; 19],
    mps: [u8; 19],
}

impl MqEnc {
    fn new() -> Self {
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
    fn put(&mut self, v: u8) {
        self.bp += 1;
        if self.bp >= self.out.len() {
            self.out.resize(self.bp + 1, 0);
        }
        self.out[self.bp] = v;
    }
    fn byteout(&mut self) {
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
    fn renorm(&mut self) {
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
    fn code(&mut self, cx: usize, d: u8) -> u8 {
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
    fn flush(mut self) -> Vec<u8> {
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

#[derive(Default)]
struct BitWriter {
    out: Vec<u8>,
    cur: u32,
    nbits: u32,
    limit: u32,
}

impl BitWriter {
    fn new() -> Self {
        BitWriter {
            limit: 8,
            ..Default::default()
        }
    }
    fn bit(&mut self, b: u32) {
        self.cur = (self.cur << 1) | (b & 1);
        self.nbits += 1;
        if self.nbits == self.limit {
            self.out.push(self.cur as u8);
            self.limit = if self.cur == 0xFF { 7 } else { 8 };
            self.cur = 0;
            self.nbits = 0;
        }
    }
    fn bits(&mut self, v: u32, n: u32) {
        for i in (0..n).rev() {
            self.bit((v >> i) & 1);
        }
    }
    fn flush(&mut self) {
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

#[derive(Clone)]
struct TagNode {
    value: i32,
    low: i32,
    parent: i32,
    known: bool,
}

struct TagEnc {
    n: Vec<TagNode>,
}

impl TagEnc {
    fn new(w: usize, h: usize) -> Self {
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
    fn set_value(&mut self, leaf: usize, v: i32) {
        let mut i = leaf as i32;
        while i >= 0 && self.n[i as usize].value > v {
            self.n[i as usize].value = v;
            i = self.n[i as usize].parent;
        }
    }
    fn encode(&mut self, bw: &mut BitWriter, leaf: usize, threshold: i32) {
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

/// The bit-plane coder (encoder side): flags bit0 significant, bit1 negative, bit2 refined, bit3 visited.
struct T1<'a> {
    mq: MqEnc,
    src: &'a [i32],
    w: usize,
    h: usize,
    s: usize,
    fl: Vec<u8>,
    orient: u8,
}

impl T1<'_> {
    fn at(&self, x: usize, y: usize) -> usize {
        (y + 1) * self.s + x + 1
    }
    fn nb(&self, x: usize, y: usize) -> (u32, u32, u32) {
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
    fn zc(&self, hh: u32, vv: u32, dd: u32) -> usize {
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
    fn bit_at(&self, x: usize, y: usize, bp: u32) -> u8 {
        ((self.src[y * self.w + x].unsigned_abs() >> bp) & 1) as u8
    }
    fn set_sig(&mut self, x: usize, y: usize) {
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
    fn sig_prop(&mut self, bp: u32) {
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
    fn mag_ref(&mut self, bp: u32) {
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
    fn cleanup(&mut self, bp: u32) {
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

fn fwd53(a: &mut [f32]) {
    let n = a.len() as i64;
    if n <= 1 {
        return;
    }
    let at = |a: &[f32], i: i64| -> f32 {
        let i = if i < 0 { -i } else { i };
        let i = if i >= n { 2 * (n - 1) - i } else { i };
        a[i as usize]
    };
    let mut i = 1;
    while i < n {
        let v = ((at(a, i - 1) + at(a, i + 1)) / 2.0).floor();
        a[i as usize] -= v;
        i += 2;
    }
    let mut i = 0;
    while i < n {
        let v = ((at(a, i - 1) + at(a, i + 1) + 2.0) / 4.0).floor();
        a[i as usize] += v;
        i += 2;
    }
}

struct Sb {
    orient: u8,
    w: usize,
    h: usize,
    v: Vec<i32>,
}

/// A lossless codestream of `pix` (`w` x `h`, `prec` bits); empty when the arguments are out of range.
pub fn encode_lossless(pix: &[u16], w: usize, h: usize, prec: u32, levels: usize) -> Vec<u8> {
    if w == 0 || h == 0 || pix.len() < w * h || !(1..=16).contains(&prec) || levels > 8 {
        return Vec::new();
    }
    let nl = levels;
    let shift = 1i32 << (prec - 1);
    let mut img: Vec<f32> = pix[..w * h]
        .iter()
        .map(|&p| (p as i32 - shift) as f32)
        .collect();
    let mut res: Vec<Vec<Sb>> = (0..=nl).map(|_| Vec::new()).collect();
    let (mut cw, mut ch) = (w, h);
    let mut col = vec![0f32; w.max(h)];
    for l in 0..nl {
        for x in 0..cw {
            for y in 0..ch {
                col[y] = img[y * w + x];
            }
            fwd53(&mut col[..ch]);
            for y in 0..ch {
                img[y * w + x] = col[y];
            }
        }
        for y in 0..ch {
            fwd53(&mut img[y * w..y * w + cw]);
        }
        let (lw, lh, hw, hh) = (cw.div_ceil(2), ch.div_ceil(2), cw / 2, ch / 2);
        let mut tmp = vec![0f32; cw * ch];
        for y in 0..ch {
            for x in 0..cw {
                tmp[y * cw + x] = img[y * w + x];
            }
        }
        let dims = [(hw, lh), (lw, hh), (hw, hh)];
        let mut bands: Vec<Sb> = dims
            .iter()
            .enumerate()
            .map(|(b, &(bw, bh))| Sb {
                orient: b as u8 + 1,
                w: bw,
                h: bh,
                v: vec![0; bw * bh],
            })
            .collect();
        for y in 0..ch {
            for x in 0..cw {
                let v = tmp[y * cw + x] as i32;
                let (xo, yo) = (x & 1 == 1, y & 1 == 1);
                if !xo && !yo {
                    img[(y / 2) * w + x / 2] = v as f32;
                } else {
                    let b = if xo && !yo {
                        0
                    } else if !xo && yo {
                        1
                    } else {
                        2
                    };
                    let bw = bands[b].w;
                    bands[b].v[(y / 2) * bw + x / 2] = v;
                }
            }
        }
        res[nl - l] = bands;
        cw = lw;
        ch = lh;
    }
    let mut ll = Sb {
        orient: 0,
        w: cw,
        h: ch,
        v: vec![0; cw * ch],
    };
    for y in 0..ch {
        for x in 0..cw {
            ll.v[y * cw + x] = img[y * w + x] as i32;
        }
    }
    res[0] = vec![ll];
    let guard = 2u32;
    let exp_of = |o: u8| {
        prec + if o == 0 {
            0
        } else if o == 3 {
            2
        } else {
            1
        }
    };
    let mut body = Vec::new();
    for bands in &res {
        let mut bw = BitWriter::new();
        let mut data = Vec::new();
        bw.bit(1);
        for sb in bands {
            let mb = guard + exp_of(sb.orient) - 1;
            let (ncw, nch) = (sb.w.div_ceil(64), sb.h.div_ceil(64));
            if ncw == 0 || nch == 0 {
                continue;
            }
            let mut inc = TagEnc::new(ncw, nch);
            let mut zb = TagEnc::new(ncw, nch);
            let mut blks: Vec<(u32, Vec<u8>)> = Vec::new();
            for by in 0..nch {
                for bx in 0..ncw {
                    let (x0, y0) = (bx * 64, by * 64);
                    let (x1, y1) = (sb.w.min(x0 + 64), sb.h.min(y0 + 64));
                    let (bw2, bh) = (x1 - x0, y1 - y0);
                    let mut blk = vec![0i32; bw2 * bh];
                    let mut mx = 0u32;
                    for y in 0..bh {
                        for x in 0..bw2 {
                            let v = sb.v[(y0 + y) * sb.w + x0 + x];
                            blk[y * bw2 + x] = v;
                            mx = mx.max(v.unsigned_abs());
                        }
                    }
                    let nbps = 32 - mx.leading_zeros();
                    if nbps > mb {
                        return Vec::new();
                    }
                    let k = by * ncw + bx;
                    if nbps == 0 {
                        inc.set_value(k, 1);
                        blks.push((0, Vec::new()));
                        continue;
                    }
                    inc.set_value(k, 0);
                    zb.set_value(k, (mb - nbps) as i32);
                    let mut t1 = T1 {
                        mq: MqEnc::new(),
                        src: &blk,
                        w: bw2,
                        h: bh,
                        s: bw2 + 2,
                        fl: vec![0; (bw2 + 2) * (bh + 2)],
                        orient: sb.orient,
                    };
                    t1.cleanup(nbps - 1);
                    for bp in (0..nbps - 1).rev() {
                        t1.sig_prop(bp);
                        t1.mag_ref(bp);
                        t1.cleanup(bp);
                    }
                    blks.push((3 * nbps - 2, t1.mq.flush()));
                }
            }
            for (k, (np, bytes)) in blks.iter().enumerate() {
                inc.encode(&mut bw, k, 1);
                let np = *np;
                if np == 0 {
                    continue;
                }
                zb.encode(&mut bw, k, 999);
                if np == 1 {
                    bw.bit(0);
                } else if np == 2 {
                    bw.bits(2, 2);
                } else if np <= 5 {
                    bw.bits(3, 2);
                    bw.bits(np - 3, 2);
                } else if np <= 36 {
                    bw.bits(15, 4);
                    bw.bits(np - 6, 5);
                } else {
                    bw.bits(0x1FF, 9);
                    bw.bits(np - 37, 7);
                }
                let mut lg = 0;
                while (2 << lg) <= np {
                    lg += 1;
                }
                let need = 32 - (bytes.len() as u32).leading_zeros();
                let mut lblock = 3;
                while lblock + lg < need {
                    bw.bit(1);
                    lblock += 1;
                }
                bw.bit(0);
                bw.bits(bytes.len() as u32, lblock + lg);
                data.extend_from_slice(bytes);
            }
        }
        bw.flush();
        body.extend_from_slice(&bw.out);
        body.extend_from_slice(&data);
    }
    let mut out = Vec::new();
    let p16 = |v: &mut Vec<u8>, x: u32| v.extend_from_slice(&(x as u16).to_be_bytes());
    let p32 = |v: &mut Vec<u8>, x: u32| v.extend_from_slice(&x.to_be_bytes());
    p16(&mut out, 0xFF4F);
    p16(&mut out, 0xFF51);
    p16(&mut out, 41);
    p16(&mut out, 0);
    for v in [w as u32, h as u32, 0, 0, w as u32, h as u32, 0, 0] {
        p32(&mut out, v);
    }
    p16(&mut out, 1);
    out.extend_from_slice(&[(prec - 1) as u8, 1, 1]);
    p16(&mut out, 0xFF52);
    p16(&mut out, 12);
    out.extend_from_slice(&[0, 0]);
    p16(&mut out, 1);
    out.extend_from_slice(&[0, nl as u8, 4, 4, 0, 1]);
    p16(&mut out, 0xFF5C);
    p16(&mut out, 3 + 3 * nl as u32 + 1);
    out.push((guard << 5) as u8);
    for bands in &res {
        for sb in bands {
            out.push((exp_of(sb.orient) << 3) as u8);
        }
    }
    p16(&mut out, 0xFF90);
    p16(&mut out, 10);
    p16(&mut out, 0);
    p32(&mut out, (12 + 2 + body.len()) as u32);
    out.extend_from_slice(&[0, 1]);
    p16(&mut out, 0xFF93);
    out.extend_from_slice(&body);
    p16(&mut out, 0xFFD9);
    out
}
