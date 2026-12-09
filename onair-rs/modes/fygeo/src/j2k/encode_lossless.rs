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

impl TagEnc {
    pub(super) fn new(w: usize, h: usize) -> Self {
        let (mut lw, mut lh) = (vec![w], vec![h]);
        while *lw.last().unwrap_or(&1) > 1 || *lh.last().unwrap_or(&1) > 1 {
            let (a, b) = (lw[lw.len() - 1], lh[lh.len() - 1]);
            lw.push(a.div_ceil(2));
            lh.push(b.div_ceil(2));
        }
        let mut off = vec![0; lw.len()];
        let mut tot = 0;
        for i in 0..lw.len() {
            off[i] = tot;
            tot += lw[i] * lh[i];
        }
        let mut n = vec![
            TagNode {
                value: i32::MAX,
                low: 0,
                parent: None,
                known: false
            };
            tot
        ];
        for l in 0..lw.len().saturating_sub(1) {
            for y in 0..lh[l] {
                for x in 0..lw[l] {
                    n[off[l] + y * lw[l] + x].parent =
                        Some(off[l + 1] + (y / 2) * lw[l + 1] + x / 2);
                }
            }
        }
        TagEnc { n }
    }
    pub(super) fn set_value(&mut self, leaf: usize, v: i32) {
        let mut i = Some(leaf);
        while let Some(k) = i {
            if self.n[k].value <= v {
                break;
            }
            self.n[k].value = v;
            i = self.n[k].parent;
        }
    }
    pub(super) fn encode(&mut self, bw: &mut BitWriter, leaf: usize, threshold: i32) {
        let mut stk = Vec::new();
        let mut i = Some(leaf);
        while let Some(k) = i {
            stk.push(k);
            i = self.n[k].parent;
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

/// Forward 5/3 lifting of a row starting at coordinate 0 (results stay interleaved).
pub(super) fn fwd53(a: &mut [f32]) {
    let n = a.len();
    if n <= 1 {
        return;
    }
    let at = |a: &[f32], i: isize| -> f32 {
        let mut i = i.unsigned_abs();
        if i >= n {
            i = 2 * (n - 1) - i;
        }
        a[i]
    };
    for i in (1..n).step_by(2) {
        a[i] -= ((at(a, i as isize - 1) + at(a, i as isize + 1)) / 2.0).floor();
    }
    for i in (0..n).step_by(2) {
        a[i] += ((at(a, i as isize - 1) + at(a, i as isize + 1) + 2.0) / 4.0).floor();
    }
}

/// A lossless codestream of one component (`w` x `h`, `prec` bits, `levels` decomposition levels).
/// Empty when the arguments are out of range.
pub fn encode_lossless(pix: &[u16], w: usize, h: usize, prec: u32, levels: usize) -> Vec<u8> {
    if w == 0
        || h == 0
        || w > 1 << 15
        || h > 1 << 15
        || pix.len() < w * h
        || !(1..=16).contains(&prec)
        || levels > 8
    {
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
            tmp[y * cw..(y + 1) * cw].copy_from_slice(&img[y * w..y * w + cw]);
        }
        let dims = [(hw, lh), (lw, hh), (hw, hh)];
        let mut bands: Vec<Sb> = (0..3)
            .map(|b| Sb {
                orient: b as u8 + 1,
                w: dims[b].0,
                h: dims[b].1,
                v: vec![0; dims[b].0 * dims[b].1],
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
            let mut blks: Vec<(u32, Vec<u8>)> = Vec::with_capacity(ncw * nch);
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
                match np {
                    1 => bw.bit(0),
                    2 => bw.bits(2, 2),
                    3..=5 => {
                        bw.bits(3, 2);
                        bw.bits(np - 3, 2);
                    }
                    6..=36 => {
                        bw.bits(15, 4);
                        bw.bits(np - 6, 5);
                    }
                    _ => {
                        bw.bits(0x1FF, 9);
                        bw.bits(np - 37, 7);
                    }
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
    p16(&mut out, 38 + 3);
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
    p16(&mut out, (3 + 3 * nl + 1) as u32);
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
