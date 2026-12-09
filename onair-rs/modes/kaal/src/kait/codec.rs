// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAIT picture codec, ported from `core/src/kait/kait_codec.cpp`: BT.601 YCbCr 4:2:0, a CDF 9/7 lifting wavelet, embedded bitplane coding
//! with a binary range coder and neighbourhood contexts. Any prefix of a stream decodes to a picture; more bytes give a better one. The same pass
//! code runs in the encoder and the decoder, so they cannot drift apart.

use crate::kris::XorShift64;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Image {
    pub w: usize,
    pub h: usize,
    /// w * h * 3, interleaved RGB.
    pub rgb: Vec<u8>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StreamInfo {
    pub w: usize,
    pub h: usize,
    pub levels: usize,
    pub top_plane: i32,
    pub decisions: u32,
}

#[derive(Clone, Debug, Default)]
pub struct Encoded {
    pub info: StreamInfo,
    pub bytes: Vec<u8>,
}

/// Largest picture the decoder accepts (the header allows 8191 x 8191; this bounds the memory).
pub const MAX_PIXELS: usize = 4096 * 2304;

// ---------------------------------------------------------------- range coder
#[derive(Clone, Copy)]
struct Prob {
    a: u16,
    b: u16,
}

impl Default for Prob {
    fn default() -> Self {
        Prob { a: 16384, b: 16384 }
    }
}

impl Prob {
    fn p(&self) -> u32 {
        ((u32::from(self.a) + u32::from(self.b)) >> 1).clamp(48, 32720)
    }
    fn upd(&mut self, bit: u32) {
        if bit != 0 {
            self.a -= self.a >> 4;
            self.b -= self.b >> 7;
        } else {
            self.a += (32768 - self.a) >> 4;
            self.b += (32768 - self.b) >> 7;
        }
    }
}

trait Coder {
    const DEC: bool;
    fn code(&mut self, pr: &mut Prob, bit: u32) -> u32;
    fn stopped(&self) -> bool;
}

struct Enc {
    low: u64,
    range: u32,
    cache: u8,
    cache_size: u64,
    out: Vec<u8>,
    max_bytes: usize,
    stopped: bool,
    decisions: u32,
}

impl Enc {
    fn new(max_bytes: usize) -> Self {
        Enc {
            low: 0,
            range: 0xFFFF_FFFF,
            cache: 0,
            cache_size: 1,
            out: Vec::new(),
            max_bytes,
            stopped: false,
            decisions: 0,
        }
    }
    fn shift_low(&mut self) {
        if (self.low as u32) < 0xFF00_0000 || (self.low >> 32) != 0 {
            let carry = (self.low >> 32) as u8;
            let mut temp = self.cache;
            loop {
                self.out.push(temp.wrapping_add(carry));
                temp = 0xFF;
                self.cache_size -= 1;
                if self.cache_size == 0 {
                    break;
                }
            }
            self.cache = ((self.low >> 24) & 0xFF) as u8;
        }
        self.cache_size += 1;
        self.low = (self.low & 0x00FF_FFFF) << 8;
    }
    fn finish(mut self) -> Vec<u8> {
        for _ in 0..5 {
            self.shift_low();
        }
        let mut r: Vec<u8> = self.out.get(1..).unwrap_or(&[]).to_vec();
        while r.last() == Some(&0) {
            r.pop();
        }
        r.truncate(self.max_bytes);
        r
    }
}

impl Coder for Enc {
    const DEC: bool = false;
    fn code(&mut self, pr: &mut Prob, bit: u32) -> u32 {
        if self.stopped {
            return bit;
        }
        if self.out.len() as u64 + self.cache_size + 8 > self.max_bytes as u64 + 1 {
            self.stopped = true;
            return bit;
        }
        let bound = (self.range >> 15) * pr.p();
        if bit == 0 {
            self.range = bound;
        } else {
            self.low += u64::from(bound);
            self.range -= bound;
        }
        pr.upd(bit);
        while self.range < (1 << 24) {
            self.range <<= 8;
            self.shift_low();
        }
        self.decisions += 1;
        bit
    }
    fn stopped(&self) -> bool {
        self.stopped
    }
}

struct Dec<'a> {
    d: &'a [u8],
    pos: usize,
    range: u32,
    cd: u32,
    stopped: bool,
    decisions: u32,
    limit: u32,
}

impl<'a> Dec<'a> {
    fn new(d: &'a [u8], limit: u32) -> Self {
        let mut s = Dec {
            d,
            pos: 0,
            range: 0xFFFF_FFFF,
            cd: 0,
            stopped: false,
            decisions: 0,
            limit,
        };
        for _ in 0..4 {
            s.cd = (s.cd << 8) | s.next();
        }
        s
    }
    fn next(&mut self) -> u32 {
        self.pos += 1;
        self.d.get(self.pos - 1).map_or(0, |&v| u32::from(v))
    }
}

impl Coder for Dec<'_> {
    const DEC: bool = true;
    fn code(&mut self, pr: &mut Prob, _bit: u32) -> u32 {
        if self.stopped {
            return 0;
        }
        if self.decisions >= self.limit {
            self.stopped = true;
            return 0;
        }
        while self.range < (1 << 24) {
            self.range <<= 8;
            self.cd = (self.cd << 8) | self.next();
        }
        if self.pos > self.d.len() {
            self.stopped = true;
            return 0;
        }
        let bound = (self.range >> 15) * pr.p();
        let bit = if self.cd < bound {
            self.range = bound;
            0
        } else {
            self.cd -= bound;
            self.range -= bound;
            1
        };
        pr.upd(bit);
        self.decisions += 1;
        bit
    }
    fn stopped(&self) -> bool {
        self.stopped
    }
}

// ---------------------------------------------------------------- wavelet
const ALPHA: f32 = -1.586_134_3;
const BETA: f32 = -0.052_980_118;
const GAMMA: f32 = 0.882_911_1;
const DELTA: f32 = 0.443_506_87;
const K: f32 = 1.230_174_1;
const LOW_SCALE: f32 = std::f32::consts::SQRT_2 / K;
const HIGH_SCALE: f32 = K / std::f32::consts::SQRT_2;

fn refl(i: isize, n: usize) -> usize {
    let n = n as isize;
    (if i < 0 {
        -i
    } else if i >= n {
        2 * (n - 1) - i
    } else {
        i
    })
    .clamp(0, n - 1) as usize
}

fn lift_step(x: &mut [f32], start: usize, c: f32) {
    let n = x.len();
    let mut i = start;
    while i < n {
        let v = c * (x[refl(i as isize - 1, n)] + x[refl(i as isize + 1, n)]);
        x[i] += v;
        i += 2;
    }
}

fn lift_fwd(x: &mut [f32]) {
    lift_step(x, 1, ALPHA);
    lift_step(x, 0, BETA);
    lift_step(x, 1, GAMMA);
    lift_step(x, 0, DELTA);
    for (i, v) in x.iter_mut().enumerate() {
        *v *= if i & 1 == 0 { LOW_SCALE } else { HIGH_SCALE };
    }
}

fn lift_inv(x: &mut [f32]) {
    for (i, v) in x.iter_mut().enumerate() {
        *v /= if i & 1 == 0 { LOW_SCALE } else { HIGH_SCALE };
    }
    lift_step(x, 0, -DELTA);
    lift_step(x, 1, -GAMMA);
    lift_step(x, 0, -BETA);
    lift_step(x, 1, -ALPHA);
}

fn line_fwd(p: &mut [f32], off: usize, n: usize, stride: usize, tmp: &mut Vec<f32>) {
    if n < 2 {
        return;
    }
    tmp.clear();
    tmp.extend((0..n).map(|i| p[off + i * stride]));
    lift_fwd(tmp);
    let nl = n.div_ceil(2);
    for (i, &v) in tmp.iter().enumerate() {
        p[off + (i >> 1) * stride + if i & 1 == 1 { nl * stride } else { 0 }] = v;
    }
}

fn line_inv(p: &mut [f32], off: usize, n: usize, stride: usize, tmp: &mut Vec<f32>) {
    if n < 2 {
        return;
    }
    let nl = n.div_ceil(2);
    tmp.clear();
    tmp.extend(
        (0..n).map(|i| p[off + (i >> 1) * stride + if i & 1 == 1 { nl * stride } else { 0 }]),
    );
    lift_inv(tmp);
    for (i, &v) in tmp.iter().enumerate() {
        p[off + i * stride] = v;
    }
}

fn dwt_fwd(pl: &mut [f32], w: usize, h: usize, levels: usize) {
    let mut tmp = Vec::new();
    let (mut cw, mut ch) = (w, h);
    for _ in 0..levels {
        for y in 0..ch {
            line_fwd(pl, y * w, cw, 1, &mut tmp);
        }
        for x in 0..cw {
            line_fwd(pl, x, ch, w, &mut tmp);
        }
        cw = cw.div_ceil(2);
        ch = ch.div_ceil(2);
    }
}

fn dwt_inv(pl: &mut [f32], w: usize, h: usize, levels: usize) {
    let mut tmp = Vec::new();
    let mut cws = vec![w];
    let mut chs = vec![h];
    for _ in 0..levels {
        cws.push(cws[cws.len() - 1].div_ceil(2));
        chs.push(chs[chs.len() - 1].div_ceil(2));
    }
    for l in (0..levels).rev() {
        let (cw, ch) = (cws[l], chs[l]);
        for x in 0..cw {
            line_inv(pl, x, ch, w, &mut tmp);
        }
        for y in 0..ch {
            line_inv(pl, y * w, cw, 1, &mut tmp);
        }
    }
}

// ---------------------------------------------------------------- bands
#[derive(Default)]
struct Band {
    comp: usize,
    orient: usize,
    level: usize,
    rank: usize,
    ox: usize,
    oy: usize,
    bw: usize,
    bh: usize,
    parent: Option<usize>,
    q: Vec<i32>,
    neg: Vec<u8>,
    sv: Vec<u8>,
    sp: Vec<i8>,
    lp: Vec<i8>,
}

struct Layout {
    w: [usize; 3],
    h: [usize; 3],
    lv: [usize; 3],
    bands: Vec<Band>,
}

fn make_layout(w: usize, h: usize, l: usize) -> Layout {
    let (cwf, chf) = (w.div_ceil(2), h.div_ceil(2));
    let mut ly = Layout {
        w: [w, cwf, cwf],
        h: [h, chf, chf],
        lv: [l, l.saturating_sub(1), l.saturating_sub(1)],
        bands: Vec::new(),
    };
    let mut cw: Vec<Vec<usize>> = vec![Vec::new(); 3];
    let mut ch: Vec<Vec<usize>> = vec![Vec::new(); 3];
    for c in 0..3 {
        cw[c].push(ly.w[c]);
        ch[c].push(ly.h[c]);
        for _ in 0..ly.lv[c] {
            let (a, b) = (
                cw[c][cw[c].len() - 1].div_ceil(2),
                ch[c][ch[c].len() - 1].div_ceil(2),
            );
            cw[c].push(a);
            ch[c].push(b);
        }
    }
    let add = |bands: &mut Vec<Band>, comp, orient, level, rank, ox, oy, bw, bh| {
        bands.push(Band {
            comp,
            orient,
            level,
            rank,
            ox,
            oy,
            bw,
            bh,
            ..Band::default()
        });
        bands.len() - 1
    };
    for c in 0..3 {
        let lv = ly.lv[c];
        add(&mut ly.bands, c, 0, lv, l, 0, 0, cw[c][lv], ch[c][lv]);
    }
    let mut idx = vec![vec![None; l + 2]; 3];
    for r in (1..=l).rev() {
        for c in 0..3 {
            let lvl = if c == 0 { r } else { r - 1 };
            if lvl < 1 || lvl > ly.lv[c] {
                continue;
            }
            let (pw, ph) = (cw[c][lvl - 1], ch[c][lvl - 1]);
            let (lw, lh) = (cw[c][lvl], ch[c][lvl]);
            let (hw, hh) = (pw - lw, ph - lh);
            idx[c][lvl] = Some(add(&mut ly.bands, c, 1, lvl, r, lw, 0, hw, lh));
            add(&mut ly.bands, c, 2, lvl, r, 0, lh, lw, hh);
            add(&mut ly.bands, c, 3, lvl, r, lw, lh, hw, hh);
        }
    }
    let lv = ly.lv;
    for b in ly.bands.iter_mut() {
        if b.orient == 0 || b.level >= lv[b.comp] {
            continue;
        }
        if let Some(base) = idx[b.comp][b.level + 1] {
            b.parent = Some(base + (b.orient - 1));
        }
    }
    for b in ly.bands.iter_mut() {
        let n = b.bw * b.bh;
        b.q = vec![0; n];
        b.neg = vec![0; n];
        b.sv = vec![0; (b.bw + 2) * (b.bh + 2)];
        b.sp = vec![-1; n];
        b.lp = vec![-1; n];
    }
    ly
}

// ---------------------------------------------------------------- the passes
struct Passes {
    sig_p: [[[[Prob; 2]; 6]; 2]; 4],
    grp_p: [[[Prob; 4]; 2]; 4],
    ref_p: [Prob; 3],
    sgn_p: [Prob; 9],
}

fn nb_count(sv: &[u8], pi: usize, w: usize) -> usize {
    [
        pi - 1,
        pi + 1,
        pi - w,
        pi + w,
        pi - w - 1,
        pi - w + 1,
        pi + w - 1,
        pi + w + 1,
    ]
    .iter()
    .filter(|&&i| sv[i] != 0)
    .count()
}

impl Passes {
    fn new() -> Self {
        Passes {
            sig_p: [[[[Prob::default(); 2]; 6]; 2]; 4],
            grp_p: [[[Prob::default(); 4]; 2]; 4],
            ref_p: [Prob::default(); 3],
            sgn_p: [Prob::default(); 9],
        }
    }

    fn sig_pass<C: Coder>(&mut self, rc: &mut C, ly: &mut Layout, p: i32) -> bool {
        let t = 1i32 << p;
        for bi in 0..ly.bands.len() {
            let (bw, bh) = (ly.bands[bi].bw, ly.bands[bi].bh);
            if bw == 0 || bh == 0 {
                continue;
            }
            // the parent's significance map, copied out (it is never written in this band's loop)
            let par = ly.bands[bi].parent.and_then(|pi| {
                let pb = &ly.bands[pi];
                (pb.bw > 0 && pb.bh > 0).then(|| (pb.bw, pb.bh, pb.sv.clone()))
            });
            let b = &mut ly.bands[bi];
            let w = bw + 2;
            let lc = usize::from(b.rank >= 3);
            for y in 0..bh {
                let mut x0 = 0;
                while x0 < bw {
                    let len = 8.min(bw - x0);
                    let mut quiet = true;
                    'q: for dy in 0..3 {
                        let row = (y + dy) * w;
                        for xx in x0..x0 + len + 2 {
                            if b.sv[row + xx] != 0 {
                                quiet = false;
                                break 'q;
                            }
                        }
                    }
                    if quiet {
                        let mut pc = 0;
                        if let Some((pbw, pbh, psv)) = &par {
                            let pw = pbw + 2;
                            let py = (y >> 1).min(pbh - 1);
                            for px in (x0 >> 1)..=((x0 + len - 1) >> 1) {
                                let pxc = px.min(pbw - 1);
                                if psv[(py + 1) * pw + pxc + 1] != 0 {
                                    pc += 1;
                                }
                            }
                        }
                        let mut flag = 0;
                        if !C::DEC && (0..len).any(|xx| b.q[y * bw + x0 + xx] >= t) {
                            flag = 1;
                        }
                        flag = rc.code(&mut self.grp_p[b.orient][lc][pc.min(3)], flag);
                        if rc.stopped() {
                            return false;
                        }
                        if flag == 0 {
                            x0 += 8;
                            continue;
                        }
                    }
                    for xx in x0..x0 + len {
                        let pi = (y + 1) * w + xx + 1;
                        if b.sv[pi] != 0 {
                            continue;
                        }
                        let qi = y * bw + xx;
                        let nb = nb_count(&b.sv, pi, w);
                        let mut ps = 0;
                        if let Some((pbw, pbh, psv)) = &par {
                            let (px, py) = ((xx >> 1).min(pbw - 1), (y >> 1).min(pbh - 1));
                            ps = usize::from(psv[(py + 1) * (pbw + 2) + px + 1] != 0);
                        }
                        let mut bit = if C::DEC { 0 } else { u32::from(b.q[qi] >= t) };
                        bit = rc.code(&mut self.sig_p[b.orient][lc][nb.min(5)][ps], bit);
                        if rc.stopped() {
                            return false;
                        }
                        if bit != 0 {
                            let sctx = 3 * usize::from(b.sv[pi - 1]) + usize::from(b.sv[pi - w]);
                            let mut s = if C::DEC { 0 } else { u32::from(b.neg[qi]) };
                            s = rc.code(&mut self.sgn_p[sctx.min(8)], s);
                            if rc.stopped() {
                                return false;
                            }
                            b.sv[pi] = 1 + s as u8;
                            b.sp[qi] = p as i8;
                            b.lp[qi] = p as i8;
                            if C::DEC {
                                b.q[qi] = t;
                                b.neg[qi] = s as u8;
                            }
                        }
                    }
                    x0 += 8;
                }
            }
        }
        true
    }

    fn ref_pass<C: Coder>(&mut self, rc: &mut C, ly: &mut Layout, p: i32) -> bool {
        for b in ly.bands.iter_mut() {
            if b.bw == 0 || b.bh == 0 {
                continue;
            }
            let w = b.bw + 2;
            for y in 0..b.bh {
                for x in 0..b.bw {
                    let qi = y * b.bw + x;
                    if i32::from(b.sp[qi]) <= p {
                        continue;
                    }
                    let first = i32::from(b.sp[qi]) == p + 1;
                    let ctx = if first {
                        usize::from(nb_count(&b.sv, (y + 1) * w + x + 1, w) > 0)
                    } else {
                        2
                    };
                    let mut bit = if C::DEC {
                        0
                    } else {
                        ((b.q[qi] >> p) & 1) as u32
                    };
                    bit = rc.code(&mut self.ref_p[ctx], bit);
                    if rc.stopped() {
                        return false;
                    }
                    if C::DEC && bit != 0 {
                        b.q[qi] |= 1 << p;
                    }
                    b.lp[qi] = p as i8;
                }
            }
        }
        true
    }
}

// ---------------------------------------------------------------- colour
fn to_planes(img: &Image) -> [Vec<f32>; 3] {
    let (w, h) = (img.w, img.h);
    let (cw, ch) = (w.div_ceil(2), h.div_ceil(2));
    let mut y = vec![0f32; w * h];
    let mut cb = vec![0f32; w * h];
    let mut cr = vec![0f32; w * h];
    for i in 0..w * h {
        let (r, g, b) = (
            f32::from(img.rgb[3 * i]),
            f32::from(img.rgb[3 * i + 1]),
            f32::from(img.rgb[3 * i + 2]),
        );
        y[i] = 0.299 * r + 0.587 * g + 0.114 * b - 128.0;
        cb[i] = -0.168_736 * r - 0.331_264 * g + 0.5 * b;
        cr[i] = 0.5 * r - 0.418_688 * g - 0.081_312 * b;
    }
    let mut pb = vec![0f32; cw * ch];
    let mut pr = vec![0f32; cw * ch];
    for yy in 0..ch {
        for x in 0..cw {
            let (mut sb, mut sr) = (0f32, 0f32);
            for dy in 0..2 {
                for dx in 0..2 {
                    let i = (2 * yy + dy).min(h - 1) * w + (2 * x + dx).min(w - 1);
                    sb += cb[i];
                    sr += cr[i];
                }
            }
            pb[yy * cw + x] = sb * 0.25;
            pr[yy * cw + x] = sr * 0.25;
        }
    }
    [y, pb, pr]
}

fn bilinear(p: &[f32], pw: usize, ph: usize, fx: f32, fy: f32) -> f32 {
    let fx = fx.clamp(0.0, (pw - 1) as f32);
    let fy = fy.clamp(0.0, (ph - 1) as f32);
    let (x0, y0) = (fx as usize, fy as usize);
    let (x1, y1) = ((x0 + 1).min(pw - 1), (y0 + 1).min(ph - 1));
    let (ax, ay) = (fx - x0 as f32, fy - y0 as f32);
    let a = p[y0 * pw + x0] * (1.0 - ax) + p[y0 * pw + x1] * ax;
    let b = p[y1 * pw + x0] * (1.0 - ax) + p[y1 * pw + x1] * ax;
    a * (1.0 - ay) + b * ay
}

fn from_planes(pl: &[Vec<f32>; 3], w: usize, h: usize) -> Image {
    let (cw, ch) = (w.div_ceil(2), h.div_ceil(2));
    let mut rgb = vec![0u8; w * h * 3];
    let px = |v: f32| (v.clamp(0.0, 255.0) + 0.5) as u8;
    for y in 0..h {
        for x in 0..w {
            let yy = pl[0][y * w + x] + 128.0;
            let (fx, fy) = ((x as f32 - 0.5) * 0.5, (y as f32 - 0.5) * 0.5);
            let cb = bilinear(&pl[1], cw, ch, fx, fy);
            let cr = bilinear(&pl[2], cw, ch, fx, fy);
            let o = 3 * (y * w + x);
            rgb[o] = px(yy + 1.402 * cr);
            rgb[o + 1] = px(yy - 0.344_136 * cb - 0.714_136 * cr);
            rgb[o + 2] = px(yy + 1.772 * cb);
        }
    }
    Image { w, h, rgb }
}

fn levels_for(w: usize, h: usize, want: usize) -> usize {
    let mut l = want;
    while l > 1 && (w.min(h) >> l) < 1 {
        l -= 1;
    }
    l.max(1)
}

/// Encodes until `max_bytes` are used or every plane is coded.
pub fn encode_image(img: &Image, max_bytes: usize, levels: usize) -> Encoded {
    let mut out = Encoded {
        info: StreamInfo {
            w: img.w,
            h: img.h,
            levels,
            top_plane: -1,
            decisions: 0,
        },
        bytes: Vec::new(),
    };
    if img.w == 0 || img.h == 0 || img.w * img.h > MAX_PIXELS || img.rgb.len() < img.w * img.h * 3 {
        return out;
    }
    let l = levels_for(img.w, img.h, levels);
    out.info.levels = l;
    let mut pl = to_planes(img);
    let mut ly = make_layout(img.w, img.h, l);
    for (c, p) in pl.iter_mut().enumerate() {
        dwt_fwd(p, ly.w[c], ly.h[c], ly.lv[c]);
    }
    let mut maxq = 0;
    let lw = ly.w;
    for b in ly.bands.iter_mut() {
        let p = &pl[b.comp];
        for y in 0..b.bh {
            for x in 0..b.bw {
                let v = p[(b.oy + y) * lw[b.comp] + b.ox + x];
                let q = v.abs().min(30000.0) as i32;
                b.q[y * b.bw + x] = q;
                b.neg[y * b.bw + x] = u8::from(v < 0.0);
                maxq = maxq.max(q);
            }
        }
    }
    let top = (0..15).filter(|&p| (1 << p) <= maxq).max().unwrap_or(-1);
    out.info.top_plane = top;
    let mut enc = Enc::new(max_bytes);
    let mut ps = Passes::new();
    for p in (0..=top).rev() {
        if !ps.sig_pass(&mut enc, &mut ly, p) || !ps.ref_pass(&mut enc, &mut ly, p) {
            break;
        }
    }
    out.info.decisions = enc.decisions;
    out.bytes = enc.finish();
    out
}

/// Decodes whatever the bytes hold. Empty for an unusable `info`.
pub fn decode_image(bytes: &[u8], info: &StreamInfo) -> Image {
    if info.w == 0
        || info.h == 0
        || info.w * info.h > MAX_PIXELS
        || info.levels < 1
        || info.levels > 8
        || info.top_plane > 14
    {
        return Image::default();
    }
    let mut ly = make_layout(info.w, info.h, info.levels);
    let mut dec = Dec::new(bytes, info.decisions);
    let mut ps = Passes::new();
    for p in (0..=info.top_plane).rev() {
        if !ps.sig_pass(&mut dec, &mut ly, p) || !ps.ref_pass(&mut dec, &mut ly, p) {
            break;
        }
    }
    let mut pl: [Vec<f32>; 3] = std::array::from_fn(|c| vec![0f32; ly.w[c] * ly.h[c]]);
    for b in &ly.bands {
        let p = &mut pl[b.comp];
        for y in 0..b.bh {
            for x in 0..b.bw {
                let qi = y * b.bw + x;
                if b.lp[qi] < 0 {
                    continue;
                }
                let v = b.q[qi] as f32 + 0.42 * (1i32 << b.lp[qi]) as f32;
                p[(b.oy + y) * ly.w[b.comp] + b.ox + x] = if b.neg[qi] != 0 { -v } else { v };
            }
        }
    }
    for (c, p) in pl.iter_mut().enumerate() {
        dwt_inv(p, ly.w[c], ly.h[c], ly.lv[c]);
    }
    from_planes(&pl, info.w, info.h)
}

pub fn psnr_rgb(a: &Image, b: &Image) -> f64 {
    if a.w != b.w || a.h != b.h || a.rgb.len() != b.rgb.len() || a.rgb.is_empty() {
        return 0.0;
    }
    let se: f64 = a
        .rgb
        .iter()
        .zip(&b.rgb)
        .map(|(&x, &y)| (f64::from(x) - f64::from(y)).powi(2))
        .sum();
    if se == 0.0 {
        return 99.0;
    }
    10.0 * (255.0 * 255.0 / (se / a.rgb.len() as f64)).log10()
}

/// The demo picture: gradients, a horizon, text-like strokes, soft discs and a band of noise texture.
pub fn synthetic_picture(w: usize, h: usize) -> Image {
    let mut rgb = vec![0u8; w * h * 3];
    let mut xs = XorShift64::raw(
        0x77u64
            .wrapping_mul(0x9E37_79B9_7F4A_7C15)
            .wrapping_add(0x2545_F491_4F6C_DD1D),
    );
    let mut spare: Option<f64> = None;
    let mut gauss = || {
        if let Some(s) = spare.take() {
            return s;
        }
        let mut u1 = (xs.next() >> 11) as f64 * (1.0 / 9_007_199_254_740_992.0);
        let u2 = (xs.next() >> 11) as f64 * (1.0 / 9_007_199_254_740_992.0);
        if u1 < 1e-300 {
            u1 = 1e-300;
        }
        let r = (-2.0 * u1.ln()).sqrt();
        spare = Some(r * (std::f64::consts::TAU * u2).sin());
        r * (std::f64::consts::TAU * u2).cos()
    };
    let (wf, hf) = (w as f64, h as f64);
    for y in 0..h {
        for x in 0..w {
            let (u, v) = (x as f64 / wf, y as f64 / hf);
            let (mut r, mut g, mut b) = (
                60.0 + 150.0 * u,
                90.0 + 100.0 * (1.0 - v) + 40.0 * (6.0 * u).sin(),
                200.0 - 140.0 * u * v + 30.0 * (9.0 * v).cos(),
            );
            if v > 0.62 {
                r = 40.0 + 60.0 * v;
                g = 110.0 - 40.0 * (v - 0.62) / 0.38 + 15.0 * (40.0 * u + 8.0 * v).sin();
                b = 50.0;
            }
            let (cx, cy, rr) = ([0.25, 0.7, 0.5], [0.3, 0.35, 0.8], [0.12, 0.09, 0.07]);
            for k in 0..3 {
                let (dx, dy) = ((u - cx[k]) * wf, (v - cy[k]) * wf);
                let d = (dx * dx + dy * dy).sqrt() / (rr[k] * wf);
                if d < 1.0 {
                    // 3.14159, not PI: the C++ demo picture uses this value
                    #[allow(clippy::approx_constant)]
                    let s = 0.5 + 0.5 * (3.14159 * d).cos();
                    let col = [
                        [250.0, 230.0, 60.0],
                        [240.0, 60.0, 70.0],
                        [60.0, 200.0, 220.0],
                    ][k];
                    r = r * (1.0 - s) + col[0] * s;
                    g = g * (1.0 - s) + col[1] * s;
                    b = b * (1.0 - s) + col[2] * s;
                }
            }
            let (yf, xf) = (y as f64, x as f64);
            if yf > hf * 0.08 && yf < hf * 0.20 && xf > wf * 0.05 && xf < wf * 0.55 {
                let lx = x as i64 - (wf * 0.05) as i64;
                let ly = y as i64 - (hf * 0.08) as i64;
                let glyph = (lx / 6) % 3 != 2
                    && (ly / 3) % 4 != 3
                    && ((lx / 6) * 7 + (ly / 14) * 13) % 5 < 3;
                (r, g, b) = if glyph {
                    (20.0, 20.0, 30.0)
                } else {
                    (235.0, 235.0, 225.0)
                };
            }
            if yf > hf * 0.85 && yf < hf * 0.95 {
                let n = gauss() * 18.0;
                r += n;
                g += n;
                b += n;
            }
            let o = 3 * (y * w + x);
            rgb[o] = r.clamp(0.0, 255.0) as u8;
            rgb[o + 1] = g.clamp(0.0, 255.0) as u8;
            rgb[o + 2] = b.clamp(0.0, 255.0) as u8;
        }
    }
    Image { w, h, rgb }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn prefixes_decode_and_improve() {
        let img = synthetic_picture(160, 120);
        let full = encode_image(&img, 1 << 20, 5);
        let exact = decode_image(&full.bytes, &full.info);
        assert!(psnr_rgb(&img, &exact) > 30.0, "{}", psnr_rgb(&img, &exact));
        let mut last = 0.0;
        for n in [200, 1000, 4000] {
            let e = encode_image(&img, n, 5);
            assert!(e.bytes.len() <= n);
            let p = psnr_rgb(&img, &decode_image(&e.bytes, &e.info));
            assert!(p > last, "{n}: {p}");
            last = p;
            // a prefix of the long stream gives the same picture class
            let q = psnr_rgb(&img, &decode_image(&full.bytes[..n], &full.info));
            assert!(q > 10.0, "{n}: {q}");
        }
        assert!(
            decode_image(
                &[0xFF; 10],
                &StreamInfo {
                    w: 0,
                    ..StreamInfo::default()
                }
            )
            .rgb
            .is_empty()
        );
    }
}
