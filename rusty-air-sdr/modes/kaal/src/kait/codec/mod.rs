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

mod passes;
mod range;
#[cfg(test)]
mod tests;
mod wavelet;

use passes::*;
use range::*;
use wavelet::*;
