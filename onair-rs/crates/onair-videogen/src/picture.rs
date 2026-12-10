// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Pictures of the generator: a YUV 4:2:0 frame, the test generator's patterns, how a source picture fits into the
//! output picture, scaling, and the conversions between RGBA and YUV (BT.601, limited range).

/// A planar YUV 4:2:0 picture with even width and height.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Yuv {
    pub w: usize,
    pub h: usize,
    pub y: Vec<u8>,
    pub u: Vec<u8>,
    pub v: Vec<u8>,
}

impl Yuv {
    /// A black picture.
    pub fn new(w: usize, h: usize) -> Self {
        let (w, h) = (w & !1, h & !1);
        Yuv {
            w,
            h,
            y: vec![16; w * h],
            u: vec![128; w * h / 4],
            v: vec![128; w * h / 4],
        }
    }

    pub fn black(&mut self) {
        self.y.fill(16);
        self.u.fill(128);
        self.v.fill(128);
    }
}

/// The colour bars: white, yellow, cyan, green, magenta, red, blue, black.
const BAR_Y: [u8; 8] = [235, 210, 170, 145, 106, 81, 41, 16];
const BAR_U: [u8; 8] = [128, 16, 166, 54, 202, 90, 240, 128];
const BAR_V: [u8; 8] = [128, 146, 16, 34, 222, 240, 110, 128];

/// The pattern of the test generator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pattern {
    /// Colour bars, a moving sweep, a chequerboard with a bouncing ball.
    TestCard,
    ColourBars,
    GreyRamp,
}

/// Frame `n` of the test generator at `fps`. The bars and the ramp follow the width; the squares, the ball, the
/// sweep and the second bar follow the height (made for 640 x 360). A white bar grows along the bottom once a second.
pub fn draw_test_card(out: &mut Yuv, n: u32, fps: f64, pattern: Pattern) {
    let (w, h) = (out.w as i64, out.h as i64);
    if w < 2 || h < 2 {
        return;
    }
    let n = (n % (1 << 30)) as i64;
    let t = n as f64 / fps;
    let sc = h as f64 / 360.0;
    let cell = ((40.0 * sc).round() as i64).max(2);
    let scroll = n * ((2.0 * sc).round() as i64).max(1);
    let ramp = pattern == Pattern::GreyRamp;
    let mul = if ramp { 1 } else { 3 };
    let off = if ramp {
        0
    } else {
        n * ((6.0 * sc).round() as i64).max(1)
    }; // the ramp stands still
    let ball_x = (w as f64 * (0.5 + 0.42 * (1.3 * t).sin())) as i64;
    let ball_y = (h as f64 * (0.62 + 0.17 * (2.9 * t).sin())) as i64;
    let outer = (46.0 * sc).round() as i64;
    let inner = (14.0 * sc).round() as i64;
    for row in 0..h {
        // 0 bars, 1 ramp or sweep, 2 chequerboard with the ball
        let band = if pattern == Pattern::ColourBars
            || (pattern == Pattern::TestCard && (row as f64) < h as f64 * 0.38)
        {
            0
        } else if ramp || (row as f64) < h as f64 * 0.44 {
            1
        } else {
            2
        };
        let chroma = row & 1 == 0;
        for col in 0..w {
            let (mut y, mut u, mut v) = (52u8, 128u8, 128u8);
            match band {
                0 => {
                    let i = (col * 8 / w) as usize;
                    (y, u, v) = (BAR_Y[i], BAR_U[i], BAR_V[i]);
                }
                1 => y = (16 + ((col * mul + off) % w) * 219 / w) as u8,
                _ => {
                    let (ex, ey) = (col - ball_x, row - ball_y);
                    let d2 = ex * ex + ey * ey;
                    if d2 < inner * inner {
                        y = 235;
                    } else if d2 < outer * outer {
                        (y, u, v) = (210, 90, 170);
                    } else if ((col + scroll) / cell + row / cell) & 1 != 0 {
                        (y, u, v) = (70, 134, 122);
                    }
                }
            }
            out.y[(row * w + col) as usize] = y;
            if chroma && col & 1 == 0 {
                let i = ((row / 2) * (w / 2) + col / 2) as usize;
                out.u[i] = u;
                out.v[i] = v;
            }
        }
    }
    // along the bottom, full once a second
    let per_sec = (fps.round() as i64).max(1);
    let margin = ((20.0 * sc).round() as i64).max(1);
    let len = ((n % per_sec) * (w - 2 * margin) / per_sec).max(0);
    let (r0, r1) = (
        h - (22.0 * sc).round() as i64,
        h - (12.0 * sc).round() as i64,
    );
    for row in r0.max(0)..r1.min(h) {
        let a = (row * w + margin) as usize;
        out.y[a..a + len as usize].fill(235);
    }
}

/// What happens when the source has another shape than the output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fit {
    Stretch,
    Letterbox,
    Crop,
}

/// Where the source picture goes in the output picture (even numbers): the part of the source to use (s*) and where
/// it lands (d*).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FitPlan {
    pub sx: i32,
    pub sy: i32,
    pub sw: i32,
    pub sh: i32,
    pub dx: i32,
    pub dy: i32,
    pub dw: i32,
    pub dh: i32,
}

pub fn fit_plan(src_w: i32, src_h: i32, dst_w: i32, dst_h: i32, f: Fit) -> FitPlan {
    let (sw, sh, dw, dh) = (src_w & !1, src_h & !1, dst_w & !1, dst_h & !1);
    let mut p = FitPlan {
        sw,
        sh,
        dw,
        dh,
        ..Default::default()
    };
    if sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0 || f == Fit::Stretch {
        return p;
    }
    let (sa, da) = (sw as f64 / sh as f64, dw as f64 / dh as f64);
    let even = |v: f64| (v.round() as i32) & !1;
    if f == Fit::Letterbox {
        if sa > da {
            p.dh = dh.min(even(dw as f64 / sa));
            p.dy = ((dh - p.dh) / 2) & !1;
        } else {
            p.dw = dw.min(even(dh as f64 * sa));
            p.dx = ((dw - p.dw) / 2) & !1;
        }
    } else if sa > da {
        p.sw = sw.min(even(sh as f64 * da));
        p.sx = ((sw - p.sw) / 2) & !1;
    } else {
        p.sh = sh.min(even(sw as f64 / da));
        p.sy = ((sh - p.sh) / 2) & !1;
    }
    p
}

/// A part of an RGBA picture (`sw` pixels wide; the part starts at `sx`, `sy` and is `pw` x `ph`) scaled to
/// `dw` x `dh`: the mean of the source pixels under each output pixel, or the nearest pixels when enlarged.
#[allow(clippy::too_many_arguments)]
pub fn scale_rgba(
    src: &[u8],
    sw: usize,
    sx: usize,
    sy: usize,
    pw: usize,
    ph: usize,
    dw: usize,
    dh: usize,
) -> Vec<u8> {
    let mut out = vec![0u8; dw * dh * 4];
    if pw == 0 || ph == 0 || dw == 0 || dh == 0 {
        return out;
    }
    for j in 0..dh {
        let y0 = sy + j * ph / dh;
        let y1 = (sy + ((j + 1) * ph).div_ceil(dh)).max(y0 + 1).min(sy + ph);
        for i in 0..dw {
            let x0 = sx + i * pw / dw;
            let x1 = (sx + ((i + 1) * pw).div_ceil(dw)).max(x0 + 1).min(sx + pw);
            // alpha weighted mean, so a transparent edge does not darken the picture
            let (mut r, mut g, mut b, mut a) = (0u64, 0u64, 0u64, 0u64);
            for y in y0..y1 {
                for x in x0..x1 {
                    let p = &src[(y * sw + x) * 4..(y * sw + x) * 4 + 4];
                    let pa = p[3] as u64;
                    r += p[0] as u64 * pa;
                    g += p[1] as u64 * pa;
                    b += p[2] as u64 * pa;
                    a += pa;
                }
            }
            let n = ((y1 - y0) * (x1 - x0)) as u64;
            let o = &mut out[(j * dw + i) * 4..(j * dw + i) * 4 + 4];
            if let (Some(r), Some(g), Some(b)) =
                (r.checked_div(a), g.checked_div(a), b.checked_div(a))
            {
                o.copy_from_slice(&[r as u8, g as u8, b as u8, (a / n) as u8]);
            }
        }
    }
    out
}

/// One RGB pixel as Y, U, V.
#[inline]
pub fn rgb_to_yuv(r: i32, g: i32, b: i32) -> (i32, i32, i32) {
    (
        ((66 * r + 129 * g + 25 * b + 128) >> 8) + 16,
        ((-38 * r - 74 * g + 112 * b + 128) >> 8) + 128,
        ((112 * r - 94 * g - 18 * b + 128) >> 8) + 128,
    )
}

/// Lays an RGBA picture (`w` x `h`, straight alpha) over a YUV frame with its top-left corner at `dx`, `dy`.
pub fn blend_rgba(rgba: &[u8], w: usize, h: usize, out: &mut Yuv, dx: usize, dy: usize) {
    let (dx, dy) = (dx & !1, dy & !1);
    for j in (0..h).step_by(2) {
        for i in (0..w).step_by(2) {
            let (mut asum, mut uacc, mut vacc) = (0i32, 0i32, 0i32);
            for dj in 0..2 {
                for di in 0..2 {
                    let (x, y) = (i + di, j + dj);
                    if x >= w || y >= h || dx + x >= out.w || dy + y >= out.h {
                        continue;
                    }
                    let p = &rgba[(y * w + x) * 4..(y * w + x) * 4 + 4];
                    let a = p[3] as i32;
                    if a == 0 {
                        continue;
                    }
                    let (yy, uu, vv) = rgb_to_yuv(p[0] as i32, p[1] as i32, p[2] as i32);
                    let py = &mut out.y[(dy + y) * out.w + dx + x];
                    *py = ((*py as i32 * (255 - a) + yy * a + 127) / 255) as u8;
                    asum += a;
                    uacc += a * uu;
                    vacc += a * vv;
                }
            }
            if asum == 0 || dx + i >= out.w || dy + j >= out.h {
                continue;
            }
            let a = asum / 4; // mean coverage of the 2x2 block
            let c = ((dy + j) / 2) * (out.w / 2) + (dx + i) / 2;
            out.u[c] = ((out.u[c] as i32 * (255 - a) + (uacc / asum) * a + 127) / 255) as u8;
            out.v[c] = ((out.v[c] as i32 * (255 - a) + (vacc / asum) * a + 127) / 255) as u8;
        }
    }
}

/// A source picture (RGBA, `sw` x `sh`) fitted into `out`, black around it.
pub fn fit_rgba(src: &[u8], sw: usize, sh: usize, out: &mut Yuv, fit: Fit) {
    out.black();
    let p = fit_plan(sw as i32, sh as i32, out.w as i32, out.h as i32, fit);
    if p.sw < 2 || p.sh < 2 || p.dw < 2 || p.dh < 2 || src.len() < sw * sh * 4 {
        return;
    }
    let scaled = scale_rgba(
        src,
        sw,
        p.sx as usize,
        p.sy as usize,
        p.sw as usize,
        p.sh as usize,
        p.dw as usize,
        p.dh as usize,
    );
    blend_rgba(
        &scaled,
        p.dw as usize,
        p.dh as usize,
        out,
        p.dx as usize,
        p.dy as usize,
    );
}

/// The frame as RGBA at no more than `max_w` pixels wide (for the preview): (width, height, pixels).
pub fn to_rgba(f: &Yuv, max_w: usize) -> (usize, usize, Vec<u8>) {
    let step = f.w.div_ceil(max_w.max(1)).max(1);
    let (w, h) = (f.w / step, f.h / step);
    let mut out = vec![255u8; w * h * 4];
    for j in 0..h {
        for i in 0..w {
            let (x, y) = (i * step, j * step);
            let c = 298 * (f.y[y * f.w + x] as i32 - 16);
            let ci = (y / 2) * (f.w / 2) + x / 2;
            let (d, e) = (f.u[ci] as i32 - 128, f.v[ci] as i32 - 128);
            let o = &mut out[(j * w + i) * 4..(j * w + i) * 4 + 3];
            o[0] = ((c + 409 * e + 128) >> 8).clamp(0, 255) as u8;
            o[1] = ((c - 100 * d - 208 * e + 128) >> 8).clamp(0, 255) as u8;
            o[2] = ((c + 516 * d + 128) >> 8).clamp(0, 255) as u8;
        }
    }
    (w, h, out)
}
