// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Parts adapted from museld, GPL-3.0-or-later, Copyright 2024-2026 Staffan Ulfberg
// (non-linearity and gamma constants, de-emphasis taps, luma placement).

//! MUSE signal generator (port of `muse_gen.cpp` and `muse_synth.cpp`):
//! picture -> baseband frame (1125 rows x 480 samples, levels 0..255) -> FM
//! as complex baseband. Own conventions (provisional, not measured on a real
//! signal): luma = 16 + 223 Y', chroma = 128 + 222 Pb/Pr (SMPTE 240M),
//! chroma line-sequential, luma subsampled with the museld placement, no
//! band-limiting prefilter (feed smooth pictures).
//!
//! The C++ engine signal rendered three frames, cut one frame period out of
//! the middle and played it round; the FM phase did not match at the cut
//! (and the period was rounded to whole samples), so every loop had a phase
//! step. Here the frame is interpolated and modulated as a stream: the
//! symbol clock and the FM phase simply run on, with no seam.

use super::{
    CHROMA_COL0, CHROMA_ROW0, CHROMA_W, CTRL_COL0, CTRL_ROW0, Control, FIELD_ROWS, H, LUMA_COL0,
    LUMA_ROW0, LUMA_W, OUT_H, OUT_W, PIXEL_HZ, W, control_encode_rows, control_to_bits,
};
use crate::util::Prng;
use onair_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;
use std::sync::OnceLock;

pub const DE: [f32; 4] = [0.5, 5.0 / 32.0, 1.0 / 16.0, 1.0 / 32.0];
const NL_K: f32 = 964.23;
const NL_H: f32 = 96.65;
const NL_A: f32 = 483.50;
const NL_B: f32 = 883.43;

/// museld non-linearity, receiver side (0..255 scale).
pub fn nl_rx(v: f32) -> f32 {
    let x = (v - 128.0) * 2.0;
    let ell = |x: f32| {
        (NL_B * NL_B * (1.0 - (x - NL_H) * (x - NL_H) / (NL_A * NL_A)))
            .max(0.0)
            .sqrt()
    };
    let y = if x > 512.0 {
        512.0
    } else if x > 224.0 {
        NL_K - ell(x)
    } else if x < -512.0 {
        -512.0
    } else if x < -224.0 {
        -NL_K + ell(-x)
    } else {
        x / 2.0
    };
    y + 128.0
}

/// Transmitter side: receiver-domain value -> transmitted level.
pub fn nl_tx(u: f32) -> f32 {
    let y = u - 128.0;
    let ay = y.abs();
    if ay <= 112.0 {
        return u;
    }
    let q = (NL_K - ay.min(512.0)) / NL_B;
    let x = NL_H + NL_A * (1.0 - q * q).max(0.0).sqrt();
    128.0 + if y < 0.0 { -x } else { x } / 2.0
}

pub fn inv_gamma_y(v: f32) -> f32 {
    let n = (v.clamp(16.0, 239.0) - 16.0) / 223.0;
    ((0.6 * n + 0.4) * n) * 223.0 + 16.0
}

fn fwd_gamma_y(t: f32) -> f32 {
    let x = (t.clamp(16.0, 239.0) - 16.0) / 223.0;
    16.0 + 223.0 * (-0.4 + (0.16 + 2.4 * x).sqrt()) / 1.2
}

pub fn inv_gamma_c(v: f32) -> f32 {
    let (a, b, c) = (-48.0f32 / 11.0, 67.0f32 / 33.0, -1.0f32 / 132.0);
    let s = if v >= 128.0 { 1.0 } else { -1.0 };
    let y = (v - 128.0).abs().min(112.0) / 112.0;
    let x = if y < 5.0 / 72.0 {
        0.6 * y
    } else if y < 47.0 / 33.0 / 8.0 {
        -b / (2.0 * a) - (b * b / (4.0 * a * a) - (c - y) / a).max(0.0).sqrt()
    } else {
        33.0 / 31.0 * (y - 2.0 / 33.0)
    };
    128.0 + x * s * 112.0
}

fn fwd_gamma_c(t: f32) -> f32 {
    static LUT: OnceLock<Vec<f32>> = OnceLock::new();
    let lut = LUT.get_or_init(|| {
        (0..=4096)
            .map(|i| {
                let x = i as f32 / 4096.0;
                let (mut lo, mut hi) = (0f32, 1f32);
                for _ in 0..30 {
                    let m = 0.5 * (lo + hi);
                    if (inv_gamma_c(128.0 + 112.0 * m) - 128.0) / 112.0 < x {
                        lo = m;
                    } else {
                        hi = m;
                    }
                }
                0.5 * (lo + hi)
            })
            .collect()
    });
    let m = ((t - 128.0).abs() / 112.0).min(1.0) * 4096.0;
    let i = (m as usize).min(4095);
    let y = lut[i] + (lut[i + 1] - lut[i]) * (m - i as f32);
    128.0 + if t >= 128.0 { y } else { -y } * 112.0
}

fn sync_line(v: &mut [f32], row: usize) {
    let s = if row == 0 {
        1.0
    } else if row == 1 || row.is_multiple_of(2) {
        -1.0
    } else {
        1.0
    };
    v[0] = 128.0;
    v[5] = 128.0;
    v[10] = 128.0;
    for c in 1..=3 {
        v[c] = 128.0 - s * 60.5;
    }
    v[4] = 128.0 - s * 30.0;
    v[6] = 128.0 + s * 30.0;
    for c in 7..=9 {
        v[c] = 128.0 + s * 60.5;
    }
}

/// Finds u with D(u) = g for one segment; `rd(u, i)` is the receiver's view of index i.
fn solve_de(g: &[f32], u: &mut [f32], rd: impl Fn(&[f32], isize) -> f32) {
    let n = g.len();
    u.copy_from_slice(g);
    let mut nu = vec![0f32; n];
    for _ in 0..60 {
        let mut worst = 0f32;
        for i in 0..n {
            let mut d = DE[0] * u[i];
            for k in 1..=3 {
                d += DE[k] * (rd(u, i as isize - k as isize) + rd(u, (i + k) as isize));
            }
            let e = g[i] - d;
            nu[i] = u[i] + e;
            worst = worst.max(e.abs());
        }
        u.copy_from_slice(&nu);
        if worst < 0.01 {
            break;
        }
    }
}

/// Root-raised-cosine impulse response, t in symbols (unit DC gain).
pub fn rrc(x: f64, b: f64) -> f64 {
    if x.abs() < 1e-9 {
        return 1.0 + b * (4.0 / PI - 1.0);
    }
    if (x.abs() - 1.0 / (4.0 * b)).abs() < 1e-9 {
        return b / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * b)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * b)).cos());
    }
    let d = 4.0 * b * x;
    ((PI * x * (1.0 - b)).sin() + d * (PI * x * (1.0 + b)).cos()) / (PI * x * (1.0 - d * d))
}

/// An RGBA picture (gamma-coded R'G'B').
#[derive(Clone, Debug, Default)]
pub struct Picture {
    pub w: usize,
    pub h: usize,
    pub rgba: Vec<u8>,
}

/// Smooth, band-limited colour pattern.
pub fn test_picture(w: usize, h: usize) -> Picture {
    let mut rgba = vec![0u8; w * h * 4];
    for y in 0..h {
        for x in 0..w {
            let (u, v) = (x as f64 / w as f64, y as f64 / h as f64);
            let r = 0.5 + 0.30 * (2.0 * PI * (3.0 * u + v)).sin();
            let g = 0.5 + 0.30 * (2.0 * PI * (2.0 * v - u) + 1.0).sin();
            let b = 0.5 + 0.28 * (2.0 * PI * (4.0 * u - 2.0 * v)).cos();
            let q = &mut rgba[(y * w + x) * 4..(y * w + x) * 4 + 4];
            for (k, c) in [r, g, b].into_iter().enumerate() {
                q[k] = (c.clamp(0.0, 1.0) * 255.0).round() as u8;
            }
            q[3] = 255;
        }
    }
    Picture { w, h, rgba }
}

pub struct FrameOut {
    /// H * W transmitted levels.
    pub baseband: Vec<f32>,
    /// What a decoder should compute in the picture and colour areas; equals baseband elsewhere.
    pub target: Vec<f32>,
}

/// One frame of `pic`. Only the motion fields and the frame phases of `ctrl`
/// are taken; the field phase of field f is (ctrl.field_phase_y + f) & 1.
pub fn generate_frame(pic: &Picture, ctrl: &Control) -> FrameOut {
    let n = OUT_W * OUT_H;
    let (mut yp, mut pb, mut pr) = (vec![0f32; n], vec![0f32; n], vec![0f32; n]);
    let (pw, ph) = (pic.w.max(1), pic.h.max(1));
    let px = |x: usize, y: usize, k: usize| -> f32 {
        pic.rgba.get((y * pw + x) * 4 + k).copied().unwrap_or(0) as f32
    };
    for y in 0..OUT_H {
        let sy = ((y as f64 + 0.5) * ph as f64 / OUT_H as f64 - 0.5).clamp(0.0, ph as f64 - 1.0);
        let y0 = sy as usize;
        let y1 = (y0 + 1).min(ph - 1);
        let fy = (sy - y0 as f64) as f32;
        for x in 0..OUT_W {
            let sx =
                ((x as f64 + 0.5) * pw as f64 / OUT_W as f64 - 0.5).clamp(0.0, pw as f64 - 1.0);
            let x0 = sx as usize;
            let x1 = (x0 + 1).min(pw - 1);
            let fx = (sx - x0 as f64) as f32;
            let mut c = [0f32; 3];
            for (k, ck) in c.iter_mut().enumerate() {
                let (a, b) = (px(x0, y0, k), px(x1, y0, k));
                let (d, e) = (px(x0, y1, k), px(x1, y1, k));
                *ck = ((a + (b - a) * fx) * (1.0 - fy) + (d + (e - d) * fx) * fy) / 255.0;
            }
            let yy = 0.212 * c[0] + 0.701 * c[1] + 0.087 * c[2];
            let i = y * OUT_W + x;
            yp[i] = yy;
            pb[i] = (c[2] - yy) / (2.0 * (1.0 - 0.087));
            pr[i] = (c[0] - yy) / (2.0 * (1.0 - 0.212));
        }
    }
    let mut bb = vec![128f32; H * W];
    let mut tgt = vec![128f32; H * W];
    for r in 0..H {
        sync_line(&mut bb[r * W..(r + 1) * W], r);
    }
    for c in (19..=258).chain(312..=477) {
        bb[c] = 239.0;
        bb[W + c] = 16.0;
    }
    for f in 0..2 {
        let mut c = *ctrl;
        c.field_phase_y = Some((ctrl.field_phase_y.unwrap_or(0) + f as u8) & 1);
        c.frame_phase_y = Some(ctrl.frame_phase_y.unwrap_or(0));
        c.frame_phase_c = Some(ctrl.frame_phase_c.unwrap_or(0));
        let rows = control_encode_rows(&control_to_bits(&c));
        for (i, row) in rows.iter().enumerate() {
            let o = (CTRL_ROW0[f] + i) * W + CTRL_COL0;
            bb[o..o + 80].copy_from_slice(row);
        }
        let fp_y = c.field_phase_y.unwrap_or(0) as usize;
        let fp_c = c.frame_phase_c.unwrap_or(0) as usize;
        let mut tl = [0f32; LUMA_W];
        let mut tc = [0f32; CHROMA_W];
        let mut g = [0f32; LUMA_W];
        let mut u = [0f32; LUMA_W];
        let mut gc = [0f32; CHROMA_W];
        let mut uc = [0f32; CHROMA_W];
        for r in 0..FIELD_ROWS {
            let yo = 2 * r + f;
            let par = (fp_y + r + 1) & 1;
            let p = &yp[yo * OUT_W..(yo + 1) * OUT_W];
            for (cc, t) in tl.iter_mut().enumerate() {
                let xx = 1.5 * (2 * cc + par) as f64;
                let x0 = (xx as usize).min(OUT_W - 2);
                let fx = (xx - x0 as f64) as f32;
                *t = 16.0 + 223.0 * (p[x0] + (p[x0 + 1] - p[x0]) * fx).clamp(0.0, 1.0);
            }
            let pl = if (r + fp_c) & 1 == 0 { &pr } else { &pb };
            let pl = &pl[yo * OUT_W..(yo + 1) * OUT_W];
            for (j, t) in tc.iter_mut().enumerate() {
                let xc = (j as f64 + 0.5) * OUT_W as f64 / CHROMA_W as f64 - 0.5;
                let c0 = xc.round() as isize - 6;
                let s: f32 = (0..12)
                    .map(|i| pl[(c0 + i).clamp(0, OUT_W as isize - 1) as usize])
                    .sum();
                *t = 128.0 + 222.0 * s / 12.0;
            }
            let rl = LUMA_ROW0[f] + r;
            let rc = CHROMA_ROW0[f] + r;
            for cc in 0..LUMA_W {
                g[cc] = fwd_gamma_y(tl[cc]);
                tgt[rl * W + LUMA_COL0 + cc] = tl[cc];
            }
            solve_de(&g, &mut u, |a, i| {
                if i < 0 || i >= LUMA_W as isize {
                    128.0
                } else {
                    a[i as usize]
                }
            });
            for cc in 0..LUMA_W {
                bb[rl * W + LUMA_COL0 + cc] = nl_tx(u[cc]).clamp(0.0, 255.0);
            }
            for j in 0..CHROMA_W {
                gc[j] = fwd_gamma_c(tc[j]);
                tgt[rc * W + CHROMA_COL0 + j] = tc[j];
            }
            let mut before = [0f32; CHROMA_COL0];
            before.copy_from_slice(&bb[rc * W..rc * W + CHROMA_COL0]);
            solve_de(&gc, &mut uc, |a, i| {
                if i >= CHROMA_W as isize {
                    128.0
                } else if i < 0 {
                    before[(CHROMA_COL0 as isize + i).max(0) as usize]
                } else {
                    a[i as usize]
                }
            });
            for j in 0..CHROMA_W {
                bb[rc * W + CHROMA_COL0 + j] = nl_tx(uc[j]).clamp(0.0, 255.0);
            }
        }
    }
    let mut target = bb.clone();
    for f in 0..2 {
        for r in 0..FIELD_ROWS {
            let o = (LUMA_ROW0[f] + r) * W + LUMA_COL0;
            target[o..o + LUMA_W].copy_from_slice(&tgt[o..o + LUMA_W]);
            let o = (CHROMA_ROW0[f] + r) * W + CHROMA_COL0;
            target[o..o + CHROMA_W].copy_from_slice(&tgt[o..o + CHROMA_W]);
        }
    }
    FrameOut {
        baseband: bb,
        target,
    }
}

fn luma_row(r: usize) -> bool {
    (46..562).contains(&r) || (608..1124).contains(&r)
}

fn chroma_row(r: usize) -> bool {
    (42..558).contains(&r) || (604..1120).contains(&r)
}

/// Receiver stages 3 and 4 of the museld shaders (non-linearity, 7-tap
/// de-emphasis, inverse gamma) on a levelled frame (H * W samples).
pub fn emulate_rx(frame: &[f32], out: &mut [f32]) {
    if frame.len() < H * W || out.len() < H * W {
        return;
    }
    let mut a = [0f32; W];
    for r in 0..H {
        let (lr, cr) = (luma_row(r), chroma_row(r));
        let src = &frame[r * W..(r + 1) * W];
        for c in 0..W {
            let pl = lr && c >= LUMA_COL0;
            let pc = cr && (CHROMA_COL0..105).contains(&c);
            a[c] = if pl || pc { nl_rx(src[c]) } else { src[c] };
        }
        let o = &mut out[r * W..(r + 1) * W];
        for c in 0..W {
            let pl = lr && c >= LUMA_COL0;
            let pc = cr && (CHROMA_COL0..105).contains(&c);
            let mut v = a[c];
            if pl || pc {
                let rd = |i: isize| -> f32 {
                    if pl {
                        if i < LUMA_COL0 as isize || i >= W as isize {
                            128.0
                        } else {
                            a[i as usize]
                        }
                    } else if i >= 105 {
                        128.0
                    } else {
                        a[i.max(0) as usize]
                    }
                };
                v = DE[0] * a[c];
                for k in 1..=3isize {
                    v += DE[k as usize] * (rd(c as isize - k) + rd(c as isize + k));
                }
                v = if pl { inv_gamma_y(v) } else { inv_gamma_c(v) };
            }
            o[c] = v;
        }
    }
}

/// The default test frame (the test picture, control all zero), made once.
pub fn test_frame() -> &'static FrameOut {
    static F: OnceLock<FrameOut> = OnceLock::new();
    F.get_or_init(|| generate_frame(&test_picture(OUT_W, OUT_H), &Control::default()))
}

#[derive(Clone, Debug)]
pub struct MuseGenConfig {
    pub rate: f64,
    /// Carrier to noise in 20 MHz; >= 99: no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// Sample clock error of the output (ppm).
    pub ppm: f64,
    pub dev_hz: f64,
    pub amp: f64,
    pub seed: u64,
}

impl Default for MuseGenConfig {
    fn default() -> Self {
        MuseGenConfig {
            rate: super::RATE,
            snr_db: 30.0,
            cfo_hz: 0.0,
            ppm: 0.0,
            dev_hz: 1.9e6,
            amp: 0.5,
            seed: 5,
        }
    }
}

const HALF: usize = 10;
const PHASES: usize = 512;

/// The test frame played for ever: RRC interpolated to the output rate and
/// FM modulated (f = (v - 128) / 112 * dev around the carrier).
pub struct MuseGen {
    c: MuseGenConfig,
    bb: &'static [f32],
    /// RRC table: PHASES + 1 rows of 2 * HALF taps.
    tab: Vec<f32>,
    /// Symbol position of the next output sample.
    t: f64,
    step: f64,
    ph: f64,
    rng: Prng,
    sigma: f32,
}

impl MuseGen {
    pub fn new(c: MuseGenConfig) -> MuseGen {
        let rate = if c.rate.is_finite() && c.rate >= 1e6 {
            c.rate
        } else {
            super::RATE
        };
        let mut tab = vec![0f32; (PHASES + 1) * 2 * HALF];
        for p in 0..=PHASES {
            for m in 0..2 * HALF {
                // symbol k = floor(t) - HALF + 1 + m, so t - k = frac + HALF - 1 - m
                let x = p as f64 / PHASES as f64 + HALF as f64 - 1.0 - m as f64;
                tab[p * 2 * HALF + m] = rrc(x, 0.1) as f32;
            }
        }
        let sigma = if c.snr_db >= 99.0 {
            0.0
        } else {
            (c.amp * (0.5 * rate / (20e6 * 10f64.powf(c.snr_db / 10.0))).sqrt()) as f32
        };
        MuseGen {
            bb: &test_frame().baseband,
            tab,
            t: 0.0,
            step: PIXEL_HZ / (rate * (1.0 + c.ppm * 1e-6)),
            ph: 0.0,
            rng: Prng::new(c.seed),
            sigma,
            c: MuseGenConfig { rate, ..c },
        }
    }
}

impl Generator for MuseGen {
    fn mode(&self) -> ModeId {
        super::ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let n = self.bb.len() as i64;
        let k_ph = 2.0 * PI / self.c.rate;
        for o in out.iter_mut() {
            let fl = self.t.floor();
            let fr = self.t - fl;
            let pf = fr * PHASES as f64;
            let p = (pf as usize).min(PHASES - 1);
            let a = (pf - p as f64) as f32;
            let (r0, r1) = (
                &self.tab[p * 2 * HALF..(p + 1) * 2 * HALF],
                &self.tab[(p + 1) * 2 * HALF..(p + 2) * 2 * HALF],
            );
            let k0 = fl as i64 - HALF as i64 + 1;
            let mut s = 0f32;
            for m in 0..2 * HALF {
                let k = (k0 + m as i64).rem_euclid(n) as usize;
                s += self.bb[k] * (r0[m] + (r1[m] - r0[m]) * a);
            }
            *o = Complex32::new(
                (self.ph.cos() * self.c.amp) as f32,
                (self.ph.sin() * self.c.amp) as f32,
            );
            self.ph += k_ph * (self.c.cfo_hz + self.c.dev_hz * (s as f64 - 128.0) / 112.0);
            if self.ph.abs() > 1e3 {
                self.ph = self.ph.rem_euclid(2.0 * PI);
            }
            self.t += self.step;
            if self.t >= n as f64 {
                self.t -= n as f64;
            }
        }
        self.rng.add_noise(out, self.sigma);
    }
}
