// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Parts adapted from museld, GPL-3.0-or-later, Copyright 2024-2026 Staffan Ulfberg
// (non-linearity and gamma constants, de-emphasis taps, luma placement).
// MUSE signal generator (port of `muse_gen.cpp` and `muse_synth.cpp`):
// picture -> baseband frame (1125 rows x 480 samples, levels 0..255) -> FM
// as complex baseband. Own conventions (provisional, not measured on a real
// signal): luma = 16 + 223 Y', chroma = 128 + 222 Pb/Pr (SMPTE 240M),
// chroma line-sequential, luma subsampled with the museld placement, no
// band-limiting prefilter (feed smooth pictures).

use super::*;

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
