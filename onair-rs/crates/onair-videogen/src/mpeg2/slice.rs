// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One slice: a row of macroblocks. In an I-picture every macroblock is intra coded. In a P-picture a macroblock
//! that is the same as in the reference picture is skipped (the first and the last of the row cannot be skipped, so
//! they are sent as "motion vector 0, nothing coded"), and a changed one is intra coded.
use super::bits::BitWriter;
use super::dct::fdct;
use super::vlc::{INTRA_MATRIX, ZIGZAG, put_ac, put_dc, put_increment};
use crate::picture::Yuv;

/// Quantiser for one quantiser_scale_code: per scan position, 16 / (matrix * scale).
pub struct Quant {
    pub code: u8,
    /// No coefficients after the DC (the coarsest step of the rate control).
    pub dc_only: bool,
    recip: [f32; 64],
}

impl Quant {
    /// `level` 1..=31 is the quantiser_scale_code; 32 is code 31 with the DC only.
    pub fn new(level: u8) -> Self {
        let code = level.clamp(1, 31);
        let scale = 2.0 * code as f32; // q_scale_type 0
        let mut recip = [0f32; 64];
        for (i, r) in recip.iter_mut().enumerate() {
            *r = 16.0 / (INTRA_MATRIX[ZIGZAG[i]] as f32 * scale);
        }
        Quant {
            code,
            dc_only: level >= 32,
            recip,
        }
    }
}

/// What to do with a row.
pub struct RowJob<'a> {
    pub cur: &'a Yuv,
    /// P-picture: the picture the decoder has. `None`: an I-picture.
    pub reference: Option<&'a Yuv>,
    /// P-picture: send nothing new (every macroblock as in the reference).
    pub repeat: bool,
    pub row: usize,
    pub quant: &'a Quant,
    pub escape_only: bool,
}

/// An 8 x 8 block of a plane (`pw` x `ph`) at `x0`, `y0`; pixels outside the plane repeat its edge.
#[inline]
fn fetch(plane: &[u8], pw: usize, ph: usize, x0: usize, y0: usize, out: &mut [f32; 64]) {
    if x0 + 8 <= pw && y0 + 8 <= ph {
        for y in 0..8 {
            let src = &plane[(y0 + y) * pw + x0..(y0 + y) * pw + x0 + 8];
            for x in 0..8 {
                out[y * 8 + x] = src[x] as f32;
            }
        }
    } else {
        for y in 0..8 {
            let yy = (y0 + y).min(ph - 1);
            for x in 0..8 {
                out[y * 8 + x] = plane[yy * pw + (x0 + x).min(pw - 1)] as f32;
            }
        }
    }
}

fn same_region(a: &[u8], b: &[u8], pw: usize, ph: usize, x0: usize, y0: usize, n: usize) -> bool {
    let x1 = (x0 + n).min(pw);
    (y0..(y0 + n).min(ph)).all(|y| a[y * pw + x0..y * pw + x1] == b[y * pw + x0..y * pw + x1])
}

/// True when macroblock (`mx`, `my`) has the same pixels in both pictures.
fn same_mb(a: &Yuv, b: &Yuv, mx: usize, my: usize) -> bool {
    let (cw, ch) = (a.w / 2, a.h / 2);
    same_region(&a.y, &b.y, a.w, a.h, mx * 16, my * 16, 16)
        && same_region(&a.u, &b.u, cw, ch, mx * 8, my * 8, 8)
        && same_region(&a.v, &b.v, cw, ch, mx * 8, my * 8, 8)
}

fn block(w: &mut BitWriter, px: &mut [f32; 64], luma: bool, pred: &mut i32, job: &RowJob) {
    fdct(px);
    let dc = ((px[0] / 8.0).round() as i32).clamp(0, 255);
    put_dc(w, luma, dc - *pred);
    *pred = dc;
    if !job.quant.dc_only {
        let mut run = 0;
        for i in 1..64 {
            let c = px[ZIGZAG[i]];
            // a dead zone of 3/8 of a step: small coefficients cost many bits and show little
            let level = ((c.abs() * job.quant.recip[i] + 0.375) as i32).min(2047);
            if level == 0 {
                run += 1;
            } else {
                put_ac(
                    w,
                    run,
                    if c < 0.0 { -level } else { level },
                    job.escape_only,
                );
                run = 0;
            }
        }
    }
    w.put(0b10, 2); // end of block
}

/// Writes the slice of a row and returns the number of intra coded macroblocks.
pub fn encode_row(job: &RowJob, w: &mut BitWriter) -> usize {
    let f = job.cur;
    let mbw = f.w.div_ceil(16);
    let (cw, ch) = (f.w / 2, f.h / 2);
    w.start_code(job.row as u8 + 1);
    w.put(job.quant.code as u32, 5);
    w.put(0, 1); // extra_bit_slice
    let p_picture = job.reference.is_some() || job.repeat;
    let mut incr = 1;
    let mut pred = [128i32; 3];
    let mut coded = 0;
    let mut px = [0f32; 64];
    for mx in 0..mbw {
        let same = job.repeat || job.reference.is_some_and(|r| same_mb(f, r, mx, job.row));
        if same {
            pred = [128; 3];
            if mx == 0 || mx == mbw - 1 {
                put_increment(w, incr);
                incr = 1;
                w.put(0b001, 3); // macroblock_type: forward motion, not coded
                w.put(0b11, 2); // both motion codes 0
            } else {
                incr += 1; // skipped
            }
            continue;
        }
        put_increment(w, incr);
        incr = 1;
        if p_picture {
            w.put(0b00011, 5); // macroblock_type: intra
        } else {
            w.put(1, 1);
        }
        for b in 0..4 {
            fetch(
                &f.y,
                f.w,
                f.h,
                mx * 16 + (b & 1) * 8,
                job.row * 16 + (b >> 1) * 8,
                &mut px,
            );
            block(w, &mut px, true, &mut pred[0], job);
        }
        fetch(&f.u, cw, ch, mx * 8, job.row * 8, &mut px);
        block(w, &mut px, false, &mut pred[1], job);
        fetch(&f.v, cw, ch, mx * 8, job.row * 8, &mut px);
        block(w, &mut px, false, &mut pred[2], job);
        coded += 1;
    }
    w.align();
    coded
}
