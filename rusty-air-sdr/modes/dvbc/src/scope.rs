// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Pictures for the screens: the constellation of the equalised cells and a spectrum line.

use rusty_air_sdr_core::{Complex32, ImageOut};

/// A constellation diagram of `cells` (unit mean power), `size` x `size` pixels, axes to +-`span`.
pub fn constellation_image(key: &str, title: &str, cells: &[Complex32], span: f32) -> ImageOut {
    const S: usize = 256;
    let mut acc = vec![0u32; S * S];
    for c in cells {
        if !(c.re.is_finite() && c.im.is_finite()) {
            continue;
        }
        let x = ((c.re / span + 1.0) * 0.5 * S as f32) as i64;
        let y = ((1.0 - c.im / span) * 0.5 * S as f32) as i64;
        if (0..S as i64).contains(&x) && (0..S as i64).contains(&y) {
            acc[y as usize * S + x as usize] += 1;
        }
    }
    let mut rgba = vec![0u8; S * S * 4];
    for (i, px) in rgba.chunks_exact_mut(4).enumerate() {
        let (x, y) = (i % S, i / S);
        let axis = x == S / 2 || y == S / 2;
        let v = acc[i];
        let (r, g, b) = if v > 0 {
            let l = (80 + 60 * v.min(3)) as u8;
            (l / 2, l, l)
        } else if axis {
            (40, 40, 48)
        } else {
            (12, 12, 16)
        };
        px.copy_from_slice(&[r, g, b, 255]);
    }
    ImageOut {
        key: key.into(),
        title: title.into(),
        width: S as u32,
        height: S as u32,
        rgba,
        partial: false,
    }
}

/// A spectrum (dB values, 0 at the top) drawn as a filled line over `range_db` dB.
pub fn spectrum_image(key: &str, title: &str, db: &[f32], range_db: f32) -> ImageOut {
    const W: usize = 512;
    const H: usize = 160;
    let mut rgba = vec![0u8; W * H * 4];
    for x in 0..W {
        let v = if db.is_empty() {
            -range_db
        } else {
            let i = x * db.len() / W;
            db[i.min(db.len() - 1)]
        };
        let v = if v.is_finite() {
            v.clamp(-range_db, 0.0)
        } else {
            -range_db
        };
        let top = ((-v / range_db) * (H - 1) as f32) as usize;
        for y in 0..H {
            let p = (y * W + x) * 4;
            let c = if y >= top {
                [40, 150, 170, 255]
            } else {
                [12, 12, 16, 255]
            };
            rgba[p..p + 4].copy_from_slice(&c);
        }
    }
    ImageOut {
        key: key.into(),
        title: title.into(),
        width: W as u32,
        height: H as u32,
        rgba,
        partial: false,
    }
}
