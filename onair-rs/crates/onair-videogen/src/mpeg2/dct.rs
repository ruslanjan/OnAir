// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The forward 8 x 8 discrete cosine transform (ISO/IEC 13818-2 annex A), in single precision.
use std::sync::OnceLock;

/// C[u][x] = c(u) / 2 * cos((2x + 1) u pi / 16).
fn matrix() -> &'static [[f32; 8]; 8] {
    static M: OnceLock<[[f32; 8]; 8]> = OnceLock::new();
    M.get_or_init(|| {
        let mut m = [[0f32; 8]; 8];
        for (u, row) in m.iter_mut().enumerate() {
            let c = if u == 0 { (0.5f64).sqrt() } else { 1.0 };
            for (x, v) in row.iter_mut().enumerate() {
                *v = (c / 2.0 * ((2 * x + 1) as f64 * u as f64 * std::f64::consts::PI / 16.0).cos())
                    as f32;
            }
        }
        m
    })
}

/// The transform of a block (row * 8 + column), in place.
pub fn fdct(b: &mut [f32; 64]) {
    let m = matrix();
    let mut t = [0f32; 64];
    for y in 0..8 {
        let r: [f32; 8] = b[y * 8..y * 8 + 8].try_into().unwrap_or([0.0; 8]);
        for u in 0..8 {
            let c = &m[u];
            t[y * 8 + u] = c[0] * r[0]
                + c[1] * r[1]
                + c[2] * r[2]
                + c[3] * r[3]
                + c[4] * r[4]
                + c[5] * r[5]
                + c[6] * r[6]
                + c[7] * r[7];
        }
    }
    for v in 0..8 {
        let c = &m[v];
        for u in 0..8 {
            b[v * 8 + u] = c[0] * t[u]
                + c[1] * t[8 + u]
                + c[2] * t[16 + u]
                + c[3] * t[24 + u]
                + c[4] * t[32 + u]
                + c[5] * t[40 + u]
                + c[6] * t[48 + u]
                + c[7] * t[56 + u];
        }
    }
}
