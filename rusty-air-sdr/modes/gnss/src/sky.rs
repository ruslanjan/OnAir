// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The sky plot: satellites by azimuth and elevation, coloured by C/N0.

use rusty_air_sdr_core::ImageOut;

/// Side of the picture, pixels.
pub const SIZE: u32 = 256;

/// One satellite on the plot.
pub struct SkySat {
    pub prn: u8,
    pub az: f64,
    pub el: f64,
    pub cn0: f64,
    pub used: bool,
}

/// 3 x 5 digits, rows top to bottom, 3 bits each (bit 2 = left).
const DIGITS: [[u8; 5]; 10] = [
    [7, 5, 5, 5, 7],
    [2, 6, 2, 2, 7],
    [7, 1, 7, 4, 7],
    [7, 1, 7, 1, 7],
    [5, 5, 7, 1, 1],
    [7, 4, 7, 1, 7],
    [7, 4, 7, 5, 7],
    [7, 1, 1, 1, 1],
    [7, 5, 7, 5, 7],
    [7, 5, 7, 1, 7],
];
/// N, E, S, W.
const LETTERS: [[u8; 5]; 4] = [
    [5, 7, 7, 7, 5],
    [7, 4, 6, 4, 7],
    [7, 4, 7, 1, 7],
    [5, 5, 5, 7, 5],
];

struct Canvas {
    px: Vec<u8>,
}

impl Canvas {
    fn set(&mut self, x: i32, y: i32, c: [u8; 3]) {
        if (0..SIZE as i32).contains(&x) && (0..SIZE as i32).contains(&y) {
            let i = ((y as u32 * SIZE + x as u32) * 4) as usize;
            self.px[i..i + 3].copy_from_slice(&c);
            self.px[i + 3] = 255;
        }
    }

    fn glyph(&mut self, g: &[u8; 5], x: i32, y: i32, scale: i32, c: [u8; 3]) {
        for (r, row) in g.iter().enumerate() {
            for col in 0..3 {
                if row >> (2 - col) & 1 == 1 {
                    for dy in 0..scale {
                        for dx in 0..scale {
                            self.set(x + col * scale + dx, y + r as i32 * scale + dy, c);
                        }
                    }
                }
            }
        }
    }

    fn number(&mut self, v: u32, x: i32, y: i32, c: [u8; 3]) {
        let s = v.to_string();
        for (k, ch) in s.bytes().enumerate() {
            let d = usize::from(ch - b'0');
            self.glyph(&DIGITS[d], x + 4 * k as i32 * 2, y, 2, c);
        }
    }
}

/// Draw the plot.
pub fn draw(sats: &[SkySat]) -> ImageOut {
    let mut cv = Canvas {
        px: vec![0; (SIZE * SIZE * 4) as usize],
    };
    let c = SIZE as f64 / 2.0;
    let rmax = c - 14.0;
    for y in 0..SIZE as i32 {
        for x in 0..SIZE as i32 {
            let (dx, dy) = (f64::from(x) - c, f64::from(y) - c);
            let r = (dx * dx + dy * dy).sqrt();
            let col = if r <= rmax { [16, 22, 34] } else { [8, 10, 14] };
            cv.set(x, y, col);
            // rings at 0, 30 and 60 degrees of elevation, and the four directions
            let ring = [rmax, rmax * 2.0 / 3.0, rmax / 3.0]
                .iter()
                .any(|&rr| (r - rr).abs() < 0.6);
            let cross = r <= rmax && (dx.abs() < 0.5 || dy.abs() < 0.5);
            if ring || cross {
                cv.set(x, y, [60, 72, 92]);
            }
        }
    }
    let lc = [150, 160, 180];
    cv.glyph(&LETTERS[0], c as i32 - 3, 1, 2, lc);
    cv.glyph(&LETTERS[1], SIZE as i32 - 8, c as i32 - 5, 2, lc);
    cv.glyph(&LETTERS[2], c as i32 - 3, SIZE as i32 - 11, 2, lc);
    cv.glyph(&LETTERS[3], 2, c as i32 - 5, 2, lc);
    for s in sats {
        if !(s.el.is_finite() && s.az.is_finite()) || s.el < 0.0 {
            continue;
        }
        let r = rmax * (90.0 - s.el.min(90.0)) / 90.0;
        let a = s.az.to_radians();
        let (x, y) = (c + r * a.sin(), c - r * a.cos());
        let col = if !s.used {
            [130, 130, 130]
        } else if s.cn0 >= 40.0 {
            [70, 210, 90]
        } else if s.cn0 >= 33.0 {
            [230, 200, 60]
        } else {
            [230, 80, 60]
        };
        for dy in -6..=6 {
            for dx in -6..=6 {
                if dx * dx + dy * dy <= 36 {
                    cv.set(x as i32 + dx, y as i32 + dy, col);
                }
            }
        }
        cv.number(
            u32::from(s.prn),
            x as i32 + 8,
            y as i32 - 5,
            [235, 235, 240],
        );
    }
    ImageOut {
        key: "gnss_sky".into(),
        title: "GNSS sky plot".into(),
        width: SIZE,
        height: SIZE,
        rgba: cv.px,
        partial: false,
    }
}
