// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Waterfall colour maps: a level in 0..1 to an opaque colour. Ported from
//! `app/gfx/colormap.h` (Turbo with a black noise floor is the default there).

use egui::Color32;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
pub enum ColorMap {
    #[default]
    Turbo,
    Classic,
    Viridis,
    Inferno,
    Grey,
}

impl ColorMap {
    pub const ALL: [ColorMap; 5] = [
        ColorMap::Turbo,
        ColorMap::Classic,
        ColorMap::Viridis,
        ColorMap::Inferno,
        ColorMap::Grey,
    ];

    pub fn name(self) -> &'static str {
        match self {
            ColorMap::Turbo => "Turbo",
            ColorMap::Classic => "Classic",
            ColorMap::Viridis => "Viridis",
            ColorMap::Inferno => "Inferno",
            ColorMap::Grey => "Grey",
        }
    }

    /// The colour of level `v` (0 = floor, 1 = top). NaN maps to the floor.
    pub fn color(self, v: f32) -> Color32 {
        let v = if v.is_nan() { 0.0 } else { v.clamp(0.0, 1.0) };
        match self {
            ColorMap::Turbo => turbo(v),
            ColorMap::Classic => stops(&CLASSIC, v),
            ColorMap::Viridis => stops(&VIRIDIS, v),
            ColorMap::Inferno => stops(&INFERNO, v),
            ColorMap::Grey => stops(&GREY, v),
        }
    }

    /// A lookup table of `N` colours (fast path for the waterfall rows).
    pub fn lut<const N: usize>(self) -> [Color32; N] {
        let mut t = [Color32::BLACK; N];
        for (i, c) in t.iter_mut().enumerate() {
            *c = self.color(i as f32 / (N - 1).max(1) as f32);
        }
        t
    }
}

/// Map a level in dB to 0..1 between `min_db` and `max_db`.
pub fn level(db: f32, min_db: f32, max_db: f32) -> f32 {
    let span = max_db - min_db;
    if !db.is_finite() || span.abs() < 1e-6 {
        return 0.0;
    }
    ((db - min_db) / span).clamp(0.0, 1.0)
}

const CLASSIC: [[f32; 3]; 5] = [
    [6., 10., 20.],
    [16., 38., 70.],
    [30., 100., 140.],
    [110., 190., 205.],
    [240., 250., 250.],
];
const GREY: [[f32; 3]; 5] = [
    [0., 0., 0.],
    [34., 34., 33.],
    [96., 95., 92.],
    [170., 168., 162.],
    [244., 242., 236.],
];
const VIRIDIS: [[f32; 3]; 9] = [
    [68., 1., 84.],
    [71., 44., 122.],
    [59., 81., 139.],
    [44., 113., 142.],
    [33., 144., 141.],
    [39., 173., 129.],
    [92., 200., 99.],
    [170., 220., 50.],
    [253., 231., 37.],
];
const INFERNO: [[f32; 3]; 9] = [
    [0., 0., 4.],
    [31., 12., 72.],
    [85., 15., 109.],
    [136., 34., 106.],
    [186., 54., 85.],
    [227., 89., 51.],
    [249., 140., 10.],
    [249., 201., 50.],
    [252., 255., 164.],
];

fn stops(s: &[[f32; 3]], v: f32) -> Color32 {
    let n = s.len();
    let x = v * (n - 1) as f32;
    let i = (x as usize).min(n - 2);
    let f = x - i as f32;
    let ch = |k: usize| (s[i][k] + (s[i + 1][k] - s[i][k]) * f + 0.5) as u8;
    Color32::from_rgb(ch(0), ch(1), ch(2))
}

/// Google's Turbo (polynomial fit), with the noise floor fading to black.
fn turbo(v: f32) -> Color32 {
    let t = 0.12 + 0.84 * v;
    let poly = |a: [f32; 6]| {
        (a[0] + t * (a[1] + t * (a[2] + t * (a[3] + t * (a[4] + t * a[5]))))).clamp(0.0, 1.0)
    };
    let r = poly([
        0.135_721_38,
        4.615_392_6,
        -42.660_323,
        132.131_08,
        -152.942_39,
        59.286_38,
    ]);
    let g = poly([
        0.091_402_61,
        2.194_188_4,
        4.842_966_6,
        -14.185_033,
        4.277_298_6,
        2.829_566,
    ]);
    let b = poly([
        0.106_673_3,
        12.641_946,
        -60.582_05,
        110.362_77,
        -89.903_11,
        27.348_25,
    ]);
    let f = (v / 0.22).min(1.0);
    let k = f * f * (3.0 - 2.0 * f);
    let q = |c: f32| (c * k * 255.0 + 0.5) as u8;
    Color32::from_rgb(q(r), q(g), q(b))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ends() {
        assert_eq!(ColorMap::Turbo.color(0.0), Color32::BLACK);
        assert_eq!(ColorMap::Grey.color(0.0), Color32::BLACK);
        assert_eq!(ColorMap::Grey.color(1.0), Color32::from_rgb(244, 242, 236));
        assert_eq!(
            ColorMap::Viridis.color(1.0),
            Color32::from_rgb(253, 231, 37)
        );
        assert_eq!(ColorMap::Classic.color(-5.0), ColorMap::Classic.color(0.0));
        assert_eq!(
            ColorMap::Classic.color(f32::NAN),
            ColorMap::Classic.color(0.0)
        );
        // Turbo's top is a dark red
        let top = ColorMap::Turbo.color(1.0);
        assert!(top.r() > 100 && top.g() < 60 && top.b() < 30, "{top:?}");
    }

    #[test]
    fn opaque_and_brighter_up_the_scale() {
        for m in ColorMap::ALL {
            let lut = m.lut::<64>();
            assert!(lut.iter().all(|c| c.a() == 255));
            let lum = |c: Color32| u32::from(c.r()) + u32::from(c.g()) + u32::from(c.b());
            assert!(lum(lut[0]) < lum(lut[40]), "{}", m.name());
        }
    }

    #[test]
    fn levels() {
        assert_eq!(level(-100.0, -100.0, -20.0), 0.0);
        assert_eq!(level(-20.0, -100.0, -20.0), 1.0);
        assert_eq!(level(-60.0, -100.0, -20.0), 0.5);
        assert_eq!(level(f32::NEG_INFINITY, -100.0, -20.0), 0.0);
        assert_eq!(level(-60.0, -50.0, -50.0), 0.0);
    }
}
