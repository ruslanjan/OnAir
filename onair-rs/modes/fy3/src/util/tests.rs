// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn rng_is_deterministic_and_gaussian() {
    let mut a = Rng::new(5);
    let mut b = Rng::new(5);
    let (mut s, mut s2) = (0.0f64, 0.0f64);
    for _ in 0..20000 {
        let v = a.gauss();
        assert_eq!(v, b.gauss());
        s += v as f64;
        s2 += (v * v) as f64;
    }
    assert!((s / 20000.0).abs() < 0.05);
    assert!((s2 / 20000.0 - 1.0).abs() < 0.05);
}

#[test]
fn picture_cap_and_images() {
    let mut p = Picture::new("k", "K", 4, 2, 3);
    p.set_line(0, &[1, 2, 3, 4, 5, 6, 7, 8]);
    p.set_line(5, &[9; 8]);
    assert_eq!(p.height(), 1);
    let im = p.channel_image(1, "2");
    assert!(im.is_valid());
    assert_eq!(im.rgba[0], 5);
    let im = p.composite([1, 0, 0], [false, false, true], "c", "c");
    assert_eq!(&im.rgba[..4], &[5, 1, 254, 255]);
    let im = p.crop_image(1, 2, "a", "a");
    assert_eq!(im.width, 2);
    assert_eq!(im.rgba[0], 2);
}
