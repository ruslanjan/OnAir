// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::util::testutil::*;
const FS: f64 = 12000.0;

fn squash(s: &str) -> String {
    s.chars().filter(|c| !c.is_whitespace()).collect()
}

#[test]
fn variants_round_trip() {
    for v in 0..6 {
        let text = "CQ CQ DE W1AW K";
        let fc = [900.0, 1500.0, 2700.0][v % 3];
        let x = generate(text, v, FS, fc, 0.5, 4);
        let mut y = noise_only((x.len() + FS as usize).max((16.0 * FS) as usize), 0.005, 3);
        for (i, s) in x.iter().enumerate() {
            y[i + FS as usize] += s;
        }
        let r = decode(&y, FS, None).expect("decode");
        assert!(
            squash(&r.text).contains(&squash(text)),
            "{}: '{}' as {}",
            name(v),
            r.text,
            name(r.variant)
        );
        assert_eq!(r.variant, v, "{}", name(v));
        assert!(
            (r.centre_hz - fc).abs() < 3.0,
            "{} centre {}",
            name(v),
            r.centre_hz
        );
    }
    let mut x = generate("TEST? A@B=C", 1, FS, 1200.0, 0.5, 4);
    x.resize(x.len().max((16.0 * FS) as usize), 0.0);
    let r = decode(&x, FS, None).unwrap();
    assert!(squash(&r.text).contains("TEST?A@B=C"), "{}", r.text);
}

#[test]
fn noise_and_carrier() {
    for seed in 0..3 {
        assert!(decode(&noise_only((20.0 * FS) as usize, 0.1, seed + 30), FS, None).is_none());
    }
    let cw: Vec<f32> = (0..(20.0 * FS) as usize)
        .map(|i| (0.5 * (2.0 * PI * 1500.0 * i as f64 / FS).sin()) as f32)
        .collect();
    assert!(decode(&cw, FS, None).is_none());
}
