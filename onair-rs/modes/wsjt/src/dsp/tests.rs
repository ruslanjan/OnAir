// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn resample_keeps_a_tone() {
    let x: Vec<f32> = (0..12000)
        .map(|i| (2.0 * PI * 1000.0 * i as f64 / 12000.0).cos() as f32)
        .collect();
    let y = resample(&x, 12000.0, 8000.0);
    assert!((y.len() as i64 - 8000).abs() <= 1);
    let e = tone_energy(&y, 8000.0, 2000, 4000, 1000.0);
    assert!((e.sqrt() / 2000.0 - 1.0).abs() < 0.05, "{}", e.sqrt());
    assert!(resample(&[], 1.0, 2.0).is_empty());
    assert!((log_i0(1.0) - 1.266_065_9f64.ln()).abs() < 1e-4);
    assert_eq!(igray_inv(1), 1);
}
