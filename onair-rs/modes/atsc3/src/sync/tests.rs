// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::util::Noise;

#[test]
fn resampler_keeps_a_tone() {
    let x = tone(20000, 300e3, 6.912e6);
    let y = resample_exact_rot(&x, 6.912e6, 6.144e6, 0.0, 0.0, 0.0);
    let want = tone(y.len(), 300e3, 6.144e6);
    let mut err = 0.0f64;
    for i in 200..y.len() - 200 {
        err += (y[i] - want[i]).norm_sqr() as f64;
    }
    err /= (y.len() - 400) as f64;
    assert!(err < 1e-5, "{err}");
}

#[test]
fn finds_bootstrap_with_offset() {
    let bs = Bootstrap {
        minor_version: 0,
        preamble_structure: 10,
        bsr_coefficient: 2,
        ..Default::default()
    };
    let sym = generate_bootstrap(&bs);
    let mut x = vec![c32(0.0, 0.0); 9000];
    x.extend_from_slice(&sym);
    x.extend(vec![c32(0.0, 0.0); 9000]);
    let mut nz = Noise::new(5);
    let cfo = 7_345.0;
    for (i, v) in x.iter_mut().enumerate() {
        *v = *v * expj(2.0 * PI * cfo * i as f64 / BOOTSTRAP_RATE)
            + c32(nz.gauss() * 0.1, nz.gauss() * 0.1);
    }
    let f = find_bootstrap(&x, 20000.0, None);
    assert!(f.found && f.det.valid);
    assert!((f.start - 9000.0).abs() < 1.0, "{}", f.start);
    assert!((f.cfo_hz - cfo).abs() < 30.0, "{}", f.cfo_hz);
    assert_eq!(f.det.info, bs);
    assert!(!find_bootstrap(&vec![c32(f32::NAN, 0.0); 40000], 20000.0, None).found);
}
