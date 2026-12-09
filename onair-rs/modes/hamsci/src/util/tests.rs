// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn fano_round_trip() {
    let data: Vec<u8> = (0..42).map(|i| ((i * 7 + 3) % 5 == 0) as u8).collect();
    let mut reg = 0u32;
    let mut llr = Vec::new();
    for i in 0..73 {
        let b = if i < 42 { data[i] } else { 0 };
        reg = (reg << 1) | u32::from(b);
        let (p, q) = conv_bits(reg);
        llr.push(if p == 1 { 3.0 } else { -3.0 });
        llr.push(if q == 1 { 3.0 } else { -3.0 });
    }
    assert_eq!(fano(&llr, 73, 42, 100_000).unwrap(), data);
    assert!(fano(&llr[..10], 73, 42, 100).is_none());
}

#[test]
fn morse_and_pictures() {
    assert_eq!(
        morse_tokens("cq  de <SK>"),
        vec!["C", "Q", " ", "D", "E", " ", "<SK>"]
    );
    assert_eq!(morse_decode("-.-."), Some("C"));
    let img = spectrogram("k", "t", &[vec![0.0, 1.0], vec![2.0]], 0.0, 2.0).unwrap();
    assert!(img.is_valid());
    let p = line_plot("p", "t", &[&[1.0, f32::NAN, 3.0]], 50, 20).unwrap();
    assert!(p.is_valid());
    assert!(line_plot("p", "t", &[&[]], 50, 20).is_none());
}
