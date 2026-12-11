// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn coding_round_trips() {
    let mut m = [0x2Bu8; 23];
    m[0] = 0x49;
    m[1] = 0x06;
    m[2] = 0x1B;
    let c = xcch_encode(&m);
    let b = xcch_interleave(&c);
    let mut soft = [[0f32; 114]; 4];
    for k in 0..4 {
        for i in 0..114 {
            soft[k][i] = if b[k][i] != 0 { -4.0 } else { 4.0 };
        }
    }
    soft[1][7] = -soft[1][7];
    assert_eq!(xcch_decode(&xcch_deinterleave(&soft)), Some(m));
    let sc = sch_encode(13, 123_456);
    let mut l78 = [0f32; 78];
    for i in 0..78 {
        l78[i] = if sc[i] != 0 { -4.0 } else { 4.0 };
    }
    let (bsic, f) = sch_decode(&l78).unwrap();
    assert_eq!(bsic, 13);
    // the SCH only carries T3' (multiple of 10 + 1)
    assert_eq!(f % 51, 1 + 10 * ((123_456 % 51 - 1) / 10));
}

#[test]
fn fcch_among_fill_that_looks_like_a_carrier() {
    // a strong carrier 10 kHz off: random bursts, one frequency burst, and a long stretch of the bit pattern 0011
    // (the phase turns back and forth: nearly a tone at the carrier, 67.7 kHz below the FCCH tone)
    let mut rng = crate::util::Rng::new(4);
    let mut x = Vec::new();
    let mut burst = |bits: Vec<u8>| x.extend(gmsk_burst(&bits, SPS));
    for part in 0..6 {
        match part {
            2 => burst(vec![0; 148]),
            4 => burst((0..600).map(|i| (i / 2 % 2) as u8).collect()),
            _ => burst((0..148).map(|_| (rng.next_u32() & 1) as u8).collect()),
        }
    }
    let w = 2.0 * PI * 10e3 / STREAM_RATE;
    for (n, v) in x.iter_mut().enumerate() {
        let ph = w * n as f64;
        *v *= Complex32::new(ph.cos() as f32, ph.sin() as f32);
    }
    let h = find_fcch(&x);
    assert_eq!(h.len(), 1, "{h:?}");
    assert!((h[0].freq_err_hz - 10e3).abs() < 300.0, "{h:?}");
}
