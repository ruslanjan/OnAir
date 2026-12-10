// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::util::testutil::*;
const FS: f64 = 12000.0;

fn cyclic_contains(s: &str, w: &str) -> bool {
    !s.is_empty() && format!("{s}{s}").contains(w)
}

#[test]
fn tone_plan_and_round_trip() {
    assert!((tone_hz(-1) - 1076.66).abs() < 0.01 && (tone_hz(42) - 2002.59).abs() < 0.01);
    assert_eq!(message("K1JT W9XYZ 26"), "K1JT W9XYZ 26 ");
    assert_eq!(message("AB"), "AB  ");
    for (off, drift) in [(0.0, 0.0), (-150.0, 0.0), (120.0, 0.0), (40.0, 2.0)] {
        let x = generate("K1JT W9XYZ 26", FS, 4.0, off, 0.5, 0.0, drift);
        let b = decode_block(&x, FS, 200.0).expect("decode");
        let t: String = b.pings.iter().map(|p| p.text.clone()).collect();
        assert!(t.contains("W9XYZ") && t.contains("K1JT"), "{off}: {t}");
        assert!(
            (b.freq_offset_hz - (off + drift * 2.0)).abs() <= 10.0,
            "{off}: {}",
            b.freq_offset_hz
        );
        assert!(
            b.period == 14 && cyclic_contains(&b.averaged, "K1JT W9XYZ 26 "),
            "{} {}",
            b.period,
            b.averaged
        );
    }
}

#[test]
fn noise_sweep() {
    for (snr, need) in [(4.0, 4), (0.0, 3)] {
        let mut ok = 0;
        for seed in 0..4 {
            let mut x = generate("K1JT W9XYZ 26", FS, 3.0, 0.0, 0.5, 0.0, 0.0);
            add_noise_snr(&mut x, FS, snr, 2500.0, seed + 1, 0.125);
            if let Some(b) = decode_block(&x, FS, 200.0) {
                let all: String = b.pings.iter().map(|p| p.text.clone()).collect();
                if (all.contains("W9XYZ") && all.contains("K1JT"))
                    || (b.period == 14 && cyclic_contains(&b.averaged, "K1JT W9XYZ"))
                {
                    ok += 1;
                }
            }
        }
        assert!(ok >= need, "{snr} dB: {ok} of 4");
    }
}

#[test]
fn streaming_ping_and_noise() {
    let mut s = noise_only((20.0 * FS) as usize, 0.10, 5);
    let at = 5.6;
    let p = generate("K1JT W9XYZ 26", FS, 1.0, -50.0, 0.5, 0.0, 0.0);
    let a = (at * FS) as usize;
    for (i, v) in p.iter().enumerate() {
        s[a + i] += v;
    }
    let mut d = Jt6mDecoder::new(FS);
    for c in s.chunks(777) {
        d.feed(c);
    }
    d.flush();
    let r = d.take();
    assert!(!r.is_empty() && r.len() <= 2, "{r:?}");
    let all: String = r.iter().map(|p| p.text.clone()).collect();
    assert!(all.contains("W9XYZ"), "{all}");
    assert!(
        (r[0].start_sec - at).abs() < 0.2 && (r[0].freq_offset_hz + 50.0).abs() < 10.0,
        "{r:?}"
    );
    let mut d = Jt6mDecoder::new(FS);
    d.feed(&noise_only((40.0 * FS) as usize, 0.12, 9));
    d.flush();
    assert!(d.take().is_empty());
    let cw: Vec<f32> = (0..(6.0 * FS) as usize)
        .map(|i| (0.5 * (2.0 * PI * tone_hz(-1) * i as f64 / FS).sin()) as f32)
        .collect();
    assert!(decode_block(&cw, FS, 200.0).is_none());
}
