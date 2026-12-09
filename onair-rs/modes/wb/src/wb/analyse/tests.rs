// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::wb::Kind;
use crate::wb::signal::{GenSpec, generate};

#[test]
fn tones_peaks_and_levels() {
    let rate = 48_000.0;
    let f = [1234.5, -7000.0, 15000.0];
    let a = [0.1f64, 0.03, 0.01];
    let x: Vec<Complex32> = (0..1 << 18)
        .map(|i| {
            let mut v = Complex32::default();
            for k in 0..3 {
                let p = 2.0 * std::f64::consts::PI * f[k] * i as f64 / rate;
                v += Complex32::new((a[k] * p.cos()) as f32, (a[k] * p.sin()) as f32);
            }
            v
        })
        .collect();
    let m = spectrum_measure(&x, rate, 8192, Win::Hann, 0.0, 0.0).unwrap();
    assert!(m.peaks.len() >= 3);
    for k in 0..3 {
        assert!((m.peaks[k].freq_hz - f[k]).abs() < 3.0, "{:?}", m.peaks[k]);
        assert!(
            (m.peaks[k].level_db - 20.0 * a[k].log10()).abs() < 1.0,
            "{:?}",
            m.peaks[k]
        );
    }
    let m = spectrum_measure(&x, rate, 8192, Win::Hann, 5000.0, 20000.0).unwrap();
    assert!((m.peaks[0].freq_hz - 15000.0).abs() < 3.0);
}

/// Symbol rates of 2-FSK, 4-FSK, GMSK, OOK, BPSK, QPSK, 8PSK, 16-QAM within 2 % at 37 dB Es/N0
/// (25 dB over the whole band, as the C++ test: no band filter here).
#[test]
fn symbol_rates() {
    let cases = [
        (Kind::Fsk2, 19200.0, 1200.0),
        (Kind::Fsk4, 38400.0, 2400.0),
        (Kind::Gmsk, 38400.0, 2400.0),
        (Kind::Ask, 16000.0, 1000.0),
        (Kind::Bpsk, 38400.0, 2400.0),
        (Kind::Qpsk, 38400.0, 2400.0),
        (Kind::Psk8, 38400.0, 2400.0),
        (Kind::Qam16, 38400.0, 2400.0),
    ];
    for (kind, rate, baud) in cases {
        let r = generate(&GenSpec {
            kind,
            rate,
            baud,
            nbits: 8000,
            snr_db: 37.0,
            differential: true,
            ..GenSpec::default()
        });
        let e = estimate_symbol_rate(&r.x, rate).unwrap_or_else(|| panic!("{kind:?}: none"));
        assert!(
            (e.baud - baud).abs() < 0.02 * baud,
            "{kind:?}: {} vs {baud} ({})",
            e.baud,
            e.method
        );
    }
    assert!(estimate_symbol_rate(&[Complex32::default(); 100], 1e3).is_none());
}

#[test]
fn a_burst_between_noise() {
    let r = generate(&GenSpec {
        kind: Kind::Fsk2,
        rate: 19200.0,
        baud: 1200.0,
        nbits: 600,
        snr_db: 25.0,
        lead_s: 0.2,
        tail_s: 0.3,
        ..GenSpec::default()
    });
    let blk = 16;
    let p: Vec<f32> =
        r.x.chunks_exact(blk)
            .map(|c| db(c.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / blk as f64) as f32)
            .collect();
    let (b, _, duty) = detect_bursts(&p, blk as f64 / r.rate, 0.0);
    assert_eq!(b.len(), 1, "{b:?}");
    let len = (r.signal_end - r.signal_start) as f64 / r.rate;
    assert!((b[0].start_s - 0.2).abs() < 0.01);
    assert!((b[0].len_s - len).abs() < 0.03 * len);
    assert!(duty > 0.4 && duty < 0.6, "duty {duty}");
}
