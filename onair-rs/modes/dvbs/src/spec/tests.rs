// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::signal::{Signal, SignalConfig};

#[test]
fn finds_carrier_and_rate() {
    let c = SignalConfig {
        sample_rate: 10e6,
        symbol_rate: 3e6,
        esn0_db: 10.0,
        cfo_hz: 1.2e6,
        ..Default::default()
    };
    let mut st = 1u32;
    let mut sig = Signal::new(
        c,
        Box::new(move |o: &mut [Complex32]| {
            for v in o.iter_mut() {
                st = st.wrapping_mul(1103515245).wrapping_add(12345);
                *v = Complex32::new(
                    if st & 0x10000 != 0 { 0.707 } else { -0.707 },
                    if st & 0x20000 != 0 { 0.707 } else { -0.707 },
                );
            }
        }),
    );
    let mut x = vec![Complex32::new(0.0, 0.0); 1 << 18];
    sig.generate(&mut x);
    let mut s = SpectrumEstimator::new(10e6, 4096);
    s.push(&x);
    let r = s.analyse(None);
    assert!(r.valid);
    assert!((r.center_hz - 1.2e6).abs() < 30e3, "{r:?}");
    assert!((r.rate_hz / 3e6 - 1.0).abs() < 0.03, "{r:?}");
    let rc = cyclic_rate(&x, 10e6, r.center_hz, r.rate_hz, 1 << 18, 12.0, 0.6);
    assert!((rc / 3e6 - 1.0).abs() < 0.001, "{rc}");
}
