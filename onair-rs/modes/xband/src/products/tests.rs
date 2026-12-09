// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Products made from the channels of a pass (port of core/src/xband/xband_products.cpp): colour composites
// and, for AVHRR, brightness temperature maps from the instrument's own calibration. AVHRR is calibrated from
// its on-board black body and space views (NOAA KLM User's Guide method), coefficients from SatDump's
// resources/calibration/AVHRR.json (GPL-3.0, Copyright Aang23 and contributors). MODIS and VIIRS are not
// calibrated here, so their band differences are relative contrast only ("uncalibrated").

use super::*;

#[test]
fn black_body_count_gives_black_body_temperature() {
    let mut cal = AvhrrCal::default();
    let mut w = vec![0u16; 10400];
    for (k, v) in [300u16, 301, 302].iter().enumerate() {
        w[10297 + k] = *v;
    }
    for i in 0..10 {
        for j in 0..3 {
            w[10305 + 5 * i + j + 2] = 400;
            w[5 * i + j + 2] = 985;
        }
    }
    cal.set_line(0, false, &w);
    let tbb = (276.5853 + 276.5335 + 276.5721) / 3.0 + 0.05102 * 301.0 + 1.5e-06 * 301.0 * 301.0;
    let t4 = avhrr_temperature(&cal, 0, 1, 400.0);
    let t5 = avhrr_temperature(&cal, 0, 2, 400.0);
    assert!(
        (t4 - tbb).abs() < 2.0 && (t5 - tbb).abs() < 2.0,
        "{t4} {t5} {tbb}"
    );
    assert_eq!(avhrr_temperature(&cal, 5, 1, 400.0), 0.0);
    cal.set_line(1 << 30, false, &w);
    assert!(cal.lines.len() <= CAL_MAX);
}
