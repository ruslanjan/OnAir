// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn layouts_build() {
    for tm in 1..=3 {
        for sm in SPECTRUM_MODES {
            assert!(layout_for(tm, sm).is_some(), "tm {tm} sm {sm}");
        }
    }
}

#[test]
fn si_round_trip_through_the_code() {
    let si = SysInfo {
        spec: 9,
        frame: 2,
        subframe: 3,
        alloc: 2,
        msd_mod: 1,
        rate_hi: 2,
        ..Default::default()
    };
    let b = si_to_bits(&si);
    assert_eq!(si_from_bits(&b), Some(si));
    let mut code = [0u8; SI_CODED];
    conv_encode(&b, &mut code);
    let mut llr: Vec<f32> = code
        .iter()
        .map(|&c| if c == 0 { 4.0 } else { -4.0 })
        .collect();
    for i in (0..llr.len()).step_by(7) {
        llr[i] = -llr[i] * 0.5;
    }
    assert_eq!(conv_decode(&llr, SI_BITS), b.to_vec());
}
