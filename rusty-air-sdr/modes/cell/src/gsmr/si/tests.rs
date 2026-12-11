// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn freq_lists_round_trip() {
    for l in [
        vec![1u32, 5, 124],
        vec![955, 958, 961, 967, 970, 973],
        vec![0, 20, 975, 1000],
    ] {
        let mut cd = [0u8; 16];
        assert!(encode_freq_list(&l, &mut cd), "{l:?}");
        let mut want = l.clone();
        want.sort_unstable();
        assert_eq!(decode_freq_list(&cd).unwrap(), want);
    }
    let s = Si3 {
        cell_id: 12001,
        lai: Lai {
            mcc: 1,
            mnc: 1,
            mnc_digits: 2,
            lac: 4711,
        },
        ..Si3::default()
    };
    let b = parse_bcch(&encode_si3(&s)).unwrap();
    assert_eq!(b.si3, s);
}
