// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn first10(c: &[u8; CHIPS]) -> u32 {
    c[..10].iter().fold(0, |v, &b| (v << 1) | u32::from(b))
}

#[test]
fn delay_codes_match_the_gps_tap_codes() {
    // PRN 1 is G2 delay 5, PRN 2 delay 6, PRN 19 delay 471 (IS-GPS-200 Table 3-I)
    for (prn, d) in [(1u8, 5usize), (2, 6), (19, 471)] {
        let want = rusty_air_sdr_mode_gnss::codes::ca_code(prn).unwrap();
        assert_eq!(l1_code_delay(d), want, "PRN {prn}");
    }
    // SBAS first chips (octal), from the PRN code assignment table
    assert_eq!(first10(&sbas_code(120).unwrap()), 0o1106 ^ 0o1777);
    assert!(sbas_code(119).is_none() && sbas_code(159).is_none());
}

#[test]
fn navic_codes_check_column() {
    // Table 7, the "first 10 chips in octal" column of the ICD (L5)
    let want = [
        0o130, 0o1731, 0o713, 0o1215, 0o117, 0o1624, 0o1753, 0o1317, 0o1547, 0o233, 0o1663, 0o203,
        0o455, 0o1025,
    ];
    for (p, w) in want.iter().enumerate() {
        assert_eq!(
            first10(&navic_code(p as u8 + 1).unwrap()),
            *w,
            "PRN {}",
            p + 1
        );
    }
    assert!(navic_code(0).is_none() && navic_code(15).is_none());
}
