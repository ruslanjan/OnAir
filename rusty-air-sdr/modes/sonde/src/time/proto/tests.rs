// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
#[test]
fn every_station_round_trips() {
    // a few minutes around the year, DST changes and a leap year
    let times = [
        1780272000i64 + 12 * 3600 + 34 * 60,
        1774746000 - 120,
        1798761540,
        1709208000 + 60 * 7,
    ];
    for st in Station::ALL {
        for &t0 in &times {
            let m = t0 - t0.rem_euclid(60);
            let s = encode_minute(
                st,
                m,
                &EncodeOpts {
                    dut1: -3,
                    ..EncodeOpts::default()
                },
            );
            // HLA sends no year: the hint is the year of the Korean date
            let y = civil(m + if st == Station::Hla { 9 * 3600 } else { 0 }).y;
            let n = st.frame_len();
            for k in 0..60 / n {
                let f = decode_minute(st, &s[k * n..k * n + n], y)
                    .unwrap_or_else(|| panic!("{st:?} {m}"));
                assert_eq!(f.utc_minute, m + 20 * k as i64, "{st:?}");
            }
            // a wrong symbol is refused (or, by chance of the code, still a valid frame of another minute: never this one)
            let mut bad = s.clone();
            bad[25] = if bad[25] == S1 { S0 } else { S1 };
            if st != Station::Bpc {
                assert!(
                    decode_minute(st, &bad, y).is_none_or(|f| f.utc_minute != m),
                    "{st:?}"
                );
            }
        }
    }
    assert!(eu_summer_time(1780272000));
    assert!(!eu_summer_time(1798761540));
    assert_eq!(Station::for_khz(77.5, Station::Msf), Some(Station::Dcf77));
    assert_eq!(Station::for_khz(10000.0, Station::Msf), Some(Station::Wwv));
}
