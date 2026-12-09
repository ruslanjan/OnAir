// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn round(s: &str) -> String {
    let b = pack77(s).unwrap_or_else(|| panic!("pack {s}"));
    let mut h = CallHash::default();
    h.add("KH1/KH7Z");
    h.add("PJ4/K1ABC");
    unpack77(&b, Some(&mut h))
}

#[test]
fn messages_round_trip() {
    for m in [
        "CQ K1ABC FN42",
        "K1ABC W9XYZ -12",
        "W9XYZ K1ABC R-05",
        "K1ABC W9XYZ EN37",
        "W9XYZ K1ABC RRR",
        "W9XYZ K1ABC RR73",
        "W9XYZ K1ABC 73",
        "CQ DX G4ABC IO91",
        "CQ 123 K1ABC FN42",
        "CQ TEST DL1XYZ JO62",
        "K1ABC/R W9XYZ FN42",
        "G4ABC/P DL1XYZ R JO62",
        "TNX BOB 73 GL",
        "7123456789ABCDEF01",
        "CQ PJ4/K1ABC",
        "<PJ4/K1ABC> W9XYZ",
        "WA9XYZ KA1ABC R 16A EMA",
        "TU; W9XYZ K1ABC R 579 MA",
        "W9XYZ K1ABC 579 0012",
        "3DA0XYZ K1ABC +03",
    ] {
        assert_eq!(round(m), m, "{m}");
    }
    assert!(pack77("").is_none());
    assert!(pack77("THIS TEXT IS FAR TOO LONG").is_none());
}

#[test]
fn crc_hash_and_grid() {
    assert_eq!(
        call_and_grid("CQ K1ABC FN42"),
        ("K1ABC".into(), "FN42".into())
    );
    assert_eq!(
        call_and_grid("K1ABC W9XYZ EN37"),
        ("W9XYZ".into(), "EN37".into())
    );
    assert_eq!(call_and_grid("K1ABC W9XYZ -12").0, "W9XYZ");
    let (lat, lon) = grid_to_lat_lon("FN42").unwrap();
    assert!((lat - 42.5).abs() < 1e-9 && (lon + 71.0).abs() < 1e-9);
    assert!(grid_to_lat_lon("ZZ99").is_none());
}
