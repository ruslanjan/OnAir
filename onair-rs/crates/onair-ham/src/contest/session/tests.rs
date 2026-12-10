// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn qso(call: &str, band: &str, mode: &str, rcvd: &str, s: &mut ContestSession) -> LogQso {
    let mut q = LogQso {
        call: call.into(),
        band: band.into(),
        mode: mode.into(),
        freq_hz: 14.080e6,
        start_utc: 1_794_485_100.0,
        ..Default::default()
    };
    s.apply(&mut q, rcvd, "1205");
    q
}

#[test]
fn serials_dupes_sheet_and_cabrillo() {
    let mut s = ContestSession {
        on: true,
        def_id: "cqwpx-rtty".into(),
        ..Default::default()
    };
    s.station.my_call = "LY1ABC".into();
    s.header.operators = "ly1abc".into();
    assert_eq!(s.sent(""), "599 001");
    let log = vec![
        qso("W9XYZ", "20m", "RTTY", "599 12", &mut s),
        qso("G4ABC", "20m", "RTTY", "599 3", &mut s),
        qso("W9XYZ/P", "40m", "RTTY", "599 40", &mut s),
    ];
    assert_eq!(
        (
            log[0].rst_sent.as_str(),
            log[0].stx.as_str(),
            log[0].srx.as_str()
        ),
        ("599", "001", "12")
    );
    assert_eq!(log[2].stx, "003");
    assert_eq!(s.next_serial, 4);
    assert_eq!(log[0].contest_id, "CQ-WPX-RTTY");
    assert!(s.dupe(&log, "W9XYZ", "20m", "RTTY"));
    assert!(!s.dupe(&log, "W9XYZ", "15m", "RTTY"));
    assert!(!s.dupe(&log, "W9XYZ", "20m", "CW"));
    let sheet = s.sheet(&log);
    assert_eq!(sheet[0].0, "40m");
    assert_eq!(sheet[1].1, vec!["G4ABC", "W9XYZ"]);
    s.next_serial = 1;
    s.resume(&log);
    assert_eq!(s.next_serial, 4);
    let cab = s.cabrillo(&log);
    assert!(cab.starts_with("START-OF-LOG: 3.0\n"));
    assert!(cab.contains(
        "CONTEST: CQ-WPX-RTTY\nCALLSIGN: LY1ABC\nCATEGORY: SINGLE-OP ALL LOW\nOPERATORS: LY1ABC\n"
    ));
    assert!(
        cab.contains("QSO: 14080 RY 2026-11-12 1205 LY1ABC        599 001    W9XYZ         599 12")
    );
    assert!(cab.ends_with("END-OF-LOG:\n"));
    // WPX: the prefixes W9 and G4, 3 QSOs
    let sc = score(&s.contest_log(&log));
    assert_eq!((sc.qsos, sc.mults, sc.total), (3, 2, 6));
    // contest mode off: nothing changes
    s.on = false;
    let mut q = LogQso::default();
    s.apply(&mut q, "", "");
    assert!(q.contest_id.is_empty());
}

#[test]
fn zones_and_generic() {
    let mut s = ContestSession {
        on: true,
        def_id: "cqww-cw".into(),
        ..Default::default()
    };
    s.station.cq_zone = 15;
    assert_eq!(s.sent(""), "5NN 15");
    let log = vec![
        qso("W9XYZ", "20m", "CW", "599 04", &mut s),
        qso("K1ABC", "20m", "CW", "599 5", &mut s),
        qso("K1ABC", "40m", "CW", "599 5", &mut s),
        qso("K1ABC", "40m", "CW", "599 5", &mut s),
    ];
    let sc = score(&s.contest_log(&log));
    assert_eq!((sc.qsos, sc.dupes, sc.mults, sc.total), (3, 1, 3, 9));
    // the generic serial contest: no multipliers
    let mut g = ContestSession {
        on: true,
        ..Default::default()
    };
    let log = vec![qso("W9XYZ", "20m", "FT8", "", &mut g)];
    assert_eq!(log[0].contest_id, "DX");
    assert!(g.cabrillo(&log).contains("CONTEST: DX\n"));
    assert_eq!(score(&g.contest_log(&log)).total, 1);
    assert_eq!(wpx_prefix("2E0XYZ/P"), "2E0");
    assert_eq!(cabrillo_mode("usb"), "PH");
}
