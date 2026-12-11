// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn c(id: &str) -> &'static ContestDef {
    contest_by_id(id).unwrap()
}

#[test]
fn cut() {
    assert_eq!(cut_numbers("599", false), "5NN");
    assert_eq!(cut_numbers("001", false), "TT1");
    assert_eq!(cut_numbers("150", true), "AET");
    assert_eq!(uncut_numbers("5NN"), "599");
    assert_eq!(uncut_numbers("TT1"), "001");
    assert_eq!(uncut_numbers("ONE"), "ONE");
    assert_eq!(uncut_numbers("NAME"), "NAME");
}

#[test]
fn exchanges() {
    let s = ContestStation {
        my_call: "LY1ABC".into(),
        cq_zone: 15,
        itu_zone: 29,
        my_name: "Kris".into(),
        my_class: "1D".into(),
        my_section: "DX".into(),
        ..Default::default()
    };
    let ww = c("cqww-rtty");
    assert_eq!(exchange_text(ww, &s, 1, "", false), "599 15");
    assert_eq!(
        exchange_text(c("cqwpx-rtty"), &s, 7, "", true),
        "599 007 599 007"
    );
    assert_eq!(exchange_text(c("cqww-cw"), &s, 1, "", false), "5NN 15");
    assert_eq!(exchange_text(c("cqwpx-cw"), &s, 102, "", false), "5NN 1T2");
    assert_eq!(exchange_text(c("arrl-rtty"), &s, 3, "", false), "599 003");
    assert_eq!(
        exchange_text(c("bartg-rtty"), &s, 3, "1234", false),
        "599 003 1234"
    );

    let x = parse_exchange(ww, "LY1ABC DE W1AW 599 05 MA 599 05 MA").unwrap();
    assert!(x.get(F::CqZone) == "5" && x.get(F::State) == "MA");
    let x = parse_exchange(ww, "LY1ABC DL1XYZ 599 14 599 14").unwrap();
    assert!(x.get(F::CqZone) == "14" && x.get(F::State).is_empty());
    assert!(
        parse_exchange(ww, "LY1ABC DL1XYZ 599")
            .unwrap_err()
            .contains("zone")
    );
    let x = parse_exchange(c("cqww-cw"), "TU 5NN 14").unwrap();
    assert!(x.get(F::Rst) == "599" && x.get(F::CqZone) == "14");
    assert_eq!(
        parse_exchange(c("cqwpx-cw"), "5NN 1T2")
            .unwrap()
            .get(F::Serial),
        "102"
    );
    assert_eq!(
        parse_exchange(c("arrl-rtty"), "K1ABC 599 ON ON")
            .unwrap()
            .get(F::StateOrSerial),
        "ON"
    );
    let x = parse_exchange(c("naqp-rtty"), "W9XYZ DE K1ABC BOB MA BOB MA").unwrap();
    assert!(x.get(F::Name) == "BOB" && x.get(F::State) == "MA");
    let x = parse_exchange(c("arrl-fd"), "K1ABC 2A EMA").unwrap();
    assert!(x.get(F::Class) == "2A" && x.get(F::Section) == "EMA");
    assert_eq!(
        parse_exchange(c("iaru-hf"), "599 28")
            .unwrap()
            .get(F::ItuZone),
        "28"
    );
    assert!(parse_exchange(c("iaru-hf"), "599 95").is_err());
    for d in CONTESTS {
        let _ = parse_exchange(d, "\u{0101}\u{0102} 9999999999999 5NN T ;;; 0000");
    }

    let mut log = ContestLog::new(ww);
    let q = ContestQso {
        call: "W1AW".into(),
        band: "20m".into(),
        mode: "RY".into(),
        freq_hz: 14_080_000.0,
        utc: 1_792_670_400.0,
        sent: "599 15".into(),
        rcvd: "599 05 MA".into(),
    };
    assert!(!log.dupe("W1AW", "20m", "RY"));
    log.add(q.clone());
    assert!(
        log.dupe("w1aw", "20m", "RY") && !log.dupe("W1AW", "40m", "RY") && log.next_serial() == 2
    );
    assert_eq!(
        log.cabrillo_line(&q, "LY1ABC"),
        "QSO: 14080 RY 2026-10-22 1200 LY1ABC        599 15     W1AW          599 05 MA"
    );
    let cab = log.cabrillo(&s);
    assert!(cab.contains("CONTEST: CQ-WW-RTTY") && cab.contains("END-OF-LOG:"));
    let m = contest_macros(ww, &s, "W1AW", &exchange_text(ww, &s, 2, "", true));
    assert_eq!(m.len(), 6);
    assert_eq!(m[1].1, "W1AW 599 15 599 15 W1AW\n");
}
