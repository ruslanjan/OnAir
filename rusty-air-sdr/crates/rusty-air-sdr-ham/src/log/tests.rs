// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

const T0: f64 = 1_792_672_496.0;

fn mk(call: &str, mhz: f64, mode: &str, utc: f64, grid: &str) -> LogQso {
    LogQso {
        call: call.into(),
        freq_hz: mhz * 1e6,
        mode: mode.into(),
        start_utc: utc,
        grid: grid.into(),
        my_call: "LY1ABC".into(),
        my_grid: "KO24".into(),
        ..LogQso::default()
    }
}

fn dupe(b: &Logbook, call: &str, band: &str, mode: &str) -> bool {
    b.find_dupe(call, band, mode, true, true, 0.0, 0.0, 0)
        .is_some()
}

#[test]
fn edit_undo_redo_dupes_search_import() {
    let mut b = Logbook::new();
    let a = b.add(mk("k1abc", 14.074, "ft8", T0, "fn42"));
    let c = b.add(mk("JA1XYZ", 7.074, "FT8", T0 + 600.0, "PM95"));
    let qa = b.find(a).unwrap();
    assert!(qa.call == "K1ABC" && qa.band == "20m" && qa.grid == "FN42" && qa.mode == "FT8");
    assert_eq!(b.find(c).unwrap().band, "40m");
    let mut e = b.find(a).unwrap().clone();
    e.rst_sent = "-10".into();
    e.name = "John".into();
    assert!(b.update(&e));
    assert_eq!(b.undo_label(), "Undo edit K1ABC");
    assert!(b.undo() && b.find(a).unwrap().name.is_empty());
    assert!(b.redo() && b.find(a).unwrap().name == "John");
    assert!(b.remove(a) && b.len() == 1 && b.find(a).is_none());
    assert!(b.undo() && b.len() == 2 && b.index_of(a) == Some(0));
    assert!(b.undo() && b.find(a).unwrap().name.is_empty());
    assert!(b.undo() && b.len() == 1);
    assert!(b.redo() && b.len() == 2 && b.redo() && b.find(a).unwrap().name == "John");
    assert!(b.redo() && b.len() == 1 && !b.redo());
    assert!(b.undo() && b.len() == 2);
    let bad = LogQso {
        id: 999,
        ..LogQso::default()
    };
    assert!(!b.update(&bad) && !b.remove(999));
    b.add(mk("G4ABC", 21.074, "FT8", T0 + 1200.0, ""));
    assert!(!b.can_redo());

    assert!(dupe(&b, "K1ABC/P", "20m", "FT8"));
    assert!(!dupe(&b, "K1ABC", "40m", "FT8"));
    assert!(
        b.find_dupe("K1ABC", "40m", "FT8", false, true, 0.0, 0.0, 0)
            .is_some()
    );
    assert!(!dupe(&b, "K1ABC", "20m", "FT4"));
    assert!(
        b.find_dupe("K1ABC", "20m", "FT4", true, false, 0.0, 0.0, 0)
            .is_some()
    );
    assert!(
        b.find_dupe("K1ABC", "20m", "FT8", true, true, T0 + 30.0, 60.0, 0)
            .is_some()
    );
    assert!(
        b.find_dupe("K1ABC", "20m", "FT8", true, true, T0 + 3600.0, 60.0, 0)
            .is_none()
    );
    assert!(
        b.find_dupe("K1ABC", "20m", "FT8", true, true, 0.0, 0.0, a)
            .is_none()
    );
    b.add(mk("W1AW", 14.2, "USB", T0 + 2000.0, ""));
    assert!(dupe(&b, "W1AW", "20m", "SSB"));

    assert_eq!(b.search("k1abc").len(), 1);
    assert_eq!(b.search("JOHN").len(), 1);
    assert_eq!(b.search("band:40m").len(), 1);
    assert_eq!(b.search("mode:FT8").len(), 3);
    assert_eq!(b.search("ft8 20m").len(), 1);
    assert_eq!(b.search("20261022").len(), b.len());
    assert_eq!(b.search("").len(), b.len());
    assert!(b.search("nobody").is_empty() && b.search("band:4").is_empty());
    assert_eq!(b.search("")[0], b.len() - 1);

    let other = "Exported by SomeLogger\n<ADIF_VER:5>3.1.4 <PROGRAMID:4>Test\n<EOH>\n\
            <call:5>DL1AA <qso_date:8:d>20261021 <time_on:4>2358 <time_off:4>0002 <band:3>40M <mode:3>SSB <freq:5>7.150 <qsl_rcvd:1>Y\n<eor>\n\
            <CALL:5>K1ABC <QSO_DATE:8>20261022 <TIME_ON:6>123456 <BAND:3>20m <MODE:3>FT8 <EOR>\n\
            <CALL:2>XX <QSO_DATE:8>20261022 <EOR>\n\
            <CALL:6>OH2ABC <QSO_DATE:8>20261022 <TIME_ON:4>1300 <FREQ:6>50.313 <MODE:3>FT8";
    let before = b.len();
    let r = b.import_adif(other, true);
    assert_eq!(
        r,
        ImportResult {
            added: 2,
            dupes: 1,
            bad: 1
        }
    );
    let dl = b.search("call:DL1AA");
    assert_eq!(dl.len(), 1);
    let q = &b.qsos()[dl[0]];
    assert!(q.band == "40m" && q.mode == "SSB" && q.qsl_rcvd && q.end_utc - q.start_utc == 240.0);
    assert_eq!(b.qsos()[b.search("call:OH2ABC")[0]].band, "6m");
    assert!(b.undo() && b.len() == before);
    assert!(b.redo() && b.len() == before + 2);

    let dir = std::env::temp_dir().join(format!("rusty-air-sdr-ham-log-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("log.adi");
    b.save(&path).unwrap();
    let mut l2 = Logbook::new();
    l2.load(&path).unwrap();
    assert_eq!(l2.export_adif(), b.export_adif());
    let _ = std::fs::remove_dir_all(&dir);
    let mut none = Logbook::new();
    none.load(&dir.join("missing.adi")).unwrap();
    assert!(none.is_empty());
}

#[test]
fn enrich_fills_fields() {
    let mut en = Logbook::new();
    en.enrich = Some(Box::new(|q: &mut LogQso| {
        if q.dxcc == 0 && q.call.starts_with("LY") {
            q.dxcc = 146;
            q.cqz = 15;
        }
    }));
    en.add(mk("LY2XX", 3.573, "FT8", T0, ""));
    assert_eq!((en.qsos()[0].dxcc, en.qsos()[0].cqz), (146, 15));
}

#[test]
fn awards_stats_worked() {
    let mut log = vec![
        mk("K1ABC", 14.074, "FT8", T0, "FN42"),
        mk("W6XYZ", 7.074, "FT8", T0 + 100.0, "CM87"),
        mk("KL7AA", 14.2, "SSB", T0 + 200.0, ""),
        mk("JA1XYZ", 21.074, "CW", T0 + 300.0, "PM95"),
    ];
    log[0].dxcc = 291;
    log[0].state = "MA".into();
    log[0].qsl_rcvd = true;
    log[0].cqz = 5;
    log[1].dxcc = 291;
    log[1].state = "CA".into();
    log[2].dxcc = 6;
    log[3].dxcc = 339;
    log[3].country = "Japan".into();
    log[3].cqz = 25;
    for q in &mut log {
        tidy(q);
    }
    let was = award_table(&log, Award::Was, "", "");
    assert_eq!((was.worked, was.confirmed, was.total), (3, 1, 50));
    assert_eq!(
        was.rows.iter().map(|r| r.key.as_str()).collect::<Vec<_>>(),
        ["AK", "CA", "MA"]
    );
    let dx = award_table(&log, Award::Dxcc, "", "");
    assert_eq!(dx.worked, 3);
    assert_eq!(dx.bands, ["40m", "20m", "15m"]);
    assert_eq!(dx.per_band["20m"], (2, 1));
    let dig = award_table(&log, Award::Dxcc, "DIGI", "");
    assert_eq!(dig.worked, 1);
    let cq = award_table(&log, Award::Cqz, "", "");
    assert_eq!(cq.rows[0].key, "5");
    let g = award_table(&log, Award::Grid, "", "20m");
    assert_eq!(g.worked, 1);
    assert_eq!(g.rows[0].by_band["20m"], Mark::Confirmed);

    let s = log_stats(&log, "KO24");
    assert_eq!(
        (s.qsos, s.calls, s.dxcc, s.grids, s.confirmed),
        (4, 4, 3, 3, 1)
    );
    assert_eq!(s.best_call, "W6XYZ");
    assert_eq!(s.qso_per_hour_last, 4);

    let w = WorkedIndex::build(&log);
    let m = w.mark("K1ABC/P", "FN42", "20m", "FT8", "291");
    assert!(m.worked_call && m.worked_call_band && !m.new_dxcc && !m.new_grid);
    let m = w.mark("DL1AA", "JO62", "20m", "FT8", "230");
    assert!(!m.worked_call && m.new_dxcc && m.new_dxcc_band && m.new_grid);
    let m = w.mark("JA2AA", "PM95", "20m", "FT8", "339");
    assert!(!m.new_dxcc && m.new_dxcc_band && !m.new_grid && m.new_grid_band);
    assert_eq!(w.mark("", "", "", "", ""), DecodeMarks::default());
}
