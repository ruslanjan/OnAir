// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

const CSV: &str = "\u{feff}$ICAO,$Registration,$Operator,$Type,$ICAO Type,#CMPG,$Tag 1,$#Tag 2,$#Tag 3,Category,$#Link\r\n\
ae01c5,92-9000,United States Air Force,\"Boeing VC-25A, 747\",B742,Mil,Air Force One,VIP,,USAF,https://example.org\r\n\
43C6F4,ZZ336,Royal Air Force,Airbus Voyager,A332,Mil,Tanker,,,Royal Air Force,\r\n\
43c6f4,ZZ336,Royal Air Force,Airbus Voyager,A332,Mil,Tanker,,,Royal Air Force,\r\n\
4B7F4A,T-785,Swiss Air Force,Dassault Falcon 900,F900,Gov,VIP,,,,\r\n\
\r\n\
XYZ,bad,,,,,,,,,\r\n";

#[test]
fn the_file_becomes_one_list_for_each_category() {
    let v = parse_plane_alert(CSV).unwrap();
    assert_eq!(v.len(), 4);
    assert_eq!(
        (v[0].icao, v[0].kind.as_str(), v[0].category.as_str()),
        (0xAE01C5, "Boeing VC-25A, 747", "USAF")
    );
    assert_eq!(v[0].tags, ["Air Force One", "VIP"]);
    let lists = plane_alert_lists(&v);
    let names: Vec<&str> = lists.iter().map(|l| l.name.as_str()).collect();
    assert_eq!(
        names,
        [
            "plane-alert: Royal Air Force",
            "plane-alert: USAF",
            "plane-alert: Uncategorised"
        ]
    );
    assert_eq!(
        lists[0].values,
        ["43C6F4"],
        "the same address two times is one entry"
    );
    assert!(
        lists
            .iter()
            .all(|l| !l.enabled && l.kind == Kind::Aircraft && is_plane_alert_list(l))
    );
    assert!(parse_plane_alert("").is_err());
    assert!(
        parse_plane_alert("a,b\n1,2\n")
            .unwrap_err()
            .contains("ICAO")
    );
    assert!(
        parse_plane_alert("$ICAO,Category\n")
            .unwrap_err()
            .contains("no aircraft")
    );
}

#[test]
fn a_new_import_keeps_the_categories_that_were_on() {
    let mut lists = vec![List {
        id: "mine".into(),
        name: "My planes".into(),
        values: vec!["3C6444".into()],
        ..List::default()
    }];
    let n = replace_plane_alert_lists(
        &mut lists,
        plane_alert_lists(&parse_plane_alert(CSV).unwrap()),
    );
    assert_eq!((n, lists.len()), (3, 4));
    lists[2].enabled = true; // USAF
    replace_plane_alert_lists(
        &mut lists,
        plane_alert_lists(&parse_plane_alert(CSV).unwrap()),
    );
    assert_eq!(lists.len(), 4);
    assert_eq!(lists[0].name, "My planes");
    let usaf = lists.iter().find(|l| l.name.ends_with("USAF")).unwrap();
    assert!(usaf.enabled);

    // a long list matches by binary search, without case
    let plane = Event::new("adsb.decode")
        .str("hex", "ae01c5")
        .str("callsign", "SAM28000");
    assert_eq!(
        match_list(usaf, &plane),
        Some(("AE01C5".into(), "ae01c5".into()))
    );
    let other = Event::new("adsb.decode").str("hex", "3C6444");
    assert_eq!(match_list(usaf, &other), None);
}
