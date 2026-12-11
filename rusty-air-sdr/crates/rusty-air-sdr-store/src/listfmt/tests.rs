// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn rep() -> LoadReport {
    LoadReport::default()
}

#[test]
fn sdrpp() {
    let text = r#"{"bookmarkDisplayMode":1,"lists":{"Air":{"showOnWaterfall":true,"bookmarks":{
            "Tower":{"bandwidth":8333.0,"frequency":118100000.0,"mode":2},
            "Bad":{"frequency":"x"}}},
            "Broadcast":{"bookmarks":{"Radio 1":{"bandwidth":200000.0,"frequency":99500000.0,"mode":1}}}},
            "selectedList":"Air"}"#;
    assert_eq!(detect(text), ListFormat::SdrppJson);
    let mut r = rep();
    let v = parse_list(text, ListFormat::Unknown, &mut r, "");
    assert_eq!((v.len(), r.skipped), (2, 1));
    let tower = v.iter().find(|m| m.name == "Tower").unwrap();
    assert_eq!(tower.freq_hz, 118_100_000);
    assert_eq!(tower.options["demod"], "am");
    assert_eq!(tower.group, "Air");
    let r1 = v.iter().find(|m| m.name == "Radio 1").unwrap();
    assert_eq!(r1.mode, "fm");
    assert_eq!(r1.options["demod"], "wfm");
    // round trip
    let out = write_list(&v, ListFormat::SdrppJson);
    let mut r = rep();
    let back = parse_list(&out, ListFormat::Unknown, &mut r, "");
    assert_eq!(back.len(), 2);
    // same names in one list get a number
    let twice = vec![v[0].clone(), v[0].clone()];
    let out = write_list(&twice, ListFormat::SdrppJson);
    assert!(out.contains("(2)"));
}

#[test]
fn sdrsharp() {
    let text = r#"<?xml version="1.0"?>
<ArrayOfMemoryEntry xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance">
  <MemoryEntry>
    <IsFavourite>true</IsFavourite>
    <Name>Repeater &amp; co</Name>
    <Frequency>145600000</Frequency>
    <DetectorType>NFM</DetectorType>
    <Shift>-600000</Shift>
    <FilterBandwidth>12500</FilterBandwidth>
    <GroupName>Ham</GroupName>
    <Notes />
  </MemoryEntry>
  <MemoryEntry><Name>no freq</Name></MemoryEntry>
</ArrayOfMemoryEntry>"#;
    assert_eq!(detect(text), ListFormat::SdrSharpXml);
    let mut r = rep();
    let v = parse_list(text, ListFormat::Unknown, &mut r, "");
    assert_eq!((v.len(), r.skipped), (1, 1));
    let m = &v[0];
    assert_eq!(m.name, "Repeater & co");
    assert!(m.favourite);
    assert_eq!(m.options["offsetHz"], "-600000");
    assert_eq!(m.mode, "fm");
    let out = write_list(&v, ListFormat::SdrSharpXml);
    let back = parse_list(&out, ListFormat::Unknown, &mut rep(), "");
    assert_eq!(back[0].name, m.name);
    assert_eq!(back[0].options, m.options);
    assert_eq!(back[0].group, "Ham");
}

#[test]
fn chirp() {
    let text = "Location,Name,Frequency,Duplex,Offset,Tone,rToneFreq,cToneFreq,DtcsCode,DtcsPolarity,Mode,TStep,Skip,Comment\r\n\
                    0,RPT1,145.600000,-,0.600000,Tone,88.5,88.5,023,NN,FM,12.50,,Local\r\n\
                    1,Simplex,145.500000,,0.000000,,88.5,88.5,023,NN,NFM,12.50,S,\r\n\
                    2,bad,,,,,,,,,,,,\r\n";
    assert_eq!(detect(text), ListFormat::ChirpCsv);
    let mut r = rep();
    let v = parse_list(text, ListFormat::Unknown, &mut r, "Radio");
    assert_eq!((v.len(), r.skipped), (2, 1));
    assert_eq!(v[0].options["duplex"], "-");
    assert_eq!(v[0].options["offsetHz"], "600000");
    assert_eq!(v[0].options["tone"], "Tone");
    assert!(v[0].scan && !v[1].scan);
    assert_eq!(v[0].group, "Radio");
    let out = write_list(&v, ListFormat::ChirpCsv);
    let back = parse_list(&out, ListFormat::Unknown, &mut rep(), "Radio");
    assert_eq!(back[0].options["duplex"], "-");
    assert_eq!(back[0].options["offsetHz"], "600000");
    assert_eq!(back[0].freq_hz, 145_600_000);
    assert!(!back[1].scan);
}

#[test]
fn plain_csv() {
    let text = "Group;Name;Frequency (Hz);Mode;Bandwidth (Hz);Comment\n\
                    Air;Tower;118100000;AM;8,33;main\n\
                    ;x;;;;\n";
    assert_eq!(detect(text), ListFormat::SdrCsv);
    let mut r = rep();
    let v = parse_list(text, ListFormat::Unknown, &mut r, "");
    assert_eq!((v.len(), r.skipped), (1, 1));
    assert_eq!(v[0].bandwidth_hz, 8330.0);
    assert_eq!(v[0].mode, "");
    assert_eq!(v[0].options["demod"], "am");
    let out = write_list(&v, ListFormat::SdrCsv);
    assert!(out.starts_with(SDR_CSV_HEADER));
    assert_eq!(
        parse_list(&out, ListFormat::Unknown, &mut rep(), "").len(),
        1
    );
}

#[test]
fn rusty_air_sdr_formats_detected() {
    let mut b = MemoryBank::default();
    b.add(Memory::new("a", 1_000_000, "am"), DupPolicy::Keep, 1);
    assert_eq!(detect(&b.to_json()), ListFormat::RustyAirSdrJson);
    assert_eq!(detect(&b.to_csv()), ListFormat::RustyAirSdrCsv);
    assert_eq!(detect("145.5,Calling"), ListFormat::RustyAirSdrCsv);
    assert_eq!(detect(""), ListFormat::Unknown);
    assert_eq!(detect("<html>"), ListFormat::Unknown);
    for f in ListFormat::ALL {
        let out = write_list(b.all(), f);
        let v = parse_list(&out, ListFormat::Unknown, &mut rep(), "");
        assert_eq!(v.len(), 1, "{f:?}");
        assert_eq!(v[0].freq_hz, 1_000_000, "{f:?}");
    }
}

#[test]
fn preview_and_merge() {
    let mut bank = MemoryBank::default();
    let mut m = Memory::new("Old", 145_500_000, "fm");
    m.favourite = true;
    m.tags = "ham".into();
    bank.add(m, DupPolicy::Keep, 1);
    let text = "name,frequency_mhz,mode,tags,notes,favourite\n\
                    New,145.5,fm,\"ham, calling\",note,\n\
                    Other,433.5,fm,,,\n\
                    Again,433.5,fm,,,\n";
    let p = preview_import(&bank, text, ListFormat::Unknown, "");
    assert_eq!((p.fresh, p.duplicates), (1, 2));
    let mut b1 = bank.clone();
    let r = apply_import(&mut b1, &p, MergeRule::KeepExisting);
    assert_eq!(
        r,
        ImportResult {
            added: 1,
            merged: 0,
            left: 2
        }
    );
    let mut b2 = bank.clone();
    let r = apply_import(&mut b2, &p, MergeRule::Replace);
    assert_eq!((r.added, r.merged), (1, 2));
    assert_eq!(b2.all()[0].name, "New");
    assert!(b2.all()[0].favourite);
    let mut b3 = bank.clone();
    apply_import(&mut b3, &p, MergeRule::FillEmpty);
    assert_eq!(b3.all()[0].name, "Old");
    assert_eq!(b3.all()[0].notes, "note");
    assert_eq!(b3.all()[0].tags, "ham, calling");
    let mut b4 = bank.clone();
    let mut p2 = p.clone();
    p2.rows[1].take = false;
    let r = apply_import(&mut b4, &p2, MergeRule::KeepBoth);
    assert_eq!((r.added, r.left), (2, 1));
}

#[test]
fn my_lists() {
    let mut bank = MemoryBank::default();
    for (n, g, fav) in [
        ("a", "X", true),
        ("b", "Y", true),
        ("c", "", false),
        ("d", "X", false),
    ] {
        let mut m = Memory::new(n, 1_000_000 + n.len() as u64, "am");
        m.group = g.into();
        m.favourite = fav;
        bank.add(m, DupPolicy::Keep, 1);
    }
    let mut ls = ListSet::default();
    ls.sync(&bank);
    assert_eq!(ls.lists().len(), 2);
    assert!(ls.move_to(1, 0));
    let all = MemoryQuery::default();
    let names =
        |v: Vec<usize>| -> Vec<String> { v.iter().map(|&i| bank.all()[i].name.clone()).collect() };
    assert_eq!(names(ls.visible(&bank, &all)), ["b", "a", "d", "c"]);
    ls.set_enabled("Y", false);
    assert_eq!(names(ls.quick_tune(&bank, 5)), ["a"]);
    let json = ls.to_json();
    let mut ls2 = ListSet::default();
    assert!(ls2.from_json(&json));
    assert_eq!(ls2.lists(), ls.lists());
    assert!(ls.rename(&mut bank, "X", "Z"));
    assert_eq!(bank.all()[3].group, "Z");
    assert!(!ls.rename(&mut bank, "Z", "Y"));
}
