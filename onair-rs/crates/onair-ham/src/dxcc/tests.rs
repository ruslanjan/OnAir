// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

const SAMPLE: &str = "Sov Mil Order of Malta:   15:  28:  EU:   41.90:   -12.43:    -1.0:  1A:\n\
    1A,VER20240301;\n\
United States:            05:  08:  NA:   37.53:    91.67:     5.0:  K:\n\
    AA,AB,K,N,W,=W1AW(4)[7]<10.5/20.25>{SA}~3.0~,=K1TTT,K6(3)[6],KL7(1)[1];\n\
Canada:                   05:  09:  NA:   44.35:    78.75:     5.0:  VE:\n\
    CF,VA,VE,VO,VY9(2),VE8(1)[2];\n\
Germany:                  14:  28:  EU:   51.00:   -10.00:    -1.0:  DL:\n\
    DA,DB,DC,DD,DF,DG,DH,DJ,DK,DL,DM,DN,DO,DP,DQ,DR,Y2,Y3,Y4,Y5,Y6,Y7,Y8,Y9;\n\
European Russia:          16:  29:  EU:   55.00:   -37.00:    -3.0:  UA:\n\
    R?1,R?3(17),UA,UB,UC,UD,UE,UF,UG,UH,UI;\n\
*Test WAE Entity:         14:  27:  EU:   50.00:     0.00:     0.0:  *TT:\n\
    TT;\n";

fn name(d: &DxccDb, c: &str) -> String {
    d.lookup(c).name().to_owned()
}

#[test]
fn sample_file() {
    let d = DxccDb::from_cty(SAMPLE).unwrap();
    assert_eq!(d.entities().len(), 6);
    assert_eq!(d.version(), "20240301");
    let h = d.lookup("DL1ABC");
    assert!(
        h.name() == "Germany" && h.cqz == 14 && h.ituz == 28 && h.cont == "EU" && h.prefix == "DL"
    );
    assert!(h.entity.unwrap().lon > 9.9);
    let h = d.lookup("K1ABC");
    assert!(h.name() == "United States" && h.cqz == 5 && h.prefix == "K" && h.lon < -91.0);
    let h = d.lookup("KL7ABC");
    assert!(h.cqz == 1 && h.ituz == 1 && h.prefix == "KL7");
    let h = d.lookup("K6XYZ");
    assert!(h.cqz == 3 && h.ituz == 6);
    let h = d.lookup("VE8AB");
    assert!(h.name() == "Canada" && h.cqz == 1 && h.ituz == 2);
    let h = d.lookup("VY9AB");
    assert!(h.cqz == 2 && h.ituz == 9);
    let h = d.lookup("W1AW");
    assert!(h.prefix == "=W1AW" && h.cqz == 4 && h.ituz == 7 && h.cont == "SA");
    assert!(h.lat > 10.4 && h.lat < 10.6 && h.lon < -20.2);
    assert_eq!(d.lookup("K1TTT").prefix, "=K1TTT");
    assert_eq!(d.lookup("K1TTTA").prefix, "K");
    assert_eq!(d.lookup("w1aw").prefix, "=W1AW");
    let h = d.lookup("W2ABC");
    assert!(h.cont == "NA" && h.lat > 37.0 && h.lat < 38.0);
    assert_eq!(name(&d, "W1AW/VE3"), "Canada");
    assert_eq!(name(&d, "VE3/W1AW"), "Canada");
    assert_eq!(name(&d, "DL/W1AW"), "Germany");
    assert_eq!(name(&d, "W1AW/DL"), "Germany");
    for c in ["DL1ABC/P", "DL1ABC/M", "DL1ABC/QRP"] {
        assert_eq!(name(&d, c), "Germany");
    }
    assert_eq!(d.lookup("W1AW/P").prefix, "=W1AW");
    for c in [
        "DL1ABC/MM",
        "W1AW/MM",
        "W1AW/AM",
        "",
        "   ",
        "/",
        "ZZ9ZZ",
        "RA2AA",
    ] {
        assert!(d.lookup(c).entity.is_none(), "{c}");
    }
    assert_eq!(d.lookup("K1ABC/4").prefix, "K");
    assert_eq!(name(&d, "RA1AA"), "European Russia");
    assert_eq!(d.lookup("RZ3AA").cqz, 17);
    let h = d.lookup("TT1X");
    assert!(h.entity.unwrap().wae && h.key().is_empty());
    assert_eq!(d.lookup("DL1ABC").key(), "Germany");

    let crlf = format!("\u{feff}{}", SAMPLE.replace('\n', "\r\n\r\n"));
    let c = DxccDb::from_cty(&crlf).unwrap();
    assert_eq!(c.entities().len(), 6);
    assert_eq!(c.lookup("W1AW").prefix, "=W1AW");
    let w =
        DxccDb::from_cty("Fed. Rep. of Germany: 14: 28: EU: 51.00: -10.00: -1.0: DL: DL,DA,Y2;\n")
            .unwrap();
    assert_eq!(w.lookup("Y21A").cont, "EU");
}

#[test]
fn hostile_input() {
    for t in [
        "",
        "garbage garbage garbage",
        "Name: 1: 2: EU: 0: 0: 0: XX:\n XX",
        "Name: 1: 2: EU: 0:",
        "X: 1: 2: EU: 0: 0: 0: : ;",
        "\0\0\0\0",
    ] {
        assert!(DxccDb::from_cty(t).is_err(), "{t:?}");
    }
    let bin: String = (0..200_000u32)
        .map(|i| char::from((i * 131 + 7) as u8))
        .collect();
    let _ = DxccDb::from_cty(&bin);
    let q = DxccDb::from_cty("A: 1: 2: EU: 0: 0: 0: AA: ????????????,(((((,[[[[,<<<,{{{,~~~,=,;\n")
        .unwrap();
    assert!(q.prefix_count() < 100);
    assert!(q.lookup("AA1AA").entity.is_some());
    let mut big = String::from("Big: 1: 2: EU: 0: 0: 0: BB:\n");
    for i in 0..30_000 {
        big.push_str(&format!("B{i},"));
    }
    big.push_str("BX;\n");
    let mut g = DxccDb::from_cty(&big).unwrap();
    assert!(g.lookup("B777XYZ").entity.is_some());
    let huge = "x".repeat(33 << 20);
    assert!(g.load_cty(&huge).is_err());
    assert!(g.lookup("B777XYZ").entity.is_some());
}

#[test]
fn builtin_table() {
    let d = DxccDb::builtin();
    assert!(d.entities().len() > 150, "{}", d.entities().len());
    let h = d.lookup("DL1ABC");
    assert_eq!(h.name(), "Germany");
    assert_eq!(d.lookup("K1ABC").key(), "291");
    assert_eq!(d.lookup("KL7AA").key(), "6");
    assert_eq!(d.lookup("VE3XX").key(), "1");
    let ly = d.lookup("LY1ABC");
    assert_eq!(ly.key(), "146", "{}", ly.name());
    let mut q = crate::adif::LogQso {
        call: "JA1XYZ".into(),
        ..Default::default()
    };
    d.enrich(&mut q);
    assert!(q.dxcc == 339 && q.cont == "AS" && q.cqz == 25, "{q:?}");
}
