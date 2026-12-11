// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Ported from Rivet (GW.java):
//   Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later, <https://github.com/priyom/Rivet>
//   This program comes with ABSOLUTELY NO WARRANTY.

use super::*;
use crate::common::testutil::*;
use rusty_air_sdr_core::RxOutput;

fn rows(o: &RxOutput) -> Vec<(String, String)> {
    o.decodes
        .iter()
        .map(|d| {
            let f = |k: &str| {
                d.fields
                    .iter()
                    .find(|x| x.0 == k)
                    .map(|x| x.1.clone())
                    .unwrap_or_default()
            };
            (f("kind"), f("text"))
        })
        .collect()
}
fn has(o: &RxOutput, kind: &str, what: &str) -> bool {
    rows(o).iter().any(|r| r.0 == kind && r.1.contains(what))
}
fn packets(o: &RxOutput) -> usize {
    rows(o)
        .iter()
        .filter(|r| {
            matches!(
                r.0.as_str(),
                "Packet" | "Channel marker" | "ACK" | "Position"
            )
        })
        .count()
}
fn inverted(s: &str) -> String {
    s.chars()
        .map(|c| if c == '1' { '0' } else { '1' })
        .collect()
}

#[test]
fn markers_text_mmsi_all_cases() {
    let b = [
        gw_marker(0xfa),
        gw_packet(2, 0, 106, &text6("AB12E3")),
        gw_packet(2, 1, 101, &gw_ship_mmsi("235012389")),
        gw_marker(0xcc),
        gw_packet(2, 0, 106, &text6("WN,7.<")),
    ];
    for (centre, p, rev) in [
        (1700.0, Path::at(0.0), false),
        (1700.0, Path::at(27.0), false),
        (600.0, Path::at(0.0), false),
        (2900.0, Path::at(0.0), false),
        (
            1700.0,
            Path {
                offset: -8.0,
                ppm: 10_000.0,
                ..Default::default()
            },
            false,
        ),
        (1700.0, Path::at(0.0), true),
        (
            -1700.0,
            Path {
                lower: true,
                offset: 3.0,
                ..Default::default()
            },
            true,
        ),
    ] {
        let bb: Vec<String> = b
            .iter()
            .map(|s| if rev { inverted(s) } else { s.clone() })
            .collect();
        let mut x = gw_signal(&bb, centre, RATE, &p, 0.6);
        add_noise(&mut x, sigma_3k(15.0, RATE), 3);
        let o = run(receiver().as_mut(), &x, 4096);
        let what = format!("{centre} {} {rev}: {:?}", p.offset, rows(&o));
        assert!(
            has(&o, "Channel marker", "0xfa (KPH, San Francisco, USA)"),
            "{what}"
        );
        assert!(has(&o, "Channel marker", "0xcc (LFI"), "{what}");
        assert!(has(&o, "Packet", "| AB12E3"), "{what}");
        assert!(has(&o, "Packet", "MMSI : 235012389"), "{what}");
        assert!(has(&o, "Packet", "| WN,7.<"), "{what}");
        assert_eq!(packets(&o), 5, "{what}");
    }
}

#[test]
fn position_traffic_ack() {
    let mut q = vec![gw_packet(5, 0, 102, &text6("$GLL,1"))];
    let frag = [
        "234.56", ",N,012", "34.56,", "E,1234", "56,A*4", "B<<<<<", "123456", "7890,.", "**<<..",
        "AABBEE",
    ];
    for (i, f) in frag.iter().enumerate() {
        q.push(gw_packet(5, (i & 1) as i32, 86, &text6(f)));
    }
    q.push(gw_packet(5, 0, 118, &text6("<<<<<<")));
    q.push(gw_marker(0x9c));
    q.push(gw_packet(5, 1, 41, &gw_ship_mmsi("538001234567")));
    q.push("1010101010".into());
    let mut x = gw_signal(&q, 1700.0, RATE, &Path::at(5.0), 0.6);
    add_noise(&mut x, sigma_3k(15.0, RATE), 4);
    let o = run(receiver().as_mut(), &x, 4096);
    let pos: String = rows(&o)
        .into_iter()
        .filter(|r| r.0 == "Position")
        .map(|r| r.1)
        .collect();
    // a fragment may be lost at the start of a burst that closely follows another: then the report is incomplete
    assert!(
        pos.contains("234.56,N,01234.56,E,123456,A*4B<<<<<1234567890,.**<<..AABBEE<<<<<<")
            || pos.contains("incomplete: 9 fragments"),
        "{pos}"
    );
    assert_eq!(rows(&o).iter().filter(|r| r.0 == "ACK").count(), 1);
    assert!(has(&o, "Packet", "Traffic for : MMSI"));
}

#[test]
fn weak_signal() {
    // 90 % of the packets at 10 dB in 3 kHz (dial -15 Hz, clock +300 ppm)
    let (mut ok, mut n) = (0, 0);
    for seed in [1u64, 2] {
        let mut r = Rng::new(seed);
        let (mut q, mut want) = (Vec::new(), Vec::new());
        for _ in 0..10 {
            let s: String = (0..6)
                .map(|_| b"0123456789AB"[(r.next_u64() % 12) as usize] as char)
                .collect();
            q.push(gw_packet(2, 0, 106, &text6(&s)));
            want.push(format!("| {s}"));
        }
        let mut x = gw_signal(
            &q,
            1700.0,
            RATE,
            &Path {
                offset: -15.0,
                ppm: 300.0,
                ..Default::default()
            },
            0.6,
        );
        add_noise(&mut x, sigma_3k(10.0, RATE), 100 + seed);
        let o = run(receiver().as_mut(), &x, 4096);
        ok += want.iter().filter(|w| has(&o, "Packet", w)).count();
        n += 10;
    }
    assert!(ok as f64 >= 0.9 * n as f64, "{ok} / {n}");
}

#[test]
fn no_false_rows_and_blocks() {
    for seed in [7u64, 8] {
        let mut z = vec![C32::default(); (RATE * 60.0) as usize];
        add_noise(&mut z, 1.0, seed);
        assert_eq!(packets(&run(receiver().as_mut(), &z, 4096)), 0);
    }
    let mut x = tone_seq(&[(1600.0, 20.0)], RATE, &Path::default());
    add_noise(&mut x, sigma_3k(0.0, RATE), 9);
    assert_eq!(packets(&run(receiver().as_mut(), &x, 4096)), 0);
    let mut x = crate::f01::f01_signal(
        &random_groups(3, 60, false),
        1500.0,
        RATE,
        &Path::default(),
        false,
    );
    add_noise(&mut x, sigma_3k(15.0, RATE), 10);
    assert_eq!(packets(&run(receiver().as_mut(), &x, 4096)), 0);

    let mut g = generator();
    let x = gen_samples(g.as_mut(), (RATE * 6.0) as usize);
    let s = |o: &RxOutput| {
        o.decodes
            .iter()
            .map(|d| d.summary.clone())
            .collect::<Vec<_>>()
    };
    let a = run(receiver().as_mut(), &x, 1);
    let b = run(receiver().as_mut(), &x, 37);
    let c = run(receiver().as_mut(), &x, 4096);
    assert!(!a.decodes.is_empty());
    assert_eq!(s(&a), s(&b));
    assert_eq!(s(&a), s(&c));
    robustness(receiver(), RATE);
}
