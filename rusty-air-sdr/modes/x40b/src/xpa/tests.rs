// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Ported from Rivet (XPA.java, XPA2.java):
//   Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later, <https://github.com/priyom/Rivet>
//   This program comes with ABSOLUTELY NO WARRANTY.

use super::*;
use crate::common::testutil::*;
use rusty_air_sdr_core::RxOutput;

fn rows(o: &RxOutput, kind: &str) -> String {
    let mut s = String::new();
    for d in &o.decodes {
        let f = |k: &str| {
            d.fields
                .iter()
                .find(|x| x.0 == k)
                .map(|x| x.1.clone())
                .unwrap_or_default()
        };
        if f("kind") == kind {
            s += &f("text");
            s.push('\n');
        }
    }
    s
}
fn id_of(o: &RxOutput) -> String {
    o.decodes
        .iter()
        .find_map(|d| d.fields.iter().find(|x| x.0 == "id").map(|x| x.1.clone()))
        .unwrap_or_default()
}
fn decode(two: bool, baud: f64, n: usize, p: Path, snr: f64, seed: u64) -> (usize, RxOutput) {
    let g = random_groups(seed, n, false);
    let mut x = xpa_signal(&g, two, baud, RATE, &p);
    add_noise(&mut x, sigma_3k(snr, RATE), seed + 100);
    let o = run(
        if two { receiver2() } else { receiver() }.as_mut(),
        &x,
        4096,
    );
    (groups_found(&g, &rows(&o, "Groups")), o)
}

#[test]
fn xpa_both_speeds_offsets_sidebands() {
    for (baud, p) in [
        (10.0, Path::at(0.0)),
        (20.0, Path::at(437.0)),
        (
            20.0,
            Path {
                offset: -611.0,
                lower: true,
                ..Default::default()
            },
        ),
        (
            10.0,
            Path {
                offset: 250.0,
                ppm: 300.0,
                drift: 0.5,
                ..Default::default()
            },
        ),
    ] {
        let (n, o) = decode(false, baud, 30, p, 10.0, 5);
        assert!(n >= 29, "{baud} {}: {n}", p.offset);
        assert_eq!(id_of(&o), format!("XPA {baud:.0} Bd"));
        assert!(rows(&o, "End").contains("message complete"));
    }
}

#[test]
fn xpa_weak() {
    // 90 % of the groups at -10 dB (10 Bd) and -7 dB (20 Bd) in 3 kHz
    for (baud, snr) in [(10.0, -10.0), (20.0, -7.0)] {
        let (n, _) = decode(false, baud, 30, Path::at(120.0), snr, 9);
        assert!(n >= 27, "{baud} {snr}: {n}");
    }
}

#[test]
fn xpa2_reads() {
    for p in [
        Path::at(0.0),
        Path {
            offset: 333.0,
            lower: true,
            ..Default::default()
        },
    ] {
        let (n, o) = decode(true, 7.8125, 12, p, 6.0, 3);
        assert!(n >= 11, "{}: {n}", p.offset);
        assert_eq!(id_of(&o), "XPA2 7.8125 Bd");
    }
}

#[test]
fn no_false_rows_and_blocks() {
    let mut z = vec![C32::default(); (RATE * 40.0) as usize];
    add_noise(&mut z, 0.3, 4);
    assert!(run(receiver().as_mut(), &z, 4096).decodes.is_empty());
    assert!(run(receiver2().as_mut(), &z, 4096).decodes.is_empty());
    let mut fm = FmMod::default();
    let mut tone: Vec<C32> = (0..(RATE * 30.0) as usize)
        .map(|_| fm.step(900.0, RATE))
        .collect();
    add_noise(&mut tone, 0.1, 5);
    assert!(run(receiver().as_mut(), &tone, 4096).decodes.is_empty());

    let mut g = generator();
    let x = gen_samples(g.as_mut(), (RATE * 25.0) as usize);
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
    robustness(receiver2(), RATE);
}
