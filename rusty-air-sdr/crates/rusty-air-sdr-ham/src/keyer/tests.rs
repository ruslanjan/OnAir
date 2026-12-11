// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn elements(e: &[KeyEdge], dot: f64) -> String {
    e.windows(2)
        .filter(|w| w[0].down && !w[1].down)
        .map(|w| {
            if w[1].ms - w[0].ms < 2.0 * dot {
                '.'
            } else {
                '-'
            }
        })
        .collect()
}

fn play(m: KeyerMode, steps: &[(f64, bool, bool)], end_ms: f64) -> (String, Vec<KeyEdge>) {
    let mut k = CwKeyer::new(KeyerCfg {
        mode: m,
        wpm: 20.0,
        ..Default::default()
    });
    for &(t, d, a) in steps {
        k.paddles(t, d, a);
    }
    let mut t = 0.0;
    while t <= end_ms {
        k.run(t);
        t += 1.0;
    }
    let e = k.take_edges();
    (elements(&e, k.dot_ms()), e)
}

#[test]
fn code_table() {
    assert_eq!(decode_symbol(".-"), Some("A"));
    assert_eq!(decode_symbol(".-.-."), Some("<AR>"));
    assert_eq!(encode_symbol("q"), "--.-");
    assert_eq!(encode_symbol("+"), ".-.-.");
    assert_eq!(encode_symbol("#"), "");
    assert_eq!(
        tokenize("cq  de <sk>"),
        vec!["C", "Q", " ", "D", "E", " ", "<SK>"]
    );
}

#[test]
fn paddle_modes() {
    use KeyerMode::*;
    assert_eq!(
        play(
            IambicB,
            &[(0.0, true, false), (290.0, false, false)],
            1000.0
        )
        .0,
        "..."
    );
    assert_eq!(
        play(
            IambicA,
            &[(0.0, false, true), (450.0, false, false)],
            1500.0
        )
        .0,
        "--"
    );
    let sq = [
        (0.0, true, false),
        (20.0, true, true),
        (200.0, false, false),
    ];
    assert_eq!(play(IambicA, &sq, 1500.0).0, ".-");
    assert_eq!(play(IambicB, &sq, 1500.0).0, ".-.");
    let c4 = [
        (0.0, false, true),
        (10.0, true, true),
        (650.0, false, false),
    ];
    assert_eq!(play(IambicA, &c4, 2000.0).0, "-.-.");
    let mem = [
        (0.0, true, false),
        (20.0, true, true),
        (40.0, true, false),
        (50.0, false, false),
    ];
    assert_eq!(play(IambicB, &mem, 1000.0).0, ".-");
    assert_eq!(play(IambicA, &mem, 1000.0).0, ".");
    let u = play(
        Ultimatic,
        &[
            (0.0, true, false),
            (100.0, true, true),
            (900.0, false, false),
        ],
        2000.0,
    )
    .0;
    assert_eq!(&u[..4], ".---");
    let (s, e) = play(
        Bug,
        &[
            (0.0, true, false),
            (170.0, false, false),
            (400.0, false, true),
            (700.0, false, false),
        ],
        1500.0,
    );
    assert_eq!(s, "..-");
    assert_eq!(e.len(), 6);
    assert!((e[5].ms - e[4].ms - 300.0).abs() < 1.0);
}

#[test]
fn straight_and_timing() {
    let mut k = CwKeyer::new(KeyerCfg {
        mode: KeyerMode::Straight,
        ..Default::default()
    });
    k.straight(100.0, true);
    k.straight(150.0, false);
    k.straight(300.0, true);
    k.straight(480.0, false);
    let e = k.take_edges();
    assert_eq!(e.len(), 4);
    assert_eq!(e[0].ms, 100.0);
    assert_eq!(e[3].ms, 480.0);

    let (_, e) = play(
        KeyerMode::IambicB,
        &[(0.0, true, false), (170.0, false, false)],
        1000.0,
    );
    assert_eq!(e.len(), 4);
    assert!((e[1].ms - e[0].ms - 60.0).abs() < 1.01);
    assert!((e[2].ms - e[1].ms - 60.0).abs() < 1.01);
    let t = keyer_text(
        "E E",
        &KeyerCfg {
            weight: 60.0,
            ..Default::default()
        },
        0.0,
    );
    assert_eq!(t.len(), 4);
    assert!((t[1].ms - t[0].ms - 72.0).abs() < 1e-6);
}

#[test]
fn text_round_trip() {
    for wpm in [12.0, 20.0, 28.0, 40.0] {
        let c = KeyerCfg {
            wpm,
            ..Default::default()
        };
        let (d, got) = keyer_decode(&keyer_text("CQ TEST LY1ABC 5NN 15 TU", &c, 0.0));
        assert!(d.contains("LY1ABC 5NN 15"), "{wpm} WPM: {d:?}");
        assert!((got - wpm).abs() < wpm * 0.1, "{wpm} WPM read as {got}");
    }
}

#[test]
fn paddles_typed_cq() {
    let mut k = CwKeyer::new(KeyerCfg {
        wpm: 25.0,
        mode: KeyerMode::IambicB,
        ..Default::default()
    });
    let d = k.dot_ms();
    let mut t = 0.0;
    let run_to = |k: &mut CwKeyer, from: f64, to: f64| {
        let mut u = from;
        while u < to {
            k.run(u);
            u += 1.0;
        }
    };
    for code in ["-.-.", "--.-"] {
        for ch in code.chars() {
            let dah = ch == '-';
            k.paddles(t, !dah, dah);
            let len = if dah { 3.0 * d } else { d };
            run_to(&mut k, t, t + len * 0.6);
            k.paddles(t + len * 0.6, false, false);
            t += len + d;
            run_to(&mut k, t - d - len * 0.4, t);
        }
        t += 2.0 * d;
        run_to(&mut k, t - 2.0 * d, t);
    }
    run_to(&mut k, t, t + 1000.0);
    let (got, _) = keyer_decode(&k.take_edges());
    assert!(got.contains("CQ"), "{got:?}");
}

#[test]
fn audio_without_clicks() {
    let a = keyer_audio(
        &keyer_text("TEST", &KeyerCfg::default(), 0.0),
        700.0,
        48000.0,
        5.0,
    );
    let pk = a.iter().fold(0f32, |m, v| m.max(v.abs()));
    let jump = a.windows(2).fold(0f32, |m, w| m.max((w[1] - w[0]).abs()));
    assert!(pk > 0.95 && pk <= 1.0, "peak {pk}");
    assert!(jump < 0.1, "step {jump}");
}
