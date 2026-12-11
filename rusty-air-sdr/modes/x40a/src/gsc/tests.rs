// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

fn bits_of(v: u32, n: usize) -> String {
    (0..n)
        .rev()
        .map(|i| if (v >> i) & 1 != 0 { '1' } else { '0' })
        .collect()
}
fn has(o: &rusty_air_sdr_core::RxOutput, kind: &str, id: &str, what: &str) -> bool {
    o.decodes.iter().any(|d| {
        let f = |k: &str| {
            d.fields
                .iter()
                .find(|x| x.0 == k)
                .map(|x| x.1.as_str())
                .unwrap_or("")
        };
        f("kind") == kind && (id.is_empty() || f("id") == id) && f("text").contains(what)
    })
}
fn count(o: &rusty_air_sdr_core::RxOutput, kind: &str) -> usize {
    o.decodes
        .iter()
        .filter(|d| d.fields.iter().any(|x| x.0 == "kind" && x.1 == kind))
        .count()
}
fn pages(o: &rusty_air_sdr_core::RxOutput) -> usize {
    ["Tone page", "Numeric page", "Alpha page", "Voice page"]
        .iter()
        .map(|k| count(o, k))
        .sum()
}

#[test]
fn protocol() {
    let par = [
        "10000000011",
        "00001111110",
        "11000001001",
        "01111111000",
        "00001111010",
        "00000111001",
        "00011110000",
        "01000001111",
        "01111111001",
        "11100010001",
    ];
    for i in 0..10 {
        assert_eq!(
            bits_of(golay_parity(PREAMBLE_WORDS[i]), 11),
            par[i],
            "preamble {i}"
        );
    }
    assert_eq!(bits_of(golay_parity(START_CODE), 11), "01000000011");
    assert_eq!(words_of_code(954853), (3, 4, 1753, true));
    assert_eq!(bits_of(golay_parity(1753), 11), "00010101101");
    for c in (0..100_000).step_by(7) {
        let (_, w1, w2, _) = words_of_code(c);
        let (g, a) = code_of_words(w1, w2).unwrap_or((9999, 0));
        assert_eq!(g * 1000 + a, c % 100_000);
    }
    assert!(!words_of_code(10363).3 && !words_of_code(51292).3 && words_of_code(10362).3);
    for i in 0..128 {
        assert_eq!(bch_info(bch_word(i)), i);
    }
    assert_eq!((1..128).map(|i| bch_word(i).count_ones()).min(), Some(5));
    assert_eq!((1..4096).map(|i| golay_word(i).count_ones()).min(), Some(7));
    let sym = vec![1, 2, 3, 4, 5, 6, 7, 8, 9, 0, 12, 13];
    assert_eq!(
        unpack_block(&pack_block(&sym, 4, true), 4),
        Some((sym, true))
    );
    for c in "HELLO 42".chars() {
        assert_eq!(alpha_char(alpha_value(c)), Some(Some(c)));
    }
    assert!(alpha_value('A') == 0x21 && alpha_value(' ') == 0 && alpha_value('0') == 0x10);
}

fn check_mix(what: &str, o: &rusty_air_sdr_core::RxOutput) {
    assert!(has(o, "Tone page", "954853", "address 1"), "{what}: tone");
    assert!(
        has(o, "Numeric page", "010362", "555 1234-99"),
        "{what}: numeric"
    );
    assert!(
        has(o, "Alpha page", "123456", "CALL THE OFFICE AT 9"),
        "{what}: alpha"
    );
    assert!(has(o, "Voice page", "789012", "address 4"), "{what}: voice");
    assert_eq!(count(o, "Voice end"), 1, "{what}");
    assert_eq!(
        pages(o),
        4,
        "{what}: {:#?}",
        o.decodes.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
}

#[test]
fn paths() {
    let p = |off, drift, ppm, pps, dev, inv| GscPath {
        offset_hz: off,
        drift_hz_s: drift,
        ppm,
        ppm_per_s: pps,
        dev_hz: dev,
        invert: inv,
    };
    let cases = [
        ("clean", p(0.0, 0.0, 0.0, 0.0, 4500.0, false)),
        (
            "offset -2.5 kHz, drift +150 Hz/s",
            p(-2500.0, 150.0, 0.0, 0.0, 4500.0, false),
        ),
        (
            "clock -800 ppm drifting +120 ppm/s",
            p(-300.0, 0.0, -800.0, 120.0, 4500.0, false),
        ),
        ("deviation 3 kHz", p(700.0, 0.0, 200.0, 0.0, 3000.0, false)),
        ("spectrum inverted", p(400.0, 0.0, 0.0, 0.0, 4500.0, true)),
    ];
    for (what, path) in cases {
        let fs = if path.dev_hz < 4000.0 { 48_000.0 } else { RATE };
        let mut x = gsc_signal(&single(&mix_pages()), fs, &path, 7);
        // SNR 18 dB in 12.5 kHz
        gsc_noise(&mut x, 18.0, fs, 3);
        let mut rx = X40Rx::new(ID, Kind::Decoder, fs, Box::<GscDec>::default());
        check_mix(what, &run(&mut rx, &x, 4096));
    }
}

#[test]
fn batch_and_no_preamble() {
    let pre = words_of_code(301234).0;
    let bp = vec![
        Page {
            code: 301234,
            function: 1,
            ty: PageType::Tone,
            text: String::new(),
        },
        Page {
            code: 301235,
            function: 2,
            ty: PageType::Tone,
            text: String::new(),
        },
        Page {
            code: 311777,
            function: 1,
            ty: PageType::Numeric,
            text: "0123456789".into(),
        },
        Page {
            code: 321999,
            function: 3,
            ty: PageType::Alpha,
            text: "BATCH MODE".into(),
        },
    ];
    let path = GscPath {
        offset_hz: -600.0,
        ppm: 400.0,
        ..GscPath::default()
    };
    let mut x = gsc_signal(&batch(pre, &bp), RATE, &path, 7);
    gsc_noise(&mut x, 16.0, RATE, 9);
    let o = run(receiver().as_mut(), &x, 4096);
    assert!(has(&o, "Tone page", "301234", "batch"));
    assert!(has(&o, "Tone page", "301235", "address 2"));
    assert!(has(&o, "Numeric page", "311777", "0123456789"));
    assert!(has(&o, "Alpha page", "321999", "BATCH MODE"));
    assert_eq!(pages(&o), 4);

    let np = vec![
        Page {
            code: 4321,
            function: 1,
            ty: PageType::Tone,
            text: String::new(),
        },
        Page {
            code: 55500,
            function: 2,
            ty: PageType::Numeric,
            text: "911".into(),
        },
    ];
    let path = GscPath {
        offset_hz: 1200.0,
        ppm: -500.0,
        ..GscPath::default()
    };
    let mut x = gsc_signal(&no_preamble(&np), RATE, &path, 7);
    gsc_noise(&mut x, 16.0, RATE, 11);
    let o = run(receiver().as_mut(), &x, 4096);
    assert!(has(&o, "Tone page", "N04321", "no preamble"));
    assert!(has(&o, "Numeric page", "N55500", "911"));
}

#[test]
fn threshold_blocks_false() {
    // 10 dB in 12.5 kHz with offset +800 Hz and clock +300 ppm: every page of the mix
    let path = GscPath {
        offset_hz: 800.0,
        ppm: 300.0,
        ..GscPath::default()
    };
    let x0 = gsc_signal(&single(&mix_pages()), RATE, &path, 7);
    let mut x = x0.clone();
    gsc_noise(&mut x, 10.0, RATE, 21);
    check_mix("10 dB", &run(receiver().as_mut(), &x, 4096));
    let want = events(&run(receiver().as_mut(), &x0, 4096));
    for b in [1, 37] {
        assert_eq!(events(&run(receiver().as_mut(), &x0, b)), want, "block {b}");
    }
    // noise only, and a plain carrier: no pages
    let mut n = vec![C32::new(0.0, 0.0); (RATE * 30.0) as usize];
    add_noise(&mut n, (0.5f64).sqrt(), 901);
    assert_eq!(pages(&run(receiver().as_mut(), &n, 4096)), 0);
    let mut c = vec![C32::new(1.0, 0.0); (RATE * 10.0) as usize];
    gsc_noise(&mut c, 20.0, RATE, 5);
    assert_eq!(pages(&run(receiver().as_mut(), &c, 4096)), 0);
    // random FSK at 300 and 600 bit/s, 20 s each: no pages
    for (baud, seed) in [(300.0, 8u64), (600.0, 4)] {
        let mut r = Rng::new(seed);
        let mut m = FmMod::default();
        let (mut hz, mut next) = (4500.0, 0.0);
        let mut f: Vec<C32> = (0..(RATE * 20.0) as usize)
            .map(|i| {
                if i as f64 >= next {
                    hz = if r.bit() != 0 { 4500.0 } else { -4500.0 };
                    next += RATE / baud;
                }
                m.step(hz, RATE)
            })
            .collect();
        gsc_noise(&mut f, 20.0, RATE, seed);
        assert_eq!(
            pages(&run(receiver().as_mut(), &f, 4096)),
            0,
            "random FSK {baud}"
        );
    }
    robustness(receiver(), RATE);
}
