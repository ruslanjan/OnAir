// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Keyboard modes: each family's transmitter through noise, tuning and clock errors into its receiver.

use super::*;
use crate::common::testutil::{Opt, abuse, run};

const WANT: &str = "DE LY0AIR LY0AIR PSE K";

fn tx(f: Family, variant: Option<usize>, offset: f64, ppm: f64) -> KbdGen {
    let mut c = KbdConfig::new(f);
    if let Some(v) = variant {
        c.variant = v;
    }
    let mut t = TxConfig::new(c);
    t.offset_hz = offset;
    t.clock_ppm = ppm;
    KbdGen::new(t)
}

fn rx(f: Family, variant: Option<&str>) -> KbdReceiver {
    let mut r = KbdReceiver::new(f);
    if let Some(v) = variant {
        r.set_param("variant", v).unwrap();
    }
    r
}

fn check(
    f: Family,
    var: Option<usize>,
    name: Option<&str>,
    o: Opt,
    cfo: f64,
    want: &str,
) -> String {
    let mut g = tx(f, var, cfo, 0.0);
    let mut r = rx(f, name);
    let res = run(&mut g, &mut r, &o);
    assert!(res.text.contains(want), "{f:?} {name:?}: {:?}", res.text);
    res.text
}

#[test]
fn olivia() {
    // clean, then -8 dB in 3 kHz with the signal 40 Hz off the expected centre and a 100 ppm clock error
    check(
        Family::Olivia,
        None,
        None,
        Opt {
            seconds: 30.0,
            ..Opt::default()
        },
        0.0,
        WANT,
    );
    let mut g = tx(Family::Olivia, None, 40.0, 100.0);
    let mut r = rx(Family::Olivia, None);
    let res = run(
        &mut g,
        &mut r,
        &Opt {
            seconds: 30.0,
            snr_db: Some(-8.0),
            ..Opt::default()
        },
    );
    assert!(res.text.contains(WANT), "{:?}", res.text);
    let decs: Vec<_> = res.out.iter().flat_map(|o| o.decodes.iter()).collect();
    assert!(
        decs.iter().any(|d| d.summary == "callsign LY0AIR"),
        "{decs:?}"
    );
}

#[test]
fn contestia() {
    // Contestia is upper case only: the text is.
    let mut r = KbdReceiver::new(Family::Contestia);
    r.set_param("tones", "8").unwrap();
    r.set_param("bandwidth", "250").unwrap();
    let mut c = KbdConfig::new(Family::Contestia);
    c.tones = 8;
    c.bandwidth = 250;
    let mut t = TxConfig::new(c);
    t.offset_hz = -300.0;
    let mut g = KbdGen::new(t);
    let res = run(
        &mut g,
        &mut r,
        &Opt {
            seconds: 25.0,
            snr_db: Some(-5.0),
            ..Opt::default()
        },
    );
    assert!(res.text.contains(WANT), "{:?}", res.text);
}

#[test]
fn mfsk16_text_and_picture() {
    let mut g = KbdGen::family(Family::Mfsk);
    let mut r = KbdReceiver::new(Family::Mfsk);
    let res = run(
        &mut g,
        &mut r,
        &Opt {
            seconds: 30.0,
            cfo_hz: 30.0,
            ..Opt::default()
        },
    );
    assert!(res.text.contains("LY0AIR PSE K  THE QUI"), "{:?}", res.text);
    assert!(res.text.contains("Pic:32x24C;"), "{:?}", res.text);
    let imgs: Vec<_> = res.out.iter().flat_map(|o| o.images.iter()).collect();
    let fin = imgs
        .iter()
        .find(|i| !i.partial)
        .expect("a finished picture");
    assert!(fin.is_valid() && fin.width == 32 && fin.height == 24);
    // compare with the picture sent
    let want = test_picture(32, 24, true);
    let mut err = 0.0;
    for i in 0..32 * 24 {
        for c in 0..3 {
            err += (fin.rgba[i * 4 + c] as f64 - want.rgb[i * 3 + c] as f64).abs();
        }
    }
    let mean = err / (32.0 * 24.0 * 3.0);
    assert!(mean < 25.0, "mean pixel error {mean}");
}

#[test]
fn mfsk_noise_and_clock() {
    let mut g = tx(Family::Mfsk, None, 0.0, 150.0);
    let mut r = KbdReceiver::new(Family::Mfsk);
    let res = run(
        &mut g,
        &mut r,
        &Opt {
            seconds: 30.0,
            snr_db: Some(-10.0),
            ..Opt::default()
        },
    );
    assert!(
        res.text.contains("PSE K  THE QUICK BROWN FOX"),
        "{:?}",
        res.text
    );
    // MFSK32 and MFSK22 (11025 Hz)
    check(
        Family::Mfsk,
        Some(6),
        Some("MFSK32"),
        Opt {
            seconds: 12.0,
            snr_db: Some(0.0),
            ..Opt::default()
        },
        0.0,
        WANT,
    );
    check(
        Family::Mfsk,
        Some(4),
        Some("MFSK22"),
        Opt {
            seconds: 12.0,
            snr_db: Some(0.0),
            ..Opt::default()
        },
        0.0,
        WANT,
    );
}

#[test]
fn thor() {
    let mut g = tx(Family::Thor, None, 25.0, 100.0);
    let mut r = KbdReceiver::new(Family::Thor);
    let res = run(
        &mut g,
        &mut r,
        &Opt {
            seconds: 20.0,
            snr_db: Some(-8.0),
            ..Opt::default()
        },
    );
    assert!(res.text.contains(WANT), "{:?}", res.text);
    // THOR 100 (K = 15) and THOR 11 (11025 Hz)
    check(
        Family::Thor,
        Some(9),
        Some("THOR 100"),
        Opt {
            seconds: 6.0,
            snr_db: Some(5.0),
            ..Opt::default()
        },
        0.0,
        WANT,
    );
    check(
        Family::Thor,
        Some(3),
        Some("THOR 11"),
        Opt {
            seconds: 25.0,
            snr_db: Some(0.0),
            ..Opt::default()
        },
        0.0,
        WANT,
    );
}

#[test]
fn dominoex() {
    let mut g = tx(Family::Dominoex, None, -60.0, 100.0);
    let mut r = KbdReceiver::new(Family::Dominoex);
    let res = run(
        &mut g,
        &mut r,
        &Opt {
            seconds: 15.0,
            snr_db: Some(-5.0),
            ..Opt::default()
        },
    );
    assert!(res.text.contains(WANT), "{:?}", res.text);
    check(
        Family::Dominoex,
        Some(4),
        Some("DominoEX 16"),
        Opt {
            seconds: 8.0,
            snr_db: Some(3.0),
            ..Opt::default()
        },
        0.0,
        WANT,
    );
}

/// Ink in the blank rows (0, 1, 12, 13) against the inked rows, over the columns received.
fn hell_rows(img: &ImageOut) -> (f64, f64) {
    let (mut blank, mut ink, mut nb, mut ni) = (0.0, 0.0, 0, 0);
    let w = img.width as usize;
    // the last line of the picture: the column boundary has settled there
    let first = img.height as usize - (HELL_ROWS + 2);
    for y in first..img.height as usize {
        let r = y % (HELL_ROWS + 2);
        if r == 0 || r == HELL_ROWS + 1 {
            continue;
        }
        let row = r - 1;
        for x in 0..w {
            let v = 255.0 - img.rgba[(y * w + x) * 4] as f64;
            if row < 2 || row >= 12 {
                blank += v;
                nb += 1;
            } else {
                ink += v;
                ni += 1;
            }
        }
    }
    (blank / nb.max(1) as f64, ink / ni.max(1) as f64)
}

#[test]
fn hell() {
    for (var, name, secs, snr) in [
        (0, "Feld Hell", 25.0, Some(0.0)),
        (2, "Hell 80", 15.0, Some(10.0)),
        (3, "HellX5", 8.0, None),
    ] {
        let mut g = tx(Family::Hell, Some(var), 30.0, 50.0);
        let mut r = rx(Family::Hell, Some(name));
        let res = run(
            &mut g,
            &mut r,
            &Opt {
                seconds: secs,
                snr_db: snr,
                ..Opt::default()
            },
        );
        let img = res
            .out
            .iter()
            .flat_map(|o| o.images.iter())
            .next_back()
            .unwrap_or_else(|| panic!("{name}: no picture"));
        assert!(img.is_valid());
        let (blank, ink) = hell_rows(img);
        assert!(
            ink > blank + 8.0,
            "{name}: blank rows {blank:.1}, ink rows {ink:.1}"
        );
    }
}

#[test]
fn block_sizes() {
    for f in [Family::Mfsk, Family::Olivia, Family::Dominoex] {
        let mut texts = Vec::new();
        for b in [1, 37, 4096] {
            let mut g = KbdGen::new(TxConfig::new(KbdConfig::new(f)));
            let mut r = KbdReceiver::new(f);
            let res = run(
                &mut g,
                &mut r,
                &Opt {
                    seconds: 8.0,
                    block: b,
                    ..Opt::default()
                },
            );
            texts.push(res.text);
        }
        assert!(!texts[0].is_empty(), "{f:?}");
        assert_eq!(texts[0], texts[1], "{f:?}");
        assert_eq!(texts[0], texts[2], "{f:?}");
    }
}

#[test]
fn bad_input_and_noise() {
    for f in [
        Family::Olivia,
        Family::Contestia,
        Family::Mfsk,
        Family::Thor,
        Family::Dominoex,
        Family::Hell,
    ] {
        abuse(&mut KbdReceiver::new(f));
    }
    // noise alone: no text
    struct Silence;
    impl Generator for Silence {
        fn mode(&self) -> ModeId {
            OLIVIA_ID
        }
        fn generate(&mut self, out: &mut [Complex32]) {
            out.iter_mut().for_each(|v| *v = Complex32::default());
        }
    }
    for f in [Family::Olivia, Family::Mfsk, Family::Thor, Family::Dominoex] {
        let mut r = KbdReceiver::new(f);
        let res = run(
            &mut Silence,
            &mut r,
            &Opt {
                seconds: 20.0,
                snr_db: Some(0.0),
                ..Opt::default()
            },
        );
        assert!(res.text.len() < 8, "{f:?}: {:?}", res.text);
    }
}

#[test]
fn params() {
    let mut r = KbdReceiver::new(Family::Thor);
    assert!(r.set_param("variant", "THOR 22").is_ok());
    assert!(r.set_param("variant", "MFSK16").is_err());
    assert!(r.set_param("tones", "8").is_err());
    assert!(r.set_param("centre", "5000").is_err());
    assert!(
        r.params()
            .iter()
            .any(|p| p.key == "variant" && p.value == "THOR 22")
    );
}

#[test]
#[ignore]
fn debug_mfsk_pic() {
    let mut g = KbdGen::family(Family::Mfsk);
    let mut r = KbdReceiver::new(Family::Mfsk);
    let res = run(
        &mut g,
        &mut r,
        &Opt {
            seconds: 60.0,
            ..Opt::default()
        },
    );
    for (i, o) in res.out.iter().enumerate() {
        for im in &o.images {
            eprintln!("t={:.1} {:?}", i as f64 * 4096.0 / 12000.0, im);
        }
        for t in &o.text {
            eprint!("{}", t.text);
        }
    }
    eprintln!();
}

#[test]
#[ignore]
fn debug_hell() {
    let mut g = tx(Family::Hell, Some(0), 0.0, 0.0);
    let mut r = rx(Family::Hell, Some("Feld Hell"));
    let res = run(
        &mut g,
        &mut r,
        &Opt {
            seconds: 25.0,
            snr_db: Some(0.0),
            ..Opt::default()
        },
    );
    let img = res
        .out
        .iter()
        .flat_map(|o| o.images.iter())
        .next_back()
        .unwrap();
    for y in 16..img.height as usize {
        let s: String = (0..120)
            .map(|x| {
                if img.rgba[(y * img.width as usize + x) * 4] < 128 {
                    '#'
                } else {
                    '.'
                }
            })
            .collect();
        eprintln!("{s}");
    }
}
