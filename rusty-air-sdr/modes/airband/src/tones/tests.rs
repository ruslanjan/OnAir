// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn run(rx: &mut TonesRx, g: &mut TonesGen, secs: f64, block: usize) -> Vec<Decode> {
    let mut out = RxOutput::default();
    let mut v = Vec::new();
    let mut buf = vec![C32::default(); block];
    let mut done = 0;
    while done < (secs * RATE) as usize {
        g.generate(&mut buf);
        out.clear();
        rx.process(&buf, &mut out);
        v.append(&mut out.decodes);
        done += block;
    }
    v
}

fn sums(d: &[Decode]) -> Vec<String> {
    d.iter().map(|x| x.summary.clone()).collect()
}

#[test]
fn protocol_tables() {
    assert_eq!(dcs_word(23) & 0xFFF, 0x800 | 0o23);
    for &c in &DCS_STD {
        let w = dcs_word(c);
        let h = dcs_decode(w).unwrap();
        assert_eq!((h.code, h.inverted), (c, false), "{c}");
        // any rotation reads the same
        assert_eq!(dcs_decode(rotl23(w, 7)).unwrap().code, c);
    }
    assert!(seq_pool().windows(2).all(|w| w[1] > w[0]));
    assert_eq!(selcal_code_tones("AM-CP").unwrap()[0], 312.6);
    assert!(selcal_code_tones("AI-CP").is_none());
    assert_eq!(ctcss_index(123.3), Some(18));
}

#[test]
fn demo_scene_fm() {
    for (snr, cfo) in [(25.0, 0.0), (15.0, 2500.0)] {
        let mut g = TonesGen::new(TONES_ID, ToneScene::demo(1), Demod::Fm, snr, cfo, 3);
        let mut rx = TonesRx::new(false);
        let d = sums(&run(&mut rx, &mut g, 36.0, 4096));
        for want in [
            "CTCSS 123.0 Hz",
            "DCS D023N",
            "DTMF 159#",
            "ZVEI1 / PZVEI 12345",
            "SELCAL AM-CP",
            "Two-tone page",
        ] {
            assert!(
                d.iter().any(|s| s.starts_with(want)),
                "snr {snr} cfo {cfo}: {want} missing in {d:?}"
            );
        }
        assert!(d.len() <= 8, "extra decodes {d:?}");
    }
}

#[test]
fn other_sets_and_codes() {
    let mut s = ToneScene::new(2);
    s.sequential("ccir", "11223", 0.5, 100.0, 0.5);
    s.sequential("eea", "90817", 2.0, 40.0, 0.5);
    s.tone(254.1, 3.0, 4.0, 0.12);
    s.dcs(754, true, 7.5, 4.0, 0.15);
    s.pad(12.0);
    let mut g = TonesGen::new(TONES_ID, s, Demod::Fm, 20.0, 0.0, 5);
    let mut rx = TonesRx::new(false);
    let dd = run(&mut rx, &mut g, 12.0, 4096);
    let d = sums(&dd);
    for want in ["CCIR 11223", "EEA 90817", "CTCSS 254.1 Hz"] {
        assert!(
            d.iter().any(|s| s.starts_with(want)),
            "{want} missing in {d:?}"
        );
    }
    // D754I is the same waveform as D116N: the normal polarity is reported, the other reading named
    let dcs = dd
        .iter()
        .find(|x| x.summary.starts_with("DCS"))
        .expect("no DCS");
    assert!(
        dcs.summary == "DCS D754I" || dcs.fields.iter().any(|f| f.1 == "D754I"),
        "{dcs:?}"
    );
}

#[test]
fn selcal_usb_am_and_offsets() {
    for (dm, dial, snr, cfo) in [
        (Demod::Usb, 8.891e6, 10.0, 0.0),
        (Demod::Usb, 8.891e6, 15.0, 20.0),
        (Demod::Lsb, 0.0, 15.0, -15.0),
        (Demod::Am, 131.0e6, 10.0, 300.0),
    ] {
        let mut g = TonesGen::new(SELCAL_ID, ToneScene::selcal_demo(4), dm, snr, cfo, 7);
        let mut rx = TonesRx::new(true);
        rx.set_tuning(dial, 0.0);
        if dm == Demod::Lsb {
            rx.set_param("demod", "LSB").unwrap();
        }
        rx.set_param("aircraft", "AMCP G-ABCD, DH-KS N123").unwrap();
        let d = sums(&run(&mut rx, &mut g, 22.0, 4096));
        assert_eq!(
            d,
            vec![
                "SELCAL AM-CP (G-ABCD)",
                "SELCAL DH-KS (N123)",
                "SELCAL AM-CP (G-ABCD)"
            ],
            "{dm:?} snr {snr} cfo {cfo}"
        );
    }
}

#[test]
fn speech_and_noise_are_quiet() {
    let mut s = ToneScene::new(9);
    s.speech(0.0, 8.0, 0.5);
    let mut g = TonesGen::new(TONES_ID, s, Demod::Fm, 20.0, 0.0, 2);
    let mut rx = TonesRx::new(false);
    let d = run(&mut rx, &mut g, 8.0, 4096);
    assert!(d.is_empty(), "{:?}", sums(&d));
    let mut rx = TonesRx::new(false);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    rx.process(&vec![C32::new(f32::NAN, f32::INFINITY); 5000], &mut out);
    let mut n = Noise::new(1);
    let v: Vec<C32> = (0..(4.0 * RATE) as usize)
        .map(|_| C32::new(n.gauss() as f32, n.gauss() as f32))
        .collect();
    rx.process(&v, &mut out);
    assert!(out.decodes.is_empty(), "{:?}", sums(&out.decodes));
    assert!(rx.set_param("gate", "nope").is_err());
    assert!(rx.set_param("gate_dcs", "D089N").is_err());
    rx.set_param("gate_dcs", "D023N").unwrap();
}

#[test]
fn gate_follows_the_code() {
    let mut s = ToneScene::new(3);
    s.tone(100.0, 0.0, 3.0, 0.12);
    s.speech(0.0, 6.0, 0.4);
    s.tone(88.5, 3.2, 2.8, 0.12);
    let mut g = TonesGen::new(TONES_ID, s, Demod::Fm, 25.0, 0.0, 1);
    let mut rx = TonesRx::new(false);
    rx.set_param("gate", "CTCSS tone").unwrap();
    rx.set_param("gate_ctcss", "100").unwrap();
    run(&mut rx, &mut g, 2.5, 4096);
    assert!(rx.gate_open);
    run(&mut rx, &mut g, 3.0, 4096);
    assert!(!rx.gate_open);
}

#[test]
fn block_sizes_agree() {
    let mut res = Vec::new();
    for b in [1usize, 37, 4096] {
        let mut s = ToneScene::new(1);
        s.dtmf("42", 0.2, 0.1, 0.1, 0.5);
        s.selcal("BEHM", 1.0, 0.5);
        s.pad(6.0);
        let mut g = TonesGen::new(TONES_ID, s, Demod::Fm, 25.0, 0.0, 1);
        let mut rx = TonesRx::new(false);
        res.push(sums(&run(&mut rx, &mut g, 6.0, b)));
    }
    assert_eq!(res[0], vec!["DTMF 42", "SELCAL BE-HM"]);
    assert_eq!(res[0], res[1]);
    assert_eq!(res[0], res[2]);
}
