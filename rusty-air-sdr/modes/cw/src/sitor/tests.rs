// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! SITOR tests: NAVTEX in SITOR-B with noise, inverted and off frequency; SITOR-A with repeats and a change of
//! direction; block sizes; bad input.

use super::arq::{ArqGenCfg, gen_sitor_arq};
use super::{NAVTEX_TEXT, SitorGen, SitorReceiver, fec_bits, fsk_samples};
use crate::common::{Collected, RATE, Rng, abuse, add_noise, feed_blocks, generate, sigma_for};

fn chan(c: &Collected, k: &str) -> String {
    c.channel_text()
        .into_iter()
        .filter(|(a, _)| a == k)
        .map(|(_, t)| t)
        .collect()
}

fn rx_of(x: &[Complex32], block: usize) -> Collected {
    let mut rx = SitorReceiver::new();
    let mut c = Collected::default();
    feed_blocks(&mut rx, x, block, &mut c);
    c
}
use rusty_air_sdr_core::Complex32;

fn noisy(mut x: Vec<Complex32>, amp: f32, snr500: f64, seed: u64) -> Vec<Complex32> {
    let mut v = vec![Complex32::default(); 6000];
    v.append(&mut x);
    v.extend(vec![Complex32::default(); 12000]);
    add_noise(
        &mut v,
        sigma_for((amp * amp) as f64, snr500, 500.0, RATE),
        &mut Rng::new(seed),
    );
    v
}

#[test]
fn navtex_fec() {
    for (centre, invert, snr) in [
        (1700.0, false, 12.0),
        (-420.0, true, 12.0),
        (2311.0, false, 6.0),
    ] {
        let mut bits = fec_bits(NAVTEX_TEXT, 3.0);
        if invert {
            bits.iter_mut().for_each(|b| *b ^= 1);
        }
        let x = noisy(fsk_samples(&bits, RATE, centre, 0.1), 0.1, snr, 3);
        let c = rx_of(&x, 4096);
        let d = c
            .decodes
            .iter()
            .find(|d| d.summary.starts_with("NAVTEX AA01"))
            .unwrap_or_else(|| panic!("{centre}: {:?}\n{}", c.decodes, c.all_text()));
        let text = &d.fields.iter().find(|(k, _)| k == "text").unwrap().1;
        assert!(
            text.contains("DERELICT FISHING VESSEL ADRIFT IN 50-52.3N 001-24.8E."),
            "{text}"
        );
        assert!(
            chan(&c, "SITOR-B").contains("NAVAREA I WARNING 331"),
            "{}",
            chan(&c, "SITOR-B")
        );
    }
}

#[test]
fn arq_link() {
    let cfg = ArqGenCfg {
        change_over: true,
        text2: "R R QSL TNX\n".into(),
        ..ArqGenCfg::default()
    };
    let x = gen_sitor_arq(&cfg, "QTC 1 MSG FOR MV NORTHERN STAR\nTKS 73\n");
    let x = noisy(x.iter().map(|v| v * 0.1).collect(), 0.1, 20.0, 4);
    let c = rx_of(&x, 4096);
    let t = chan(&c, "SITOR-A");
    assert!(t.contains("QTC 1 MSG FOR MV NORTHERN STAR"), "{t}");
    // the other station's text, without the event lines between its blocks
    let plain: String = t.lines().filter(|l| !l.starts_with('[')).collect();
    assert!(plain.contains("QSL TNX"), "{t}");
    assert!(
        !t.contains("NORTHERN STARNORTHERN"),
        "a repeat got through: {t}"
    );
    assert!(
        c.decodes
            .iter()
            .any(|d| d.summary == "SITOR-A: call to QCXT"),
        "{:?}",
        c.decodes
    );
    assert!(
        c.decodes
            .iter()
            .any(|d| d.summary.contains("end of communication"))
    );
}

#[test]
fn generator_and_block_sizes() {
    let mut g = SitorGen::new(15.0, 7);
    let x = generate(&mut g, (RATE * 70.0) as usize);
    let mut want: Option<String> = None;
    for b in [1usize, 37, 4096] {
        let c = rx_of(&x, b);
        let t = format!("{}\n{}", chan(&c, "SITOR-B"), chan(&c, "SITOR-A"));
        assert!(
            t.contains("MARINERS ARE REQUESTED TO KEEP A SHARP LOOKOUT.")
                && t.contains("NORTHERN STAR"),
            "{t}"
        );
        if let Some(w) = &want {
            assert_eq!(w, &t);
        }
        want = Some(t);
    }
}

#[test]
fn noise_and_bad_input() {
    let x = noisy(Vec::new(), 0.1, 10.0, 9);
    let mut big = x.clone();
    for _ in 0..20 {
        big.extend_from_slice(&x);
    }
    let c = rx_of(&big, 4096);
    assert!(c.decodes.is_empty(), "{:?}", c.decodes);
    let mut rx = SitorReceiver::new();
    abuse(&mut rx, RATE);
}
