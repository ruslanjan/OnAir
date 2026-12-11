// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! FSK rows: generator + noise (SNR in 3 kHz) + frequency and clock offsets through the receiver.

use crate::common::testutil::{abuse, run};
use crate::common::{LoopOpt, RATE24};
use crate::fsk::FskKind;
use crate::fskmode::{FskGen, FskReceiver, test_cfg};
use rusty_air_sdr_core::ModeId;

fn go(
    kind: FskKind,
    snr: f64,
    cfo: f64,
    ppm: f64,
    secs: f64,
    block: usize,
) -> crate::common::testutil::Run {
    let id = ModeId("t");
    let o = LoopOpt {
        snr_db: Some(snr),
        cfo_hz: cfo,
        ppm,
        seed: 7,
        ..LoopOpt::default()
    };
    let mut g = FskGen::new(id, &test_cfg(kind), &o);
    let mut rx = FskReceiver::new(id, kind);
    run(&mut g, &mut rx, (secs * RATE24) as usize, block)
}

const WANT: &str = "THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG";

/// (kind, seconds, SNR in 3 kHz): the text (or, for EFR, three telegrams) with no offset, +70 Hz +60 ppm and -70 Hz -60 ppm.
const CASES: [(FskKind, f64, f64); 8] = [
    (FskKind::ArqE, 22.0, 0.0),
    (FskKind::ArqN, 22.0, 0.0),
    (FskKind::Autospec, 30.0, -3.0),
    (FskKind::Spread, 35.0, -3.0),
    (FskKind::GTor, 10.0, 15.0),
    (FskKind::Efr, 12.0, 3.0),
    (FskKind::Piccolo6, 22.0, -3.0),
    (FskKind::Coquelet8, 22.0, -3.0),
];

fn ok(k: FskKind, r: &crate::common::testutil::Run) -> bool {
    match k {
        FskKind::Efr => {
            r.decodes
                .iter()
                .filter(|d| {
                    d.summary
                        .starts_with("EFR telegram ok: message 37, address 12 / 34")
                })
                .count()
                >= 3
                && r.text.contains("4F4E414952204846205554494C495459")
        }
        _ => r.text.contains(WANT),
    }
}

#[test]
fn decodes_with_noise_and_offsets() {
    for (k, secs, snr) in CASES {
        for (cfo, ppm) in [(0.0, 0.0), (70.0, 60.0), (-70.0, -60.0)] {
            let r = go(k, snr, cfo, ppm, secs, 4096);
            assert!(ok(k, &r), "{k:?} {snr} dB {cfo} Hz {ppm} ppm: {:?}", r.text);
        }
    }
}

#[test]
fn gtor_frames_are_decodes() {
    let r = go(FskKind::GTor, 20.0, 0.0, 0.0, 6.0, 4096);
    let d: Vec<_> = r
        .decodes
        .iter()
        .filter(|d| d.summary.starts_with("G-TOR 300 Bd data"))
        .collect();
    assert!(d.len() >= 2, "{:?}", r.decodes);
    assert!(
        d[0].fields
            .iter()
            .any(|(k, v)| k == "text" && v.starts_with("ONAIR HF UTILITY"))
    );
}

#[test]
fn block_sizes_give_the_same_output() {
    for (k, secs) in [
        (FskKind::ArqE, 20.0),
        (FskKind::Coquelet8, 18.0),
        (FskKind::Efr, 6.0),
    ] {
        let s = |b| {
            let r = go(k, 10.0, 30.0, 20.0, secs, b);
            (
                r.text,
                r.decodes
                    .iter()
                    .map(|d| d.summary.clone())
                    .collect::<Vec<_>>(),
            )
        };
        let a = s(4096);
        assert!(!a.0.is_empty(), "{k:?}");
        assert_eq!(a, s(37), "{k:?}");
        assert_eq!(a, s(1), "{k:?}");
    }
}

#[test]
fn noise_gives_no_messages() {
    use crate::common::Rng;
    use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};
    for k in [FskKind::GTor, FskKind::Efr] {
        let mut rx = FskReceiver::new(ModeId("t"), k);
        let mut rng = Rng::new(3);
        let mut out = RxOutput::default();
        for _ in 0..60 {
            let x: Vec<Complex32> = (0..4800)
                .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
                .collect();
            rx.process(&x, &mut out);
        }
        assert!(!out.decodes.iter().any(
            |d| d.summary.starts_with("G-TOR 300") || d.summary.starts_with("EFR telegram ok")
        ));
    }
}

#[test]
fn bad_input() {
    for k in [FskKind::ArqE, FskKind::GTor, FskKind::Coquelet8] {
        abuse(&mut FskReceiver::new(ModeId("t"), k), RATE24);
    }
}

#[test]
#[ignore]
fn thresholds() {
    for (k, s) in [
        (FskKind::ArqE, 25.0),
        (FskKind::ArqN, 25.0),
        (FskKind::Autospec, 30.0),
        (FskKind::Spread, 35.0),
        (FskKind::GTor, 12.0),
        (FskKind::Efr, 12.0),
        (FskKind::Piccolo6, 25.0),
        (FskKind::Coquelet8, 25.0),
    ] {
        for snr in [12.0, 9.0, 6.0, 3.0, -3.0, -6.0, -9.0] {
            let mut ok = 0;
            for (cfo, ppm) in [(0.0, 0.0), (70.0, 60.0), (-70.0, -60.0)] {
                let r = go(k, snr, cfo, ppm, s, 4096);
                if r.text.contains(WANT) || (k == FskKind::Efr && r.decodes.len() >= 3) {
                    ok += 1;
                }
            }
            eprintln!("{k:?} {snr} dB: {ok}/3");
        }
    }
}
