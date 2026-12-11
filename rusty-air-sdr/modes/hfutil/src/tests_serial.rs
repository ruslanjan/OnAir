// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! MIL-STD-188-110 and STANAG 4285: generator + noise (SNR in 3 kHz) + offsets through the receiver.

use crate::common::testutil::{abuse, run};
use crate::common::{LoopOpt, RATE24};
use crate::serial::{SerialGenCfg, SerialStd};
use crate::serialmode::{SerialGen, SerialReceiver};

const WANT: &str = "ONAIR HF UTILITY TEST SIGNAL 12345 THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG";

fn go(
    cfg: &SerialGenCfg,
    snr: f64,
    cfo: f64,
    ppm: f64,
    secs: f64,
    block: usize,
) -> crate::common::testutil::Run {
    let o = LoopOpt {
        snr_db: Some(snr),
        cfo_hz: cfo,
        ppm,
        gap_sec: 1.0,
        seed: 5,
        ..LoopOpt::default()
    };
    let mut g = SerialGen::new(cfg, &o);
    let mut rx = SerialReceiver::new(cfg.std);
    run(&mut g, &mut rx, (secs * RATE24) as usize, block)
}

fn messages(r: &crate::common::testutil::Run) -> Vec<String> {
    r.decodes
        .iter()
        .filter(|d| d.summary.starts_with("message: "))
        .map(|d| d.summary[9..].to_string())
        .collect()
}

#[test]
#[ignore]
fn explore() {
    for (std, bps, lng, coded, secs) in [
        (SerialStd::Mil110, 600, false, true, 8.0),
        (SerialStd::Mil110, 2400, false, true, 6.0),
        (SerialStd::Mil110, 4800, false, true, 6.0),
        (SerialStd::Mil110, 1200, true, true, 16.0),
        (SerialStd::Mil110, 150, false, true, 12.0),
        (SerialStd::Mil110, 75, false, true, 20.0),
        (SerialStd::Stanag4285, 600, false, true, 8.0),
        (SerialStd::Stanag4285, 2400, false, true, 6.0),
        (SerialStd::Stanag4285, 1200, true, true, 12.0),
        (SerialStd::Stanag4285, 75, false, true, 20.0),
    ] {
        let mut c = SerialGenCfg::new(std, bps);
        c.long_intl = lng;
        c.coded = coded;
        let r = go(&c, 20.0, 0.0, 0.0, secs, 4096);
        eprintln!(
            "{std:?} {bps} {lng}: {:?}\n   {:?}",
            messages(&r),
            r.decodes.iter().map(|d| &d.summary).collect::<Vec<_>>()
        );
    }
}

#[test]
fn decodes_with_noise_and_offsets() {
    // (standard, bit/s, seconds, SNR in 3 kHz): the message with no offset, +40 Hz +30 ppm, -40 Hz -30 ppm
    for (std, bps, secs, snr) in [
        (SerialStd::Mil110, 2400, 6.0, 10.0),
        (SerialStd::Mil110, 600, 8.0, 3.0),
        (SerialStd::Mil110, 75, 22.0, 0.0),
        (SerialStd::Stanag4285, 2400, 6.0, 10.0),
        (SerialStd::Stanag4285, 600, 8.0, 3.0),
        (SerialStd::Stanag4285, 75, 22.0, 0.0),
    ] {
        for (cfo, ppm) in [(0.0, 0.0), (40.0, 30.0), (-40.0, -30.0)] {
            let r = go(&SerialGenCfg::new(std, bps), snr, cfo, ppm, secs, 4096);
            assert!(
                messages(&r).iter().any(|m| m == WANT),
                "{std:?} {bps} {snr} dB {cfo} Hz: {:?}",
                r.decodes
            );
        }
    }
}

#[test]
fn other_rates_and_interleavers() {
    for (std, bps, lng, secs) in [
        (SerialStd::Mil110, 4800, false, 5.0),
        (SerialStd::Mil110, 1200, true, 16.0),
        (SerialStd::Mil110, 300, false, 8.0),
        (SerialStd::Mil110, 150, false, 10.0),
        (SerialStd::Stanag4285, 1200, true, 12.0),
        (SerialStd::Stanag4285, 300, false, 8.0),
    ] {
        let mut c = SerialGenCfg::new(std, bps);
        c.long_intl = lng;
        let r = go(&c, 15.0, 0.0, 0.0, secs, 4096);
        let m = messages(&r);
        assert!(m.iter().any(|m| m == WANT), "{std:?} {bps} {lng}: {m:?}");
        // the end-of-message word and what follows never reach the text
        assert!(m.iter().all(|m| m.len() <= WANT.len()), "{m:?}");
    }
}

#[test]
fn stanag_4285_uncoded_forced() {
    use rusty_air_sdr_core::Receiver;
    let mut c = SerialGenCfg::new(SerialStd::Stanag4285, 2400);
    c.coded = false;
    let o = LoopOpt {
        snr_db: Some(20.0),
        gap_sec: 1.0,
        seed: 5,
        ..LoopOpt::default()
    };
    let mut g = SerialGen::new(&c, &o);
    let mut rx = SerialReceiver::new(SerialStd::Stanag4285);
    rx.set_param("profile", "2400 bit/s uncoded").unwrap();
    assert!(rx.set_param("profile", "9600").is_err());
    let r = run(&mut g, &mut rx, (3.0 * RATE24) as usize, 4096);
    assert!(r.text.contains(WANT), "{:?}", r.text);
}

#[test]
fn stanag_5066_through_110() {
    use crate::serial::{gen_serial, make_5066_non_arq};
    use crate::serialmode::text_bits;
    use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};
    let pdu = make_5066_non_arq(b"5066 PAYLOAD TEST", 0x0102, 0x0304);
    let mut bits = text_bits("XX");
    for b in &pdu {
        for i in 0..8 {
            bits.push((b >> i) & 1);
        }
    }
    let mut x = gen_serial(&SerialGenCfg::new(SerialStd::Mil110, 1200), &bits);
    x.extend(vec![Complex32::default(); 24000]);
    let mut rx = SerialReceiver::new(SerialStd::Mil110);
    let mut out = RxOutput::default();
    rx.process(&x, &mut out);
    let d: Vec<_> = out
        .decodes
        .iter()
        .filter(|d| d.summary.starts_with("STANAG 5066"))
        .collect();
    assert_eq!(d.len(), 1, "{:?}", out.decodes);
    assert_eq!(
        d[0].summary,
        "STANAG 5066 NON_ARQ_DATA  0102 -> 0304  17 bytes, CRC ok"
    );
}

#[test]
fn block_sizes_give_the_same_output() {
    for std in [SerialStd::Mil110, SerialStd::Stanag4285] {
        let s = |b| {
            let r = go(&SerialGenCfg::new(std, 600), 10.0, 25.0, 15.0, 6.0, b);
            (
                r.text,
                r.decodes
                    .iter()
                    .map(|d| d.summary.clone())
                    .collect::<Vec<_>>(),
            )
        };
        let a = s(4096);
        assert!(a.0.contains(WANT), "{std:?} {a:?}");
        assert_eq!(a, s(37));
        assert_eq!(a, s(1));
    }
}

#[test]
fn noise_gives_no_messages() {
    use crate::common::Rng;
    use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};
    for std in [SerialStd::Mil110, SerialStd::Stanag4285] {
        let mut rx = SerialReceiver::new(std);
        let mut rng = Rng::new(3);
        let mut out = RxOutput::default();
        for _ in 0..50 {
            let x: Vec<Complex32> = (0..4800)
                .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
                .collect();
            rx.process(&x, &mut out);
        }
        assert!(
            !out.decodes
                .iter()
                .any(|d| d.summary.starts_with("message") || d.summary.starts_with("STANAG 5066"))
        );
    }
}

#[test]
fn bad_input() {
    abuse(&mut SerialReceiver::new(SerialStd::Mil110), RATE24);
    abuse(&mut SerialReceiver::new(SerialStd::Stanag4285), RATE24);
    let _ = WANT;
}

#[test]
#[ignore]
fn thresholds() {
    for (std, bps, secs) in [
        (SerialStd::Mil110, 2400, 6.0),
        (SerialStd::Mil110, 600, 8.0),
        (SerialStd::Mil110, 75, 22.0),
        (SerialStd::Stanag4285, 2400, 6.0),
        (SerialStd::Stanag4285, 600, 8.0),
        (SerialStd::Stanag4285, 75, 22.0),
    ] {
        for snr in [15.0, 10.0, 6.0, 3.0, 0.0, -3.0] {
            let mut ok = 0;
            for (cfo, ppm) in [(0.0, 0.0), (40.0, 30.0), (-40.0, -30.0)] {
                let r = go(&SerialGenCfg::new(std, bps), snr, cfo, ppm, secs, 4096);
                if messages(&r).iter().any(|m| m == WANT) {
                    ok += 1;
                }
            }
            eprintln!("{std:?} {bps} {snr} dB: {ok}/3");
        }
    }
}
