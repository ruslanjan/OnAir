// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! End-to-end workbench tests: known signals through the receiver.

use super::signal::{GenSpec, generate};
use super::*;
use crate::wb::demod::tests::bit_errors;

const FS: f64 = 250e3;

fn run(spec: &GenSpec, blk: usize) -> (WbReceiver, RxOutput) {
    let s = generate(spec);
    let mut rx = WbReceiver::with_rate(spec.rate);
    rx.set_tuning(100e6, 0.0);
    rx.set_param("differential", &spec.differential.to_string())
        .unwrap();
    rx.set_param(
        "capture",
        &(s.x.len() as f64 / spec.rate - 1e-6).to_string(),
    )
    .unwrap();
    let mut out = RxOutput::default();
    let mut last = RxOutput::default();
    for c in s.x.chunks(blk) {
        out.clear();
        rx.process(c, &mut out);
        if !out.tables.is_empty() {
            std::mem::swap(&mut out, &mut last);
        }
    }
    (rx, last)
}

fn spec(kind: Kind, baud: f64, snr: f64, offset: f64) -> GenSpec {
    let bits = (baud * 0.4) as usize * super::signal::bits_per_symbol(kind);
    GenSpec {
        kind,
        rate: FS,
        baud,
        nbits: bits,
        snr_db: snr,
        offset_hz: offset,
        differential: true,
        seed: 3,
        ..GenSpec::default()
    }
}

/// Each digital kind at a stated Es/N0, off centre: the modulation is guessed,
/// the symbol rate is within 1 % and the bits come out (BER < 0.5 %).
#[test]
fn guesses_measures_and_demodulates() {
    // (kind, baud, Es/N0 dB, offset Hz)
    let cases = [
        (Kind::Fsk2, 4800.0, 18.0, 20e3),
        (Kind::Fsk4, 4800.0, 22.0, -15e3),
        (Kind::Msk, 9600.0, 18.0, 30e3),
        (Kind::Ask, 2400.0, 20.0, -40e3),
        (Kind::Bpsk, 9600.0, 15.0, 10e3),
        (Kind::Qpsk, 9600.0, 18.0, -25e3),
        (Kind::Psk8, 9600.0, 22.0, 5e3),
        (Kind::Qam16, 9600.0, 25.0, 12e3),
    ];
    for (kind, baud, snr, off) in cases {
        let g = spec(kind, baud, snr, off);
        let (rx, out) = run(&g, 4096);
        let r = rx.result().expect("analysed");
        assert!(r.signal, "{kind:?}: no signal");
        let b = r.baud.unwrap_or_else(|| panic!("{kind:?}: no symbol rate"));
        assert!((b - baud).abs() < 0.01 * baud, "{kind:?}: {b} Bd");
        assert!(
            (r.spec.centre_hz - off).abs() < 0.1 * baud + 2.0 * r.spec.bin_hz,
            "{kind:?}: centre {}",
            r.spec.centre_hz
        );
        assert_eq!(
            r.guess.kind,
            Some(kind),
            "{kind:?}: guessed {:?} ({})",
            r.guess.kind,
            r.guess.why
        );
        let d = r.demod.as_ref().expect("demodulated");
        assert!(d.ok, "{kind:?}: {}", d.msg);
        if kind != Kind::Qam16 {
            let (e, n) = bit_errors(&generate(&g).bits, &d.bits);
            assert!(
                (e as f64) < 0.005 * n as f64,
                "{kind:?}: {e} of {n} bits wrong"
            );
        } else {
            assert!(d.snr_db > 18.0, "qam evm snr {}", d.snr_db);
        }
        assert!(out.images.iter().all(|i| i.is_valid()));
        assert!(out.images.iter().any(|i| i.key == "wb_eye"));
        assert!(out.tables.iter().any(|t| t.key == "wb_measure"));
    }
}

/// A clock 200 ppm fast is followed; the measured rate moves with it.
#[test]
fn clock_offset() {
    let g = GenSpec {
        clock_ppm: 200.0,
        ..spec(Kind::Qpsk, 9600.0, 18.0, 3e3)
    };
    let (rx, _) = run(&g, 4096);
    let d = rx.result().unwrap().demod.clone().unwrap();
    let (e, n) = bit_errors(&generate(&g).bits, &d.bits);
    assert!((e as f64) < 0.005 * n as f64, "{e} of {n}");
    assert!((d.baud - 9600.0 * 1.0002).abs() < 1.0, "{}", d.baud);
}

/// Widths of a QPSK carrier and the SNR in its band.
#[test]
fn bandwidth_and_snr() {
    let g = spec(Kind::Qpsk, 20000.0, 20.0, 0.0);
    let (rx, _) = run(&g, 4096);
    let s = &rx.result().unwrap().spec;
    // 99 % of a root-raised-cosine (0.35) spectrum is 1.17 Rs; -3 dB is Rs
    assert!(
        (s.obw_hz - 1.17 * 20e3).abs() < 0.06 * 20e3,
        "obw {}",
        s.obw_hz
    );
    assert!((s.bw3_hz - 20e3).abs() < 0.1 * 20e3, "bw3 {}", s.bw3_hz);
    assert!((s.snr_db - 20.0).abs() < 2.0, "snr {}", s.snr_db);
}

#[test]
fn bursts_in_a_capture() {
    let g = GenSpec {
        lead_s: 0.1,
        tail_s: 0.15,
        nbits: 2400,
        ..spec(Kind::Fsk2, 4800.0, 20.0, 0.0)
    };
    let (rx, out) = run(&g, 4096);
    let r = rx.result().unwrap();
    assert_eq!(r.bursts.len(), 1, "{:?}", r.bursts);
    assert!((r.bursts[0].start_s - 0.1).abs() < 0.005);
    assert!(
        (r.bursts[0].len_s - 0.5).abs() < 0.015,
        "{}",
        r.bursts[0].len_s
    );
    assert!(out.tables.iter().any(|t| t.key == "wb_bursts"));
    assert_eq!(r.guess.kind, Some(Kind::Fsk2));
}

#[test]
fn block_sizes_agree() {
    let g = GenSpec {
        nbits: 1500,
        ..spec(Kind::Fsk2, 4800.0, 18.0, 5e3)
    };
    let (a, _) = run(&g, 4096);
    for blk in [1, 37] {
        let (b, _) = run(&g, blk);
        let (ra, rb) = (a.result().unwrap(), b.result().unwrap());
        assert_eq!(ra.baud, rb.baud);
        assert_eq!(
            ra.demod.as_ref().unwrap().bits,
            rb.demod.as_ref().unwrap().bits
        );
    }
}

#[test]
fn noise_settings_and_bad_input() {
    let mut rx = WbReceiver::with_rate(FS);
    rx.set_param("capture", "0.1").unwrap();
    assert!(rx.set_param("kind", "QPSK").is_ok());
    assert!(rx.set_param("kind", "Auto").is_ok());
    assert!(rx.set_param("kind", "AM").is_err());
    assert!(rx.set_param("fft", "1000").is_err());
    assert!(rx.set_param("baud", "-1").is_err());
    let mut out = RxOutput::default();
    let mut rng = crate::common::Rng::new(4);
    let x: Vec<Complex32> = (0..30_000).map(|_| rng.cnoise(1e-4)).collect();
    rx.process(&x, &mut out);
    assert!(!rx.result().unwrap().signal);
    let mut j = vec![Complex32::new(f32::NAN, f32::INFINITY); 30_000];
    j[5] = Complex32::new(1e30, -1e30);
    rx.process(&j, &mut out);
    rx.process(&[], &mut out);
    let y: Vec<Complex32> = (0..30_000)
        .map(|i| Complex32::new((i % 7) as f32, 1e6))
        .collect();
    rx.process(&y, &mut out);
    let _ = rx.status();
    // forced kind and rate on noise
    rx.set_param("kind", "16-QAM").unwrap();
    rx.set_param("baud", "1200").unwrap();
    rx.process(&x, &mut out);
    let _ = rx.status();
}

#[test]
fn analog_guesses() {
    let g = GenSpec {
        kind: Kind::Fm,
        rate: FS,
        dev_hz: 5000.0,
        tone_hz: 1000.0,
        snr_db: 30.0,
        nbits: 0,
        ..GenSpec::default()
    };
    // nbits 0: AM / FM take their length from... a fixed run below
    let n = (FS * 0.3) as usize;
    let mut x = generate(&GenSpec {
        nbits: 1,
        baud: 1.0 / 0.3,
        ..g.clone()
    })
    .x;
    x.truncate(n);
    let mut rx = WbReceiver::with_rate(FS);
    rx.set_param("capture", "0.25").unwrap();
    let mut out = RxOutput::default();
    rx.process(&x, &mut out);
    let r = rx.result().unwrap();
    assert!(r.signal);
    assert!(
        matches!(r.guess.kind, Some(Kind::Fm) | Some(Kind::Fsk2)),
        "{:?} {}",
        r.guess.kind,
        r.guess.why
    );
}

/// The mode's own test signal (QPSK, 25 kBd, +150 kHz, 20 dB, at 2 Msps) through the mode's receiver.
#[test]
fn mode_test_signal() {
    let d = crate::MODES.iter().find(|m| m.info.id == ID).unwrap();
    let mut g = (d.generator.unwrap())();
    let mut rx = (d.receiver)();
    rx.set_param("differential", "true").unwrap();
    let mut x = vec![Complex32::default(); (RATE * 0.26) as usize];
    g.generate(&mut x);
    let mut out = RxOutput::default();
    rx.process(&x, &mut out);
    assert!(rx.status().locked);
    assert!(rx.status().text.starts_with("QPSK"), "{}", rx.status().text);
    let t = out.tables.iter().find(|t| t.key == "wb_measure").unwrap();
    assert!(
        t.rows
            .iter()
            .any(|r| r[0] == "Symbol rate" && r[1].starts_with("250")),
        "{:?}",
        t.rows
    );
}
