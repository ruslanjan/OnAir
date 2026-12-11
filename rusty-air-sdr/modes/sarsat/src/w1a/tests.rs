// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Generator -> noise -> receiver tests of the W1A modes.

use super::elt::{EltOptions, EltReceiver, gen_elt};
use super::invert::{InvertOptions, InvertReceiver, gen_invert};
use super::packet::{PacketOptions, PacketReceiver, gen_packet, junk, test_info};
use super::{RATE, impair};
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Receiver, RxOutput};

const ELT: ModeId = ModeId("elt_121_5_mhz");
const INV: ModeId = ModeId("voice_inversion_scrambler");
const PKT: ModeId = ModeId("hf_packet_300_bd");

fn run<R: Receiver>(rx: &mut R, x: &[Complex32], block: usize) -> (Vec<Decode>, usize) {
    let mut out = RxOutput::default();
    let mut all = Vec::new();
    let mut audio = 0;
    for c in x.chunks(block.max(1)) {
        out.clear();
        rx.process(c, &mut out);
        all.append(&mut out.decodes);
        if let Some(a) = out.audio.take() {
            assert_eq!(a.rate, 48_000);
            assert!(a.samples.iter().all(|v| v.is_finite() && v.abs() <= 1.0));
            audio += a.samples.len();
        }
    }
    (all, audio)
}

fn field<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|f| f.0 == k)
        .map_or("", |f| f.1.as_str())
}

fn bad_inputs<R: Receiver>(mut mk: impl FnMut() -> R) {
    let mut x = junk((4.0 * RATE) as usize, 3);
    for i in (0..x.len()).step_by(997) {
        x[i] = Complex32::new(f32::NAN, f32::INFINITY);
    }
    for v in &mut x[10_000..12_000] {
        *v = Complex32::new(1e30, -1e30);
    }
    assert!(run(&mut mk(), &x, 4096).0.is_empty());
    assert!(run(&mut mk(), &[], 1).0.is_empty());
    assert!(
        run(&mut mk(), &vec![Complex32::default(); 50_000], 37)
            .0
            .is_empty()
    );
}

// ------------------------------------------------------------------ ELT

#[test]
fn elt_sweep_blocks_and_noise() {
    // 10 dB in 3 kHz, 40 Hz carrier offset, 300 ppm clock error.
    let x = impair(&gen_elt(&EltOptions::default()), 40.0, 10.0, 300.0, 7);
    let mut first = None;
    for block in [4096, 37, 1] {
        let (d, _) = run(&mut EltReceiver::new(ELT), &x, block);
        assert_eq!(d.len(), 1, "block {block}");
        let r: f64 = field(&d[0], "sweep_rate_hz").parse().unwrap();
        assert!((r - 3.0).abs() < 0.2, "rate {r}");
        let hi: f64 = field(&d[0], "sweep_high_hz").parse().unwrap();
        let lo: f64 = field(&d[0], "sweep_low_hz").parse().unwrap();
        assert!(hi > 1300.0 && lo < 600.0, "{hi} {lo}");
        if let Some(f) = &first {
            assert_eq!(f, &d[0].summary);
        } else {
            first = Some(d[0].summary.clone());
        }
    }
    // 2 sweeps per second, the slowest allowed
    let x = impair(
        &gen_elt(&EltOptions {
            sweep_hz: 2.0,
            ..EltOptions::default()
        }),
        0.0,
        15.0,
        0.0,
        8,
    );
    let (d, _) = run(&mut EltReceiver::new(ELT), &x, 4096);
    assert_eq!(d.len(), 1);
    assert!((field(&d[0], "sweep_rate_hz").parse::<f64>().unwrap() - 2.0).abs() < 0.15);
}

#[test]
fn elt_rejects_steady_and_rising_tones() {
    // a steady 1 kHz tone on the carrier, and a tone sweeping upwards, are not an ELT
    let n = (6.0 * RATE) as usize;
    let steady: Vec<Complex32> = (0..n)
        .map(|i| {
            Complex32::new(
                0.5 * (1.0 + 0.9 * (2.0 * std::f64::consts::PI * 1000.0 * i as f64 / RATE).sin())
                    as f32,
                0.0,
            )
        })
        .collect();
    assert!(
        run(
            &mut EltReceiver::new(ELT),
            &impair(&steady, 0.0, 20.0, 0.0, 1),
            4096
        )
        .0
        .is_empty()
    );
    let up = gen_elt(&EltOptions {
        high_hz: 300.0,
        low_hz: 1600.0,
        ..EltOptions::default()
    });
    assert!(
        run(
            &mut EltReceiver::new(ELT),
            &impair(&up, 0.0, 20.0, 0.0, 2),
            4096
        )
        .0
        .is_empty()
    );
    bad_inputs(|| EltReceiver::new(ELT));
}

// ------------------------------------------------------------------ inversion

#[test]
fn inversion_found_and_descrambled() {
    // 3 kHz inversion carrier, 20 dB in 3 kHz, 150 Hz FM carrier offset
    let x = impair(&gen_invert(&InvertOptions::default()), 150.0, 20.0, 0.0, 4);
    for block in [4096, 37] {
        let mut rx = InvertReceiver::new(INV);
        let (d, audio) = run(&mut rx, &x, block);
        assert_eq!(
            d.len(),
            1,
            "block {block}: {:?}",
            d.iter().map(|d| &d.summary).collect::<Vec<_>>()
        );
        let fc: f64 = field(&d[0], "carrier_hz").parse().unwrap();
        assert!((fc - 3000.0).abs() <= 150.0, "carrier {fc}");
        assert!(audio >= x.len() * 4 - 4, "audio {audio}");
    }
    // another carrier
    let x = impair(
        &gen_invert(&InvertOptions {
            invert_hz: 3300.0,
            seed: 2,
            ..InvertOptions::default()
        }),
        0.0,
        25.0,
        0.0,
        5,
    );
    let (d, _) = run(&mut InvertReceiver::new(INV), &x, 4096);
    assert_eq!(d.len(), 1);
    let fc: f64 = field(&d[0], "carrier_hz").parse().unwrap();
    assert!((fc - 3300.0).abs() <= 150.0, "carrier {fc}");
}

#[test]
fn clear_speech_and_junk_are_not_inverted() {
    let x = impair(
        &gen_invert(&InvertOptions {
            invert_hz: 0.0,
            ..InvertOptions::default()
        }),
        0.0,
        25.0,
        0.0,
        6,
    );
    let mut rx = InvertReceiver::new(INV);
    assert!(run(&mut rx, &x, 4096).0.is_empty());
    assert!(
        rx.status().text.contains("not inverted"),
        "{}",
        rx.status().text
    );
    bad_inputs(|| InvertReceiver::new(INV));
    // forced carrier: audio flows, no decode
    let mut rx = InvertReceiver::new(INV);
    assert!(rx.set_param("carrier_hz", "3000").is_ok());
    assert!(rx.set_param("carrier_hz", "x").is_err());
    let (d, audio) = run(&mut rx, &x[..24_000], 4096);
    assert!(d.is_empty() && audio == 96_000);
}

// ------------------------------------------------------------------ packet

fn packet_signal(cfo: f64, snr: f64, ppm: f64, seed: u64) -> Vec<Complex32> {
    impair(&gen_packet(&PacketOptions::default()), cfo, snr, ppm, seed)
}

fn check_frames(d: &[Decode], what: &str) {
    let got: Vec<&str> = d.iter().map(|d| field(d, "info")).collect();
    let want: Vec<String> = (1..=4).map(|i| test_info(i, 4)).collect();
    assert_eq!(got, want, "{what}");
    assert_eq!(field(&d[0], "from"), "N0CALL");
    assert_eq!(field(&d[1], "from"), "OZ1ABC-1");
    assert_eq!(field(&d[0], "to"), "CQ");
    assert_eq!(field(&d[0], "type"), "UI");
}

#[test]
fn packet_frames_blocks_offsets() {
    // 12 dB in 3 kHz, 40 Hz mistuning, 500 ppm clock error
    let x = packet_signal(40.0, 12.0, 500.0, 11);
    for block in [4096, 37, 1] {
        let mut rx = PacketReceiver::new(PKT);
        let (d, _) = run(&mut rx, &x, block);
        check_frames(&d, &format!("block {block}"));
        assert!(
            (rx.tone_offset_hz() - 40.0).abs() < 25.0,
            "offset {}",
            rx.tone_offset_hz()
        );
    }
    let (d, _) = run(
        &mut PacketReceiver::new(PKT),
        &packet_signal(-60.0, 12.0, -500.0, 12),
        4096,
    );
    check_frames(&d, "-60 Hz");
}

#[test]
fn packet_lock_ends_when_the_frames_stop() {
    let mut rx = PacketReceiver::new(PKT);
    assert!(!rx.status().locked);
    let (d, _) = run(&mut rx, &packet_signal(0.0, 20.0, 0.0, 13), 4096);
    check_frames(&d, "lock");
    // one more block: the lock follows the count of the block before
    run(&mut rx, &vec![Complex32::default(); 4096], 4096);
    assert!(rx.status().locked);
    // a minute with no frame: "decoded since the start" is not a lock
    let quiet = vec![Complex32::default(); (60.0 * RATE) as usize];
    let (d, _) = run(&mut rx, &quiet, 65_536);
    assert!(d.is_empty());
    let st = rx.status();
    assert!(!st.locked && st.decodes == 4, "{}", st.text);
}

#[test]
fn packet_junk() {
    bad_inputs(|| PacketReceiver::new(PKT));
}

#[test]
#[ignore]
fn w1a_sweep() {
    for snr in [6.0, 8.0, 10.0, 12.0, 14.0, 16.0] {
        let mut n = 0;
        for seed in 1..=5 {
            n += run(
                &mut PacketReceiver::new(PKT),
                &packet_signal(30.0, snr, 0.0, seed),
                4096,
            )
            .0
            .len();
        }
        let mut e = 0;
        for seed in 1..=5 {
            e += run(
                &mut EltReceiver::new(ELT),
                &impair(&gen_elt(&EltOptions::default()), 0.0, snr - 2.0, 0.0, seed),
                4096,
            )
            .0
            .len();
        }
        let mut v = 0;
        for seed in 1..=3 {
            let x = impair(
                &gen_invert(&InvertOptions {
                    seed,
                    ..InvertOptions::default()
                }),
                0.0,
                snr,
                0.0,
                seed,
            );
            v += run(&mut InvertReceiver::new(INV), &x, 4096).0.len();
        }
        println!(
            "snr {snr}: packet {n} of 20 frames; ELT at {} dB {e} of 5; inversion {v} of 3",
            snr - 2.0
        );
    }
}

#[test]
fn inversion_without_noise() {
    let x = gen_invert(&InvertOptions {
        seconds: 8.0,
        ..InvertOptions::default()
    });
    let (d, _) = run(&mut InvertReceiver::new(INV), &x, 4096);
    assert_eq!(d.len(), 1);
}
