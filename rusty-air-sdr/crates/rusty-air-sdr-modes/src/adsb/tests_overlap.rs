// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Two replies at the same time: the stronger one is decoded and subtracted, then the weaker one is found on what is left.

use super::demod::{Demod, RawFrame};
use super::signal::{Rng, encode_ident, encode_position, frame_signal};
use rusty_air_sdr_core::Complex32;

/// Pairs of frames; the second one starts `gap_us` after the first one, `rel_db` weaker (negative: stronger), with its
/// own carrier offset and phase. Returns the frames that were decoded and the demodulator.
fn run(
    overlap: (bool, bool),
    pairs: usize,
    gap_us: f64,
    rel_db: f32,
    noise: f32,
) -> (Vec<[u8; 14]>, Demod) {
    let mut rng = Rng::new(11);
    let mut gauss = move || {
        let u = rng.uni().max(1e-300);
        let v = rng.uni();
        ((-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()) as f32
    };
    let len = 4096;
    let mut x = Vec::with_capacity((pairs + 4) * len);
    // noise alone first: the noise floor must be known
    for _ in 0..4 * len {
        x.push(Complex32::new(noise * gauss(), noise * gauss()));
    }
    let mut rng2 = Rng::new(3);
    for i in 0..pairs {
        let a = encode_ident(0x4840D6 + i as u32, "KLM1023");
        let b = encode_position(
            0x3C6444 + i as u32,
            52.0 + 0.01 * i as f64,
            4.0,
            35_000.0,
            i % 2 == 1,
        );
        // each pair at another sampling phase
        let start = 300.0 + rng2.range(0.0, 0.5);
        let mut s = frame_signal(&a, 112, 0.5, start, len);
        let amp_b = 0.5 * 10f32.powf(-rel_db / 20.0);
        let sb = frame_signal(&b, 112, amp_b, start + gap_us, len);
        let (f_a, f_b) = (rng2.range(-60e3, 60e3), rng2.range(-60e3, 60e3));
        let ph_b = rng2.range(0.0, std::f64::consts::TAU);
        for (n, v) in s.iter_mut().enumerate() {
            let t = n as f64 / 2e6;
            let ra = Complex32::from_polar(1.0, (std::f64::consts::TAU * f_a * t) as f32);
            let rb = Complex32::from_polar(1.0, (std::f64::consts::TAU * f_b * t + ph_b) as f32);
            *v = *v * ra + sb[n] * rb + Complex32::new(noise * gauss(), noise * gauss());
        }
        x.extend(s);
    }
    let mut d = Demod::new();
    (d.overlap, d.separate) = overlap;
    let mut got = Vec::new();
    let mut sink = |f: &RawFrame| {
        // only the extended squitters (their CRC is complete): what the test sent
        if f.bytes[0] >> 3 == 17 && f.fixed == 0 {
            got.push(f.bytes);
            true
        } else {
            false
        }
    };
    for c in x.chunks(1000) {
        d.feed(c, &mut sink);
    }
    (got, d)
}

fn count(got: &[[u8; 14]], icao0: u32, pairs: usize) -> usize {
    (0..pairs as u32)
        .filter(|i| {
            let icao = icao0 + i;
            got.iter()
                .any(|b| u32::from_be_bytes([0, b[1], b[2], b[3]]) == icao)
        })
        .count()
}

#[test]
fn weaker_reply_under_a_stronger_one_is_recovered() {
    let pairs = 40;
    for (gap_us, rel_db) in [(30.0, 8.0), (61.3, 10.0), (20.0, -8.0)] {
        let (off, _) = run((false, false), pairs, gap_us, rel_db, 0.01);
        let (on, d) = run((true, true), pairs, gap_us, rel_db, 0.01);
        let (a_off, b_off) = (count(&off, 0x4840D6, pairs), count(&off, 0x3C6444, pairs));
        let (a_on, b_on) = (count(&on, 0x4840D6, pairs), count(&on, 0x3C6444, pairs));
        eprintln!(
            "gap {gap_us} us, {rel_db} dB: off {a_off}+{b_off}, on {a_on}+{b_on} of {pairs}+{pairs}; cancelled {}, recovered {}",
            d.cancelled, d.recovered
        );
        // no frame is given twice, and none that was not sent
        assert_eq!(on.len(), a_on + b_on, "frames {}", on.len());
        assert!(a_on + b_on >= a_off + b_off);
        assert!(a_on + b_on >= 2 * pairs * 8 / 10, "on {a_on}+{b_on}");
        assert!(a_off + b_off <= pairs * 13 / 10, "off {a_off}+{b_off}");
        assert!(d.recovered as usize >= pairs / 2);
    }
}

#[test]
fn single_frames_and_noise_are_not_changed() {
    // one frame alone: decoded once with and without the recovery; the second "reply" is 60 dB down
    let (off, _) = run((false, false), 30, 30.0, 60.0, 0.02);
    let (on, d) = run((true, true), 30, 30.0, 60.0, 0.02);
    assert_eq!(count(&off, 0x4840D6, 30), 30);
    assert_eq!((on.len(), count(&on, 0x4840D6, 30)), (30, 30));
    assert_eq!(d.cancelled, 30);
    assert_eq!(d.recovered, 0);
}

#[test]
fn settings_switch_the_slicers_and_survive_a_reset() {
    use rusty_air_sdr_core::Receiver;
    let mut rx = super::AdsbReceiver::new();
    assert!(rx.params().iter().all(|p| p.value == "true"));
    rx.set_param("overlap", "false").unwrap();
    rx.set_param("coherent", "false").unwrap();
    rx.reset();
    assert!(!rx.demod.overlap && !rx.demod.coherent);
    assert!(rx.set_param("overlap", "1").is_err());
    assert!(rx.set_param("other", "true").is_err());
}

/// Two replies of near level (4 to 6 dB apart): the separation slicer adds decodes and gives no wrong frame.
#[test]
fn separation_slicer_adds_decodes_at_near_levels() {
    let pairs = 40;
    let (mut with, mut without) = (0, 0);
    for (gap_us, rel_db) in [(23.1, 6.0), (36.4, 4.0), (51.8, 5.0), (9.7, 6.0)] {
        let (on, _) = run((true, true), pairs, gap_us, rel_db, 0.01);
        let (off, _) = run((true, false), pairs, gap_us, rel_db, 0.01);
        let n = |g: &[[u8; 14]]| count(g, 0x4840D6, pairs) + count(g, 0x3C6444, pairs);
        eprintln!(
            "gap {gap_us} us, {rel_db} dB: separation {}, without {}",
            n(&on),
            n(&off)
        );
        assert_eq!(on.len(), n(&on));
        with += n(&on);
        without += n(&off);
    }
    assert!(with > without, "separation {with}, without {without}");
}
