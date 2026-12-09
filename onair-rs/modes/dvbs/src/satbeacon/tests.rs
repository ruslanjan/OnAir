// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn run(c: BeaconGenConfig, secs: f64) -> (SatBeaconReceiver, Vec<String>, Vec<Vec<u8>>) {
    let mut g = BeaconGen::new(c);
    let mut rx = SatBeaconReceiver::new();
    rx.set_tuning(11_705.25e6, 0.0);
    let mut out = RxOutput::default();
    let mut x = vec![Complex32::new(0.0, 0.0); 50_000];
    let mut dec = Vec::new();
    let mut frames = Vec::new();
    for _ in 0..(secs * RATE / x.len() as f64) as usize {
        g.generate(&mut x);
        out.clear();
        rx.process(&x, &mut out);
        for d in out.decodes.drain(..) {
            if let Some(b) = d.fields.iter().find(|f| f.0 == "bytes") {
                frames.push(
                    (0..b.1.len() / 2)
                        .map(|i| u8::from_str_radix(&b.1[2 * i..2 * i + 2], 16).unwrap())
                        .collect(),
                );
            }
            dec.push(d.summary);
        }
    }
    (rx, dec, frames)
}

/// Default test signal (C/N0 60 dB-Hz, carrier +236.1 kHz drifting -24 Hz/min, reference carrier, bi-phase
/// telemetry at 4800 bit/s on 48 kHz, +7 ppm data clock): carrier, C/N0, drift and bit-exact frames.
#[test]
fn beacon_default_signal() {
    let (rx, dec, frames) = run(BeaconGenConfig::default(), 5.0);
    let b = rx.beacon();
    eprintln!(
        "{} sub {:?} chip {:?} pairs {:?}",
        rx.status().text,
        b.sub_hz,
        b.chip_rate,
        b.pair_score
    );
    assert!(
        dec.iter()
            .any(|d| d.starts_with("Frame ") && d.contains("checksum ok")),
        "{dec:?}"
    );
    let c = b.carrier_hz().unwrap();
    assert!((c - (236_100.0 - 0.4 * 5.0)).abs() < 20.0, "{c}");
    let cn0 = b.cn0().unwrap();
    assert!((cn0 - 60.0 + 3.4).abs() < 2.5, "{cn0}");
    assert!(b.lines.len() >= 2 && b.lines.iter().any(|l| (l.hz - c - 545_642.0).abs() < 100.0));
    assert_eq!(b.biphase, Some(true));
    assert!(frames.len() >= 4, "{}", frames.len());
    for f in &frames {
        assert!((0..20).any(|n| frame_bytes(1, n) == *f), "{f:02X?}");
    }
    assert_eq!(b.counter_byte, Some(4));
}

/// NRZ data at C/N0 52 dB-Hz, a -150 kHz carrier, no reference: still bit-exact frames.
#[test]
fn beacon_nrz_weaker() {
    let c = BeaconGenConfig {
        snr_db: 22.0,
        carrier_hz: -150_000.0,
        reference: false,
        biphase: false,
        bit_rate: 2400.0,
        clock_ppm: -40.0,
        seed: 3,
        ..Default::default()
    };
    let (rx, _, frames) = run(c, 8.0);
    let b = rx.beacon();
    eprintln!(
        "{} sub {:?} chip {:?} pairs {:?}",
        rx.status().text,
        b.sub_hz,
        b.chip_rate,
        b.pair_score
    );
    assert_eq!(rx.beacon().biphase, Some(false));
    assert!(frames.len() >= 2, "{}", frames.len());
    for f in &frames {
        assert!((0..20).any(|n| frame_bytes(3, n) == *f));
    }
}

/// A plain carrier: found and followed, no frames; bad input does not panic.
#[test]
fn beacon_carrier_only_and_bad_input() {
    let c = BeaconGenConfig {
        telemetry: false,
        reference: false,
        carrier_hz: 51_234.0,
        drift_hz_per_sec: 2.0,
        ..Default::default()
    };
    let (mut rx, dec, frames) = run(c, 2.5);
    assert!(frames.is_empty());
    assert!(
        dec.iter().any(|d| d.starts_with("Beacon carrier at +51.2")),
        "{dec:?}"
    );
    let mut out = RxOutput::default();
    rx.process(&vec![Complex32::new(f32::NAN, 1.0); 70_000], &mut out);
    rx.process(&[], &mut out);
    let mut s = 5u32;
    let junk: Vec<Complex32> = (0..200_000)
        .map(|_| {
            s ^= s << 13;
            s ^= s >> 17;
            s ^= s << 5;
            Complex32::new(
                (s & 0xFFFF) as f32 / 32768.0 - 1.0,
                (s >> 16) as f32 / 32768.0 - 1.0,
            )
        })
        .collect();
    let mut fresh = SatBeaconReceiver::new();
    fresh.process(&junk, &mut out);
    for k in [1usize, 37, 4096] {
        for c in junk[..20_000].chunks(k) {
            fresh.process(c, &mut out);
        }
    }
    assert!(rx.set_param("carrier", "abc").is_err());
    assert!(rx.set_param("carrier", "12.5").is_ok());
}
