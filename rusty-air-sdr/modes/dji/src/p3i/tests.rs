// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The test signal through the receiver (after tests/p3i/test_p3i_rx.cpp). SNR: burst power over noise in 50 kHz.

use super::RATE;
use super::proto::Packet;
use super::rx::P3iReceiver;
use super::testsig::{GenCfg, IDS, P3iGen, burst};
use crate::util::Rng;
use crate::util::testing::{abuse, field, run, summaries};
use rusty_air_sdr_core::{Complex32, Generator, Receiver};

fn signal(cfg: GenCfg, secs: f64) -> Vec<Complex32> {
    let mut g = P3iGen::new(cfg);
    let mut x = vec![Complex32::default(); (secs * RATE) as usize];
    g.generate(&mut x);
    x
}

fn count(d: &[rusty_air_sdr_core::Decode], id: u32) -> usize {
    d.iter()
        .filter(|x| field(x, "icao") == format!("{id:06X}"))
        .count()
}

#[test]
fn clean_signal_every_packet() {
    let x = signal(
        GenCfg {
            snr_db: 200.0,
            ..GenCfg::default()
        },
        3.0,
    );
    let mut rx = P3iReceiver::new();
    rx.set_param("position", "54.70, 25.30").unwrap();
    let (d, t) = run(&mut rx, &x, 4096);
    for id in IDS {
        assert_eq!(count(&d, id), 3, "{:#?}", summaries(&d));
    }
    assert_eq!(d.len(), 12);
    let p = d[0].position.unwrap();
    assert!((p.0 - 54.70).abs() < 0.1 && (p.1 - 25.30).abs() < 0.2);
    assert!(field(&d[0], "distance_km").parse::<f64>().unwrap() < 8.0);
    assert_eq!(t.last().unwrap().rows.len(), 4);
    assert!(rx.status().locked);
}

#[test]
fn twelve_db_with_carrier_and_clock_offsets() {
    for (cfo, ppm) in [(-6000.0, 300.0), (6000.0, -300.0)] {
        let cfg = GenCfg {
            snr_db: 12.0,
            cfo_hz: cfo,
            clock_ppm: ppm,
            seed: 4,
            ..GenCfg::default()
        };
        let x = signal(cfg, 5.0);
        let (d, _) = run(&mut P3iReceiver::new(), &x, 4096);
        // 20 packets sent: at least 90 % decoded, nothing false
        assert!(
            d.len() >= 18,
            "{cfo} {ppm}: {} {:#?}",
            d.len(),
            summaries(&d)
        );
        assert!(
            d.iter()
                .all(|x| IDS.iter().any(|&i| field(x, "icao") == format!("{i:06X}")))
        );
    }
}

#[test]
fn block_sizes_agree() {
    let x = signal(
        GenCfg {
            snr_db: 15.0,
            ..GenCfg::default()
        },
        1.6,
    );
    let a = summaries(&run(&mut P3iReceiver::new(), &x, 4096).0);
    assert!(a.len() >= 6);
    for b in [1, 37] {
        assert_eq!(summaries(&run(&mut P3iReceiver::new(), &x, b).0), a);
    }
}

#[test]
fn bad_crc_and_noise_give_nothing() {
    let p = Packet {
        icao: 0x123456,
        lat: 52.0,
        lon: 0.5,
        alt_m: 500,
        ..Packet::default()
    };
    let mut x = vec![Complex32::default(); 20000];
    x.extend(burst(&p, None, true, RATE, 0.0, 0.0));
    x.extend(vec![Complex32::default(); 20000]);
    let (d, _) = run(&mut P3iReceiver::new(), &x, 4096);
    assert!(d.is_empty());
    let mut n = vec![Complex32::default(); (4.0 * RATE) as usize];
    Rng::new(1).add_noise(&mut n, 1.0);
    let (d, _) = run(&mut P3iReceiver::new(), &n, 4096);
    assert!(d.is_empty());
    abuse(&mut P3iReceiver::new(), 200_000);
}
