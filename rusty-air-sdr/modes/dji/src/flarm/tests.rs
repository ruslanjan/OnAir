// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The test signal through the receiver (after tests/flarm/test_flarm_rx.cpp and test_flarm_impair.cpp). SNR: packet power
//! over noise in 200 kHz.

use super::RATE;
use super::rx::FlarmReceiver;
use super::testsig::{FlarmGen, GenCfg};
use crate::util::Rng;
use crate::util::testing::{abuse, field, run, summaries};
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver};

const U0: f64 = 1_800_000_010.0;

fn signal(cfg: GenCfg, secs: f64) -> Vec<Complex32> {
    let mut g = FlarmGen::new(GenCfg {
        unix0: Some(U0),
        ..cfg
    });
    let mut x = vec![Complex32::default(); (secs * RATE) as usize];
    g.generate(&mut x);
    x
}

fn rx(reference: bool) -> FlarmReceiver {
    let mut r = FlarmReceiver::new();
    r.set_unix_start(U0);
    if reference {
        r.set_param("position", "54.70 25.30").unwrap();
    }
    r
}

fn count(d: &[Decode], id: &str) -> usize {
    d.iter().filter(|x| field(x, "id") == id).count()
}

#[test]
fn clean_signal_privacy_honoured() {
    let x = signal(
        GenCfg {
            snr_db: 200.0,
            ..GenCfg::default()
        },
        4.0,
    );
    let mut r = rx(true);
    let (d, t) = run(&mut r, &x, 4096);
    for id in ["DD1234", "DDA5B6", "3F7C11"] {
        assert_eq!(count(&d, id), 4, "{id} {:#?}", summaries(&d));
    }
    assert_eq!(d.len(), 12, "{:#?}", summaries(&d));
    for x in &d {
        let p = x.position.unwrap();
        assert!(
            (p.0 - 54.70).abs() < 0.1 && (p.1 - 25.30).abs() < 0.2,
            "{p:?}"
        );
        assert!(field(x, "distance_km").parse::<f64>().unwrap() < 12.0);
    }
    let icao = d.iter().find(|x| field(x, "id") == "3F7C11").unwrap();
    assert_eq!(field(icao, "address_type"), "ICAO");
    assert_eq!(field(icao, "aircraft_type"), "powered aircraft");
    assert_eq!(t.last().unwrap().rows.len(), 3);
    let s = r.status();
    assert!(
        s.locked && s.text.contains("newer protocol") && s.text.contains("2 aircraft asked not"),
        "{}",
        s.text
    );
}

#[test]
fn no_reference_no_position() {
    let x = signal(
        GenCfg {
            snr_db: 30.0,
            ..GenCfg::default()
        },
        2.5,
    );
    let (d, _) = run(&mut rx(false), &x, 4096);
    assert!(d.len() >= 6);
    assert!(d.iter().all(|x| x.position.is_none()));
}

#[test]
fn fourteen_db_with_carrier_and_clock_offsets() {
    for (cfo, ppm, seed) in [(-10e3, 50.0, 1), (10e3, -50.0, 2)] {
        let x = signal(
            GenCfg {
                snr_db: 14.0,
                cfo_hz: cfo,
                clock_ppm: ppm,
                seed,
                ..GenCfg::default()
            },
            6.0,
        );
        let (d, _) = run(&mut rx(true), &x, 4096);
        // 18 packets of the three open aircraft: at least 80 % shown, nothing else
        assert!(
            d.len() >= 14,
            "{cfo} {ppm}: {} {:#?}",
            d.len(),
            summaries(&d)
        );
        assert!(
            d.iter()
                .all(|x| ["DD1234", "DDA5B6", "3F7C11"].contains(&field(x, "id")))
        );
    }
}

#[test]
fn block_sizes_agree() {
    let x = signal(
        GenCfg {
            snr_db: 18.0,
            ..GenCfg::default()
        },
        2.2,
    );
    let a = summaries(&run(&mut rx(true), &x, 4096).0);
    assert!(a.len() >= 6);
    for b in [1, 37] {
        assert_eq!(summaries(&run(&mut rx(true), &x, b).0), a);
    }
}

#[test]
fn noise_and_wrong_time_give_nothing() {
    let mut n = vec![Complex32::default(); (3.0 * RATE) as usize];
    Rng::new(1).add_noise(&mut n, 1.0);
    let mut r = rx(true);
    let (d, _) = run(&mut r, &n, 4096);
    assert!(d.is_empty());
    // the receiver's clock 10 minutes off: no key fits (a wrong key passes the parity half of the time, but two packets
    // of one aircraft must agree)
    let x = signal(
        GenCfg {
            snr_db: 30.0,
            ..GenCfg::default()
        },
        4.0,
    );
    let mut r = FlarmReceiver::new();
    r.set_unix_start(U0 + 600.0);
    let (d, _) = run(&mut r, &x, 4096);
    assert!(d.len() <= 2, "{:#?}", summaries(&d));
    abuse(&mut rx(true), 300_000);
}
