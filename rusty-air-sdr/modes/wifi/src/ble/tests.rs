// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Bluetooth LE: the test schedule through the receiver at stated SNRs (carrier to noise in 1 MHz), carrier and clock offsets,
//! block sizes and bad input.

use super::rx::BleReceiver;
use super::signal::{GenConfig, GfskGen, ble_config};
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput};

fn run(c: GenConfig, secs: f64, block: usize) -> (Vec<Decode>, u64) {
    let mut g = GfskGen::new(c);
    let mut rx = BleReceiver::new();
    rx.set_tuning(2402e6, 0.0);
    let total = (secs * super::RATE) as usize;
    let mut buf = vec![Complex32::default(); 8192];
    let mut out = RxOutput::default();
    let mut d = Vec::new();
    let mut done = 0;
    while done < total {
        let n = buf.len().min(total - done);
        g.generate(&mut buf[..n]);
        for c in buf[..n].chunks(block) {
            out.clear();
            rx.process(c, &mut out);
            d.append(&mut out.decodes);
        }
        done += n;
    }
    (d, g.sent)
}

fn count(d: &[Decode], s: &str) -> usize {
    d.iter().filter(|x| x.summary.contains(s)).count()
}

const WANT: &[&str] = &[
    "ADV_IND C0:FF:EE:12:34:56: \"RustyAirSDR\", test / no company",
    "iBeacon E2C56DB5-DFFB-48D2-B060-D0F5A71096E0 major 100 minor 7, -59 dBm at 1 m",
    "SCAN_REQ 66:55:44:33:22:11: scan request from 66:55:44:33:22:11",
    "SCAN_RSP C0:FF:EE:12:34:56: \"RustyAirSDR test phone\"",
    "Eddystone URL https://example.com, -20 dBm at 0 m",
    "Eddystone TLM 3000 mV, 21.5 C, 1234 adverts, up 5679 s",
    "Eddystone UID EDD1EBEAC04E5DEFA017 / 000000000001",
    "Exposure Notification, RPI 3C1A09775E42810DC62B94F06E13A558",
    "ADV_SCAN_IND 5B:12:34:56:78:9A: Apple: Nearby Info",
    "CONNECT_IND 66:55:44:33:22:11: connection request from 66:55:44:33:22:11 (not followed)",
    "ADV_EXT_IND -: extended, data on channel 12 (2M PHY, not followed), set 2",
];

#[test]
fn schedule_at_15_db() {
    let c = GenConfig {
        snr_db: 15.0,
        ..ble_config(super::RATE, 0)
    };
    let (d, sent) = run(c, 0.4, 4096);
    let cycles = sent / 11;
    assert!(cycles >= 8, "{sent} sent");
    for w in WANT {
        let n = count(&d, w);
        assert!(
            n as u64 + 1 >= cycles,
            "{w}: {n} of {cycles}: {:#?}",
            d.iter().map(|x| &x.summary).collect::<Vec<_>>()
        );
    }
    // the whitening found every channel
    for ch in 37..=39 {
        assert!(count(&d, &format!("ch {ch} ")) > 0);
    }
    assert!(d.len() as u64 <= sent);
}

#[test]
fn offsets_clock_and_low_snr() {
    for (cfo, ppm, seed) in [(50e3, 40.0, 3), (-50e3, -40.0, 4)] {
        let c = GenConfig {
            snr_db: 12.0,
            cfo_hz: cfo,
            clock_ppm: ppm,
            seed,
            ..ble_config(super::RATE, 38)
        };
        let (d, sent) = run(c, 0.4, 4096);
        assert!(
            d.len() as f64 >= 0.7 * sent as f64,
            "{cfo}: {} of {sent}",
            d.len()
        );
        assert!(d.iter().all(|x| WANT.iter().any(|w| x.summary.contains(w))));
    }
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let c = || GenConfig {
        snr_db: 20.0,
        ..ble_config(super::RATE, 0)
    };
    let s = |d: Vec<Decode>| d.into_iter().map(|x| x.summary).collect::<Vec<_>>();
    let a = s(run(c(), 0.08, 4096).0);
    assert!(a.len() >= 15);
    assert_eq!(a, s(run(c(), 0.08, 37).0));
    assert_eq!(a, s(run(c(), 0.08, 1).0));
}

#[test]
fn noise_and_bad_input() {
    let mut rx = BleReceiver::new();
    let mut out = RxOutput::default();
    let mut n = crate::util::Noise::new(9);
    let mut buf = vec![Complex32::default(); 16384];
    for _ in 0..100 {
        buf.fill(Complex32::default());
        n.add(&mut buf, 0.02);
        rx.process(&buf, &mut out);
    }
    assert!(out.decodes.is_empty());
    rx.process(&[], &mut out);
    rx.process(
        &vec![Complex32::new(f32::NAN, f32::INFINITY); 10000],
        &mut out,
    );
    rx.process(&vec![Complex32::new(1e30, -1e30); 10000], &mut out);
    let mut r = crate::util::Rng::new(5);
    let junk: Vec<Complex32> = (0..50000)
        .map(|_| Complex32::new(r.uniform() as f32 - 0.5, r.uniform() as f32 - 0.5))
        .collect();
    rx.process(&junk, &mut out);
    assert!(out.decodes.is_empty());
}
