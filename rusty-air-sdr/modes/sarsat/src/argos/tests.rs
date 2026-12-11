// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Generator -> noise -> receiver tests of the Argos mode.

use super::RATE;
use super::proto::test_ptts;
use super::rx::ArgosReceiver;
use super::tx::{ArgosGen, GenOptions};
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput};

const ID: ModeId = ModeId("argos");

fn signal(o: &GenOptions, sec: f64) -> Vec<Complex32> {
    let mut g = ArgosGen::new(ID, RATE, o);
    let mut x = vec![Complex32::default(); (sec * RATE) as usize];
    for c in x.chunks_mut(5000) {
        g.generate(c);
    }
    x
}

fn run(x: &[Complex32], block: usize, downlink: bool) -> (Vec<Decode>, ArgosReceiver) {
    let mut rx = ArgosReceiver::new(ID);
    rx.set_tuning(if downlink { 465.9875e6 } else { 401.65e6 }, 0.0);
    let mut out = RxOutput::default();
    let mut all = Vec::new();
    for c in x.chunks(block.max(1)) {
        out.clear();
        rx.process(c, &mut out);
        all.append(&mut out.decodes);
    }
    (all, rx)
}

fn field<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|f| f.0 == k)
        .map_or("", |f| f.1.as_str())
}

fn platform_ids(d: &[Decode]) -> Vec<String> {
    let mut v: Vec<String> = d
        .iter()
        .map(|d| field(d, "platform_id").to_string())
        .collect();
    v.sort();
    v.dedup();
    v
}

/// One round of the three test platforms: about 1.8 s of bursts and 6 s of gaps, from 1 s.
const ROUND: f64 = 8.6;

#[test]
fn uplink_all_platforms_blocks_offsets() {
    let want: Vec<String> = test_ptts().iter().map(|p| format!("{:07X}", p.0)).collect();
    // 10 dB C/N in 2.4 kHz, -2.5 kHz offset of the whole band, +0.5 % bit rate.
    let o = GenOptions {
        snr_db: 10.0,
        offset_hz: -2500.0,
        rate_pct: 0.5,
        ..GenOptions::default()
    };
    let x = signal(&o, ROUND);
    let mut first: Option<Vec<String>> = None;
    for block in [4096, 37, 1] {
        let (d, _) = run(&x, block, false);
        assert_eq!(platform_ids(&d), want, "block {block}");
        assert_eq!(d.len(), 3, "block {block}");
        for dd in &d {
            let p = test_ptts()
                .into_iter()
                .find(|p| format!("{:07X}", p.0) == field(dd, "platform_id"))
                .unwrap();
            assert_eq!(field(dd, "data_hex"), super::proto::hex(&p.1));
            let f: f64 = field(dd, "carrier_hz").parse().unwrap();
            assert!((f - (p.3 - 2500.0)).abs() < 40.0, "carrier {f}");
        }
        let s: Vec<String> = d.iter().map(|d| d.summary.clone()).collect();
        if let Some(f) = &first {
            assert_eq!(f, &s);
        } else {
            first = Some(s);
        }
    }
}

#[test]
fn uplink_drift_table_and_other_modulation() {
    let o = GenOptions {
        snr_db: 20.0,
        step_hz: 150.0,
        other: true,
        gap_sec: 1.0,
        ..GenOptions::default()
    };
    let x = signal(&o, 2.0 * 6.5);
    let mut rx = ArgosReceiver::new(ID);
    let mut out = RxOutput::default();
    let mut decodes = 0;
    let mut table = None;
    for c in x.chunks(4096) {
        out.clear();
        rx.process(c, &mut out);
        decodes += out.decodes.len();
        if let Some(t) = out.tables.pop() {
            table = Some(t);
        }
    }
    assert_eq!(decodes, 6);
    let t = table.expect("table");
    assert_eq!(t.rows.len(), 3);
    for r in &t.rows {
        assert_eq!(r[1], "2");
        // 150 Hz per round of about 6.4 s: about 1.4 kHz/min.
        let drift: f64 = r[4].parse().unwrap();
        assert!((drift - 1400.0).abs() < 200.0, "drift {drift}");
    }
    assert!(rx.status().text.contains("bursts") || rx.status().decodes == 6);
}

#[test]
fn uplink_weak_bursts() {
    // 5 dB C/N in 2.4 kHz: the burst finder's weak-line path; at least two of three platforms, no false IDs.
    let want: Vec<String> = test_ptts().iter().map(|p| format!("{:07X}", p.0)).collect();
    let mut got = 0;
    for seed in 1..=3 {
        let o = GenOptions {
            snr_db: 5.0,
            seed,
            ..GenOptions::default()
        };
        let (d, _) = run(&signal(&o, ROUND), 4096, false);
        for id in platform_ids(&d) {
            assert!(want.contains(&id), "false ID {id}");
        }
        got += d.len();
    }
    assert!(got >= 6, "{got} of 9");
}

#[test]
fn downlink_frames_with_doppler() {
    let want = super::proto::test_downlink_frames();
    // (phase modulation, NRZ, 12 dB C/N in 2.4 kHz, Doppler up to 3 kHz moving by 50 Hz/s) and (BPSK, NRZI, 9 dB, no Doppler).
    for (bpsk, nrzi, snr, dop) in [(false, false, 12.0, 3000.0), (true, true, 9.0, 0.0)] {
        let o = GenOptions {
            downlink: true,
            snr_db: snr,
            offset_hz: 4000.0,
            doppler_hz: dop,
            tau: 60.0,
            tca: 6.0,
            bpsk,
            nrzi,
            ..GenOptions::default()
        };
        let x = signal(&o, 12.0);
        for block in [4096, 37] {
            let (d, rx) = run(&x, block, true);
            assert!(rx.status().locked, "{}", rx.status().text);
            let good: Vec<&Decode> = d.iter().filter(|d| field(d, "fcs") == "good").collect();
            assert!(
                good.len() >= 20,
                "bpsk {bpsk} nrzi {nrzi} block {block}: {} frames",
                good.len()
            );
            for g in &good {
                let h = field(g, "hex");
                assert!(want.iter().any(|w| super::proto::hex(w) == h), "{h}");
            }
        }
    }
}

#[test]
fn junk_does_not_decode_or_panic() {
    let mut r = Rng::new(7);
    for downlink in [false, true] {
        let mut x: Vec<Complex32> = (0..(4.0 * RATE) as usize)
            .map(|_| Complex32::new(r.gauss() as f32, r.gauss() as f32))
            .collect();
        for i in (0..x.len()).step_by(9973) {
            x[i] = Complex32::new(f32::NAN, f32::INFINITY);
        }
        for i in (200_000..230_000).take(30_000) {
            x[i] = Complex32::new(1e30, -1e30);
        }
        let (d, _) = run(&x, 4096, downlink);
        assert!(d.is_empty());
        let (d, _) = run(&[], 1, downlink);
        assert!(d.is_empty());
        let (d, _) = run(&vec![Complex32::default(); 300_000], 999, downlink);
        assert!(d.is_empty());
    }
}

#[test]
fn link_param() {
    let mut rx = ArgosReceiver::new(ID);
    assert!(rx.set_param("link", "downlink").is_ok());
    assert!(rx.set_param("link", "sideways").is_err());
    assert!(rx.set_param("nope", "1").is_err());
    assert_eq!(rx.params().len(), 1);
}

#[test]
#[ignore]
fn argos_sweep() {
    for snr in [3.0, 5.0, 7.0, 9.0] {
        for seed in 1..=4 {
            let o = GenOptions {
                snr_db: snr,
                seed,
                ..GenOptions::default()
            };
            let (d, _) = run(&signal(&o, ROUND), 4096, false);
            for dd in &d {
                println!(
                    "{snr} {seed} {} q {} snr {} cms {}",
                    field(dd, "platform_id"),
                    field(dd, "quality"),
                    field(dd, "snr_db"),
                    field(dd, "carrier_ms")
                );
            }
        }
    }
}

#[test]
#[ignore]
fn downlink_sweep() {
    for dop in [0.0, 3000.0, 6000.0] {
        for snr in [6.0, 9.0, 12.0, 15.0] {
            let o = GenOptions {
                downlink: true,
                snr_db: snr,
                offset_hz: 4000.0,
                doppler_hz: dop,
                tau: 60.0,
                tca: 6.0,
                ..GenOptions::default()
            };
            let (d, rx) = run(&signal(&o, 12.0), 4096, true);
            println!(
                "dop {dop} snr {snr}: {} frames, {}",
                d.len(),
                rx.status().text
            );
        }
    }
}
