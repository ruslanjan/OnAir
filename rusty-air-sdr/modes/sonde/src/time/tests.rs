// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};

use super::RATE;
use super::proto::*;
use super::rx::TimeRx;
use super::signal::{TimeGen, TimeGenCfg};
use crate::util::Noise;

/// 2026-06-01 12:34:50 UTC: ten seconds before a minute.
const START: i64 = 1_780_272_000 + 12 * 3600 + 34 * 60 + 50;

fn run(cfg: TimeGenCfg, secs: f64, block: usize) -> (Vec<Decode>, TimeRx) {
    let st = cfg.station;
    let mut g = TimeGen::new(cfg);
    let mut rx = TimeRx::new();
    rx.set_year_hint(2026);
    rx.set_param("station", st.name()).unwrap();
    let mut out = RxOutput::default();
    let mut decodes = Vec::new();
    let total = (secs * RATE) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); 4096];
    let mut done = 0;
    let mut pending: Vec<Complex32> = Vec::new();
    while done < total {
        let n = buf.len().min(total - done);
        g.generate(&mut buf[..n]);
        pending.extend_from_slice(&buf[..n]);
        done += n;
        let mut k = 0;
        while pending.len() - k >= block {
            rx.process(&pending[k..k + block], &mut out);
            decodes.append(&mut out.decodes);
            k += block;
        }
        pending.drain(..k);
    }
    rx.process(&pending, &mut out);
    decodes.append(&mut out.decodes);
    (decodes, rx)
}

/// The UTC minutes (as named by the frame) of the decodes.
fn minutes(d: &[Decode]) -> Vec<String> {
    d.iter()
        .map(|d| {
            d.fields
                .iter()
                .find(|(k, _)| k == "UTC")
                .map(|(_, v)| v.clone())
                .unwrap_or_default()
        })
        .collect()
}

fn cfg(st: Station, snr: f64) -> TimeGenCfg {
    TimeGenCfg {
        snr_db: snr,
        seed: 7,
        ..TimeGenCfg::new(st, START as f64)
    }
}

#[test]
fn every_station_clean_and_in_noise() {
    // carrier to noise in 1 kHz
    for (st, snr) in [
        (Station::Dcf77, 0.0),
        (Station::Msf, 0.0),
        (Station::Wwvb, 0.0),
        (Station::Jjy40, 0.0),
        (Station::Jjy60, 0.0),
        (Station::Bpc, 0.0),
        (Station::Wwv, 8.0),
        (Station::Hla, 8.0),
    ] {
        for snr in [100.0, snr] {
            let (d, rx) = run(cfg(st, snr), 140.0, 4096);
            let m = minutes(&d);
            let want = match st {
                Station::Dcf77 | Station::Msf => {
                    vec!["2026-06-01T12:36:00Z", "2026-06-01T12:37:00Z"]
                }
                Station::Bpc => vec![],
                _ => vec!["2026-06-01T12:35:00Z", "2026-06-01T12:36:00Z"],
            };
            if st == Station::Bpc {
                assert!(m.len() >= 5, "{st:?} {snr}: {m:?} {}", rx.status_text());
                assert!(m.iter().all(|s| s.starts_with("2026-06-01T12:3")), "{m:?}");
            } else {
                assert_eq!(m, want, "{st:?} {snr}: {}", rx.status_text());
            }
            assert!(d.iter().all(|d| d.position.is_some()));
        }
    }
}

#[test]
fn offsets_and_clock() {
    for st in [Station::Dcf77, Station::Wwvb, Station::Wwv] {
        for (off, ppm) in [(140.0, 0.0), (-75.0, 0.0), (3.0, 300.0), (0.0, -250.0)] {
            let c = TimeGenCfg {
                offset_hz: off,
                clock_ppm: ppm,
                ..cfg(st, if st.hf() { 12.0 } else { 6.0 })
            };
            let (d, rx) = run(c, 140.0, 4096);
            assert_eq!(
                d.len(),
                2,
                "{st:?} {off} Hz {ppm} ppm: {:?} {}",
                minutes(&d),
                rx.status_text()
            );
        }
    }
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let mut all = Vec::new();
    for block in [4096, 37, 1] {
        let (d, _) = run(cfg(Station::Msf, 20.0), 80.0, block);
        all.push(minutes(&d));
    }
    assert_eq!(all[0], vec!["2026-06-01T12:36:00Z"]);
    assert_eq!(all[0], all[1]);
    assert_eq!(all[0], all[2]);
}

#[test]
fn junk_does_not_panic() {
    let mut rx = TimeRx::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut n = Noise::new(3);
    let mut v: Vec<Complex32> = (0..40_000)
        .map(|_| Complex32::new(n.gauss() as f32, n.gauss() as f32))
        .collect();
    v[5] = Complex32::new(f32::NAN, 1.0);
    v[7] = Complex32::new(f32::INFINITY, f32::NEG_INFINITY);
    v[9] = Complex32::new(1e30, -1e30);
    for st in ["auto", "DCF77", "WWV / WWVH", "BPC"] {
        rx.set_param("station", st).unwrap();
        rx.process(&v, &mut out);
        rx.process(&vec![Complex32::new(0.0, 0.0); 20_000], &mut out);
    }
    rx.set_param("station", "auto").unwrap();
    rx.set_tuning(f64::NAN, 1.0);
    rx.set_tuning(60_000.0, 0.0);
    assert_eq!(rx.station(), Station::Msf);
    rx.set_tuning(10e6, 0.0);
    assert_eq!(rx.station(), Station::Wwv);
    assert!(rx.set_param("station", "nope").is_err());
    let _ = rx.status();
    assert!(out.decodes.is_empty());
    // a generator through the trait object
    let mut g = super::generator();
    let mut b = vec![Complex32::new(0.0, 0.0); 100];
    g.generate(&mut b);
}

impl TimeRx {
    fn status_text(&self) -> String {
        self.status().text
    }
}

#[test]
#[ignore]
/// Decodes against SNR, three seeds each (cargo test --release -- --ignored --nocapture).
fn sweep() {
    for st in Station::ALL {
        for snr in [-6.0, -3.0, 0.0, 3.0, 6.0, 10.0, 15.0] {
            let mut ok = 0;
            for seed in 1..=3 {
                let (d, _) = run(
                    TimeGenCfg {
                        seed,
                        ..cfg(st, snr)
                    },
                    140.0,
                    4096,
                );
                ok += d.len();
            }
            eprintln!("{st:?} {snr} dB: {ok}");
        }
    }
}
