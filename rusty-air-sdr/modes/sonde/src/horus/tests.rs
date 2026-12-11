// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};

use super::RATE;
use super::rx::HorusRx;
use super::signal::{HorusGen, HorusGenCfg};
use crate::util::Noise;

fn run(cfg: HorusGenCfg, secs: f64, block: usize) -> (Vec<Decode>, HorusRx) {
    let mut g = HorusGen::new(cfg);
    let mut rx = HorusRx::new();
    let mut out = RxOutput::default();
    let mut d = Vec::new();
    let total = (secs * RATE) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); total];
    g.generate(&mut buf);
    for c in buf.chunks(block) {
        rx.process(c, &mut out);
        d.append(&mut out.decodes);
    }
    (d, rx)
}

fn seqs(d: &[Decode]) -> Vec<String> {
    d.iter()
        .map(|d| {
            d.fields
                .iter()
                .find(|(k, _)| k == "Sequence")
                .map(|(_, v)| v.clone())
                .unwrap_or_default()
        })
        .collect()
}

fn field<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|(f, _)| f == k)
        .map_or("", |(_, v)| v.as_str())
}

#[test]
fn binary_and_rtty_clean() {
    for (cfg, name) in [
        (HorusGenCfg::binary(2), "v2"),
        (HorusGenCfg::binary(1), "v1"),
        (
            HorusGenCfg {
                mirror: true,
                ..HorusGenCfg::binary(2)
            },
            "v2 mirrored",
        ),
        (HorusGenCfg::rtty(100, 7), "RTTY 100 7"),
        (HorusGenCfg::rtty(50, 7), "RTTY 50 7"),
        (HorusGenCfg::rtty(300, 8), "RTTY 300 8"),
    ] {
        let period = HorusGen::new(cfg.clone()).period();
        let secs = (period * 4.0 + 1.0).max(30.0);
        let (d, rx) = run(cfg.clone(), secs, 4096);
        let s = seqs(&d);
        assert!(s.len() >= 3, "{name}: {s:?} {}", rx.status().text);
        assert!(d.iter().all(|d| d.position.is_some()));
        let first = &d[0];
        if cfg.kind == 2 {
            assert_eq!(field(first, "Callsign"), "4FSKTEST-V2");
            assert_eq!(field(first, "ascent_rate"), "5.0");
            assert_eq!(field(first, "ext_temperature"), "-12.3");
        }
        if cfg.kind == 0 {
            assert_eq!(field(first, "Callsign"), "ONAIR1");
        }
        // positions climb 5 m/s: the table's ascent rate
        let t = rx.table();
        assert_eq!(t.rows.len(), 1);
        let asc: f64 = t.rows[0][6].parse().unwrap_or(0.0);
        assert!((asc - 5.0).abs() < 0.6, "{name}: ascent {asc}");
    }
}

#[test]
fn noise_offset_and_clock() {
    // SNR in 3 kHz
    for (cfg, name, min) in [
        (
            HorusGenCfg {
                snr_db: -4.0,
                seed: 3,
                ..HorusGenCfg::binary(2)
            },
            "v2 -4 dB",
            5,
        ),
        (
            HorusGenCfg {
                snr_db: -2.0,
                offset_hz: 2300.0,
                clock_ppm: 500.0,
                seed: 4,
                ..HorusGenCfg::binary(2)
            },
            "v2 +2.3 kHz 500 ppm",
            5,
        ),
        (
            HorusGenCfg {
                snr_db: -2.0,
                offset_hz: -1700.0,
                clock_ppm: -500.0,
                seed: 5,
                ..HorusGenCfg::binary(1)
            },
            "v1 -1.7 kHz",
            5,
        ),
        (
            HorusGenCfg {
                snr_db: 2.0,
                offset_hz: 1100.0,
                clock_ppm: 300.0,
                seed: 6,
                ..HorusGenCfg::rtty(100, 7)
            },
            "RTTY 2 dB",
            3,
        ),
    ] {
        let period = HorusGen::new(cfg.clone()).period();
        let (d, rx) = run(cfg, period * 6.0 + 1.0, 4096);
        assert!(
            d.len() >= min,
            "{name}: {:?} {}",
            seqs(&d),
            rx.status().text
        );
    }
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let cfg = HorusGenCfg {
        snr_db: 8.0,
        offset_hz: 600.0,
        seed: 9,
        ..HorusGenCfg::binary(2)
    };
    let secs = HorusGen::new(cfg.clone()).period() * 3.0 + 1.0;
    let a = seqs(&run(cfg.clone(), secs, 4096).0);
    assert!(a.len() >= 2, "{a:?}");
    assert_eq!(a, seqs(&run(cfg.clone(), secs, 37).0));
    assert_eq!(a, seqs(&run(cfg, secs, 1).0));
}

#[test]
fn junk_does_not_panic() {
    let mut rx = HorusRx::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut n = Noise::new(11);
    let mut v: Vec<Complex32> = (0..60_000)
        .map(|_| Complex32::new(n.gauss() as f32, n.gauss() as f32))
        .collect();
    v[3] = Complex32::new(f32::NAN, 0.0);
    v[4] = Complex32::new(f32::INFINITY, 1e38);
    rx.process(&v, &mut out);
    rx.process(&vec![Complex32::new(0.0, 0.0); 30_000], &mut out);
    rx.process(&vec![Complex32::new(1.0, 0.0); 30_000], &mut out);
    assert!(out.decodes.is_empty());
    assert!(rx.set_param("ids", "1, A\n2, B").is_ok());
    assert!(rx.set_param("ids", "nonsense").is_err());
    assert!(rx.set_param("nope", "1").is_err());
    let _ = rx.status();
    rx.reset();
    let mut g = super::generator();
    let mut b = vec![Complex32::new(0.0, 0.0); 100];
    g.generate(&mut b);
}

#[test]
#[ignore]
/// Packets against SNR (cargo test --release -- --ignored --nocapture).
fn sweep() {
    for base in [HorusGenCfg::binary(2), HorusGenCfg::rtty(100, 7)] {
        for snr in [-6.0, -5.0, -4.0, -3.0, -2.0, 0.0, 2.0, 4.0] {
            let mut ok = 0;
            let period = HorusGen::new(base.clone()).period();
            for seed in 1..=3 {
                ok += run(
                    HorusGenCfg {
                        snr_db: snr,
                        seed,
                        ..base.clone()
                    },
                    period * 6.0 + 1.0,
                    4096,
                )
                .0
                .len();
            }
            eprintln!("kind {} {snr} dB: {ok} of 18", base.kind);
        }
    }
}
