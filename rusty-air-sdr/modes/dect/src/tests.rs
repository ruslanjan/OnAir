// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use crate::RATE;
use crate::proto::*;
use crate::rx::DectReceiver;
use crate::testsig::{DectGen, GenBase, GenCfg, TEST_QT, test_bases};
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput};

const RFPI_A: u64 = 0x01_00A5_C3D1;
const RFPI_B: u64 = 0x01_00F3_1A22;

fn run_with(rx: &mut DectReceiver, cfg: GenCfg, secs: f64, block: usize) -> Vec<Decode> {
    let mut g = DectGen::new(cfg.clone());
    let total = (secs * cfg.rate) as usize;
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut decodes = Vec::new();
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.fill(&mut buf[..n]);
        out.clear();
        rx.process(&buf[..n], &mut out);
        decodes.append(&mut out.decodes);
        done += n;
    }
    decodes
}

fn run(cfg: GenCfg, secs: f64) -> (DectReceiver, Vec<Decode>) {
    let mut rx = DectReceiver::new();
    rx.set_tuning(1897.344e6, 0.0);
    let d = run_with(&mut rx, cfg, secs, 4096);
    (rx, d)
}

#[test]
fn crc_and_fields() {
    let a = make_afield(TA_NT, 1, 0, 0, RFPI_A, false);
    let p = parse_afield(a);
    assert!(p.crc_ok && !p.crc_inverted);
    assert_eq!((p.ta, p.q1, p.ba, p.q2, p.tail), (TA_NT, 1, 0, 0, RFPI_A));
    let p = parse_afield(make_afield(TA_QT, 0, 7, 1, TEST_QT, true));
    assert!(p.crc_ok && p.crc_inverted);
    assert_eq!((p.ta, p.ba, p.q2, p.tail), (TA_QT, 7, 1, TEST_QT));
    for bit in 0..64 {
        assert!(!parse_afield(a ^ (1 << bit)).crc_ok, "bit {bit}");
    }
    // the CRC is linear: it has no constant term
    assert_eq!(rcrc(0), 0);
    let r = rfpi_of(RFPI_A);
    assert_eq!((r.e, r.arc), (false, 0));
    assert_eq!(r.emc, Some(0x100A));
    assert_eq!(r.fpn, Some(((RFPI_A >> 3) & 0x1FFFF) as u32));
    assert_eq!(r.rpn, Some(1));
    let r = rfpi_of(0xA0_0000_0000);
    assert!(r.e && r.arc == 2 && r.emc.is_none());
    assert_eq!(hex40(RFPI_A), "0100A5C3D1");
}

#[test]
fn bands() {
    assert_eq!(band_of(1897.344), Some((0, 0)));
    assert_eq!(band_of(1881.792), Some((0, 9)));
    assert_eq!(band_of(1881.792 + 23.0 * 1.728), Some((1, 0)));
    assert_eq!(band_of(1900.5), None);
    assert_eq!(band_of(f64::NAN), None);
    for n in 0..CARRIERS {
        assert_eq!(carrier_of(0, carrier_mhz_eu(n)), Some(n));
        assert!((carrier_mhz(0, n) - carrier_mhz_eu(n)).abs() < 1e-9);
    }
}

fn base_counts(rx: &DectReceiver) -> (u64, u64) {
    let b = rx.bases();
    let f = |r| b.iter().find(|x| x.rfpi.value == r).map_or(0, |x| x.frames);
    (f(RFPI_A), f(RFPI_B))
}

#[test]
fn clean_signal() {
    let (rx, d) = run(GenCfg::default(), 0.2);
    let b = rx.bases();
    assert_eq!(b.len(), 2, "{b:?}");
    let a = b.iter().find(|x| x.rfpi.value == RFPI_A).expect("base A");
    let bb = b.iter().find(|x| x.rfpi.value == RFPI_B).expect("base B");
    assert_eq!(a.slots_mask, 1, "base A sends in its own slot only");
    assert_eq!(bb.slots_mask, 1);
    assert_eq!(a.qt_last, Some(TEST_QT));
    assert_eq!(bb.qt_last, Some(TEST_QT));
    // 20 frames each; base A's first burst starts at sample 0, before the noise floor is known, and its first Qt
    // comes before its first Nt
    let (na, nb) = base_counts(&rx);
    assert!(na >= 18 && nb >= 18, "{na} {nb}");
    let s = rx.stats();
    assert!(s.handset_bursts >= 38, "{s:?}");
    assert_eq!(s.blocks_bad, 0);
    assert!(s.cfo_hz.abs() < 5e3, "{s:?}");
    // decodes: each base once, its Qt once, the handset's four Ct tails, and base A's first Qt, which comes before its
    // first Nt and so belongs to no base yet
    let sums: Vec<&str> = d.iter().map(|x| x.summary.as_str()).collect();
    assert!(
        sums.iter()
            .any(|s| s.contains("new base station RFPI 0100A5C3D1")),
        "{sums:?}"
    );
    assert!(
        sums.iter()
            .any(|s| s.contains("new base station RFPI 0100F31A22")),
        "{sums:?}"
    );
    assert_eq!(
        sums.iter().filter(|s| s.contains("Qt")).count(),
        3,
        "{sums:?}"
    );
    assert!(
        sums.contains(&"base Qt (system info): 0123456789 (base 0100A5C3D1)"),
        "{sums:?}"
    );
    assert!(
        sums.contains(&"base Qt (system info): 0123456789 (base 0100F31A22)"),
        "{sums:?}"
    );
    assert_eq!(
        sums.iter().filter(|s| s.starts_with("handset")).count(),
        4,
        "{sums:?}"
    );
    assert_eq!(d.len(), 9, "{sums:?}");
    let qt = d
        .iter()
        .find(|x| x.summary.contains("Qt (system info): 0123456789 (base"))
        .unwrap();
    assert!(qt.fields.iter().any(|(k, _)| k == "base rfpi"));
    assert!(
        qt.fields
            .iter()
            .any(|(k, v)| k == "carrier" && v.starts_with("0 "))
    );
}

/// At `snr` (dB, noise in 1.152 MHz) with a carrier offset, at least `need` of the 28 beacons of the base that can be
/// decoded and attributed in 0.3 s decode.
fn noisy(snr: f64, cfo: f64, rate_ppm: f64, need: f64) {
    let cfg = GenCfg {
        snr_db: snr,
        cfo_hz: cfo,
        rate: RATE * (1.0 + rate_ppm * 1e-6),
        bases: test_bases(false),
        seed: 7 + snr as u64,
        ..GenCfg::default()
    };
    let (rx, d) = run(cfg, 0.3);
    let (na, nb) = base_counts(&rx);
    assert_eq!(nb, 0);
    assert_eq!(rx.bases().len(), 1, "{:?}", rx.bases());
    assert!(
        na as f64 >= need * 28.0,
        "snr {snr} cfo {cfo} ppm {rate_ppm}: {na} of 28 beacons, {:?}",
        rx.stats()
    );
    for x in &d {
        let s = &x.summary;
        assert!(
            s.contains("0100A5C3D1")
                || s.starts_with("handset Ct (data 0): 00C0FFEE0")
                || s == "base Qt (system info): 0123456789",
            "{s}"
        );
    }
    assert!((rx.stats().cfo_hz - cfo).abs() < 15e3, "{:?}", rx.stats());
}

#[test]
fn noisy_with_offsets() {
    noisy(13.0, 0.0, 0.0, 0.95);
    noisy(13.0, 50e3, 0.0, 0.95);
    noisy(13.0, -50e3, 0.0, 0.95);
    noisy(13.0, 20e3, 100.0, 0.95);
    noisy(13.0, -20e3, -100.0, 0.95);
    noisy(10.0, 30e3, 0.0, 0.85);
}

#[test]
fn complemented_crc_and_bad_crc() {
    let cfg = GenCfg {
        bases: vec![
            GenBase {
                inverted: true,
                ..GenBase::default()
            },
            GenBase {
                rfpi: RFPI_B,
                slot: 9,
                bad_crc: true,
                ..GenBase::default()
            },
        ],
        handset: false,
        ..GenCfg::default()
    };
    let (rx, _) = run(cfg, 0.2);
    let b = rx.bases();
    assert_eq!(b.len(), 1);
    assert_eq!(b[0].rfpi.value, RFPI_A);
    let s = rx.stats();
    assert!(s.crc_inverted >= 19 && s.crc_plain == 0, "{s:?}");
    assert!(s.blocks_bad >= 19, "{s:?}");
}

#[test]
fn noise_only() {
    let cfg = GenCfg {
        noise_only: true,
        ..GenCfg::default()
    };
    let (rx, d) = run(cfg, 0.3);
    assert!(d.is_empty());
    assert!(rx.bases().is_empty());
    assert_eq!(rx.stats().blocks_ok, 0);
    assert!(!rx.status().locked);
}

#[test]
fn block_sizes_agree() {
    let mut all = Vec::new();
    for block in [1usize, 37, 4096] {
        let mut rx = DectReceiver::new();
        let d = run_with(
            &mut rx,
            GenCfg {
                snr_db: 20.0,
                ..GenCfg::default()
            },
            0.05,
            block,
        );
        let s: Vec<String> = d.iter().map(|x| x.summary.clone()).collect();
        all.push((s, rx.stats().blocks_ok));
    }
    assert!(!all[0].0.is_empty());
    assert_eq!(all[0], all[1]);
    assert_eq!(all[0], all[2]);
}

#[test]
fn other_input_rate() {
    let mut rx = DectReceiver::with_rate(5e6);
    let d = run_with(
        &mut rx,
        GenCfg {
            rate: 5e6,
            ..GenCfg::default()
        },
        0.1,
        4096,
    );
    assert_eq!(rx.bases().len(), 2);
    assert!(!d.is_empty());
}

#[test]
fn bad_input_and_reset() {
    let mut rx = DectReceiver::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut junk = vec![Complex32::new(f32::NAN, f32::INFINITY); 5000];
    junk[10] = Complex32::new(1e30, -1e30);
    rx.process(&junk, &mut out);
    let mut r = crate::testsig::Rng::new(3);
    let rnd: Vec<Complex32> = (0..200_000)
        .map(|_| {
            Complex32::new(
                (r.uniform() * 2.0 - 1.0) as f32,
                (r.uniform() * 2.0 - 1.0) as f32,
            )
        })
        .collect();
    rx.process(&rnd, &mut out);
    rx.process(&vec![Complex32::new(1.0, 0.0); 100_000], &mut out);
    rx.process(&vec![Complex32::default(); 100_000], &mut out);
    let _ = rx.status();
    rx.reset();
    rx.set_tuning(f64::NAN, 0.0);
    let d = run_with(&mut rx, GenCfg::default(), 0.1, 4096);
    assert!(!d.is_empty());
    assert!(out.tables.iter().any(|t| t.key == "bases"));
    let _ = DectReceiver::with_rate(f64::NAN);
    let _ = DectGen::new(GenCfg {
        rate: -1.0,
        snr_db: f64::NAN,
        ..GenCfg::default()
    });
}

#[test]
#[ignore]
fn sweep() {
    for snr in [8.0, 10.0, 11.0, 12.0, 13.0, 14.0, 16.0] {
        for cfo in [0.0, 50e3] {
            let cfg = GenCfg {
                snr_db: snr,
                cfo_hz: cfo,
                bases: test_bases(false),
                seed: 3,
                ..GenCfg::default()
            };
            let (rx, _) = run(cfg, 0.3);
            eprintln!(
                "snr {snr} cfo {cfo}: {:?} {:?}",
                base_counts(&rx),
                rx.stats()
            );
        }
    }
}
