// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Datawell receiver on the test signal (port of tests/datawell/test_datawell_rx.cpp): the decoded sea state and
//! spectrum against the numbers that went in, under an offset, a clock error, inverted tones, a lower SNR, the WR-SG
//! vector; the 4FSK frame finder; noise and a plain carrier.

use super::signal::{DwGen, DwGenConfig, TEST_FRAME_BITS, test_spec_raw};
use super::*;
use crate::common::abuse;

fn run(c: &DwGenConfig, secs: f64, block: usize) -> (DatawellReceiver, Vec<Decode>) {
    run_at(c, secs, block, 0.0)
}

fn run_at(
    c: &DwGenConfig,
    secs: f64,
    block: usize,
    offset: f64,
) -> (DatawellReceiver, Vec<Decode>) {
    let mut rx = DatawellReceiver::with_rate(c.rate);
    rx.set_param("offset", &offset.to_string()).unwrap();
    rx.set_tuning(DEFAULT_HZ, 0.0);
    let mut g = DwGen::new(c.clone());
    let mut left = (secs * c.rate) as usize;
    let mut buf = vec![Complex32::default(); 48_000];
    let mut out = RxOutput::default();
    let mut dec = Vec::new();
    while left > 0 {
        let n = left.min(buf.len());
        g.generate(&mut buf[..n]);
        for ch in buf[..n].chunks(block) {
            out.clear();
            rx.process(ch, &mut out);
            dec.append(&mut out.decodes);
        }
        left -= n;
    }
    (rx, dec)
}

fn expect_hxv(
    name: &str,
    rx: &DatawellReceiver,
    offset: f64,
    inverted: bool,
    wrsg: bool,
    min_vectors: u64,
) {
    let r = rx.rx();
    assert!(
        r.found && r.cls == Format::Fsk2 && r.hxv.locked(),
        "{name}: found {} cls {:?}",
        r.found,
        r.cls
    );
    assert!(
        (r.fc + r.offset - offset).abs() < 30.0,
        "{name}: centre {:+.1} Hz (want {offset:+.0})",
        r.fc
    );
    let baud = r.r_b() / r.t_sym;
    assert!((baud - 81.92).abs() < 0.3, "{name}: {baud:.3} baud");
    assert_eq!(r.hxv.inverted(), inverted, "{name}: inverted");
    assert!(
        r.hxv.vectors >= min_vectors && r.hxv.lost <= 3,
        "{name}: {} vectors, {} lost",
        r.hxv.vectors,
        r.hxv.lost
    );
    let d = r.hxv.recent();
    // displacements are smooth: a 7.2 s swell sampled at 1.28 Hz
    let agree = d
        .windows(2)
        .filter(|w| (w[1].h - w[0].h).abs() < 110)
        .count();
    assert!(
        d.iter().all(|v| v.h.abs() <= 80),
        "{name}: heave beyond the 80 cm sent"
    );
    assert!(
        d.len() >= 10 && agree + 2 >= d.len() - 1,
        "{name}: displacements not smooth"
    );
    assert_eq!(d.last().map(|v| v.wrsg), Some(wrsg), "{name}: WR-SG flag");
    for p in r.hxv.spectrum().iter().filter(|p| p.valid) {
        let raw = test_spec_raw(p.n as u32);
        assert!(
            (p.dir_deg - raw.dir as f64 * 360.0 / 256.0).abs() < 1e-9
                && (p.k - raw.k as f64 / 100.0).abs() < 1e-9
        );
        assert!((p.spread_deg - 0.4476 * (raw.s as f64 + raw.slsb as f64 / 4.0)).abs() < 1e-9);
    }
}

#[test]
fn hxv_full_system_file_and_spectrum() {
    // 16 blocks of 18 vectors (14 s each) hold the whole system file and the 64 band spectrum
    let c = DwGenConfig {
        snr_db: 24.0,
        ..Default::default()
    };
    let (rx, dec) = run(&c, 240.0, 4096);
    expect_hxv("HXV", &rx, 1500.0, false, false, 290);
    let s = rx.rx().hxv.system();
    assert!(s.have.iter().all(|&h| h), "{:?}", s.have);
    assert!(
        (s.hs - 3.4).abs() < 1e-9 && (s.tz - 400.0 / 56.0).abs() < 1e-9,
        "Hs {} Tz {}",
        s.hs,
        s.tz
    );
    assert!((s.tw - 18.5).abs() < 1e-9 && (s.tr - 25.0).abs() < 1e-9);
    assert!(
        s.have_pos && (s.lat - 54.5).abs() < 1e-5 && (s.lon + 5.2).abs() < 1e-5,
        "{} {}",
        s.lat,
        s.lon
    );
    assert!(s.gps_fix && s.tn == 2 && s.tol_weeks == 26 && s.battery == 1);
    assert!(
        (s.orient_deg - 90.0).abs() < 1e-9
            && (s.av0 - 0.2).abs() < 1e-9
            && (s.ay0 + 0.1).abs() < 1e-9
    );
    let valid = rx.rx().hxv.spectrum().iter().filter(|p| p.valid).count();
    assert!(valid >= 60, "{valid} spectrum points");
    let p = &rx.rx().hxv.spectrum()[20];
    assert!((p.psd - p.rpsd * s.psd_max).abs() < 1e-12 && (p.hz - 0.15).abs() < 1e-12);
    assert!(
        (rx.rx().sp - 129.0).abs() < 10.0 && (rx.rx().bw90 - 155.0).abs() < 40.0,
        "{} {}",
        rx.rx().sp,
        rx.rx().bw90
    );
    // one decode per block, with the position once it is known
    assert!(dec.len() >= 15 && dec.len() <= 18, "{} decodes", dec.len());
    assert!(dec.iter().any(|d| d.summary.contains("Hs 3.40 m")));
    assert!(dec.iter().any(|d| d.position.is_some()));
    let st = rx.status();
    assert!(
        st.locked && st.text.contains("Hs 3.40") && st.text.contains("Default channel"),
        "{}",
        st.text
    );
}

#[test]
fn hxv_offset_inverted_wrsg_clock_and_low_snr() {
    let base = DwGenConfig {
        snr_db: 24.0,
        ..Default::default()
    };
    // the detector sees +-4.9 kHz of the 48 kHz channel; farther, the offset setting brings the signal in
    let c = DwGenConfig {
        offset_hz: 4500.0,
        ..base.clone()
    };
    let (rx, _) = run(&c, 30.0, 4096);
    expect_hxv("offset 4.5 kHz", &rx, 4500.0, false, false, 30);
    let c = DwGenConfig {
        offset_hz: 15000.0,
        ..base.clone()
    };
    let (rx, _) = run_at(&c, 30.0, 4096, 14000.0);
    expect_hxv(
        "offset 15 kHz with the setting",
        &rx,
        15000.0,
        false,
        false,
        30,
    );
    let c = DwGenConfig {
        offset_hz: -2300.0,
        invert: true,
        wrsg: true,
        ..base.clone()
    };
    let (rx, _) = run(&c, 40.0, 4096);
    expect_hxv("inverted WR-SG at -2300 Hz", &rx, -2300.0, true, true, 40);
    for ppm in [3000.0, -3000.0] {
        let c = DwGenConfig {
            clock_ppm: ppm,
            ..base.clone()
        };
        let (rx, _) = run(&c, 40.0, 4096);
        expect_hxv("clock 0.3 %", &rx, 1500.0, false, false, 40);
        let est = (rx.rx().t_nom() / rx.rx().t_sym - 1.0) * 1e6;
        assert!(
            (est - ppm).abs() < 1500.0,
            "clock error {est:+.0} ppm, sent {ppm:+.0}"
        );
    }
    // 15 dB in 100 Hz: still decoded (repairs show up)
    let c = DwGenConfig {
        snr_db: 15.0,
        seed: 3,
        ..base.clone()
    };
    let (rx, dec) = run(&c, 60.0, 4096);
    let r = rx.rx();
    assert!(
        r.hxv.locked() && r.hxv.vectors >= 60 && r.hxv.lost <= 8,
        "15 dB: {} vectors, {} lost",
        r.hxv.vectors,
        r.hxv.lost
    );
    assert!(!dec.is_empty());
}

#[test]
fn fsk4_frames_found_by_structure() {
    let c = DwGenConfig {
        four: true,
        offset_hz: -2300.0,
        snr_db: 24.0,
        ..Default::default()
    };
    let (rx, dec) = run(&c, 50.0, 4096);
    let r = rx.rx();
    assert!(
        r.found && r.cls == Format::Fsk4 && r.locked && (r.sp - 78.0).abs() < 10.0,
        "4FSK: {:?} sp {}",
        r.cls,
        r.sp
    );
    assert!(!r.hxv.locked());
    assert_eq!(r.period, TEST_FRAME_BITS);
    assert!(r.sync.hex.starts_with("D391"), "{}", r.sync.hex);
    assert_eq!(r.hit.name, "CRC-16/CCITT-FALSE");
    assert!(
        r.frames_ok >= 3 && r.frames_bad == 0,
        "{} ok {} bad",
        r.frames_ok,
        r.frames_bad
    );
    assert!(
        dec.len() as u64 == r.frames_ok
            && dec.iter().all(|d| d.summary.starts_with("4FSK frame D391"))
    );
}

#[test]
fn noise_and_carrier_give_nothing() {
    let c = DwGenConfig {
        noise_only: true,
        ..Default::default()
    };
    let (rx, dec) = run(&c, 20.0, 4096);
    assert!(!rx.rx().found && !rx.rx().hxv.locked() && rx.rx().hxv.vectors == 0 && dec.is_empty());
    let c = DwGenConfig {
        carrier_only: true,
        ..Default::default()
    };
    let (rx, dec) = run(&c, 20.0, 4096);
    assert!(rx.rx().cls == Format::Tone && !rx.rx().hxv.locked() && dec.is_empty());
    assert!(!rx.status().locked);
    assert_eq!(channel_near(30.4752, 6.0), "Default");
    assert_eq!(channel_near(35.3875, 6.0), "English Channel, UK");
    assert_eq!(channel_near(30.0, 6.0), "");
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let c = DwGenConfig {
        snr_db: 20.0,
        ..Default::default()
    };
    let sums = |b: usize| {
        run(&c, 45.0, b)
            .1
            .into_iter()
            .map(|d| d.summary)
            .collect::<Vec<_>>()
    };
    let a = sums(4096);
    assert!(a.len() >= 2);
    assert_eq!(a, sums(37));
    assert_eq!(a, sums(1));
}

#[test]
fn survives_abuse() {
    let mut rx = DatawellReceiver::new();
    abuse(&mut rx);
    assert!(rx.set_param("format", "4FSK").is_ok() && rx.set_param("format", "x").is_err());
    assert!(rx.set_param("offset", "NaN").is_err());
}
