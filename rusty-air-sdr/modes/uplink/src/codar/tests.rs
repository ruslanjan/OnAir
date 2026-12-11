// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::rx::{CodarRx, Station};
use super::signal::{CodarGen, GenConfig, test_radars};
use super::*;
use rusty_air_sdr_core::{Complex32, RxOutput};

fn run(cfg: GenConfig, rx_rate: f64, secs: f64, block: usize) -> (CodarRx, RxOutput) {
    let mut g = CodarGen::new(cfg);
    let mut rx = CodarRx::new(rx_rate);
    rx.set_centre(DEFAULT_HZ);
    let mut out = RxOutput::default();
    let mut buf = vec![Complex32::default(); block];
    let total = (secs * rx_rate) as usize;
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.fill(&mut buf[..n]);
        rx.feed(&buf[..n], &mut out);
        done += n;
    }
    (rx, out)
}

fn find(st: &[Station], off_khz: f64) -> Option<&Station> {
    st.iter().find(|s| (s.offset_khz - off_khz).abs() < 5.0)
}

/// The three test radars: offset, width, direction, period.
fn check_radars(st: &[Station], shift_khz: f64) {
    for (off, bw, dir, per) in [
        (-300.0, 50.0, 1, 0.5),
        (250.0, 100.0, -1, 1.0),
        (550.0, 25.0, 1, 0.5),
    ] {
        let s = find(st, off + shift_khz).unwrap_or_else(|| panic!("radar at {off} kHz: {st:#?}"));
        assert!((s.bw_khz - bw).abs() < 0.06 * bw, "{s:?}");
        assert_eq!(s.dir, dir);
        assert!((s.period_sec - per).abs() < 0.01, "{s:?}");
        assert!(
            (s.rate_khz_s - bw / (0.9 * per)).abs() < 0.08 * bw / (0.9 * per),
            "{s:?}"
        );
    }
    assert_eq!(st.len(), 3, "{st:#?}");
}

#[test]
fn three_radars_and_the_id_at_20db() {
    let cfg = GenConfig {
        snr_db: 20.0,
        radars: test_radars(true),
        ..GenConfig::default()
    };
    let (rx, out) = run(cfg, RATE, 19.5, 65536);
    let st = rx.stations();
    check_radars(&st, 0.0);
    let s = find(&st, -300.0).unwrap();
    assert_eq!(s.callsign, "AB1CD");
    assert!((s.centre_mhz - 13.2).abs() < 0.002 && s.band == "12 - 14 MHz");
    assert!(
        out.decodes
            .iter()
            .any(|d| d.summary.contains("ID AB1CD (unverified)"))
    );
    // one "heard" decode per radar
    assert_eq!(
        out.decodes
            .iter()
            .filter(|d| d.summary.contains("heard"))
            .count(),
        3
    );
    assert!(out.images.last().is_some_and(|i| i.is_valid()));
    assert!(
        out.tables
            .iter()
            .any(|t| t.key == "stations" && t.rows.len() == 3)
    );
}

#[test]
fn offset_clock_error_and_low_snr() {
    // 12 dB per bin, every signal 17 kHz off, the generator's clock 80 ppm fast
    let cfg = GenConfig {
        snr_db: 12.0,
        offset_hz: 17e3,
        rate: RATE * (1.0 + 80e-6),
        seed: 7,
        ..GenConfig::default()
    };
    let (rx, _) = run(cfg, RATE, 6.0, 4096);
    check_radars(&rx.stations(), 17.0);
}

#[test]
fn quarter_rate_receiver() {
    // 500 ksps: the first radar only, moved into the span
    let mut r = test_radars(false);
    r.truncate(1);
    r[0].offset_hz = 100e3;
    let cfg = GenConfig {
        rate: 500e3,
        snr_db: 15.0,
        radars: r,
        ..GenConfig::default()
    };
    let (rx, _) = run(cfg, 500e3, 4.0, 4096);
    let st = rx.stations();
    assert_eq!(st.len(), 1);
    assert!((st[0].bw_khz - 50.0).abs() < 3.0 && (st[0].period_sec - 0.5).abs() < 0.01);
}

#[test]
fn junk_and_noise_count_nothing() {
    let cfg = GenConfig {
        junk: true,
        radars: vec![],
        ..GenConfig::default()
    };
    let (rx, out) = run(cfg, RATE, 6.0, 4096);
    assert!(rx.stations().is_empty(), "{:#?}", rx.stations());
    assert!(out.decodes.is_empty());
    let cfg = GenConfig {
        noise_only: true,
        ..GenConfig::default()
    };
    let (rx, _) = run(cfg, RATE, 3.0, 4096);
    assert!(rx.stations().is_empty() && rx.sweeps_ok == 0);
}

#[test]
fn block_sizes_give_the_same_result() {
    let go = |b| {
        let (rx, out) = run(GenConfig::default(), RATE, 4.5, b);
        (
            out.decodes
                .iter()
                .map(|d| d.summary.clone())
                .collect::<Vec<_>>(),
            format!("{:?}", rx.stations()),
        )
    };
    let a = go(4096);
    assert_eq!(a.0.len(), 3);
    assert_eq!(a, go(37));
    assert_eq!(a, go(1));
}

#[test]
fn bad_input_does_not_panic() {
    let mut r = receiver();
    let mut out = RxOutput::default();
    r.set_tuning(f64::NAN, 1.0);
    r.process(&[], &mut out);
    r.process(
        &vec![Complex32::new(f32::NAN, f32::INFINITY); 300_000],
        &mut out,
    );
    r.process(&vec![Complex32::new(1e30, -1e30); 300_000], &mut out);
    r.process(&vec![Complex32::new(1.0, 0.0); 300_000], &mut out);
    let mut s = 3u64;
    let junk: Vec<Complex32> = (0..400_000)
        .map(|_| {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            Complex32::new((s & 0xFF) as f32 - 128.0, ((s >> 8) & 0xFF) as f32 - 128.0)
        })
        .collect();
    r.process(&junk, &mut out);
    let _ = r.status();
    r.reset();
    let _ = CodarRx::new(f64::NAN);
    let _ = CodarGen::new(GenConfig {
        rate: -1.0,
        ..GenConfig::default()
    });
}
