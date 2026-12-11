// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use crate::nav::ecef_to_lla;
use crate::rx::GpsRx;
use crate::sim::{GpsSim, SimConfig};
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput};

/// Run `secs` seconds of the simulation through receivers, each fed in blocks
/// of its own size (the signal is made once, in blocks of 4096).
fn run_many(
    cfg: SimConfig,
    secs: f64,
    blocks: &[usize],
) -> (Vec<(GpsRx, Vec<Decode>, RxOutput)>, GpsSim) {
    let mut sim = GpsSim::new(cfg);
    let mut rxs: Vec<(GpsRx, Vec<Decode>, RxOutput)> = blocks
        .iter()
        .map(|_| (GpsRx::new(), Vec::new(), RxOutput::default()))
        .collect();
    let mut buf = vec![Complex32::new(0.0, 0.0); 4096];
    let total = (secs * crate::acq::FS) as usize;
    let mut done = 0;
    while done < total {
        let n = 4096.min(total - done);
        sim.fill(&mut buf[..n]);
        for ((rx, dec, last), &b) in rxs.iter_mut().zip(blocks) {
            for part in buf[..n].chunks(b) {
                let mut out = RxOutput::default();
                rx.process(part, &mut out);
                dec.append(&mut out.decodes);
                if !out.tables.is_empty() {
                    *last = out;
                }
            }
        }
        done += n;
    }
    (rxs, sim)
}

fn run(cfg: SimConfig, secs: f64) -> (GpsRx, Vec<Decode>, RxOutput, GpsSim) {
    let (mut v, sim) = run_many(cfg, secs, &[4096]);
    let (rx, d, o) = v.remove(0);
    (rx, d, o, sim)
}

fn pos_error(rx: &GpsRx, sim: &GpsSim) -> f64 {
    let f = rx.fix().expect("a fix");
    let t = sim.rx_ecef();
    let e =
        ((f.pos[0] - t[0]).powi(2) + (f.pos[1] - t[1]).powi(2) + (f.pos[2] - t[2]).powi(2)).sqrt();
    let (la, lo, h) = ecef_to_lla(&f.pos);
    eprintln!(
        "fix {la:.6} {lo:.6} {h:.1}: error {e:.2} m, {} sats, PDOP {:.2}, speed {:.2} m/s, drift {:.1} m/s",
        f.used,
        f.pdop,
        (f.vel[0].powi(2) + f.vel[1].powi(2) + f.vel[2].powi(2)).sqrt(),
        f.drift_mps
    );
    e
}

/// The whole chain at a realistic C/N0 (41 to 47 dB-Hz): every satellite found,
/// its ephemeris decoded, the position within 30 m, the table and the sky plot.
#[test]
fn position_fix() {
    let cfg = SimConfig::default();
    let (rx, decodes, last, sim) = run(cfg.clone(), 24.0);
    let sats = sim.sats();
    assert!(sats.len() >= 6);
    for s in &sats {
        let prn = s.eph.prn;
        let got = rx
            .ephemeris(prn)
            .unwrap_or_else(|| panic!("PRN {prn} ephemeris"));
        assert_eq!(got.iode, s.eph.iode);
        assert!((got.sqrt_a - s.eph.sqrt_a).abs() < 1e-6);
        let ch = rx
            .channels()
            .into_iter()
            .find(|c| c.0 == prn)
            .expect("tracked");
        eprintln!(
            "PRN {prn:2}: C/N0 {:.1} (sent {:.1}), el {:.1}",
            ch.1, s.cn0, s.el
        );
        assert!((ch.1 - s.cn0).abs() < 3.0, "C/N0 of PRN {prn}");
    }
    assert_eq!(rx.channels().len(), sats.len(), "no false satellites");
    assert!(pos_error(&rx, &sim) < 30.0);
    let f = rx.fix().unwrap();
    let speed = (f.vel[0].powi(2) + f.vel[1].powi(2) + f.vel[2].powi(2)).sqrt();
    assert!(speed < 1.0, "speed {speed}");
    // decodes: one ephemeris per satellite, then a fix with a position
    let eph = decodes
        .iter()
        .filter(|d| d.summary.contains("ephemeris"))
        .count();
    assert_eq!(eph, sats.len());
    let fixd: Vec<&Decode> = decodes.iter().filter(|d| d.position.is_some()).collect();
    assert_eq!(fixd.len(), 1, "one fix decode per 10 s");
    let (la, lo) = fixd[0].position.unwrap();
    assert!((la - cfg.lat).abs() < 1e-3 && (lo - cfg.lon).abs() < 1e-3);
    assert!(
        fixd[0]
            .fields
            .iter()
            .any(|(k, v)| k == "utc" && v.starts_with("2026-12-08"))
    );
    // the satellite table and the sky plot
    let t = &last.tables[0];
    assert_eq!(t.rows.len(), sats.len());
    assert!(t.rows.iter().all(|r| r[7] == "yes" && !r[4].is_empty()));
    assert!(last.images[0].is_valid());
    assert!(rx.status().locked);
}

/// A radio 3 kHz off frequency and a sample clock 2 ppm fast; also lasts until
/// subframe 4 page 18, so the ionosphere is corrected.
#[test]
fn frequency_and_clock_offset() {
    let cfg = SimConfig {
        cfo_hz: 3000.0,
        sro_ppm: 2.0,
        seed: 7,
        start_tow: 200_007.0,
        ..SimConfig::default()
    };
    let (rx, _, _, sim) = run(cfg, 28.5);
    assert_eq!(rx.channels().len(), sim.sats().len());
    assert!(rx.iono().is_some(), "page 18");
    let e = pos_error(&rx, &sim);
    assert!(e < 30.0);
    // the clock drift shows the radio's frequency error: 3 kHz at L1 is -571 m/s
    // (the simulated sample clock error does not move the carrier)
    let d = rx.fix().unwrap().drift_mps;
    assert!((d + 570.9).abs() < 5.0, "drift {d}");
}

/// The output does not depend on how the input is cut.
#[test]
fn block_sizes_give_the_same_output() {
    let (v, _) = run_many(SimConfig::default(), 22.0, &[1, 37, 4096]);
    let sum = |d: &[Decode]| d.iter().map(|d| d.summary.clone()).collect::<Vec<_>>();
    let a = sum(&v[2].1);
    assert!(a.len() >= 6, "{a:?}");
    for (rx, d, last) in &v[..2] {
        assert_eq!(sum(d), a);
        assert_eq!(last.tables, v[2].2.tables);
        assert_eq!(rx.status().text, v[2].0.status().text);
    }
}

#[test]
fn bad_input_does_not_panic() {
    let mut rx = GpsRx::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut s = 12345u64;
    let mut v = Vec::new();
    for i in 0..300_000 {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        let x = match i % 1000 {
            0 => f32::NAN,
            1 => f32::INFINITY,
            2 => 1e30,
            _ => (s >> 40) as f32 / 8e6 - 1.0,
        };
        v.push(Complex32::new(x, -x * 0.5));
    }
    for c in v.chunks(7777) {
        rx.process(c, &mut out);
    }
    rx.process(&vec![Complex32::new(0.0, 0.0); 100_000], &mut out);
    let _ = rx.status();
    for p in rx.params() {
        rx.set_param(&p.key, &p.value).unwrap();
    }
    assert!(rx.set_param("mask", "NaN").is_err() && rx.set_param("x", "1").is_err());
    rx.reset();
}
