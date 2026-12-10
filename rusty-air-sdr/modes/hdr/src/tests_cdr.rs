// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CDR: the test signal through the receiver.

use crate::cdr::phy::{FS as RATE, QAM16, QAM64, QPSK};
use crate::cdr::rx::CdrReceiver;
use crate::cdr::txgen::{CdrGen, CdrGenConfig, TEXT};
use rusty_air_sdr_core::{Complex32, Generator, Receiver, RxOutput};
use rusty_air_sdr_dsp::resample::Resampler;

pub struct Run {
    pub rx: CdrReceiver,
    pub decodes: Vec<String>,
    pub tables: usize,
    pub audio: usize,
}

pub fn run(cfg: CdrGenConfig, secs: f64, block: usize, ppm: f64) -> Run {
    run_ch(cfg, secs, block, ppm, false)
}

pub fn run_ch(cfg: CdrGenConfig, secs: f64, block: usize, ppm: f64, mirror: bool) -> Run {
    let mut g = CdrGen::with_config(cfg);
    let mut rx = CdrReceiver::new();
    let total = (secs * RATE) as usize;
    let mut raw = vec![Complex32::new(0.0, 0.0); 65536];
    let mut buf: Vec<Complex32> = Vec::new();
    let mut rs =
        (ppm != 0.0).then(|| Resampler::with_passband(RATE, RATE * (1.0 + ppm * 1e-6), 0.9));
    let mut tmp = Vec::new();
    let mut out = RxOutput::default();
    let mut r = Run {
        rx: CdrReceiver::new(),
        decodes: vec![],
        tables: 0,
        audio: 0,
    };
    let mut done = 0;
    while done < total {
        while buf.len() < block.min(total - done) {
            g.generate(&mut raw);
            match &mut rs {
                Some(rs) => {
                    rs.process(&raw, &mut tmp);
                    buf.extend_from_slice(&tmp);
                }
                None if mirror => buf.extend(raw.iter().map(|v| v.conj())),
                None => buf.extend_from_slice(&raw),
            }
        }
        let n = block.min(total - done);
        out.clear();
        rx.process(&buf[..n], &mut out);
        buf.drain(..n);
        r.decodes
            .extend(out.decodes.iter().map(|d| d.summary.clone()));
        r.tables += out.tables.len();
        if let Some(a) = &out.audio {
            r.audio += a.samples.len();
        }
        done += n;
    }
    r.rx = rx;
    r
}

fn cfg(sm: i32, snr: f64, cfo: f64) -> CdrGenConfig {
    CdrGenConfig {
        sm,
        snr_db: snr,
        cfo_hz: cfo,
        ..Default::default()
    }
}

/// Network, the three services and the text all decoded, and no bad code words after the first logical frames.
fn check_full(r: &Run, what: &str) {
    let t = r.rx.telemetry();
    let d = &r.decodes;
    eprintln!(
        "{what}: {:?}\n  si {}/{} sdc {}/{} ldpc {}/{} mux {}/{} snr {:.1} cfo {:.0} drift {:.1}",
        d,
        t.si_ok,
        t.si_bad,
        t.sdc_ok,
        t.sdc_bad,
        t.blocks_ok,
        t.blocks_bad,
        t.mux_ok,
        t.mux_bad,
        t.snr_db,
        t.cfo_hz,
        t.timing_drift_ppm
    );
    assert!(
        d.iter().any(|s| s.contains("network \"RustyAirSDR CDR\"")),
        "{what}: no network"
    );
    for id in ["1001", "1002", "1003"] {
        assert!(
            d.iter()
                .any(|s| s.starts_with(&format!("CDR service {id}"))),
            "{what}: no service {id}"
        );
    }
    assert!(d.iter().any(|s| s.contains(TEXT)), "{what}: no text");
    assert!(
        t.blocks_ok > 0 && t.blocks_bad * 10 <= t.blocks_ok,
        "{what}: LDPC {} ok {} bad",
        t.blocks_ok,
        t.blocks_bad
    );
    assert_eq!(t.unlocks, 0, "{what}: lost lock");
}

#[test]
fn qpsk_rate_3_4_decodes_everything() {
    let r = run(cfg(1, 7.0, 1234.0), 5.0, 8192, 0.0);
    check_full(&r, "spectrum mode 1, QPSK 3/4, 7 dB, +1234 Hz");
    assert!((r.rx.telemetry().cfo_hz - 1234.0).abs() < 20.0);
    assert!(r.tables > 0);
}

#[test]
fn rate_1_4_at_1_db() {
    let r = run(
        CdrGenConfig {
            rate: 0,
            ..cfg(1, 1.0, -800.0)
        },
        5.0,
        8192,
        0.0,
    );
    check_full(&r, "QPSK 1/4, 1 dB, -800 Hz");
}

#[test]
fn below_threshold_gives_nothing_wrong() {
    // QPSK 3/4 needs about 5.5 dB: at 3 dB the code words fail and nothing false comes out
    let r = run(cfg(1, 3.0, 0.0), 4.0, 8192, 0.0);
    assert!(
        r.decodes
            .iter()
            .all(|d| d.contains("RustyAirSDR CDR") || d.contains("service 100")),
        "{:?}",
        r.decodes
    );
    assert_eq!(r.rx.telemetry().mux_ok, 0);
}

#[test]
fn transmission_modes_2_and_3() {
    let r = run(
        CdrGenConfig {
            tm: 2,
            ..cfg(2, 12.0, -5000.0)
        },
        5.0,
        8192,
        0.0,
    );
    check_full(&r, "mode 2, spectrum 2, 12 dB, -5 kHz");
    assert_eq!(r.rx.telemetry().tm, 2);
    let r = run(
        CdrGenConfig {
            tm: 3,
            ..cfg(1, 12.0, 700.0)
        },
        5.0,
        8192,
        0.0,
    );
    check_full(&r, "mode 3, spectrum 1, 12 dB, +700 Hz");
    assert_eq!(r.rx.telemetry().tm, 3);
}

#[test]
fn hybrid_modes_beside_an_fm_programme() {
    for sm in [9, 10, 22, 23] {
        let r = run(cfg(sm, 15.0, 300.0), 5.0, 8192, 0.0);
        check_full(&r, &format!("spectrum mode {sm} with FM host, 15 dB"));
        assert_eq!(r.rx.telemetry().sm, sm);
        assert!(
            r.audio > 48_000 * 4,
            "spectrum mode {sm}: analogue audio {}",
            r.audio
        );
    }
}

#[test]
fn qam_and_allocations() {
    let r = run(
        CdrGenConfig {
            msd_mod: QAM16,
            rate: 2,
            ..cfg(1, 15.0, 0.0)
        },
        5.0,
        8192,
        0.0,
    );
    check_full(&r, "16-QAM 1/2, 15 dB");
    let r = run(
        CdrGenConfig {
            msd_mod: QAM64,
            sdi_mod: QAM16,
            ..cfg(1, 22.0, -200.0)
        },
        5.0,
        8192,
        0.0,
    );
    check_full(&r, "64-QAM 3/4, 22 dB");
    for alloc in [2, 3] {
        let r = run(
            CdrGenConfig {
                alloc,
                msd_mod: QPSK,
                ..cfg(1, 10.0, 0.0)
            },
            5.0,
            8192,
            0.0,
        );
        check_full(&r, &format!("allocation {alloc}, 10 dB"));
    }
}

#[test]
fn clock_offsets() {
    for ppm in [40.0, -60.0] {
        let r = run(cfg(1, 12.0, 500.0), 5.0, 8192, ppm);
        check_full(&r, &format!("clock {ppm:+} ppm, 12 dB"));
        assert!((r.rx.telemetry().timing_drift_ppm - ppm).abs() < 5.0);
    }
}

#[test]
fn mirrored_spectrum() {
    let r = run_ch(cfg(10, 15.0, 2000.0), 5.0, 8192, 0.0, true);
    check_full(&r, "mirrored, spectrum mode 10");
    assert!(r.rx.telemetry().mirrored);
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let c = cfg(1, 10.0, 321.0);
    let a = run(c.clone(), 4.0, 4096, 0.0);
    assert!(a.decodes.len() >= 5, "{:?}", a.decodes);
    for b in [1, 37] {
        let r = run(c.clone(), 4.0, b, 0.0);
        assert_eq!(r.decodes, a.decodes, "block {b}");
    }
}

#[test]
fn garbage_does_not_panic() {
    let mut rx = CdrReceiver::new();
    let mut out = RxOutput::default();
    let mut n = crate::util::Noise::new(5);
    rx.process(&[], &mut out);
    for round in 0..40 {
        let x: Vec<Complex32> = (0..20_000)
            .map(|i| match (round + i) % 97 {
                0 => Complex32::new(f32::NAN, 1.0),
                1 => Complex32::new(f32::INFINITY, f32::NEG_INFINITY),
                2 => Complex32::new(1e30, -1e30),
                _ => Complex32::new(n.gauss(), n.gauss()),
            })
            .collect();
        rx.process(&x, &mut out);
    }
    // a plain carrier and a steady FM tone
    let mut ph = 0f64;
    let x: Vec<Complex32> = (0..800_000)
        .map(|i| {
            ph += 2.0 * std::f64::consts::PI * 40e3 * (i as f64 * 1e-4).sin() / RATE;
            Complex32::new(ph.cos() as f32, ph.sin() as f32)
        })
        .collect();
    rx.process(&x, &mut out);
    assert!(out.decodes.is_empty());
    let _ = rx.status();
    assert!(rx.set_param("analog", "maybe").is_err());
    assert!(rx.set_param("analog", "false").is_ok());
    rx.reset();
    rx.process(&[Complex32::new(0.0, 0.0); 3], &mut out);
}
