// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::common::*;
use crate::c::rx::{DvbcDemod, RxOut};
use crate::c::signal::{Signal, SignalConfig};
use rusty_air_sdr_core::Complex32;

/// Generates `secs` of signal, decodes it in blocks of `block`, returns the clean packets and the status.
fn run(cfg: SignalConfig, secs: f64, block: usize, demod: Option<DvbcDemod>) -> (usize, DvbcDemod) {
    let (src, sent) = recorded_source();
    let fs = cfg.sample_rate;
    let mut sig = Signal::new(cfg, src);
    let mut d = demod.unwrap_or_else(|| DvbcDemod::new(fs));
    let n = (secs * fs) as usize;
    let mut x = vec![Complex32::new(0.0, 0.0); n];
    sig.generate(&mut x);
    let mut out = Vec::new();
    for c in x.chunks(block) {
        d.feed(c, &mut out);
    }
    let mut got = Vec::new();
    let mut losses = 0;
    for o in out {
        match o {
            RxOut::Packet(p) => {
                assert_eq!(
                    p[1] & 0x80,
                    0,
                    "an uncorrectable packet after {} good",
                    got.len()
                );
                got.push(p);
            }
            RxOut::Loss => losses += 1,
        }
    }
    assert_eq!(losses, 0, "the stream was interrupted");
    let sent = sent.lock().unwrap();
    (check_exact(&sent, &got), d)
}

#[test]
fn dvbc_64qam_clean() {
    let cfg = SignalConfig {
        snr_db: 35.0,
        ..Default::default()
    };
    let (n, d) = run(cfg, 0.25, 4096, None);
    eprintln!("{:?}", d.status());
    assert!(n > 500, "{n} packets");
}

fn cfg(qam: usize, snr: f64) -> SignalConfig {
    SignalConfig {
        qam,
        snr_db: snr,
        ..Default::default()
    }
}

#[test]
fn dvbc_all_orders() {
    // Es/N0 a few dB above each order's threshold
    for (q, snr) in [(0, 20.0), (1, 23.0), (3, 29.0), (4, 32.0)] {
        let (n, d) = run(cfg(q, snr), 0.3, 4096, None);
        let s = d.status();
        assert_eq!(s.qam, Some(q));
        assert!(n > 300, "q {q}: {n} packets {s:?}");
    }
}

#[test]
fn dvbc_offsets() {
    // carrier +120 kHz and the symbol clock +40 ppm; then -75 kHz, -30 ppm, inverted spectrum, annex C
    let c = SignalConfig {
        cfo_hz: 120e3,
        clock_ppm: 40.0,
        snr_db: 30.0,
        ..Default::default()
    };
    let (n, d) = run(c, 0.3, 4096, None);
    let s = d.status();
    assert!((s.cfo_hz - 120e3).abs() < 200.0, "{s:?}");
    assert!(n > 500);
    let c = SignalConfig {
        cfo_hz: -75e3,
        clock_ppm: -30.0,
        snr_db: 30.0,
        inverted: true,
        roll_off: 0.13,
        ..Default::default()
    };
    let mut dm = DvbcDemod::new(c.sample_rate);
    dm.set_annex_c(true);
    let (n, d) = run(c, 0.3, 4096, Some(dm));
    assert!(d.status().inverted);
    assert!(n > 500);
}

#[test]
fn dvbc_other_symbol_rate_and_echo() {
    // 5.217 Msym/s 256-QAM with an echo 12 dB down, 0.5 us late; manual symbol rate given
    let c = SignalConfig {
        qam: 4,
        symbol_rate: 5.217e6,
        snr_db: 34.0,
        echo_db: 12.0,
        ..Default::default()
    };
    let (n, d) = run(c.clone(), 0.35, 4096, None);
    assert!((d.status().symbol_rate / 5.217e6 - 1.0).abs() < 1e-4);
    assert!(n > 300);
    let mut dm = DvbcDemod::new(c.sample_rate);
    dm.set_symbol_rate(5.217e6);
    dm.set_qam(Some(4));
    let (n, _) = run(c, 0.3, 4096, Some(dm));
    assert!(n > 300);
}

#[test]
fn dvbc_block_sizes_agree() {
    let c = cfg(2, 30.0);
    let (n1, _) = run(c.clone(), 0.2, 1, None);
    let (n37, _) = run(c.clone(), 0.2, 37, None);
    let (n4096, _) = run(c, 0.2, 4096, None);
    assert!(n4096 > 200);
    assert_eq!(n1, n4096);
    assert_eq!(n37, n4096);
}

#[test]
fn dvbc_garbage_does_not_panic() {
    let mut d = DvbcDemod::new(10e6);
    let mut out = Vec::new();
    d.feed(&[], &mut out);
    let mut s = 1u32;
    let mut x = Vec::new();
    for i in 0..1_500_000 {
        s = s.wrapping_mul(1103515245).wrapping_add(12345);
        let v = (s >> 8) as f32 / 16777216.0 - 0.5;
        x.push(match i % 100_000 {
            0 => Complex32::new(f32::NAN, 0.0),
            1 => Complex32::new(f32::INFINITY, -f32::INFINITY),
            2 => Complex32::new(1e30, 1e30),
            _ => Complex32::new(v, -v * 0.5),
        });
    }
    for c in x.chunks(7777) {
        d.feed(c, &mut out);
    }
    let z = vec![Complex32::new(0.0, 0.0); 600_000];
    d.feed(&z, &mut out);
    d.set_symbol_rate(f64::NAN);
    d.set_symbol_rate(1e12);
    d.feed(&x[..400_000], &mut out);
    assert!(!d.locked());
}

/// First Es/N0 with every packet correct, per order (run with --ignored --nocapture).
#[test]
#[ignore]
fn dvbc_snr_sweep() {
    for q in 0..5 {
        let mut snr = 14.0 + 3.0 * q as f64;
        loop {
            let (src, sent) = recorded_source();
            let c = cfg(q, snr);
            let mut sig = Signal::new(c, src);
            let mut d = DvbcDemod::new(10e6);
            d.set_qam(Some(q));
            let mut x = vec![Complex32::new(0.0, 0.0); 4_000_000];
            sig.generate(&mut x);
            let mut out = Vec::new();
            d.feed(&x, &mut out);
            let _ = sent;
            let s = d.status();
            if s.rs_failed == 0 && s.packets > 1000 {
                eprintln!(
                    "{}: {snr:.1} dB (MER {:.1})",
                    crate::c::map::qam_name(q),
                    s.mer_db
                );
                break;
            }
            snr += 0.5;
            if snr > 45.0 {
                break;
            }
        }
    }
}
