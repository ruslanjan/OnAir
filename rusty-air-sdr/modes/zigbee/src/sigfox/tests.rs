// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::proto::{self, PREAMBLE_BITS};
use super::rx::SigfoxReceiver;
use super::testsig::{SigfoxGen, SigfoxGenConfig, test_devices};
use crate::util::{Rng, hex};
use crate::{SIGFOX, SIGFOX_RATE};
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput};

fn hex_bits(h: &str) -> Vec<u8> {
    h.chars()
        .flat_map(|c| {
            let v = c.to_digit(16).unwrap();
            (0..4).rev().map(move |i| (v >> i & 1) as u8)
        })
        .collect()
}

#[test]
fn public_example_frame() {
    // the example uplink of the renard project's README: device 004D33DB, counter 0x1A0, payload ABAD1DEA
    let b = hex_bits("aaaaa35f01a0db334d00abad1deadc32758a");
    let u = proto::parse_frame(&b, PREAMBLE_BITS).expect("parse");
    assert_eq!((u.ft, u.container, u.rank), (0x035F, 12, 1));
    assert_eq!(u.id, 0x004D_33DB);
    assert_eq!(u.mc, 0x1A0);
    assert_eq!(hex(&u.payload, ""), "ABAD1DEA");
    assert_eq!(hex(&u.auth, ""), "DC32");
    assert_eq!(u.crc, 0x758A);
}

#[test]
fn build_parse_round_trip() {
    for len in 0..=12usize {
        let p: Vec<u8> = (0..len).map(|i| (i * 37 + 1) as u8).collect();
        for r in 1..=3u8 {
            let b = proto::build_frame(
                0x1234_5678 + len as u32,
                (len * 100) as u32 + r as u32,
                &p,
                r,
                len == 5,
                false,
                false,
            );
            let u = proto::parse_frame(&b, PREAMBLE_BITS).expect("parse");
            assert_eq!(u.payload, p);
            assert_eq!(u.rank, r);
            assert_eq!(u.downlink_request, len == 5);
        }
    }
    for v in [false, true] {
        let b = proto::build_frame(0xCAFE, 9, &[], 2, false, true, v);
        let u = proto::parse_frame(&b, PREAMBLE_BITS).unwrap();
        assert!(u.single_bit && u.bit_value == v);
    }
}

fn run(cfg: SigfoxGenConfig, secs: f64, block: usize) -> (Vec<Decode>, SigfoxReceiver) {
    let mut g = SigfoxGen::new(SIGFOX, cfg.clone());
    let mut rx = SigfoxReceiver::new(SIGFOX, cfg.rate);
    rx.set_tuning(868.130e6, 0.0);
    let mut d = Vec::new();
    let mut left = (secs * cfg.rate) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); block];
    while left > 0 {
        let n = left.min(block);
        g.fill(&mut buf[..n]);
        let mut out = RxOutput::default();
        rx.process(&buf[..n], &mut out);
        d.extend(out.decodes);
        left -= n;
    }
    (d, rx)
}

fn expect_all(rx: &SigfoxReceiver, d: &[Decode], ranks: u8, what: &str) {
    for t in test_devices() {
        let m = rx
            .core()
            .messages
            .iter()
            .filter(|m| m.id == t.id)
            .max_by_key(|m| m.reps)
            .unwrap_or_else(|| {
                panic!(
                    "{what}: device {:08X} missing: {:#?}",
                    t.id,
                    rx.core().messages
                )
            });
        assert_eq!(m.payload, t.payload, "{what}");
        assert_eq!(m.single_bit, t.single_bit, "{what}");
        assert_eq!(m.bit_value, t.bit_value, "{what}");
        assert_eq!(m.downlink_request, t.downlink_request, "{what}");
        assert_eq!(m.rank_mask, ranks, "{what}: {:08X}", t.id);
        assert!(d.iter().any(|x| {
            x.fields
                .iter()
                .any(|(k, v)| k == "device" && *v == format!("{:08X}", t.id))
        }));
    }
    for m in &rx.core().messages {
        assert!(
            test_devices().iter().any(|t| t.id == m.id),
            "{what}: stray {:08X}",
            m.id
        );
    }
    // one decode per message
    assert_eq!(d.len(), rx.core().messages.len(), "{what}");
}

#[test]
fn rc1_100_bit_noise_offset_drift() {
    let mut cfg = SigfoxGenConfig::new(SIGFOX_RATE);
    let secs = SigfoxGen::cycle_sec(&cfg) + 0.5;
    cfg.snr_db = 14.0;
    cfg.cfo_hz = -1500.0;
    cfg.drift = 15.0;
    cfg.seed = 5;
    let (d, rx) = run(cfg, secs, 65536);
    expect_all(&rx, &d, 7, "14 dB, -1.5 kHz, 15 Hz/s");
}

#[test]
fn rc2_600_bit_and_other_rate() {
    let mut cfg = SigfoxGenConfig::new(1.024e6);
    cfg.baud = 600;
    cfg.snr_db = 20.0;
    cfg.cfo_hz = 1500.0;
    let secs = SigfoxGen::cycle_sec(&cfg) + 0.5;
    let (d, rx) = run(cfg, secs, 4096);
    expect_all(&rx, &d, 7, "600 bit/s at 1.024 Msps");
}

#[test]
fn block_sizes_same() {
    let mut cfg = SigfoxGenConfig::new(SIGFOX_RATE);
    cfg.baud = 600;
    cfg.reps = 1;
    cfg.snr_db = 20.0;
    let secs = 1.6;
    let s = |b| {
        run(cfg.clone(), secs, b)
            .0
            .iter()
            .map(|d| d.summary.clone())
            .collect::<Vec<_>>()
    };
    let a = s(4096);
    assert!(!a.is_empty());
    assert_eq!(a, s(37));
    assert_eq!(a, s(1));
}

#[test]
fn noise_and_garbage() {
    let mut rx = SigfoxReceiver::new(SIGFOX, SIGFOX_RATE);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut r = Rng::new(11);
    for _ in 0..20 {
        let x: Vec<Complex32> = (0..100_000).map(|_| r.noise(0.1)).collect();
        rx.process(&x, &mut out);
    }
    assert!(out.decodes.is_empty());
    rx.process(
        &vec![Complex32::new(f32::NAN, f32::INFINITY); 5000],
        &mut out,
    );
    rx.process(&vec![Complex32::new(1e30, -1e30); 50_000], &mut out);
    let _ = rx.status();
    let mut low = SigfoxReceiver::new(SIGFOX, 1000.0);
    low.process(&[Complex32::new(1.0, 0.0); 100], &mut out);
    for _ in 0..20000 {
        let n = (r.next_u32() % 250) as usize;
        let b: Vec<u8> = (0..n).map(|_| (r.next_u32() & 1) as u8).collect();
        let _ = proto::parse_frame(&b, (r.next_u32() % 30) as usize);
    }
}
