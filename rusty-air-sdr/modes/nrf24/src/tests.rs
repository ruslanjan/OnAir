// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! nRF24 tests (after tests/nrf24/test_nrf24_rx.cpp, test_nrf24_matrix.cpp and test_nrf24_sweep.cpp). SNR is Eb/N0.

use crate::proto::{self, Frame};
use crate::rx::{ID, Nrf24Receiver, RATE};
use crate::testsig::{GenConfig, Nrf24Gen, test_frames};
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};
use rusty_air_sdr_mode_halow::util::Rng;

fn samples(c: GenConfig, sec: f64) -> Vec<Complex32> {
    let mut g = Nrf24Gen::new(ID, c);
    let mut x = vec![Complex32::default(); (sec * RATE) as usize];
    for ch in x.chunks_mut(65536) {
        g.generate(ch);
    }
    x
}

fn run_x(x: &[Complex32], block: usize) -> (Nrf24Receiver, Vec<Decode>) {
    let mut rx = Nrf24Receiver::new(RATE);
    let mut out = RxOutput::default();
    let mut d = Vec::new();
    for c in x.chunks(block) {
        out.clear();
        rx.process(c, &mut out);
        d.append(&mut out.decodes);
    }
    out.clear();
    rx.flush(&mut out);
    d.append(&mut out.decodes);
    (rx, d)
}

fn cfg(kbps: u32, frames: Vec<Frame>, ebn0: f64, cfo: f64) -> GenConfig {
    let mut c = GenConfig::new(RATE);
    c.rate_kbps = kbps;
    c.frames = frames;
    c.ebn0_db = ebn0;
    c.cfo_hz = cfo;
    c
}

/// How many of `frames` were decoded with the right address, payload, PID, NO_ACK and CRC size.
fn hits(rx: &Nrf24Receiver, frames: &[Frame]) -> usize {
    frames
        .iter()
        .filter(|f| {
            rx.frames().iter().any(|e| {
                e.address == proto::hex(&f.address)
                    && e.payload_hex == proto::hex(&f.payload)
                    && e.pid == f.pid
                    && e.no_ack == f.no_ack
                    && e.crc_bits == f.crc_bits
            })
        })
        .count()
}

#[test]
fn clean_every_rate() {
    for kbps in [250, 1000, 2000] {
        let frames = test_frames(0);
        let x = samples(cfg(kbps, frames.clone(), 99.0, 0.0), 0.03);
        let (rx, d) = run_x(&x, 4096);
        assert_eq!(
            hits(&rx, &frames),
            frames.len(),
            "{kbps} kbit/s: {:?}",
            rx.frames()
        );
        assert_eq!(rx.devices().len(), 4);
        assert!(d.iter().any(|d| d.summary.contains("Hello nRF24")));
        assert!(d.iter().all(|d| {
            d.fields
                .iter()
                .any(|(k, v)| k == "rate_kbps" && *v == kbps.to_string())
        }));
    }
}

#[test]
fn crc8_needs_three_sights() {
    let frames = test_frames(1);
    let x = samples(cfg(1000, frames.clone(), 99.0, 0.0), 0.05);
    let (rx, _) = run_x(&x, 4096);
    assert_eq!(hits(&rx, &frames), frames.len(), "{:?}", rx.frames());
    assert!(rx.frames().iter().all(|e| e.crc_bits == 8));
    // one frame heard once is held back
    let mut c = cfg(1000, vec![frames[0].clone()], 99.0, 0.0);
    c.gap_sec = 1.0;
    let x = samples(c, 0.01);
    let (rx, d) = run_x(&x, 4096);
    assert!(rx.frames().is_empty() && d.is_empty());
}

#[test]
fn noise_offset_and_clock() {
    // Eb/N0 18 dB (15 dB at 250 kbit/s), carrier +-100 kHz, 40 ppm clock error: every frame
    for kbps in [250, 1000, 2000] {
        for cfo in [-100e3, 100e3] {
            let frames = test_frames(0);
            let mut c = cfg(
                kbps,
                frames.clone(),
                if kbps == 250 { 15.0 } else { 18.0 },
                cfo,
            );
            c.clock_ppm = 40.0;
            c.seed = 3 + kbps as u64;
            let x = samples(c, 0.04);
            let (rx, _) = run_x(&x, 4096);
            assert_eq!(
                hits(&rx, &frames),
                frames.len(),
                "{kbps} k cfo {cfo}: {:?}",
                rx.frames()
            );
            assert!(
                (rx.cfo_hz() - cfo).abs() < 30e3,
                "cfo {} for {cfo}",
                rx.cfo_hz()
            );
        }
    }
}

#[test]
fn mirrored_mixed_rates() {
    // the three rates in turn at Eb/N0 16 dB; the spectrum mirrored (I and Q swapped by the radio) as well
    for mirror in [false, true] {
        let frames = test_frames(0);
        let mut c = cfg(2000, frames.clone(), 16.0, 30e3);
        c.rates = vec![1000, 2000, 250];
        c.seed = 9;
        let mut x = samples(c, 0.08);
        if mirror {
            x.iter_mut().for_each(|v| *v = v.conj());
        }
        let (rx, _) = run_x(&x, 4096);
        assert_eq!(
            hits(&rx, &frames),
            frames.len(),
            "mirror {mirror}: {:?}",
            rx.frames()
        );
        let rates: Vec<u32> = rx.frames().iter().map(|e| e.rate_kbps).collect();
        for r in [250, 1000, 2000] {
            assert!(rates.contains(&r), "mirror {mirror}: no {r} k frame");
        }
        assert_eq!(rx.devices().len(), 4);
    }
}

#[test]
fn matrix_of_frame_shapes() {
    // every address length, both CRC sizes, payloads of 0, 1 and 32 bytes, at every rate, Eb/N0 22 dB, +-100 kHz
    let mut bad = Vec::new();
    let mut rng = Rng::new(4);
    for kbps in [250, 1000, 2000] {
        for aw in 3..=5usize {
            for crc in [8u32, 16] {
                for len in [0usize, 1, 32] {
                    let f = Frame {
                        address: (0..aw).map(|_| rng.next_u32() as u8).collect(),
                        pid: (rng.next_u32() & 3) as u8,
                        no_ack: rng.next_u32() & 1 == 1,
                        payload: (0..len).map(|_| rng.next_u32() as u8).collect(),
                        crc_bits: crc,
                        start_bit: 0,
                    };
                    let cfo = if len == 1 { -100e3 } else { 100e3 };
                    let mut c = cfg(kbps, vec![f.clone()], 22.0, cfo);
                    c.seed = rng.next_u64();
                    let x = samples(c, 0.012);
                    let (rx, _) = run_x(&x, 4096);
                    if hits(&rx, &[f]) != 1 {
                        bad.push((kbps, aw, crc, len));
                    }
                }
            }
        }
    }
    assert!(bad.is_empty(), "missed: {bad:?}");
}

#[test]
fn random_bits_and_noise_give_nothing() {
    let mut c = cfg(1000, Vec::new(), 12.0, 0.0);
    c.random_bits = true;
    let x = samples(c, 0.25);
    let (rx, d) = run_x(&x, 4096);
    let (bursts, _) = rx.bursts();
    assert!(
        bursts > 80 && d.is_empty(),
        "{bursts} bursts, {} frames",
        d.len()
    );
    let x = samples(cfg(1000, Vec::new(), 10.0, 0.0), 0.1);
    let mut x2 = x.clone();
    Rng::new(3).add_noise(&mut x2, 0.01);
    let (rx, d) = run_x(&x2, 4096);
    assert!(rx.bursts().0 == 0 && d.is_empty());
}

#[test]
fn block_sizes() {
    let frames = test_frames(2);
    let mut c = cfg(2000, frames, 20.0, 20e3);
    c.rates = vec![1000, 2000, 250];
    let x = samples(c, 0.06);
    let mut all = Vec::new();
    for b in [1usize, 37, 4096] {
        let (_, d) = run_x(&x, b);
        assert!(d.len() >= 7, "block {b}: {} decodes", d.len());
        all.push(d.iter().map(|d| d.summary.clone()).collect::<Vec<_>>());
    }
    assert_eq!(all[0], all[1]);
    assert_eq!(all[0], all[2]);
}

#[test]
fn bad_input() {
    let mut rx = Nrf24Receiver::new(RATE);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut rng = Rng::new(5);
    let mut x: Vec<Complex32> = (0..400_000)
        .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
        .collect();
    rx.process(&x, &mut out);
    for (i, v) in x.iter_mut().enumerate() {
        *v = match i % 4 {
            0 => Complex32::new(f32::NAN, 0.0),
            1 => Complex32::new(f32::INFINITY, f32::NEG_INFINITY),
            2 => Complex32::new(1e30, -1e30),
            _ => Complex32::new(1e10, 0.0),
        };
    }
    rx.process(&x, &mut out);
    // a burst longer than the store
    let long: Vec<Complex32> = (0..200_000)
        .map(|i| Complex32::from_polar(1.0, i as f32 * 0.3))
        .collect();
    rx.process(&long, &mut out);
    let _ = rx.status();
    rx.reset();
    rx.process(&x[..100], &mut out);
    assert!(out.decodes.is_empty());
    // the registry's generator through the receiver
    let mut g = crate::nrf24_generator();
    let mut y = vec![Complex32::default(); (0.1 * RATE) as usize];
    g.generate(&mut y);
    let (rx, d) = run_x(&y, 4096);
    assert!(d.len() >= 7 && rx.devices().len() >= 5, "{}", d.len());
}

#[test]
fn yield_at_18_db() {
    // 0.2 s of the four CRC-16 test frames, +40 kHz, 20 ppm. Measured (frames decoded of those sent):
    //   250 k: 26 at 12 dB, 75 of 75 from 16 dB; 1 M: 66 at 16 dB, 85 at 18 dB, 91 at 20 dB, 92 at 30 dB;
    //   2 M: 70 at 16 dB, 90 at 18 dB, 95 at 30 dB
    for (kbps, min) in [(250u32, 72u64), (1000, 80), (2000, 84)] {
        let mut c = cfg(kbps, test_frames(0), 18.0, 40e3);
        c.seed = 77;
        c.clock_ppm = 20.0;
        let x = samples(c, 0.2);
        let (rx, _) = run_x(&x, 4096);
        let got = rx.bursts().0 - rx.bursts().1;
        assert!(got >= min, "{kbps} k at 18 dB: {got} frames");
    }
}
