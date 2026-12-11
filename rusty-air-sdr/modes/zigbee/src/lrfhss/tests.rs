// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::proto::*;
use super::rx::LrfhssReceiver;
use super::testsig::{GenConfig, LrfhssGen, cycle_seconds, test_phy};
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput};

const ID: rusty_air_sdr_core::ModeId = crate::LRFHSS;

fn run(c: GenConfig, secs: f64, block: usize) -> Vec<Decode> {
    let mut g = LrfhssGen::new(ID, c.clone());
    let mut rx = LrfhssReceiver::new(ID, c.rate);
    let n = (secs * c.rate) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); block];
    let mut out = RxOutput::default();
    let mut done = 0;
    while done < n {
        let k = block.min(n - done);
        g.fill(&mut buf[..k]);
        rx.process(&buf[..k], &mut out);
        done += k;
    }
    out.decodes
}

fn devaddrs(d: &[Decode]) -> Vec<String> {
    d.iter()
        .filter_map(|x| {
            x.fields
                .iter()
                .find(|(k, _)| k == "DevAddr")
                .map(|(_, v)| v.clone())
        })
        .collect()
}

fn span(c: &GenConfig, n: u32) -> f64 {
    (0..n).map(|k| cycle_seconds(c, k)).sum::<f64>() + 0.1
}

#[test]
fn header_and_payload_round_trip() {
    for cr in 0..4u8 {
        let phy = test_phy(1);
        let h = Header {
            len: phy.len(),
            cr,
            grid: 0,
            hop: true,
            bw: 2,
            seq_id: 58,
            idx: 2,
        };
        let bits = encode_header_bits(&h);
        let mut llr = [0f32; 114];
        for (l, b) in llr.iter_mut().zip(&bits) {
            *l = if *b != 0 { -1.0 } else { 1.0 };
        }
        assert_eq!(decode_header(&llr), Some(h));
        let sy = encode_payload(&phy, cr);
        assert_eq!(sy.len(), payload_symbols(phy.len(), cr));
        let mut llr: Vec<f32> = sy
            .iter()
            .map(|&b| if b != 0 { -1.0 } else { 1.0 })
            .collect();
        // a few wrong symbols are corrected
        for i in (5..llr.len()).step_by(37) {
            llr[i] = -llr[i] * 0.5;
        }
        assert_eq!(decode_payload(&llr, phy.len(), cr), Some(phy.clone()));
        llr[3] = f32::NAN;
        let _ = decode_payload(&llr, phy.len(), cr);
    }
}

#[test]
fn hop_sequence_in_range() {
    for (bw, grid) in [(2usize, 0u8), (4, 0), (8, 0), (8, 1)] {
        let n = channel_count(bw, grid) as i32;
        for seq in 0..hop_sequence_count(bw, grid) {
            for v in hop_channels(bw, grid, seq, 20) {
                assert!((0..n).contains(&v), "bw {bw} grid {grid} seq {seq}: {v}");
            }
        }
    }
}

#[test]
fn decodes_four_uplinks_with_offset() {
    // 500 ksps (1024 samples a symbol), SNR 10 dB in 488 Hz, 1.2 kHz carrier offset, 10 ppm clock error
    let mut c = GenConfig::new(500e3);
    c.snr_db = 10.0;
    c.cfo_hz = 1200.0;
    c.ppm = 10.0;
    let d = run(c.clone(), span(&c, 4), 4096);
    let a = devaddrs(&d);
    assert_eq!(a, ["26010100", "26010101", "26010102", "26010103"], "{d:?}");
    assert!(d[0].summary.starts_with("EU868 DR8"), "{}", d[0].summary);
}

#[test]
fn decodes_at_2msps_and_coding_rate_2_3() {
    let mut c = GenConfig::new(2e6);
    c.snr_db = 12.0;
    c.cr = 1;
    c.cfo_hz = -3000.0;
    let d = run(c.clone(), span(&c, 2), 4096);
    assert_eq!(devaddrs(&d), ["26010100", "26010101"], "{d:?}");
    assert!(d[0].summary.starts_with("EU868 DR9"));
}

#[test]
fn weak_signal() {
    // 6 dB in 488 Hz (about 3 dB less fails often): every packet decodes
    for seed in [5u64, 6] {
        let mut c = GenConfig::new(500e3);
        c.snr_db = 6.0;
        c.cfo_hz = 500.0;
        c.seed = seed;
        let d = run(c.clone(), span(&c, 4), 4096);
        assert_eq!(devaddrs(&d).len(), 4, "seed {seed}: {d:?}");
    }
}

#[test]
fn block_sizes_give_same_decodes() {
    let mut c = GenConfig::new(500e3);
    c.snr_db = 15.0;
    let secs = span(&c, 1);
    let r: Vec<Vec<String>> = [1usize, 37, 4096]
        .iter()
        .map(|&b| {
            run(c.clone(), secs, b)
                .iter()
                .map(|d| format!("{} {:?}", d.summary, d.fields))
                .collect()
        })
        .collect();
    assert_eq!(r[0].len(), 1);
    assert_eq!(r[0], r[1]);
    assert_eq!(r[0], r[2]);
}

#[test]
fn garbage_does_not_panic() {
    let mut rx = LrfhssReceiver::new(ID, 2e6);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut rng = Rng::new(3);
    let mut v: Vec<Complex32> = (0..400_000).map(|_| rng.noise(1.0)).collect();
    for i in (0..v.len()).step_by(1001) {
        v[i] = Complex32::new(f32::NAN, f32::INFINITY);
    }
    for i in 100_000..150_000 {
        v[i] = Complex32::new(1e30, -1e30);
    }
    rx.process(&v, &mut out);
    assert!(out.decodes.is_empty());
    let _ = rx.status();
    let mut odd = LrfhssReceiver::new(ID, 1.5e6);
    odd.process(&v, &mut out);
    assert!(!odd.status().text.is_empty());
    assert!(rx.set_param("ocw", "137").is_ok());
    assert!(rx.set_param("ocw", "x").is_err());
}
