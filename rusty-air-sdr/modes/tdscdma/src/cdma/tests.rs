// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::phy::*;
use super::rx::CdmaReceiver;
use super::testsig::{CdmaGen, test_cells};
use crate::util::Rng;
use crate::util::testing::{Run, feed, field, garbage, generate};
use rusty_air_sdr_core::Receiver;

/// One scan: the 0.98 s block.
const SPAN: usize = (FS * 1.0) as usize;

fn run(cfo: f64, snr: f64, ppm: f64, blocks: &[usize]) -> Run {
    let mut g = CdmaGen::new(&test_cells(), cfo, snr, ppm, 5);
    let x = generate(&mut g, SPAN);
    let mut rx = CdmaReceiver::new();
    rx.set_tuning(878.49e6, 0.0);
    feed(&mut rx, &x, blocks)
}

fn pns(r: &Run) -> Vec<String> {
    let mut v: Vec<String> = r
        .decodes
        .iter()
        .filter_map(|d| field(d, "pilot_pn").map(String::from))
        .collect();
    v.sort();
    v
}

#[test]
fn pn_sequences() {
    for s in [pn_i(), pn_q()] {
        assert_eq!(s.len(), PN_LEN);
        assert_eq!(s.iter().filter(|&&b| b == 1).count(), 16384);
        assert_eq!(s[0], 1);
        assert!(s[PN_LEN - 15..].iter().all(|&b| b == 0));
    }
}

#[test]
fn coding_chain() {
    let m = SyncMsg {
        sid: 4139,
        nid: 65535,
        pilot_pn: 511,
        ltm_off: -16,
        daylt: true,
        prat: 1,
        sys_time: (1 << 36) - 1,
        ..SyncMsg::default()
    };
    let pdu = encode_sync_pdu(&m);
    assert_eq!(pdu.len() % 8, 2);
    assert_eq!(parse_sync_pdu(&pdu), Some(m.clone()));
    let cap = encapsulate(&pdu);
    // capsule in frames of 31 bits after a SOM bit, through the reassembler
    let mut ra = SyncReassembler::default();
    let mut pdus = Vec::new();
    for (q, chunk) in cap.chunks(31).enumerate() {
        let mut f = vec![u8::from(q == 0)];
        f.extend_from_slice(chunk);
        f.resize(32, 0);
        ra.frame(&f, &mut pdus);
    }
    assert_eq!(pdus.len(), 1);
    assert_eq!(parse_sync_pdu(&pdus[0]), Some(m));
    // the interleaver is a permutation
    let mut seen = [false; 128];
    for i in 0..128 {
        seen[interleave_addr(i, 7, 1)] = true;
    }
    assert!(seen.iter().all(|&s| s));
    // the code and the Viterbi decoder, with noise
    let mut rng = Rng::new(3);
    let info: Vec<u8> = (0..400).map(|_| (rng.next_u32() & 1) as u8).collect();
    let mut enc = ConvEnc::default();
    let mut code = Vec::new();
    for &b in &info {
        enc.push(b, &mut code);
    }
    let llr: Vec<f32> = code
        .iter()
        .map(|&c| (if c != 0 { -1.0 } else { 1.0 }) + rng.gauss() as f32 * 0.6)
        .collect();
    let dec = viterbi_k9(&llr);
    assert_eq!(&dec[..390], &info[..390]);
    assert_eq!(sys_time_text(0, 0, 0, false), "1980-01-06 00:00:00.00 UTC");
    assert_eq!(sys_time_text(25, 0, -2, true), "1980-01-05 23:00:02.00");
    assert_eq!(channel_hz(0, 283).map(|v| v.round()), Some(878_490_000.0));
}

#[test]
fn finds_base_stations() {
    let r = run(0.0, 10.0, 0.0, &[8192]);
    assert_eq!(pns(&r), ["12", "168"], "{:?}", r.summaries());
    let d = r
        .decodes
        .iter()
        .find(|d| field(d, "pilot_pn") == Some("168"))
        .unwrap();
    assert_eq!(field(d, "sid"), Some("4139"));
    assert_eq!(field(d, "nid"), Some("1"));
    assert_eq!(field(d, "leap_seconds"), Some("18"));
    assert_eq!(field(d, "cdma_freq"), Some("283 (878.490 MHz)"));
    assert!(
        field(d, "system_time").unwrap().starts_with("2026-"),
        "{:?}",
        field(d, "system_time")
    );
    let t = r.table("cdma2000_cells").unwrap();
    assert_eq!(t.rows[0][0], "168");
    assert!(t.title.contains("band class 0"));
}

#[test]
fn offsets_and_noise() {
    let r = run(2200.0, 0.0, 0.0, &[8192]);
    assert_eq!(pns(&r), ["12", "168"], "+2.2 kHz 0 dB: {:?}", r.summaries());
    let d = r
        .decodes
        .iter()
        .find(|d| field(d, "pilot_pn") == Some("168"))
        .unwrap();
    let cfo: f64 = field(d, "cfo_hz").unwrap().parse().unwrap();
    assert!((cfo - 2200.0).abs() < 20.0, "{cfo}");
    let r = run(-3700.0, 3.0, 3.0, &[8192]);
    assert_eq!(
        pns(&r),
        ["12", "168"],
        "-3.7 kHz 3 ppm: {:?}",
        r.summaries()
    );
}

#[test]
fn low_snr() {
    // -12 dB over the whole band: the stronger base station identified, the weaker one's pilot at its relative offset
    let r = run(1000.0, -12.0, 0.0, &[8192]);
    assert_eq!(pns(&r), ["168"], "{:?}", r.summaries());
    assert!(
        r.decodes
            .iter()
            .any(|d| field(d, "rel_offset") == Some("356")),
        "{:?}",
        r.summaries()
    );
}

#[test]
fn block_sizes_agree() {
    let a = run(400.0, 6.0, 0.0, &[1]).summaries();
    let b = run(400.0, 6.0, 0.0, &[37]).summaries();
    let c = run(400.0, 6.0, 0.0, &[4096]).summaries();
    assert_eq!(a.len(), 2);
    assert_eq!(a, b);
    assert_eq!(a, c);
}

#[test]
fn garbage_does_not_panic() {
    garbage(&mut CdmaReceiver::new(), SPAN);
}

/// cargo test --release -- --ignored --nocapture cdma_snr_sweep
#[test]
#[ignore]
fn cdma_snr_sweep() {
    for snr in [-18.0, -15.0, -13.0, -11.0] {
        let r = run(1000.0, snr, 0.0, &[8192]);
        println!("{snr} dB: {:?}", r.summaries());
    }
}
