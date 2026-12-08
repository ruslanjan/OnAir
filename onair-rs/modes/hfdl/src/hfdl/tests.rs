// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HFDL tests: bit layers round trip, PDU builders through the parser, then generated bursts through the receiver with
//! carrier offsets, clock errors, fading paths and noise. Simulated signals only.

use super::layers::*;
use super::signal::*;
use super::*;
use crate::util::{Noise, chunks};

fn run_rx(rx: &mut HfdlRx, x: &[Complex32], block: usize) -> Vec<Decode> {
    let mut out = RxOutput::default();
    let mut dec = Vec::new();
    chunks(x, block, |c| {
        out.clear();
        rx.process(c, &mut out);
        dec.append(&mut out.decodes);
    });
    let z = vec![Complex32::default(); (IN_RATE * 0.5) as usize];
    out.clear();
    rx.process(&z, &mut out);
    dec.append(&mut out.decodes);
    dec
}

const CH: (f64, u8) = (8.927e6, 1);

/// One burst on 8927 kHz at `t`, into a capture centred on 8.9 MHz.
fn one(m1: usize, pdu: &[u8], cfo: f64, ppm: f64, paths: &[Path], snr_es_n0: Option<f64>, seed: u64) -> Vec<Complex32> {
    let b = TxBurst { t: 0.2, chan: 0, m1, pdu: pdu.to_vec(), level_db: 0.0, car_off_hz: 0.0 };
    let secs = 0.4 + burst_seconds(m1) + 0.3;
    let mut x = render_bursts(&[b], &[CH], IN_RATE, 8.9e6, secs, cfo, ppm, paths);
    if let Some(s) = snr_es_n0 {
        // Es/N0 of the 0.1 amplitude burst: noise power in the symbol band
        Noise::new(seed).add(&mut x, 0.01 / 10f64.powf(s / 10.0) * (IN_RATE / BAUD));
    }
    x
}

fn rx1() -> HfdlRx {
    let mut rx = HfdlRx::new(IN_RATE);
    rx.set_channels(&[CH.0]);
    rx
}

#[test]
fn psk_maps() {
    for bps in 1..=3 {
        for v in 0..(1 << bps) {
            assert_eq!(decide(bps, psk(bps, v)), v);
            let mut s = [0f32; 3];
            soft_bits(bps, psk(bps, v), 1.0, &mut s);
            for b in 0..bps {
                assert_eq!(s[b] < 0.0, (v >> b) & 1 != 0);
            }
        }
    }
    // QPSK on the axes
    assert!((psk(2, 0) - Complex32::new(1.0, 0.0)).norm() < 1e-6);
}

#[test]
fn bit_layers_round_trip() {
    let mut r = Noise::new(3);
    for m1 in 0..8 {
        let n = phy::payload_octets(m1 as i32) as usize;
        let pdu: Vec<u8> = (0..n).map(|_| r.next_u64() as u8).collect();
        let s = burst_symbols(m1, &pdu);
        assert_eq!(s.len(), PREKEY + phy::burst_syms(m1 as i32) as usize);
        let rt = phy::rate(m1 as i32);
        let bps = rt.bits_per_sym as usize;
        let scr = scrambler(rt.blocks as usize * DATA_LEN);
        let mut soft = vec![0f32; phy::coded_bits(m1 as i32) as usize];
        let mut di = 0;
        for b in 0..rt.blocks as usize {
            for q in 0..DATA_LEN {
                let y = s[PREKEY + PRE_LEN + b * BLOCK_LEN + q] * scr[di] as f32;
                soft_bits(bps, y, 1.0, &mut soft[di * bps..di * bps + bps]);
                di += 1;
            }
        }
        assert_eq!(decode_soft(m1, &soft), pdu, "m1 {m1}");
    }
}

#[test]
fn pdus_parse() {
    let sq = Squitter { gs_id: 7, utc: true, frame_index: 1234, mask: 0x3F, systable: 50, other: [GsMask { id: 1, utc: true, mask: 3 }, GsMask { id: 3, utc: false, mask: 1 }] };
    let m = parse_pdu(&spdu(&sq));
    assert_eq!(m.len(), 1);
    assert!(m[0].squitter && m[0].gs_id == 7 && m[0].frame_index == 1234);
    assert_eq!(m[0].active_khz, [11384, 10081, 8942, 8843, 6532, 5547]);
    assert!(m[0].summary.starts_with("Squitter Shannon"), "{}", m[0].summary);
    let m = parse_pdu(&mpdu_up(1, 0, &[logon_confirm(0xA1B2C3, 12)]));
    assert_eq!((m[0].kind.as_str(), m[0].icao, m[0].ac_id), ("Logon confirm", 0xA1B2C3, 12));
    let m = parse_pdu(&mpdu_down(1, 12, &[unnumbered(&perf_data("UA0901", 45.5, -30.25, 40000, 1, 0))]));
    let (la, lo) = m[0].pos.unwrap();
    assert!((la - 45.5).abs() < 1e-3 && (lo + 30.25).abs() < 1e-3);
    assert_eq!(m[0].flight, "UA0901");
    let m = parse_pdu(&mpdu_down(1, 12, &[unnumbered(&acars_hfnpdu("N123UA", "5Z", b'3', "M02AUA0901/B6 POSN45300W030150,,120000,350"))]));
    let a = m[0].acars.as_ref().unwrap();
    assert!(a.crc_ok);
    assert_eq!((a.reg.as_str(), a.label.as_str(), a.flight.as_str()), ("N123UA", "5Z", "UA0901"));
    assert_eq!(m[0].reg, "N123UA");
    let (la, lo) = m[0].pos.unwrap();
    assert!((la - 45.5).abs() < 1e-9 && (lo + 30.25).abs() < 1e-9, "{la} {lo}");
    assert_eq!(m[0].alt_ft, Some(35000));
    // a broken check sequence
    let mut p = spdu(&sq);
    p[10] ^= 1;
    assert!(parse_pdu(&p).is_empty());
}

#[test]
fn text_positions() {
    let p = acars::text_position("16", "N 45.123,W 30.5,35000").unwrap();
    assert!((p.lat - 45.123).abs() < 1e-9 && (p.lon + 30.5).abs() < 1e-9 && p.alt_ft == Some(35000));
    let p = acars::text_position("20", "POSN45123W030500,ABC,123456,350").unwrap();
    assert!((p.lat - 45.123).abs() < 1e-9 && p.sec_of_day == Some(12 * 3600 + 34 * 60 + 56));
    assert!(acars::text_position("H1", "NO POSITION HERE").is_none());
}

fn squitter_pdu() -> Vec<u8> {
    spdu(&Squitter { gs_id: 1, utc: true, frame_index: 99, mask: 0xFF, systable: 50, other: [GsMask::default(); 2] })
}

#[test]
fn every_rate_decodes() {
    let pdu = mpdu_down(1, 12, &[unnumbered(&perf_data("UA0901", 45.5, -30.25, 40000, 1, 0))]);
    for m1 in 0..8 {
        let p = if m1 == 1 { squitter_pdu() } else { pdu.clone() };
        let x = one(m1, &p, 0.0, 0.0, &[], Some(30.0), m1 as u64);
        let mut rx = rx1();
        let d = run_rx(&mut rx, &x, 65536);
        assert_eq!(d.len(), 1, "m1 {m1}");
        assert_eq!(rx.good(), 1);
        if m1 != 1 {
            assert!(d[0].position.is_some());
        }
    }
}
