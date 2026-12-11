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
fn one(
    m1: usize,
    pdu: &[u8],
    cfo: f64,
    ppm: f64,
    paths: &[Path],
    snr_es_n0: Option<f64>,
    seed: u64,
) -> Vec<Complex32> {
    let b = TxBurst {
        t: 0.2,
        chan: 0,
        m1,
        pdu: pdu.to_vec(),
        level_db: 0.0,
        car_off_hz: 0.0,
    };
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
    let sq = Squitter {
        gs_id: 7,
        utc: true,
        frame_index: 1234,
        mask: 0x3F,
        systable: 50,
        other: [
            GsMask {
                id: 1,
                utc: true,
                mask: 3,
            },
            GsMask {
                id: 3,
                utc: false,
                mask: 1,
            },
        ],
    };
    let m = parse_pdu(&spdu(&sq));
    assert_eq!(m.len(), 1);
    assert!(m[0].squitter && m[0].gs_id == 7 && m[0].frame_index == 1234);
    assert_eq!(m[0].active_khz, [11384, 10081, 8942, 8843, 6532, 5547]);
    assert!(
        m[0].summary.starts_with("Squitter Shannon"),
        "{}",
        m[0].summary
    );
    let m = parse_pdu(&mpdu_up(1, 0, &[logon_confirm(0xA1B2C3, 12)]));
    assert_eq!(
        (m[0].kind.as_str(), m[0].icao, m[0].ac_id),
        ("Logon confirm", 0xA1B2C3, 12)
    );
    let m = parse_pdu(&mpdu_down(
        1,
        12,
        &[unnumbered(&perf_data("UA0901", 45.5, -30.25, 40000, 1, 0))],
    ));
    let (la, lo) = m[0].pos.unwrap();
    assert!((la - 45.5).abs() < 1e-3 && (lo + 30.25).abs() < 1e-3);
    assert_eq!(m[0].flight, "UA0901");
    let m = parse_pdu(&mpdu_down(
        1,
        12,
        &[unnumbered(&acars_hfnpdu(
            "N123UA",
            "5Z",
            b'3',
            "M02AUA0901/B6 POSN45300W030150,,120000,350",
        ))],
    ));
    let a = m[0].acars.as_ref().unwrap();
    assert!(a.crc_ok);
    assert_eq!(
        (a.reg.as_str(), a.label.as_str(), a.flight.as_str()),
        ("N123UA", "5Z", "UA0901")
    );
    assert_eq!(m[0].reg, "N123UA");
    let (la, lo) = m[0].pos.unwrap();
    assert!(
        (la - 45.5).abs() < 1e-9 && (lo + 30.25).abs() < 1e-9,
        "{la} {lo}"
    );
    assert_eq!(m[0].alt_ft, Some(35000));
    // a broken check sequence
    let mut p = spdu(&sq);
    p[10] ^= 1;
    assert!(parse_pdu(&p).is_empty());
}

#[test]
fn text_positions() {
    let p = acars::text_position("16", "N 45.123,W 30.5,35000").unwrap();
    assert!(
        (p.lat - 45.123).abs() < 1e-9 && (p.lon + 30.5).abs() < 1e-9 && p.alt_ft == Some(35000)
    );
    let p = acars::text_position("20", "POSN45123W030500,ABC,123456,350").unwrap();
    assert!((p.lat - 45.123).abs() < 1e-9 && p.sec_of_day == Some(12 * 3600 + 34 * 60 + 56));
    assert!(acars::text_position("H1", "NO POSITION HERE").is_none());
}

fn squitter_pdu() -> Vec<u8> {
    spdu(&Squitter {
        gs_id: 1,
        utc: true,
        frame_index: 99,
        mask: 0xFF,
        systable: 50,
        other: [GsMask::default(); 2],
    })
}

#[test]
fn every_rate_decodes() {
    let pdu = mpdu_down(
        1,
        12,
        &[unnumbered(&perf_data("UA0901", 45.5, -30.25, 40000, 1, 0))],
    );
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

fn acars_pdu(m1: usize) -> Vec<u8> {
    let text = if phy::payload_octets(m1 as i32) > 120 {
        "M01AUA0901POSN51300W030150,,120000,350 REQ WX FL350"
    } else {
        "M01AUA0901POSN51300W030150"
    };
    mpdu_down(
        1,
        12,
        &[unnumbered(&acars_hfnpdu("N123UA", "H1", b'2', text))],
    )
}

/// Decoded ACARS messages (good check sequence) and their carrier offset.
fn acars_ok(m1: usize, snr: f64, cfo: f64, ppm: f64, paths: &[Path], seed: u64) -> (usize, f64) {
    let x = one(m1, &acars_pdu(m1), cfo, ppm, paths, Some(snr), seed);
    let mut rx = rx1();
    run_rx(&mut rx, &x, 65536);
    let ok: Vec<&Message> = rx
        .messages()
        .iter()
        .filter(|m| m.acars.as_ref().is_some_and(|a| a.crc_ok))
        .collect();
    (ok.len(), ok.first().map(|m| m.cfo_hz).unwrap_or(f64::NAN))
}

#[test]
fn offsets_and_clock() {
    for m1 in 0..8 {
        for (cfo, ppm) in [
            (200.0, 0.0),
            (-200.0, 0.0),
            (150.0, 100.0),
            (-150.0, -100.0),
        ] {
            let (n, got) = acars_ok(m1, 25.0, cfo, ppm, &[], m1 as u64 + 7);
            assert_eq!(n, 1, "m1 {m1} cfo {cfo} ppm {ppm}");
            assert!((got - cfo).abs() < 3.0, "m1 {m1}: cfo {got} sent {cfo}");
        }
    }
    let (n, _) = acars_ok(2, 25.0, 0.0, 0.0, &[], 3);
    assert_eq!(n, 1);
    let m = parse_pdu(&acars_pdu(2));
    let (la, _) = m[0].pos.unwrap();
    assert!((la - 51.5).abs() < 0.01);
}

#[test]
fn noise_thresholds() {
    // Es/N0 of the burst: the C++ thresholds
    for (m1, snr, cfo) in [
        (1, 7.0, 20.0),
        (0, 4.0, -20.0),
        (2, 11.0, 40.0),
        (3, 16.0, -40.0),
        (1, 10.0, 180.0),
        (4, 10.0, -180.0),
        (2, 13.0, 120.0),
        (7, 15.0, -120.0),
    ] {
        assert_eq!(
            acars_ok(m1, snr, cfo, 0.0, &[], 1).0,
            1,
            "m1 {m1} at {snr} dB"
        );
    }
    // weak: the fallbacks (tracker, known symbols) below what the equaliser holds
    for (m1, snr, need) in [(1, 4.0, 6), (0, 2.0, 6), (1, 0.0, 2)] {
        let ok: usize = (0..6)
            .map(|i| acars_ok(m1, snr, 40.0 * (i % 3) as f64 - 40.0, 0.0, &[], 10 + i).0)
            .sum();
        assert!(ok >= need, "m1 {m1} at {snr} dB: {ok} of 6");
    }
}

#[test]
fn hf_paths() {
    let two = [
        Path {
            delay_sec: 0.0,
            ..Default::default()
        },
        Path {
            delay_sec: 0.001,
            gain_db: -3.0,
            ..Default::default()
        },
    ];
    assert_eq!(acars_ok(3, 20.0, 70.0, 0.0, &two, 1).0, 1, "static 1 ms");
    let two = [
        Path::default(),
        Path {
            delay_sec: 0.0025,
            gain_db: -1.0,
            ..Default::default()
        },
    ];
    assert_eq!(acars_ok(2, 20.0, -70.0, 0.0, &two, 2).0, 1, "static 2.5 ms");
    // CCIR good: 0.5 ms, 0.1 Hz
    let good = [
        Path {
            spread_hz: 0.1,
            ..Default::default()
        },
        Path {
            delay_sec: 0.0005,
            spread_hz: 0.1,
            ..Default::default()
        },
    ];
    for m1 in [0, 1, 2, 3] {
        let ok: usize = (0..4)
            .map(|i| acars_ok(m1, 25.0, 60.0, 0.0, &good, 100 + i * 17 + m1 as u64).0)
            .sum();
        assert!(ok >= 3, "CCIR good m1 {m1}: {ok} of 4");
    }
}

#[test]
fn noise_alone_gives_nothing() {
    let mut x = vec![Complex32::default(); (IN_RATE * 20.0) as usize];
    Noise::new(5).add(&mut x, 0.01 / 10.0 * (IN_RATE / BAUD));
    let mut rx = HfdlRx::new(IN_RATE);
    let d = run_rx(&mut rx, &x, 65536);
    assert!(d.is_empty(), "{} messages", d.len());
    assert!(rx.channel_dials().len() >= 10);
}

#[test]
fn traffic_on_three_channels() {
    let chans = [(8.927e6, 1u8), (8.942e6, 7), (8.977e6, 3)];
    let (mut x, sent) = traffic_scene(&chans, 4, 2, IN_RATE, 8.9e6, 70.0);
    Noise::new(9).add(&mut x, 0.01 / 10f64.powf(2.5) * (IN_RATE / BAUD));
    let mut rx = HfdlRx::new(IN_RATE);
    let d = run_rx(&mut rx, &x, 48_000);
    let whole = sent
        .iter()
        .filter(|b| b.t + burst_seconds(b.m1) < 70.0)
        .count() as u64;
    assert_eq!(
        rx.good(),
        whole,
        "{} of {whole} bursts, {} bad",
        rx.good(),
        rx.bad()
    );
    assert_eq!(rx.bad(), 0);
    let sf = &rx.stations()[&1];
    assert_eq!(sf.name, "San Francisco");
    assert!(sf.squitters >= 2 && sf.utc_sync);
    assert!(
        rx.aircraft()
            .iter()
            .filter(|a| a.logged_on && a.icao != 0)
            .count()
            >= 3
    );
    assert!(
        rx.aircraft()
            .iter()
            .any(|a| a.pos.is_some() && !a.flight.is_empty())
    );
    assert!(
        rx.messages()
            .iter()
            .any(|m| m.acars.as_ref().is_some_and(|a| a.crc_ok))
    );
    assert!(d.iter().filter(|d| d.position.is_some()).count() >= 6);
    let rates: std::collections::BTreeSet<i32> = rx.messages().iter().map(|m| m.bps).collect();
    assert!(rates.len() >= 4, "{rates:?}");
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let b = [
        TxBurst {
            t: 0.2,
            chan: 0,
            m1: 1,
            pdu: squitter_pdu(),
            level_db: 0.0,
            car_off_hz: 0.0,
        },
        TxBurst {
            t: 2.7,
            chan: 0,
            m1: 2,
            pdu: acars_pdu(2),
            level_db: -3.0,
            car_off_hz: 0.0,
        },
    ];
    let mut x = render_bursts(&b, &[CH], IN_RATE, 8.9e6, 5.2, 30.0, 0.0, &[]);
    Noise::new(4).add(&mut x, 0.01 / 10f64.powf(2.0) * (IN_RATE / BAUD));
    let mut first: Option<Vec<String>> = None;
    for bs in [1, 37, 4096] {
        let mut rx = rx1();
        let d: Vec<String> = run_rx(&mut rx, &x, bs)
            .iter()
            .map(|d| d.summary.clone())
            .collect();
        assert_eq!(d.len(), 2, "block {bs}");
        if let Some(f) = &first {
            assert_eq!(f, &d, "block {bs}");
        }
        first = Some(d);
    }
}

#[test]
fn generator_decodes() {
    use rusty_air_sdr_core::Generator;
    let mut g = HfdlGen::new(IN_RATE, 8.9e6);
    let mut rx = HfdlRx::new(IN_RATE);
    let mut buf = vec![Complex32::default(); 23_040];
    let mut out = RxOutput::default();
    let mut n = 0;
    for _ in 0..(12.0 * IN_RATE / 23_040.0) as usize {
        g.generate(&mut buf);
        out.clear();
        rx.process(&buf, &mut out);
        n += out.decodes.len();
    }
    assert!(n >= 5, "{n} decodes");
    assert!(rx.status().locked);
}

#[test]
fn junk_pdus_do_not_panic() {
    let mut r = Noise::new(8);
    for n in [0usize, 1, 3, 4, 10, 66, 100, 300] {
        for _ in 0..200 {
            let mut p: Vec<u8> = (0..n).map(|_| r.next_u64() as u8).collect();
            let _ = parse_pdu(&p);
            if n > 8 {
                // a valid header with junk LPDUs
                p[0] = 0x03 | (1 << 2);
                let f = phy::fcs(&p[..7]);
                p[7] = f as u8;
                p[8] = (f >> 8) as u8;
                let _ = parse_pdu(&p);
            }
            let _ = acars::read(&p);
            let _ = acars::text_position("16", &String::from_utf8_lossy(&p));
        }
    }
}
