// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::rx::AuracastReceiver;
use super::*;
use rusty_air_sdr_core::{Decode, Receiver, RxOutput};

fn run(g: &mut GfskGen, rx: &mut AuracastReceiver, sec: f64, block: usize) -> Vec<Decode> {
    let mut x = vec![Complex32::default(); (sec * g.config().rate) as usize];
    g.generate(&mut x);
    let mut out = RxOutput::default();
    for c in x.chunks(block) {
        rx.process(c, &mut out);
    }
    out.decodes
}

fn field<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|f| f.0 == k)
        .map_or("", |f| f.1.as_str())
}

fn count(ds: &[Decode], typ: &str, addr: &str) -> usize {
    ds.iter()
        .filter(|d| field(d, "type") == typ && field(d, "address") == addr)
        .count()
}

fn second() -> Broadcaster {
    Broadcaster {
        adv_a: [0x21, 0x43, 0x65, 0x87, 0xA9, 0xCB],
        sid: 1,
        broadcast_id: 0x123456,
        features: 0x03,
        name: "Lounge TV".into(),
        sync_aa: 0x6B8A_43D1,
        sync_crc_init: 0x00_A5C3,
        adv_channel: 15,
        sync_channel: 20,
        big_info: (0..BIGINFO_ENCRYPTED).map(|i| i as u8).collect(),
        ..Default::default()
    }
}

const A1: &str = "C6:55:44:33:22:11";
const A2: &str = "CB:A9:87:65:43:21";

#[test]
fn channels_in_window() {
    let rx = AuracastReceiver::new();
    let mhz: Vec<f64> = rx
        .channels()
        .iter()
        .map(|&c| crate::ble::proto::channel_mhz(c))
        .collect();
    assert_eq!(mhz, vec![2434., 2436., 2438., 2440., 2442., 2444., 2446.]);
    assert!(
        AuracastReceiver::with_rate(6e6, CENTER)
            .channels()
            .is_empty()
    );
}

/// Two broadcasters (one encrypted, with a 57-octet BIGInfo) at 30 dB, 0.2 s: every packet, the table filled in.
#[test]
fn scene() {
    let mut g = capture(
        &[Broadcaster::default(), second()],
        RATE,
        CENTER,
        30.,
        0.,
        0.,
        3,
    );
    let mut rx = AuracastReceiver::new();
    let ds = run(&mut g, &mut rx, 0.2, 4096);
    // each broadcaster sends every 40 ms here (two in turn): 5 announcements, the first periodic packet follows the first announcement
    for a in [A1, A2] {
        assert!(
            count(&ds, "announcement", a) >= 4,
            "{a}: {}",
            count(&ds, "announcement", a)
        );
        assert!(count(&ds, "periodic", a) >= 4, "{a}");
    }
    let t = &rx.table;
    assert_eq!(t.len(), 2);
    let b = &t[0];
    assert_eq!(
        (b.name.as_str(), b.broadcast_id, b.sid),
        ("RustyAirSDR Auracast", Some(0x0A1B2C), 3)
    );
    assert!(b.public && !b.encrypted && b.high_quality && b.standard_quality);
    assert_eq!(b.base.as_ref().unwrap(), &default_base());
    assert_eq!(
        (b.program.as_str(), b.language.as_str()),
        ("Gate 12 announcements", "eng")
    );
    assert_eq!(b.channel, 16);
    assert!(b.big_info.is_some() && !b.big_encrypted);
    let b = &t[1];
    assert!(
        b.encrypted
            && b.big_encrypted
            && b.standard_quality
            && b.name == "Lounge TV"
            && b.channel == 15
    );
    assert!(b.audio_status().contains("encrypted"));
    let d = ds.iter().find(|d| field(d, "type") == "periodic").unwrap();
    assert!(
        d.summary.contains("LC3 48 kHz 10 ms 100 octets, 2 BIS"),
        "{}",
        d.summary
    );
    assert_eq!(rx.status().decodes as usize, ds.len());
}

/// Fraction of the packets sent that were decoded, over 0.4 s (20 of each).
fn rate_at_r(snr: f64, cfo: f64, ppm: f64, center: f64, seed: u32, rate: f64) -> (f64, f64) {
    let mut g = capture(&[Broadcaster::default()], rate, center, snr, cfo, ppm, seed);
    let mut rx = AuracastReceiver::with_rate(rate, center);
    let ds = run(&mut g, &mut rx, 0.4, 4096);
    for d in &ds {
        assert_eq!(field(d, "address"), A1, "wrong decode {}", d.summary);
    }
    (
        count(&ds, "announcement", A1) as f64 / 20.,
        count(&ds, "periodic", A1) as f64 / 20.,
    )
}

/// 20 announcements and 20 periodic packets; the periodic train may lose a little more (longer packets).
#[test]
fn snr_and_offsets() {
    for (snr, cfo, ppm, center, rate, min) in [
        (30., 150e3, 30., CENTER, RATE, 1.),
        (30., -150e3, -50., CENTER, RATE, 1.),
        (12., 0., 0., CENTER, RATE, 0.85),
        (12., 100e3, 20., 2436e6, RATE, 0.8),
        (12., -150e3, -50., 2444e6, RATE, 0.8),
        (14., 50e3, 10., CENTER, 8e6, 0.85),
    ] {
        let (a, p) = rate_at_r(snr, cfo, ppm, center, 7, rate);
        assert!(
            a >= min && p >= min - 0.05,
            "{snr} dB {cfo} Hz {ppm} ppm at {center} {rate}: {a} {p}"
        );
    }
}

#[test]
fn block_sizes() {
    let mut want = Vec::new();
    for block in [4096, 37, 1] {
        let mut g = capture(&[Broadcaster::default()], RATE, CENTER, 20., 30e3, 10., 5);
        let mut rx = AuracastReceiver::new();
        let ds: Vec<String> = run(&mut g, &mut rx, 0.05, block)
            .into_iter()
            .map(|d| d.summary)
            .collect();
        assert!(ds.len() >= 4, "{ds:?}");
        if want.is_empty() {
            want = ds;
        } else {
            assert_eq!(ds, want, "block {block}");
        }
    }
}

#[test]
fn bad_input() {
    let mut rx = AuracastReceiver::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut n = crate::util::Noise::new(9);
    let mut x = vec![Complex32::default(); 1_600_000];
    n.add(&mut x, 0.1);
    rx.process(&x, &mut out);
    x.fill(Complex32::new(f32::NAN, f32::INFINITY));
    rx.process(&x, &mut out);
    x.fill(Complex32::new(1e38, -1e38));
    rx.process(&x, &mut out);
    x.fill(Complex32::default());
    rx.process(&x, &mut out);
    assert!(out.decodes.is_empty());
    rx.set_tuning(f64::NAN, 0.);
    rx.set_tuning(2402e6, 1e6);
    rx.reset();
    // still works after that
    let b = Broadcaster {
        adv_channel: 0,
        sync_channel: 2,
        ..Default::default()
    };
    let mut g = capture(&[b], RATE, 2403e6, 25., 0., 0., 2);
    let _ = run(&mut g, &mut rx, 0.06, 4096);
    assert_eq!(rx.table.len(), 1);
}

/// The access address of a packet after silence with noise (the running slicing level still holds noise for the early bits).
#[test]
fn access_address_after_noise() {
    use crate::ble::demod::Demod;
    let b = Broadcaster::default();
    for (snr, cfo) in [
        (99., 150e3),
        (40., 150e3),
        (40., 0.),
        (40., -150e3),
        (25., 150e3),
    ] {
        let mut tot = 0;
        for seed in 1..6 {
            let pk = vec![GenPacket {
                gap_sec: 0.003,
                amp_scale: 1.,
                cfo_hz: 0.,
                off_hz: 0.,
                bits: crate::ble::proto::packet_bits_aa(
                    &b.aux_adv(),
                    16,
                    crate::ble::proto::ADV_ACCESS,
                    crate::ble::proto::ADV_CRC_INIT,
                ),
            }];
            let mut g = GfskGen::new(GfskConfig {
                rate: 4e6,
                snr_db: snr,
                cfo_hz: cfo,
                clock_ppm: 0.,
                amp: 0.3,
                lead_sec: 0.002,
                looped: true,
                seed,
                pkts: pk,
            });
            let mut x = vec![Complex32::default(); 400_000];
            g.generate(&mut x);
            let mut d = Demod::new(&[crate::ble::proto::ADV_ACCESS]);
            let mut out = Vec::new();
            d.process(&x, &mut |_| None, &mut out);
            tot += d.aa_hits;
        }
        assert!(
            tot >= 5 * 28 - 2,
            "{snr} dB {cfo} Hz: {tot} hits of {}",
            5 * 28
        );
    }
}
