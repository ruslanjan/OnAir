// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ESP-NOW: the scene and every payload size through the receiver at stated SNRs with carrier and clock offsets, block sizes and bad input
//! (after tests/espnow/test_espnow_rx.cpp).

use super::proto::{Build, make_frame, parse};
use super::rx::EspnowReceiver;
use super::test_schedule;
use crate::wifi::signal::*;
use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};

fn run(
    frames: Vec<GenFrame>,
    snr: f64,
    cfo: f64,
    ppm: f64,
    secs: f64,
    blk: usize,
    seed: u32,
) -> (EspnowReceiver, RxOutput) {
    let mut g = WifiGen::new(GenConfig {
        snr_db: snr,
        cfo_hz: cfo,
        clock_ppm: ppm,
        seed,
        frames,
        ..Default::default()
    });
    let mut r = EspnowReceiver::new();
    r.set_tuning(2412e6, 0.);
    let mut buf = vec![Complex32::new(0., 0.); (secs * 20e6) as usize];
    g.generate(&mut buf);
    let mut out = RxOutput::default();
    for c in buf.chunks(blk) {
        r.process(c, &mut out);
    }
    (r, out)
}

fn dev<'a>(r: &'a EspnowReceiver, mac: &str) -> Option<&'a super::rx::Device> {
    r.devices.iter().find(|d| d.mac == mac)
}

#[test]
fn scene_25_db() {
    let (r, out) = run(test_schedule(false), 25., 0., 0., 0.15, 65536, 1);
    assert_eq!(
        r.devices.len(),
        5,
        "{:?}",
        r.devices.iter().map(|d| &d.mac).collect::<Vec<_>>()
    );
    let s = dev(&r, "24:6F:28:11:22:33").unwrap();
    assert!(s.espressif && s.vendor == "Espressif" && s.broadcasts >= 5);
    let b = dev(&r, "84:CC:A8:44:55:66").unwrap();
    assert!(
        b.last_to == "24:6F:28:11:22:33"
            && b.last_payload.len() == 12
            && b.last_payload[4] == 0x2A
            && b.broadcasts == 0
    );
    let c = &r.counts;
    assert!(c.per_rate.iter().all(|&n| n >= 5), "{:?}", c.per_rate);
    let e = dev(&r, "30:AE:A4:77:88:99").unwrap();
    assert!(e.last_encrypted && e.encrypted >= 5 && e.last_payload.is_empty());
    assert!(dev(&r, "3C:37:86:01:02:03").is_none() && c.wifi_frames > c.espnow_frames);
    let sums: Vec<&str> = out.decodes.iter().map(|d| d.summary.as_str()).collect();
    assert!(
        sums.iter()
            .any(|s| s.ends_with("v1, 28 bytes to broadcast: \"temp=21.5C hum=40% bat=3.91V\"")),
        "{sums:?}"
    );
    assert!(
        sums.iter()
            .any(|s| s.contains("v2, 600 bytes to broadcast, several elements"))
    );
    assert!(
        sums.iter()
            .any(|s| s.contains("\"and again at 12 Mbit/s\""))
    );
    assert!(
        sums.iter()
            .any(|s| s.starts_with("30:AE:A4:77:88:99: encrypted (CCMP, PN 4660)"))
    );
    assert_eq!(out.decodes.len() as u64, c.espnow_frames);
}

fn sizes(phy: u8) -> Vec<GenFrame> {
    [0usize, 1, 13, 64, 200, 250, 251, 600, 1470]
        .iter()
        .enumerate()
        .map(|(i, &n)| {
            let b = Build {
                version: if n > 250 { 2 } else { 1 },
                seq: 10 + i as u16,
                body: (0..n).map(|k| (k * 11 + i) as u8).collect(),
                ..Default::default()
            };
            GenFrame::new(make_frame(&b), phy, 0.0007, 0., 1.0)
        })
        .collect()
}

#[test]
fn every_size_with_impairments() {
    let secs = 0.15;
    // (name, phy, SNR dB, offset Hz, clock ppm)
    let cases = [
        ("1M 8 dB +100 kHz +25 ppm", PHY_DSSS1, 8., 100e3, 25.),
        ("1M 8 dB -100 kHz -25 ppm", PHY_DSSS1, 8., -100e3, -25.),
        (
            "2M long 15 dB +40 kHz +20 ppm",
            PHY_DSSS2_LONG,
            15.,
            40e3,
            20.,
        ),
        (
            "2M short 15 dB +30 kHz -20 ppm",
            PHY_DSSS2_SHORT,
            15.,
            30e3,
            -20.,
        ),
        ("OFDM 6 20 dB +50 kHz +10 ppm", PHY_OFDM6, 20., 50e3, 10.),
        (
            "OFDM 12 22 dB -50 kHz -10 ppm",
            PHY_OFDM12,
            22.,
            -50e3,
            -10.,
        ),
    ];
    for (name, phy, snr, cfo, ppm) in cases {
        let fr = sizes(phy);
        let clean = run(fr.clone(), 99., 0., 0., secs, 65536, 11)
            .0
            .counts
            .espnow_frames;
        let (r, out) = run(fr.clone(), snr, cfo, ppm, secs, 65536, 11);
        let mut seen = [0u32; 9];
        for d in &out.decodes {
            let seq: usize = d
                .fields
                .iter()
                .find(|(k, _)| k == "seq")
                .map(|(_, v)| v.parse().unwrap())
                .unwrap();
            let i = seq - 10;
            seen[i] += 1;
            let want = parse(&fr[i].mpdu[..fr[i].mpdu.len() - 4]).unwrap().body;
            let got = d
                .fields
                .iter()
                .find(|(k, _)| k == "payload")
                .map(|(_, v)| v.clone())
                .unwrap_or_default();
            assert_eq!(
                got,
                crate::util::hex_spaced(&want, 1470),
                "{name}: payload of seq {seq}"
            );
        }
        assert!(seen.iter().all(|&n| n > 0), "{name}: per size {seen:?}");
        assert!(
            r.counts.espnow_frames * 10 >= clean * 9,
            "{name}: {} of clean {clean}",
            r.counts.espnow_frames
        );
        if phy == PHY_DSSS1 {
            assert!(
                (r.core.cfo_hz - cfo).abs() < 15e3,
                "{name}: offset {}",
                r.core.cfo_hz
            );
        }
    }
}

#[test]
fn block_sizes_and_bad_input() {
    let sums = |blk| {
        run(test_schedule(false), 18., 20e3, 15., 0.03, blk, 4)
            .1
            .decodes
            .into_iter()
            .map(|d| d.summary)
            .collect::<Vec<_>>()
    };
    let a = sums(4096);
    assert!(a.len() >= 7, "{a:?}");
    assert_eq!(sums(37), a);
    assert_eq!(sums(1), a);
    let (r, out) = run(Vec::new(), 0., 0., 0., 0.03, 4096, 2);
    assert!(out.decodes.is_empty() && r.devices.is_empty());
    let mut r = EspnowReceiver::new();
    let mut out = RxOutput::default();
    r.set_param("show_bad_fcs", "true").unwrap();
    assert!(r.set_param("nope", "1").is_err());
    let mut x = vec![Complex32::new(f32::NAN, 0.); 3000];
    x.extend(vec![Complex32::new(f32::INFINITY, 1e30); 3000]);
    x.extend((0..100_000).map(|i| {
        Complex32::new(
            ((i * 7919) % 1000) as f32 / 500. - 1.,
            ((i * 104729) % 997) as f32 / 498. - 1.,
        )
    }));
    for c in x.chunks(777) {
        r.process(c, &mut out);
    }
    r.process(&[], &mut out);
    assert!(out.decodes.is_empty());
}
