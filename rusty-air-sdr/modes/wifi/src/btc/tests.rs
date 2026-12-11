// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Bluetooth Classic: the scene through the receiver at stated C/N, with radio offsets, Wi-Fi bursts, cut-off packets, a loud neighbour,
//! block sizes and bad input (after tests/btc/test_btc_rx.cpp). The scene's periods are shortened ten times to keep the runs short.

use super::proto::GIAC;
use super::rx::BtcReceiver;
use super::*;
use rusty_air_sdr_core::{Receiver, RxOutput};
use std::collections::BTreeSet;

const LAPS: [u32; 5] = [GIAC, 0x3C5A96, 0xE17B24, 0xA1B2C3, 0x0F0E0D];

struct Res {
    laps: BTreeSet<u32>,
    fhs: BTreeSet<String>,
    wrong: usize,
    sums: Vec<String>,
    rx: BtcReceiver,
}

fn fast(mut c: GenConfig) -> GenConfig {
    for d in &mut c.devs {
        d.period *= 0.1;
        d.phase *= 0.1;
    }
    c
}

fn run(c: GenConfig, secs: f64, blk: usize, extra: &[u32]) -> Res {
    let mut g = BtcGen::new(c);
    let mut rx = BtcReceiver::new();
    rx.set_tuning(2441e6, 0.);
    let mut buf = vec![Complex32::new(0., 0.); (secs * RATE) as usize];
    g.generate(&mut buf);
    let mut out = RxOutput::default();
    for ch in buf.chunks(blk) {
        rx.process(ch, &mut out);
    }
    let get = |d: &rusty_air_sdr_core::Decode, k: &str| {
        d.fields
            .iter()
            .find(|(f, _)| f == k)
            .map(|(_, v)| v.clone())
    };
    let mut r = Res {
        laps: BTreeSet::new(),
        fhs: BTreeSet::new(),
        wrong: 0,
        sums: Vec::new(),
        rx,
    };
    for d in &out.decodes {
        let lap = u32::from_str_radix(&get(d, "lap").unwrap(), 16).unwrap();
        if !LAPS.contains(&lap) && !extra.contains(&lap) {
            r.wrong += 1;
        }
        r.laps.insert(lap);
        if let Some(a) = get(d, "address") {
            if a != "12:34:5E:A1:B2:C3" && a != "C0:DE:7A:0F:0E:0D" {
                r.wrong += 1;
            }
            r.fhs.insert(a);
        }
        r.sums.push(d.summary.clone());
    }
    r
}

#[test]
fn clean_scene_and_offsets() {
    let r = run(fast(GenConfig::default()), 0.3, 65536, &[]);
    assert!(
        r.laps.len() == 5 && r.wrong == 0 && r.fhs.len() == 2,
        "{:?} {:?} {}",
        r.laps,
        r.fhs,
        r.wrong
    );
    assert!(r.rx.channels_covered() >= 18 && r.rx.counts.giac_ids > 0);
    let ph = r.rx.devices.iter().find(|d| d.lap == 0xA1B2C3).unwrap();
    assert!(
        ph.has_fhs && ph.major == "Phone" && ph.cod.contains("smartphone"),
        "{ph:?}"
    );
    assert!(r.sums.iter().any(|s| s == "2440 MHz inquiry response: 12:34:5E:A1:B2:C3, Phone: smartphone (Object transfer, Telephony)"), "{:?}", r.sums);
    for off in [50e3, -50e3, 100e3] {
        let r = run(
            fast(GenConfig {
                cfo_hz: off,
                seed: 3,
                ..Default::default()
            }),
            0.3,
            65536,
            &[],
        );
        assert!(r.laps.len() == 5 && r.wrong == 0, "{off}: {:?}", r.laps);
    }
}

#[test]
fn snr_16_and_10_db() {
    let r = run(
        fast(GenConfig {
            snr_db: 16.,
            seed: 5,
            ..Default::default()
        }),
        0.5,
        65536,
        &[],
    );
    assert!(r.laps.len() == 5 && r.wrong == 0, "16 dB: {:?}", r.laps);
    let r = run(
        fast(GenConfig {
            snr_db: 10.,
            seed: 6,
            ..Default::default()
        }),
        0.5,
        65536,
        &[],
    );
    assert!(
        !r.laps.is_empty() && r.wrong == 0,
        "10 dB: {:?} wrong {}",
        r.laps,
        r.wrong
    );
}

#[test]
fn wifi_bursts_cut_packets_and_loud_neighbour() {
    let r = run(
        fast(GenConfig {
            wifi_at: 0.037,
            wifi_db: 12.,
            ..Default::default()
        }),
        1.2,
        65536,
        &[],
    );
    assert!(
        r.laps.len() == 5 && r.wrong == 0 && r.rx.counts.bursts_wide > 0,
        "{:?} wide {}",
        r.laps,
        r.rx.counts.bursts_wide
    );
    let mut c = fast(GenConfig::default());
    c.devs.iter_mut().for_each(|d| d.truncate = 0.4);
    let r = run(c, 0.3, 65536, &[]);
    assert_eq!(r.wrong, 0);
    let mut c = GenConfig::default();
    c.devs.push(GenDevice {
        kind: Kind::Piconet,
        lap: 0x777777,
        channel: 39,
        level_db: 30.,
        period: 0.37,
        phase: 0.011,
        ..Default::default()
    });
    let r = run(fast(c), 0.3, 65536, &[0x777777]);
    assert!(r.wrong == 0 && r.laps.contains(&0x777777), "{:?}", r.laps);
}

#[test]
fn block_sizes_noise_and_bad_input() {
    let a = run(
        fast(GenConfig {
            snr_db: 20.,
            ..Default::default()
        }),
        0.12,
        4096,
        &[],
    )
    .sums;
    assert!(a.len() >= 4, "{a:?}");
    for blk in [37, 1] {
        assert_eq!(
            run(
                fast(GenConfig {
                    snr_db: 20.,
                    ..Default::default()
                }),
                0.12,
                blk,
                &[]
            )
            .sums,
            a,
            "block {blk}"
        );
    }
    let r = run(
        GenConfig {
            snr_db: 20.,
            devs: Vec::new(),
            ..Default::default()
        },
        0.5,
        65536,
        &[],
    );
    assert!(r.sums.is_empty(), "noise: {:?}", r.sums);
    let r = run(
        GenConfig {
            snr_db: 99.,
            devs: Vec::new(),
            ..Default::default()
        },
        0.1,
        65536,
        &[],
    );
    assert!(r.sums.is_empty());
    let mut rx = BtcReceiver::new();
    let mut out = RxOutput::default();
    let mut x = vec![Complex32::new(f32::NAN, 0.); 3000];
    x.extend(vec![Complex32::new(f32::INFINITY, -1e30); 3000]);
    x.extend((0..300_000).map(|i| {
        Complex32::new(
            ((i * 7919) % 1000) as f32 / 500. - 1.,
            ((i * 104729) % 997) as f32 / 498. - 1.,
        )
    }));
    for c in x.chunks(999) {
        rx.process(c, &mut out);
    }
    rx.process(&[], &mut out);
    rx.set_tuning(f64::NAN, 0.);
    rx.set_tuning(2402e6, 0.);
    rx.process(&x[..5000], &mut out);
    assert!(out.decodes.is_empty());
}
