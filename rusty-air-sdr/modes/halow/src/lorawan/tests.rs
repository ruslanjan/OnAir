// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The LoRaWAN test scene through the wide receiver.

use super::plan::*;
use super::rx::LorawanReceiver;
use super::testsig::{GenCfg, LwGen};
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};

fn run(c: GenCfg, secs: f64, block: usize) -> Vec<Decode> {
    let rate = c.rate;
    let mut g = LwGen::new(c);
    let mut rx = LorawanReceiver::new(rate);
    let total = (secs * rate) as usize;
    let mut buf = vec![Complex32::default(); 65536];
    let mut out = RxOutput::default();
    let mut d = Vec::new();
    let mut done = 0;
    while done < total {
        let n = buf.len().min(total - done);
        g.generate(&mut buf[..n]);
        for c in buf[..n].chunks(block) {
            out.clear();
            rx.process(c, &mut out);
            d.append(&mut out.decodes);
        }
        done += n;
    }
    d
}

fn has(d: &[Decode], s: &str) -> bool {
    d.iter().any(|x| x.summary.contains(s))
}

const LORA_LINES: &[&str] = &[
    "868.300 MHz SF7 Unconfirmed up: DevAddr 26011A2B FCnt 100",
    "868.100 MHz SF11 Unconfirmed up: DevAddr 26014C01 FCnt 3041",
    "DevEUI 70B3D57ED0123456",
    "868.500 MHz SF12 Join accept (gateway)",
    "DevAddr 260B1234 FCnt 7 FPort 10",
    "(gateway): DevAddr 260B1234 FCnt 2001 [LinkADRReq]",
    "DevAddr 2701AAAA",
    "DevAddr 27023C00 FCnt 55",
    "SF8 Proprietary",
];
const FSK_LINES: &[&str] = &[
    "FSK Unconfirmed up: DevAddr 26015A7E FCnt 812",
    "FSK Join request: JoinEUI 70B3D57ED0000002 DevEUI 0004A30B001C0530",
    "FSK Unconfirmed down: DevAddr 26015A7E FCnt 77",
];

fn check(d: &[Decode], lines: &[&str]) {
    for s in lines {
        assert!(
            has(d, s),
            "missing {s}: {:#?}",
            d.iter().map(|x| &x.summary).collect::<Vec<_>>()
        );
    }
}

/// One pass of the scene, decoded once each, and nothing else.
fn check_exact(d: &[Decode], lines: &[&str]) {
    check(d, lines);
    assert_eq!(
        d.len(),
        lines.len(),
        "{:#?}",
        d.iter().map(|x| &x.summary).collect::<Vec<_>>()
    );
}

#[test]
fn lora_scene_at_minus_5_db_with_offsets() {
    let mut c = GenCfg::for_plan(EU868, super::RATE);
    c.fsk.clear();
    c.snr_db = -5.0;
    c.cfo_hz = 3000.0;
    c.ppm = 10.0;
    let secs = super::testsig::scene_seconds(&c.frames) + 0.1;
    check_exact(&run(c, secs, 4096), LORA_LINES);
}

#[test]
fn fsk_frames_at_12_db_with_offsets() {
    let mut c = GenCfg::for_plan(EU868, super::RATE);
    c.frames.clear();
    c.snr_db = 12.0;
    c.cfo_hz = -5000.0;
    c.ppm = -20.0;
    check_exact(&run(c, 1.4, 4096), FSK_LINES);
}

#[test]
fn block_sizes_agree() {
    let mut c = GenCfg::for_plan(EU868, super::RATE);
    c.frames.truncate(1);
    c.fsk.truncate(1);
    let secs = 0.3;
    let a: Vec<String> = run(c.clone(), secs, 4096)
        .into_iter()
        .map(|d| d.summary)
        .collect();
    assert_eq!(a.len(), 2, "{a:?}");
    for blk in [1, 37] {
        let b: Vec<String> = run(c.clone(), secs, blk)
            .into_iter()
            .map(|d| d.summary)
            .collect();
        assert_eq!(a, b);
    }
}

#[test]
fn bad_input_does_not_panic() {
    let mut rx = LorawanReceiver::new(super::RATE);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let x: Vec<Complex32> = (0..20000)
        .map(|i| match i % 3 {
            0 => Complex32::new(f32::NAN, 1.0),
            1 => Complex32::new(1e30, -1e30),
            _ => Complex32::new(((i * 7919) % 13) as f32, 0.5),
        })
        .collect();
    rx.process(&x, &mut out);
    for p in rx.params() {
        let v = match &p.kind {
            rusty_air_sdr_core::ParamKind::Choice(c) => c[1].clone(),
            _ => p.value.clone(),
        };
        rx.set_param(&p.key, &v).unwrap();
    }
    assert!(rx.set_param("plan", "nope").is_err());
    rx.process(&x, &mut out);
}
