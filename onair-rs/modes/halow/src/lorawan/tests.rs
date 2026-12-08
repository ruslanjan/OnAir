// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The LoRaWAN test scene through the wide receiver.

use super::testsig::{GenCfg, LwGen};
use super::plan::*;
use super::rx::LorawanReceiver;
use onair_core::{Complex32, Decode, Generator, Receiver, RxOutput};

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

fn check_scene(d: &[Decode]) {
    for s in [
        "DevAddr 26011A2B FCnt 100",
        "DevAddr 26014C01 FCnt 3041",
        "DevEUI 70B3D57ED0123456",
        "join accept",
        "DevAddr 260B1234 FCnt 7 FPort 10",
        "DevAddr 260B1234 FCnt 2001 [LinkADRReq]",
        "DevAddr 2701AAAA",
        "DevAddr 27023C00 FCnt 55",
        "proprietary",
        "FSK Unconfirmed up: DevAddr 26015A7E FCnt 812",
        "DevEUI 0004A30B001C0530",
        "FSK Unconfirmed down: DevAddr 26015A7E FCnt 77",
    ] {
        assert!(has(d, s), "missing {s}: {:#?}", d.iter().map(|x| &x.summary).collect::<Vec<_>>());
    }
}

#[test]
fn eu868_scene_with_noise_and_offsets() {
    let mut c = GenCfg::for_plan(EU868, super::RATE);
    c.snr_db = 0.0;
    c.cfo_hz = 3000.0;
    c.ppm = 10.0;
    let secs = super::testsig::scene_seconds(&c.frames) + 0.2;
    let d = run(c, secs, 4096);
    check_scene(&d);
}

#[test]
fn block_sizes_agree() {
    let c = GenCfg::for_plan(EU868, super::RATE);
    let secs = 1.6;
    let a: Vec<String> = run(c.clone(), secs, 4096).into_iter().map(|d| d.summary).collect();
    let b: Vec<String> = run(c, secs, 37).into_iter().map(|d| d.summary).collect();
    assert!(!a.is_empty());
    assert_eq!(a, b);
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
            onair_core::ParamKind::Choice(c) => c[1].clone(),
            _ => p.value.clone(),
        };
        rx.set_param(&p.key, &v).unwrap();
    }
    assert!(rx.set_param("plan", "nope").is_err());
    rx.process(&x, &mut out);
}
