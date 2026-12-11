// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ISM sensors tests.

use super::proto::decode;
use super::txgen::{ALL_TX, encode, truth, truth_matches};

/// Every encoder's train, as the slicer would see it without noise, decodes to the expected reading.
#[test]
fn every_encoder_decodes() {
    let mut bad = Vec::new();
    for &p in &ALL_TX {
        for k in 0..2 {
            let t = encode(p, k);
            let r = decode(&t);
            if !r.iter().any(|x| truth_matches(x, p, k)) {
                bad.push(format!(
                    "{p:?} k={k}: want {} {} got {:?}",
                    truth(p, k).model,
                    truth(p, k).id,
                    r.iter()
                        .map(|x| format!("{} {} {}", x.model, x.id, x.fields_text()))
                        .collect::<Vec<_>>()
                ));
            }
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

use super::rx::IsmReceiver;
use super::txgen::{GenConfig, GenDevice, SceneGen, Tx};
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput};

/// Runs a scene through a receiver; returns the decodes.
pub(crate) fn run_scene(rate: f64, cfg: GenConfig, secs: f64, block: usize) -> Vec<Decode> {
    let mut g = SceneGen::new(GenConfig { rate, ..cfg });
    let mut rx = IsmReceiver::new(super::ID, rate);
    rx.set_tuning(433.92e6, 0.0);
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut all = Vec::new();
    let total = (secs * rate) as usize;
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        out.clear();
        rx.process(&buf[..n], &mut out);
        all.append(&mut out.decodes);
        done += n;
    }
    all
}

fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields.iter().find(|f| f.0 == k).map(|f| f.1.as_str())
}

/// Did the decodes hold transmission 0 (or 1) of `p`?
fn has(ds: &[Decode], p: Tx) -> bool {
    use super::txgen::truth;
    (0..2).any(|k| {
        let t = truth(p, k);
        ds.iter().any(|d| {
            field(d, "model") == Some(t.model)
                && field(d, "id") == Some(t.id)
                && field(d, t.field).is_some_and(|v| {
                    let num: String = v
                        .chars()
                        .take_while(|c| c.is_ascii_digit() || *c == '.' || *c == '-')
                        .collect();
                    num.parse::<f64>()
                        .is_ok_and(|x| (x - t.value).abs() <= t.tol.max(0.051))
                        || (t.field == "Command Class" && v == "Switch Binary")
                })
        })
    })
}

/// One burst of each device alone, through the whole RF chain at `snr` dB (in 100 kHz), offset `off` Hz, clock factor `clock`.
fn each_device(list: &[Tx], snr: f64, cfo: f64, clock: f64) -> Vec<Tx> {
    let mut bad = Vec::new();
    for &p in list {
        let devs = vec![GenDevice::new(p, 0.0, 0.05, 100.0)];
        let cfg = GenConfig {
            snr_db: snr,
            cfo_hz: cfo,
            clock,
            seed: 11,
            devs,
            ..GenConfig::default()
        };
        let secs = 0.05
            + super::txgen::encode(p, 0)
                .p
                .iter()
                .map(|q| (q.pulse_us + q.gap_us.min(1e5)) as f64)
                .sum::<f64>()
                * 1e-6
                * clock
            + 0.06;
        let ds = run_scene(super::RATE, cfg, secs, 4096);
        if !has(&ds, p) {
            bad.push(p);
        }
    }
    bad
}

#[test]
fn rf_each_device_snr20() {
    let list: Vec<Tx> = super::txgen::ALL_TX
        .iter()
        .copied()
        .filter(|&p| p != Tx::Davis)
        .collect();
    let bad = each_device(&list, 20.0, 0.0, 1.0);
    assert!(bad.is_empty(), "not decoded: {bad:?}");
}

/// Frequency offset: every device 40 kHz off its nominal frequency (the drift of cheap sensors), SNR 20 dB.
#[test]
fn rf_frequency_offset() {
    let list = [
        Tx::Nexus,
        Tx::Toyota,
        Tx::Bresser6in1,
        Tx::OregonV3,
        Tx::ZwaveR2,
        Tx::MbusT,
        Tx::Ev1527,
        Tx::Wh24,
    ];
    for cfo in [-40e3, 40e3] {
        let bad = each_device(&list, 20.0, cfo, 1.0);
        assert!(bad.is_empty(), "cfo {cfo}: not decoded: {bad:?}");
    }
}

/// Clock-rate offset: every duration 2 % long or short (a sensor's RC or crystal clock), SNR 20 dB.
#[test]
fn rf_clock_offset() {
    let list = [
        Tx::Nexus,
        Tx::Tx141th,
        Tx::Toyota,
        Tx::Bresser6in1,
        Tx::OregonV21,
        Tx::Ev1527,
        Tx::Wh24,
        Tx::Renault,
        Tx::Efergy,
    ];
    for clock in [0.98, 1.02] {
        let bad = each_device(&list, 20.0, 0.0, clock);
        assert!(bad.is_empty(), "clock {clock}: not decoded: {bad:?}");
    }
}

/// The C++ test scenes, every device of each found in one pass at SNR 25 dB.
#[test]
fn rf_scenes() {
    for sc in 0..6 {
        let devs = super::txgen::scene(sc);
        let end = devs.iter().map(|d| d.phase).fold(0.0, f64::max) + 1.2;
        let list: Vec<Tx> = devs.iter().map(|d| d.proto).collect();
        let ds = run_scene(
            super::RATE,
            GenConfig {
                snr_db: 25.0,
                seed: 3 + sc as u64,
                devs,
                ..GenConfig::default()
            },
            end,
            4096,
        );
        let bad: Vec<Tx> = list.into_iter().filter(|&p| !has(&ds, p)).collect();
        assert!(bad.is_empty(), "scene {sc}: not decoded {bad:?}");
        // one Decode per message: no device decoded twice from one transmission
        assert!(
            ds.len() <= super::txgen::scene(sc).len(),
            "scene {sc}: {} decodes",
            ds.len()
        );
    }
}

/// The Sub-GHz mode: the same decoders on a 250 kHz channel.
#[test]
fn rf_sub_ghz_scene() {
    let devs = super::sub_scene();
    let list: Vec<Tx> = devs.iter().map(|d| d.proto).collect();
    let mut g = SceneGen::new(GenConfig {
        rate: super::SUB_RATE,
        snr_db: 20.0,
        devs,
        ..GenConfig::default()
    });
    let mut rx = super::sub_receiver();
    let mut buf = vec![Complex32::default(); 4096];
    let mut out = RxOutput::default();
    let mut ds = Vec::new();
    for _ in 0..(4.5 * super::SUB_RATE / 4096.0) as usize {
        g.generate(&mut buf);
        out.clear();
        rx.process(&buf, &mut out);
        ds.append(&mut out.decodes);
    }
    let bad: Vec<Tx> = list.into_iter().filter(|&p| !has(&ds, p)).collect();
    assert!(bad.is_empty(), "not decoded {bad:?}");
}

/// Blocks of 1, 37 and 4096 samples give the same decodes.
#[test]
fn block_sizes_agree() {
    let mk = || GenConfig {
        snr_db: 20.0,
        seed: 5,
        devs: vec![
            GenDevice::new(Tx::Ev1527, 30e3, 0.02, 1.0),
            GenDevice::new(Tx::Toyota, -20e3, 0.45, 1.0),
        ],
        ..GenConfig::default()
    };
    let sum = |v: Vec<Decode>| v.into_iter().map(|d| d.summary).collect::<Vec<_>>();
    let a = sum(run_scene(super::RATE, mk(), 0.55, 4096));
    assert_eq!(a.len(), 2, "{a:?}");
    assert_eq!(a, sum(run_scene(super::RATE, mk(), 0.55, 37)));
    assert_eq!(a, sum(run_scene(super::RATE, mk(), 0.55, 1)));
}

/// Random, NaN, infinite, huge and empty input never panics; the device table comes out.
#[test]
fn bad_input_does_not_panic() {
    for rate in [super::RATE, super::SUB_RATE] {
        let mut rx = IsmReceiver::new(super::ID, rate);
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        let mut r = crate::util::Rng::new(9);
        let junk: Vec<Complex32> = (0..300_000)
            .map(|i| match i % 7 {
                0 => Complex32::new(f32::NAN, 1.0),
                1 => Complex32::new(f32::INFINITY, f32::NEG_INFINITY),
                2 => Complex32::new(1e30, -1e30),
                _ => r.noise(if (i / 5000) % 2 == 0 { 1.0 } else { 0.001 }),
            })
            .collect();
        for c in junk.chunks(4093) {
            rx.process(c, &mut out);
        }
        // a strong random on / off pattern: bursts that decode as nothing
        let mut x = Vec::new();
        for i in 0..400_000usize {
            let on = r.next_u64().is_multiple_of(3) && (i / 3000) % 2 == 0;
            x.push(
                if on {
                    Complex32::new(0.5, 0.0)
                } else {
                    Complex32::default()
                } + r.noise(0.001),
            );
        }
        rx.process(&x, &mut out);
        rx.reset();
        let _ = rx.status();
        rx.set_param("threshold_db", "9").unwrap();
        assert!(rx.set_param("threshold_db", "99").is_err());
        assert!(rx.set_param("nope", "1").is_err());
    }
}

#[test]
fn device_table_and_decode_fields() {
    let cfg = GenConfig {
        snr_db: 25.0,
        devs: vec![GenDevice::new(Tx::Nexus, 10e3, 0.02, 1.2)],
        ..GenConfig::default()
    };
    let mut g = SceneGen::new(cfg);
    let mut rx = IsmReceiver::new(super::ID, super::RATE);
    rx.set_tuning(433.92e6, 0.0);
    let mut buf = vec![Complex32::default(); 8192];
    let mut out = RxOutput::default();
    let mut ds = Vec::new();
    let mut table = None;
    for _ in 0..(3.5 * super::RATE / 8192.0) as usize {
        g.generate(&mut buf);
        out.clear();
        rx.process(&buf, &mut out);
        ds.append(&mut out.decodes);
        if let Some(t) = out.tables.iter().find(|t| t.key == "devices") {
            table = Some(t.clone());
        }
    }
    assert_eq!(
        ds.len(),
        3,
        "{:?}",
        ds.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
    let f = field(&ds[0], "frequency_mhz")
        .unwrap()
        .parse::<f64>()
        .unwrap();
    assert!((f - 433.93).abs() < 0.002, "{f}");
    let t = table.unwrap();
    assert_eq!(t.rows.len(), 1);
    assert_eq!(t.rows[0][0], "Nexus-TH");
    assert_eq!(t.rows[0][6], "3");
    assert!(rx.status().locked);
}
