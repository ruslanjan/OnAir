// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::synth::{AeroGen, GenConfig, PLANES, SCRIPT};
use super::*;
use rusty_air_sdr_core::Generator;

fn run(cfg: GenConfig, secs: f64, block: usize) -> (Vec<Decode>, AeroRx) {
    let mut g = AeroGen::new(ID, RATE, cfg);
    let mut rx = AeroRx::new();
    rx.set_tuning(DEFAULT_HZ, 0.0);
    let mut out = RxOutput::default();
    let mut decodes = Vec::new();
    let total = (secs * RATE) as usize;
    let mut buf = vec![C::default(); 65536];
    let mut done = 0;
    while done < total {
        let n = buf.len().min(total - done);
        g.generate(&mut buf[..n]);
        for c in buf[..n].chunks(block) {
            out.clear();
            rx.process(c, &mut out);
            decodes.append(&mut out.decodes);
        }
        done += n;
    }
    (decodes, rx)
}

fn acars(d: &[Decode]) -> Vec<&Decode> {
    d.iter()
        .filter(|x| x.fields.iter().any(|(a, b)| a == "type" && b == "ACARS"))
        .collect()
}
fn field<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|(a, _)| a == k)
        .map(|(_, b)| b.as_str())
        .unwrap_or("")
}

#[test]
fn generator_decodes() {
    let (d, rx) = run(GenConfig::default(), 30.0, 65536);
    for x in &d {
        eprintln!("{}", x.summary);
    }
    eprintln!("{}", rx.status().text);
    let a = acars(&d);
    for rate in ["600", "1200", "10500"] {
        assert!(
            a.iter().any(|x| field(x, "bit_rate") == rate),
            "no ACARS at {rate} bit/s"
        );
    }
    assert!(a.iter().all(|x| field(x, "crc_ok") == "true"));
    // uplinks carry the script's texts; downlinks are position reports with a place on the map
    assert!(a.iter().any(|x| {
        field(x, "dir") == "uplink"
            && SCRIPT
                .iter()
                .any(|s| !s.2.is_empty() && field(x, "text") == s.2)
    }));
    let pos: Vec<_> = a.iter().filter(|x| x.position.is_some()).collect();
    assert!(pos.len() >= 3);
    for p in &pos {
        let (la, lo) = p.position.unwrap_or_default();
        assert!(
            (10.0..30.0).contains(&la) && (55.0..75.0).contains(&lo),
            "{la} {lo}"
        );
        assert!(PLANES.iter().any(|pl| pl.flight == field(p, "flight")));
    }
    assert!(d.iter().any(|x| field(x, "type") == "logon"));
    assert!(d.iter().any(|x| field(x, "type") == "satellite"));
    assert!(rx.status().locked);
}

#[test]
fn offsets() {
    // carrier offset on every channel plus a drift, and the bit clocks off nominal
    for (cfo, drift, ppm) in [(450.0, 2.0, 60.0), (-380.0, -1.5, -60.0)] {
        let cfg = GenConfig {
            cfo_hz: cfo,
            drift_hz_per_s: drift,
            sro_ppm: ppm,
            ..Default::default()
        };
        let (d, _) = run(cfg, 14.0, 65536);
        let a = acars(&d);
        assert!(
            a.iter().filter(|x| field(x, "bit_rate") == "10500").count() >= 3,
            "cfo {cfo}"
        );
        assert!(
            a.iter().any(|x| field(x, "bit_rate") == "1200"),
            "cfo {cfo}"
        );
    }
}

#[test]
fn noise_thresholds() {
    // Eb/N0 per channel bit: 7 dB still decodes every rate, 5 dB the 10500 bit/s channel
    let (d, _) = run(
        GenConfig {
            ebn0_db: 7.0,
            seed: 3,
            ..Default::default()
        },
        30.0,
        65536,
    );
    let a = acars(&d);
    for rate in ["600", "1200", "10500"] {
        assert!(
            a.iter().any(|x| field(x, "bit_rate") == rate),
            "7 dB: {rate}"
        );
    }
    assert!(a.iter().all(|x| field(x, "crc_ok") == "true"));
    let (d, _) = run(
        GenConfig {
            ebn0_db: 5.0,
            seed: 4,
            mask: 4,
            ..Default::default()
        },
        14.0,
        65536,
    );
    assert!(acars(&d).len() >= 3, "5 dB");
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let cfg = GenConfig {
        mask: 4,
        ..Default::default()
    };
    let s = |d: Vec<Decode>| {
        d.into_iter()
            .map(|x| format!("{} {:?}", x.summary, x.position))
            .collect::<Vec<_>>()
    };
    let a = s(run(cfg, 5.0, 4096).0);
    assert!(a.len() >= 3, "{a:?}");
    assert_eq!(a, s(run(cfg, 5.0, 37).0));
    assert_eq!(a, s(run(cfg, 5.0, 1).0));
}

#[test]
fn bad_input_and_noise() {
    let mut rx = AeroRx::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    rx.process(&vec![C::new(f32::NAN, f32::INFINITY); 50_000], &mut out);
    rx.process(&vec![C::new(1.0, 0.0); 300_000], &mut out);
    let mut nz = crate::util::Noise::new(9);
    let mut x = vec![C::default(); (3.0 * RATE) as usize];
    for v in x.iter_mut() {
        *v = C::new(
            (nz.uniform() * 2.0 - 1.0) as f32 * 1e3,
            (nz.uniform() * 2.0 - 1.0) as f32,
        );
    }
    rx.process(&x, &mut out);
    nz.add_sigma(&mut x, 0.0);
    x.iter_mut().for_each(|v| *v = C::default());
    nz.add_sigma(&mut x, 0.1);
    rx.process(&x, &mut out);
    assert!(
        out.decodes.is_empty(),
        "{:?}",
        out.decodes.first().map(|d| &d.summary)
    );
    let _ = rx.status();
    rx.reset();
}

#[test]
#[ignore]
fn scan_ebn0() {
    for e in [-1.0, 0.0, 1.0, 2.0, 3.0, 5.0] {
        let (d, _) = run(
            GenConfig {
                ebn0_db: e,
                seed: 11,
                ..Default::default()
            },
            40.0,
            65536,
        );
        let a = acars(&d);
        let c = |r: &str| a.iter().filter(|x| field(x, "bit_rate") == r).count();
        eprintln!(
            "Eb/N0 {e} dB: 600 {} 1200 {} 10500 {} bad {}",
            c("600"),
            c("1200"),
            c("10500"),
            a.iter().filter(|x| field(x, "crc_ok") != "true").count()
        );
    }
}
