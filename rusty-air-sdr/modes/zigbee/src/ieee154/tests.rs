// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::mac;
use super::rx::{Ieee154Receiver, Phy};
use super::testsig::{GenConfig, Ieee154Gen, thread_schedule, zigbee_schedule};
use crate::util::Rng;
use crate::{IEEE154_RATE, THREAD, ZIGBEE};
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput};

fn run(
    cfg: GenConfig,
    thread: bool,
    secs: f64,
    block: usize,
    phy: Option<&str>,
) -> (Vec<Decode>, RxOutput) {
    let id = if thread { THREAD } else { ZIGBEE };
    let rate = cfg.rate;
    let mut g = Ieee154Gen::new(id, cfg);
    let mut rx = Ieee154Receiver::new(id, thread, rate);
    if let Some(p) = phy {
        rx.set_param("phy", p).unwrap();
    }
    let mut all = RxOutput::default();
    let mut left = (secs * rate) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); block];
    while left > 0 {
        let n = left.min(block);
        g.fill(&mut buf[..n]);
        let mut out = RxOutput::default();
        rx.process(&buf[..n], &mut out);
        all.decodes.extend(out.decodes);
        all.tables.extend(out.tables);
        left -= n;
    }
    (all.decodes.clone(), all)
}

fn summaries(d: &[Decode]) -> Vec<String> {
    d.iter().map(|d| d.summary.clone()).collect()
}

fn psdus(v: &[super::testsig::GenFrame]) -> usize {
    v.len()
}

#[test]
fn zigbee_clean_all_frames() {
    let sched = zigbee_schedule();
    let n = psdus(&sched);
    for p in &sched {
        assert!(mac::fcs_ok(&p.psdu));
    }
    let mut cfg = GenConfig::new(IEEE154_RATE, sched);
    cfg.snr_db = 30.0;
    let (d, all) = run(cfg, false, 0.3, 4096, None);
    let s = summaries(&d);
    assert!(d.len() >= n, "{} of {n}: {s:#?}", d.len());
    let txt = s.join("\n");
    assert!(txt.contains("Beacon") || txt.contains("beacon"), "{txt}");
    assert!(d.iter().any(|d| {
        d.fields
            .iter()
            .any(|(k, v)| k == "nwk_src" && v == "0x1234")
    }));
    assert!(d.iter().any(|d| {
        d.fields
            .iter()
            .any(|(k, v)| k == "ext_pan" && v.contains("DD"))
    }));
    assert!(
        all.tables
            .iter()
            .any(|t| t.key == "networks" && t.rows.iter().any(|r| r[0] == "0x1A62"))
    );
    assert!(all.tables.iter().any(|t| {
        t.key == "devices"
            && t.rows
                .iter()
                .any(|r| r[2].contains("Philips") || r[2].contains("Signify"))
    }));
}

#[test]
fn zigbee_noise_offset_clock() {
    let n = zigbee_schedule().len();
    let mut cfg = GenConfig::new(IEEE154_RATE, zigbee_schedule());
    cfg.snr_db = 4.0;
    cfg.cfo_hz = 60e3;
    cfg.clock_ppm = 40.0;
    cfg.seed = 7;
    let (d, _) = run(cfg, false, 0.06, 4096, None);
    assert!(
        d.len() >= n - 1,
        "{} of {n} at 4 dB: {:#?}",
        d.len(),
        summaries(&d)
    );
}

#[test]
fn zigbee_other_rate() {
    let n = zigbee_schedule().len();
    let mut cfg = GenConfig::new(5.0e6, zigbee_schedule());
    cfg.snr_db = 20.0;
    cfg.cfo_hz = -40e3;
    let (d, _) = run(cfg, false, 0.06, 4096, None);
    assert!(d.len() >= n, "{} of {n}", d.len());
}

#[test]
fn bpsk_868_and_915() {
    for (phy, name, cfo) in [
        (Phy::Bpsk868, "868 MHz BPSK", 2e3),
        (Phy::Bpsk915, "915 MHz BPSK", -4e3),
    ] {
        let mut sched = zigbee_schedule();
        sched.truncate(4);
        for f in sched.iter_mut() {
            f.cfo_hz = 0.0;
            f.gap_sec = 0.01;
        }
        let n = sched.len();
        let mut cfg = GenConfig::new(IEEE154_RATE, sched);
        cfg.phy = phy;
        cfg.snr_db = 10.0;
        cfg.cfo_hz = cfo;
        cfg.lead_sec = 0.003;
        let secs = if phy == Phy::Bpsk868 { 0.25 } else { 0.13 };
        let (d, _) = run(cfg, false, secs, 4096, Some(name));
        assert!(
            d.len() >= n,
            "{name}: {} of {n}: {:#?}",
            d.len(),
            summaries(&d)
        );
    }
}

#[test]
fn thread_frames() {
    let n = thread_schedule().len();
    let mut cfg = GenConfig::new(IEEE154_RATE, thread_schedule());
    cfg.snr_db = 8.0;
    cfg.cfo_hz = 25e3;
    let (d, all) = run(cfg, true, 0.3, 4096, None);
    let s = summaries(&d);
    assert!(d.len() >= n, "{} of {n}: {s:#?}", d.len());
    assert!(
        d.iter().any(|d| d
            .fields
            .iter()
            .any(|(k, v)| k == "network_name" && v == "OnAirHome")),
        "{s:#?}"
    );
    assert!(
        d.iter().any(|d| d
            .fields
            .iter()
            .any(|(k, v)| k == "udp" && v.contains("19788"))),
        "{s:#?}"
    );
    assert!(d.iter().any(|d| {
        d.fields
            .iter()
            .any(|(k, v)| k == "encrypted" && v == "true")
    }));
    assert!(
        all.tables
            .iter()
            .any(|t| t.key == "networks" && t.rows.iter().any(|r| r[2] == "OnAirHome"))
    );
}

#[test]
fn block_sizes_same() {
    let mk = || {
        let mut c = GenConfig::new(IEEE154_RATE, zigbee_schedule());
        c.snr_db = 15.0;
        c.cfo_hz = 20e3;
        c
    };
    let a = summaries(&run(mk(), false, 0.02, 1, None).0);
    let b = summaries(&run(mk(), false, 0.02, 37, None).0);
    let c = summaries(&run(mk(), false, 0.02, 4096, None).0);
    assert!(!a.is_empty());
    assert_eq!(a, b);
    assert_eq!(a, c);
}

#[test]
fn garbage_does_not_panic() {
    for thread in [false, true] {
        let mut rx = Ieee154Receiver::new(ZIGBEE, thread, IEEE154_RATE);
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        let mut r = Rng::new(3);
        let x: Vec<Complex32> = (0..200_000).map(|_| r.noise(1.0)).collect();
        rx.process(&x, &mut out);
        let y = vec![Complex32::new(f32::NAN, f32::INFINITY); 5000];
        rx.process(&y, &mut out);
        let z = vec![Complex32::new(1e30, -1e30); 5000];
        rx.process(&z, &mut out);
        rx.set_tuning(868.3e6, 0.0);
        rx.process(&x, &mut out);
        rx.set_tuning(f64::NAN, f64::INFINITY);
        rx.process(&x[..1000], &mut out);
        let _ = rx.status();
    }
    // random PSDUs through the parsers
    let mut r = Rng::new(9);
    for _ in 0..20000 {
        let n = (r.next_u32() % 130) as usize;
        let d: Vec<u8> = (0..n).map(|_| r.next_u32() as u8).collect();
        let f = mac::parse(&d);
        let _ = super::thread::analyse(&f, &d);
    }
}
