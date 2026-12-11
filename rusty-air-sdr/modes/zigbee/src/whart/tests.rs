// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::proto;
use super::rx::WhartReceiver;
use super::testsig::{WhartGen, WhartGenConfig, schedule};
use crate::util::Rng;
use crate::{WHART, WHART_CENTER, WHART_RATE};
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput};

fn run(cfg: WhartGenConfig, center: f64, secs: f64, block: usize) -> (Vec<Decode>, RxOutput) {
    let rate = cfg.rate;
    let mut g = WhartGen::new(WHART, cfg);
    let mut rx = WhartReceiver::new(WHART, rate);
    rx.set_tuning(center, 0.0);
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

fn sched() -> Vec<super::testsig::WhartFrame> {
    let ch = WhartReceiver::channels_for(WHART_RATE, WHART_CENTER, 0xFFFF);
    schedule(ch[0].0, ch[ch.len() - 1].0)
}

#[test]
fn parses_every_built_frame() {
    let s = sched();
    assert_eq!(s.len(), 14);
    for f in &s {
        let d = proto::analyse(&f.psdu).expect("analyse");
        assert!(d.ok, "{}", d.info);
        assert!((17..=19).contains(&f.channel));
    }
}

#[test]
fn wideband_all_frames() {
    let s = sched();
    let n = s.len();
    let mut cfg = WhartGenConfig::new(WHART_RATE, WHART_CENTER, s);
    cfg.snr_db = 6.0;
    cfg.cfo_hz = 30e3;
    cfg.clock_ppm = 30.0;
    let (d, all) = run(cfg, WHART_CENTER, 0.3, 4096);
    let txt: Vec<String> = d.iter().map(|d| d.summary.clone()).collect();
    let uniq: std::collections::BTreeSet<&String> = txt.iter().collect();
    assert_eq!(uniq.len(), n, "{txt:#?}");
    assert!(d.len() >= 2 * n, "{txt:#?}");
    assert!(txt.iter().any(|t| t.starts_with("Advertise: ASN")));
    assert!(txt.iter().any(|t| t.contains("source route 2 hops")));
    assert!(txt.iter().any(|t| t.contains("proxy route")));
    assert!(
        all.tables
            .iter()
            .any(|t| t.key == "networks" && t.rows.iter().any(|r| r[0] == "0x2B3C"))
    );
    assert!(
        all.tables
            .iter()
            .any(|t| t.key == "devices" && t.rows.iter().any(|r| r[3] == "network manager"))
    );
}

#[test]
fn one_channel_capture() {
    // a 4 Msps capture of one channel of unknown number
    let mut s = sched();
    for f in s.iter_mut() {
        f.channel = 18;
    }
    let n = s.len();
    let mut cfg = WhartGenConfig::new(4e6, 2440e6, s);
    cfg.snr_db = 10.0;
    let (d, _) = run(cfg, 0.0, 0.14, 37);
    assert_eq!(d.len(), n);
}

#[test]
fn block_sizes_same() {
    let mk = || {
        let mut c = WhartGenConfig::new(WHART_RATE, WHART_CENTER, sched());
        c.snr_db = 12.0;
        c
    };
    let a: Vec<String> = run(mk(), WHART_CENTER, 0.05, 1)
        .0
        .iter()
        .map(|d| d.summary.clone())
        .collect();
    let b: Vec<String> = run(mk(), WHART_CENTER, 0.05, 37)
        .0
        .iter()
        .map(|d| d.summary.clone())
        .collect();
    let c: Vec<String> = run(mk(), WHART_CENTER, 0.05, 4096)
        .0
        .iter()
        .map(|d| d.summary.clone())
        .collect();
    assert!(a.len() >= 3);
    assert_eq!(a, b);
    assert_eq!(a, c);
}

#[test]
fn garbage_does_not_panic() {
    let mut rx = WhartReceiver::new(WHART, WHART_RATE);
    rx.set_tuning(WHART_CENTER, 0.0);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut r = Rng::new(5);
    let x: Vec<Complex32> = (0..100_000).map(|_| r.noise(1.0)).collect();
    rx.process(&x, &mut out);
    rx.process(&vec![Complex32::new(f32::NAN, 1e30); 3000], &mut out);
    rx.set_tuning(f64::NAN, 0.0);
    rx.process(&x, &mut out);
    let _ = rx.status();
    assert!(rx.set_param("channels", "11 30").is_err());
    rx.set_param("channels", "18 19").unwrap();
    let mut small = WhartReceiver::new(WHART, 1e6);
    small.process(&x, &mut out);
    let _ = small.status();
    for _ in 0..20000 {
        let n = (r.next_u32() % 130) as usize;
        let mut d: Vec<u8> = (0..n).map(|_| r.next_u32() as u8).collect();
        if n > 2 {
            d[0] = 0x41;
            d[1] = [0x88, 0x8C, 0xC8, 0xCC][(r.next_u32() & 3) as usize];
        }
        let _ = proto::analyse(&d);
    }
}
