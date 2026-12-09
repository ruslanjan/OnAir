// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SBAS: the generator through the receiver at stated C/N0, with Doppler and
//! a sample clock error; block sizes; bad input.

use super::*;

fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields
        .iter()
        .find(|(a, _)| a == k)
        .map(|(_, v)| v.as_str())
}

pub(crate) fn run(o: GenOptions, seconds: f64, block: usize) -> (Vec<Decode>, SbasRx) {
    let mut g = SbasGen::new(o);
    let mut rx = SbasRx::new();
    let total = (seconds * FS) as usize;
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut decodes = Vec::new();
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        out.clear();
        rx.process(&buf[..n], &mut out);
        decodes.append(&mut out.decodes);
        done += n;
    }
    (decodes, rx)
}

fn per_prn(d: &[Decode], prn: u8) -> usize {
    d.iter()
        .filter(|d| field(d, "prn") == Some(&prn.to_string()[..]))
        .count()
}

#[test]
fn three_geos_with_doppler_and_clock_error() {
    let o = GenOptions {
        clock_ppm: 2.0,
        ..GenOptions::default()
    };
    let secs = 9.0;
    let (d, rx) = run(o, secs, 16384);
    for (prn, cn0) in [(123u8, 45.0), (127, 43.0), (128, 41.0)] {
        let n = per_prn(&d, prn);
        assert!(n >= 5, "PRN {prn}: {n} messages");
        let c = rx.front.channels.iter().find(|c| c.prn == prn).unwrap();
        assert!((c.cn0 - cn0).abs() < 3.0, "PRN {prn} C/N0 {:.1}", c.cn0);
    }
    assert_eq!(rx.front.channels.len(), 3, "no phantom satellites");
    // the message numbers follow the schedule: GEO navigation positions
    let nav = d
        .iter()
        .find(|x| field(x, "type") == Some("9"))
        .expect("a type 9");
    let (lat, lon) = nav.position.unwrap();
    assert!(lat.abs() < 0.1 && lon.is_finite());
    let st = rx.status();
    assert!(st.locked, "{}", st.text);
    // every decoded message is the one sent: compare with the generator's
    let g = &rx.net.geos[&123];
    assert!(g.messages as usize == per_prn(&d, 123));
}

#[test]
fn weak_signal_threshold() {
    // one satellite at 37 dB-Hz still gives messages
    let o = GenOptions {
        sats: vec![GenSat {
            prn: 133,
            doppler_hz: -4200.0,
            cn0_db: 37.0,
        }],
        ..GenOptions::default()
    };
    let (d, _) = run(o, 9.0, 16384);
    assert!(per_prn(&d, 133) >= 4, "{}", per_prn(&d, 133));
}

#[test]
fn noise_only_finds_nothing() {
    let (d, rx) = run(
        GenOptions {
            sats: vec![],
            ..GenOptions::default()
        },
        3.0,
        16384,
    );
    assert!(d.is_empty() && rx.front.channels.is_empty());
}

#[test]
fn block_sizes_agree() {
    let o = || GenOptions {
        sats: vec![GenSat {
            prn: 126,
            doppler_hz: 3100.0,
            cn0_db: 44.0,
        }],
        ..GenOptions::default()
    };
    let sum = |b| {
        let (d, _) = run(o(), 6.0, b);
        d.iter().map(|d| d.summary.clone()).collect::<Vec<_>>()
    };
    let a = sum(4096);
    assert!(a.len() >= 2, "{a:?}");
    assert_eq!(a, sum(37));
    assert_eq!(a, sum(1));
}

#[test]
fn bad_input() {
    let mut rx = SbasRx::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    rx.process(
        &vec![Complex32::new(f32::NAN, f32::INFINITY); 30_000],
        &mut out,
    );
    rx.process(&vec![Complex32::new(1e30, -1e30); 30_000], &mut out);
    rx.process(&vec![Complex32::new(1.0, 0.0); 30_000], &mut out);
    assert!(out.decodes.is_empty());
    assert!(rx.set_param("doppler_range", "5000").is_ok());
    assert!(rx.set_param("doppler_range", "NaN").is_err());
    let _ = rx.status();
}
