// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! TETRA tests: generator -> noise -> receiver; offsets; bad input; block sizes.

use super::phy::RATE;
use super::signal::{CARRIER, CC, LA, MCC, MNC, TIME_TEXT, TRAFFIC_TS};
use super::{GenOptions, TetraGen, TetraReceiver};
use crate::common::{Rng, add_noise};
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};

/// SNR in the 25 kHz channel.
pub fn run(
    opt: GenOptions,
    seconds: f64,
    snr_db: f32,
    block: usize,
) -> (Vec<Decode>, TetraReceiver) {
    run_with(opt, seconds, snr_db, block, false)
}

/// As `run`; `mirror`: the spectrum mirrored (I and Q swapped).
fn run_with(
    opt: GenOptions,
    seconds: f64,
    snr_db: f32,
    block: usize,
    mirror: bool,
) -> (Vec<Decode>, TetraReceiver) {
    let amp = opt.amp;
    let mut g = TetraGen::new(opt);
    let mut rx = TetraReceiver::new();
    let mut rng = Rng::new(5);
    let var = amp * amp / 10f32.powf(snr_db / 10.0) * (RATE as f32 / 25_000.0);
    let total = (seconds * RATE) as usize;
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut dec = Vec::new();
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        add_noise(&mut rng, &mut buf[..n], var);
        if mirror {
            buf[..n].iter_mut().for_each(|v| *v = v.conj());
        }
        out.clear();
        Receiver::process(&mut rx, &buf[..n], &mut out);
        dec.append(&mut out.decodes);
        done += n;
    }
    (dec, rx)
}

fn has(d: &[Decode], s: &str) -> bool {
    d.iter().any(|x| x.summary.contains(s))
}

fn check(d: &[Decode], rx: &TetraReceiver) {
    let s: Vec<&str> = d.iter().map(|x| x.summary.as_str()).collect();
    assert!(
        has(
            d,
            &format!("TETRA cell MCC {MCC} MNC {MNC}, colour code {CC}")
        ),
        "{s:#?}"
    );
    assert!(
        has(d, &format!("TETRA SYSINFO: LA {LA}, carrier {CARRIER} (")),
        "{s:#?}"
    );
    assert!(has(d, "air interface encryption"), "{s:#?}");
    assert!(has(d, "TETRA neighbour cell 1: carrier 3704"), "{s:#?}");
    assert!(has(d, "TETRA neighbour cell 2: carrier 3710"), "{s:#?}");
    assert!(has(d, &format!("TETRA network time {TIME_TEXT}")), "{s:#?}");
    for x in d {
        let t = &x.summary;
        let ok = t.contains(&format!("MCC {MCC} MNC {MNC}"))
            || t.contains(&format!("LA {LA}, carrier {CARRIER}"))
            || t.contains("neighbour cell 1: carrier 3704")
            || t.contains("neighbour cell 2: carrier 3710")
            || t.contains(TIME_TEXT);
        assert!(ok, "unexpected {t}");
    }
    let (ok, _bad, enc, traffic) = rx.counts();
    assert!(ok > 20, "{:?}", rx.counts());
    assert!(enc > 0, "{:?}", rx.counts());
    assert!(
        traffic[TRAFFIC_TS - 1] > 0
            && traffic
                .iter()
                .enumerate()
                .all(|(i, &n)| i == TRAFFIC_TS - 1 || n == 0),
        "{traffic:?}"
    );
    assert!(rx.status().locked);
}

#[test]
fn clean() {
    let (d, rx) = run(GenOptions::default(), 5.0, 30.0, 4096);
    check(&d, &rx);
    assert_eq!(rx.counts().1, 0, "{:?}", rx.counts());
}

/// A mirrored spectrum (I and Q swapped) decodes as well as the right one, with the carrier off tune; a signal the
/// right way round is not turned at the decoding limit.
#[test]
fn mirrored_spectrum() {
    let opt = GenOptions {
        offset_hz: 1500.0,
        ..GenOptions::default()
    };
    let (d, rx) = run_with(opt.clone(), 5.0, 6.0, 4096, true);
    check(&d, &rx);
    assert!(rx.mirrored);
    assert!((rx.cfo_hz + 1500.0).abs() < 100.0, "{}", rx.cfo_hz);
    let (_, rx) = run(opt, 5.0, 2.0, 4096);
    assert!(!rx.mirrored);
}

#[test]
fn noise() {
    let (d, rx) = run(GenOptions::default(), 5.0, 6.0, 4096);
    check(&d, &rx);
}

/// 3.5 dB in 25 kHz, where the differential detector with one decoding pass lost nearly every block: the coherent
/// detector and the iteration with the channel decoder keep most of them.
#[test]
fn weak_signal() {
    let (d, rx) = run(GenOptions::default(), 8.0, 3.5, 4096);
    check(&d, &rx);
    let (clean, ..) = run(GenOptions::default(), 8.0, 40.0, 4096).1.counts();
    let (ok, ..) = rx.counts();
    assert!(ok * 10 >= clean * 8, "{ok} of {clean} blocks");
}

/// The same with the carrier off tune and the sample clock off.
#[test]
fn weak_signal_off_tune() {
    let opt = GenOptions {
        offset_hz: 1500.0,
        ppm: 30.0,
        ..GenOptions::default()
    };
    let (d, rx) = run(opt.clone(), 8.0, 4.0, 4096);
    check(&d, &rx);
    let (clean, ..) = run(opt, 8.0, 40.0, 4096).1.counts();
    let (ok, ..) = rx.counts();
    assert!(ok * 10 >= clean * 8, "{ok} of {clean} blocks");
}

#[test]
fn offsets() {
    let (d, rx) = run(
        GenOptions {
            offset_hz: 1200.0,
            ppm: 50.0,
            ..GenOptions::default()
        },
        5.0,
        20.0,
        4096,
    );
    check(&d, &rx);
    let (d, rx) = run(
        GenOptions {
            offset_hz: -800.0,
            ppm: -50.0,
            ..GenOptions::default()
        },
        5.0,
        20.0,
        4096,
    );
    check(&d, &rx);
}

#[test]
fn low_snr_nothing_wrong() {
    let (d, _) = run(GenOptions::default(), 4.0, 2.0, 4096);
    for x in &d {
        let t = &x.summary;
        assert!(
            t.contains(&format!("MCC {MCC} MNC {MNC}"))
                || t.contains(&format!("LA {LA}"))
                || t.contains("neighbour cell")
                || t.contains(TIME_TEXT),
            "{t}"
        );
    }
}

#[test]
fn block_sizes_same() {
    let key = |d: &[Decode]| d.iter().map(|x| x.summary.clone()).collect::<Vec<_>>();
    let a = key(&run(GenOptions::default(), 3.0, 15.0, 1).0);
    let b = key(&run(GenOptions::default(), 3.0, 15.0, 37).0);
    let c = key(&run(GenOptions::default(), 3.0, 15.0, 4096).0);
    assert!(!a.is_empty());
    assert_eq!(a, b);
    assert_eq!(a, c);
}

#[test]
fn bad_input() {
    let mut rx = TetraReceiver::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut rng = Rng::new(3);
    let v: Vec<Complex32> = (0..300_000)
        .map(|_| Complex32::new(rng.gauss(), rng.gauss()))
        .collect();
    rx.process(&v, &mut out);
    let w: Vec<Complex32> = (0..200_000)
        .map(|i| match i % 5 {
            0 => Complex32::new(f32::NAN, 0.0),
            1 => Complex32::new(f32::INFINITY, -1.0),
            2 => Complex32::new(1e30, 1e30),
            _ => Complex32::new(0.0, 0.0),
        })
        .collect();
    rx.process(&w, &mut out);
    assert!(!rx.status().locked || out.decodes.is_empty());
}

/// A radio's DC spike (local oscillator leak) on a carrier at the centre of the capture: the receiver must remove it
/// before the frequency estimate, else the fourth-power estimate is pulled off and no slot is found.
#[test]
fn dc_spike_on_carrier() {
    let opt = GenOptions::default();
    let amp = opt.amp;
    let dc = Complex32::new(amp, amp);
    let mut g = TetraGen::new(opt);
    let mut rx = TetraReceiver::new();
    let mut rng = Rng::new(9);
    let var = amp * amp / 10f32.powf(2.0) * (RATE as f32 / 25_000.0);
    let mut buf = vec![Complex32::default(); 4096];
    let mut out = RxOutput::default();
    let mut d = Vec::new();
    for _ in 0..(3.0 * RATE / 4096.0) as usize {
        g.generate(&mut buf);
        add_noise(&mut rng, &mut buf, var);
        for v in buf.iter_mut() {
            *v += dc;
        }
        out.clear();
        Receiver::process(&mut rx, &buf, &mut out);
        d.append(&mut out.decodes);
    }
    assert!(
        has(
            &d,
            &format!("TETRA cell MCC {MCC} MNC {MNC}, colour code {CC}")
        ),
        "{:?} {:?}",
        d.iter().map(|x| &x.summary).collect::<Vec<_>>(),
        rx.counts()
    );
}

/// The first second of a real recording (392.775 MHz, a cell of MCC 401 MNC 11), resampled to 72 kHz with the
/// recording's DC spike kept: the carrier sits on the spike (tests/data/README.md).
#[test]
fn real_recording_with_dc() {
    // the recording is not in git (*.cs8 is ignored): the test is skipped where the file is missing
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/data/tetra_392775_72k_dc.cs8"
    );
    let Ok(raw) = std::fs::read(path) else {
        eprintln!("skipped: {path} is missing");
        return;
    };
    let iq: Vec<Complex32> = raw
        .chunks_exact(2)
        .map(|c| Complex32::new(f32::from(c[0] as i8) / 128.0, f32::from(c[1] as i8) / 128.0))
        .collect();
    let mut rx = TetraReceiver::new();
    let mut out = RxOutput::default();
    Receiver::process(&mut rx, &iq, &mut out);
    let s: Vec<&str> = out.decodes.iter().map(|x| x.summary.as_str()).collect();
    assert!(
        has(&out.decodes, "TETRA cell MCC 401 MNC 11, colour code 43"),
        "{s:#?} {:?}",
        rx.counts()
    );
    let (ok, bad, _, _) = rx.counts();
    assert!(ok >= 50 && bad <= 2, "{:?}", rx.counts());
}
