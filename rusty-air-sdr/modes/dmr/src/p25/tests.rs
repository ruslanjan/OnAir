// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! P25 tests: generator -> noise -> receiver; offsets; bad input; block sizes.

use super::signal::{CALL1, CALL2, CALL3, LLID};
use super::{GenOptions, P25Gen, P25Receiver};
use crate::common::{Rng, add_noise};
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};

pub fn run(opt: GenOptions, seconds: f64, snr_db: f32, block: usize) -> (Vec<Decode>, P25Receiver) {
    let amp = opt.amp;
    let mut g = P25Gen::new(opt);
    let mut rx = P25Receiver::new();
    let mut rng = Rng::new(7);
    let var = amp * amp / 10f32.powf(snr_db / 10.0) * (48_000.0 / 12_500.0);
    let total = (seconds * 48_000.0) as usize;
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut dec = Vec::new();
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        add_noise(&mut rng, &mut buf[..n], var);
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

fn check(d: &[Decode]) {
    let s: Vec<&str> = d.iter().map(|x| x.summary.as_str()).collect();
    assert!(has(d, "NET_STS_BCST WACN BEE00 system 3A1"), "{s:#?}");
    assert!(has(d, "RFSS_STS_BCST system 3A1, RFSS 1, site 2"), "{s:#?}");
    assert!(has(d, "ADJ_STS_BCST system 3A1, RFSS 1, site 3"), "{s:#?}");
    assert!(
        has(d, "IDEN_UP 1: base 851.00625 MHz, spacing 12.50 kHz"),
        "{s:#?}"
    );
    assert!(
        has(
            d,
            &format!(
                "GRP_V_CH_GRANT {} -> TG {} on channel 1-114",
                CALL1.0, CALL1.1
            )
        ),
        "{s:#?}"
    );
    assert!(
        has(d, &format!("group call {} -> TG {}", CALL1.0, CALL1.1)),
        "{s:#?}"
    );
    assert!(
        has(
            d,
            &format!(
                "end of group call {} -> TG {}, 2.0 s, 90 voice frames",
                CALL1.0, CALL1.1
            )
        ),
        "{s:#?}"
    );
    assert!(
        has(
            d,
            &format!(
                "end of group call {} -> TG {}, encrypted, AES-256",
                CALL2.0, CALL2.1
            )
        ),
        "{s:#?}"
    );
    assert!(
        has(
            d,
            &format!("unit to unit call {} -> {}, emergency", CALL3.0, CALL3.1)
        ),
        "{s:#?}"
    );
    assert!(
        has(d, &format!("data packet to LLID {LLID}, SAP 4")),
        "{s:#?}"
    );
    let end = d
        .iter()
        .find(|x| {
            x.summary
                .contains(&format!("end of group call {}", CALL1.0))
        })
        .unwrap();
    assert!(end.summary.contains("90 voice frames"), "{}", end.summary);
    for x in d {
        let t = &x.summary;
        let ok = t.contains("_STS_")
            || t.contains("IDEN_UP")
            || t.contains("GRANT")
            || t.contains(&CALL1.0.to_string())
            || t.contains(&CALL2.0.to_string())
            || t.contains(&CALL3.0.to_string())
            || t.contains(&LLID.to_string());
        assert!(ok, "unexpected {t}");
    }
}

#[test]
fn clean() {
    let (d, rx) = run(GenOptions::default(), 9.0, 30.0, 4096);
    check(&d);
    assert!(rx.counts().1 == 0, "{:?}", rx.counts());
}

#[test]
fn noise() {
    let (d, _) = run(GenOptions::default(), 9.0, 10.0, 4096);
    check(&d);
}

#[test]
fn offsets() {
    let (d, _) = run(
        GenOptions {
            offset_hz: 1500.0,
            ppm: 100.0,
            ..GenOptions::default()
        },
        9.0,
        20.0,
        4096,
    );
    check(&d);
    let (d, _) = run(
        GenOptions {
            offset_hz: -1000.0,
            ppm: -100.0,
            ..GenOptions::default()
        },
        9.0,
        20.0,
        4096,
    );
    check(&d);
}

#[test]
fn low_snr_nothing_wrong() {
    let (d, _) = run(GenOptions::default(), 9.0, 3.0, 4096);
    for x in &d {
        let t = &x.summary;
        let ok = t.contains("_STS_")
            || t.contains("IDEN_UP")
            || t.contains("GRANT")
            || t.contains(&CALL1.0.to_string())
            || t.contains(&CALL2.0.to_string())
            || t.contains(&CALL3.0.to_string())
            || t.contains(&LLID.to_string())
            || t.contains("link control not received");
        assert!(ok, "wrong {t}");
    }
}

#[test]
fn block_sizes_same() {
    let f = |b| -> Vec<String> {
        run(GenOptions::default(), 4.0, 25.0, b)
            .0
            .into_iter()
            .map(|d| d.summary)
            .collect()
    };
    let a = f(4096);
    assert!(a.len() > 5);
    assert_eq!(a, f(37));
    assert_eq!(a, f(1));
}

#[test]
fn bad_input() {
    let mut rx = P25Receiver::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut r = Rng::new(9);
    let v: Vec<Complex32> = (0..48_000)
        .map(|_| Complex32::new(r.gauss(), r.gauss()))
        .collect();
    rx.process(&v, &mut out);
    rx.process(&vec![Complex32::new(f32::NAN, 1.0); 3000], &mut out);
    rx.process(&vec![Complex32::new(1e38, 1e38); 3000], &mut out);
    assert!(out.decodes.is_empty());
}

#[test]
fn voice_to_codec_clear_calls_only() {
    let n = std::sync::Arc::new(std::sync::atomic::AtomicU64::new(0));
    let _g = crate::common::test_codec::install("imbe", 23, n.clone());
    let (d, rx) = run(GenOptions::default(), 12.0, 30.0, 4096);
    let field = |x: &Decode, k: &str| {
        x.fields
            .iter()
            .find(|(a, _)| a == k)
            .map(|(_, v)| v.clone())
    };
    let frames = |enc: &str| -> u64 {
        d.iter()
            .filter(|x| {
                x.summary.contains("end of") && field(x, "encrypted").as_deref() == Some(enc)
            })
            .filter_map(|x| field(x, "voice_frames")?.parse::<u64>().ok())
            .sum()
    };
    let (clear, enc) = (frames("no"), frames("yes"));
    let got = n.load(std::sync::atomic::Ordering::Relaxed);
    assert!(clear > 0 && enc > 0, "clear {clear}, encrypted {enc}");
    assert!(
        got > 0 && got <= clear && got + 18 >= clear,
        "decoded {got}, clear {clear}, encrypted {enc}"
    );
    assert_eq!(rx.voice_frames_decoded(), got);
}
