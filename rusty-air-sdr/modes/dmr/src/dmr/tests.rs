// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! DMR tests: generator -> noise -> receiver; frequency and clock offsets; direct mode; bad input; block sizes.

use super::signal::{ALIAS1, CALL1, CALL2, CSBK_IDS, LRRP, SMS};
use super::{DmrGen, DmrReceiver, GenOptions};
use crate::common::{Rng, add_noise};
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};

/// SNR: carrier power over the noise power in 12.5 kHz.
pub fn run(opt: GenOptions, seconds: f64, snr_db: f32, block: usize) -> (Vec<Decode>, DmrReceiver) {
    run_with(opt, seconds, snr_db, block, false)
}

/// As `run`; `mirror`: the spectrum mirrored (I and Q swapped).
fn run_with(
    opt: GenOptions,
    seconds: f64,
    snr_db: f32,
    block: usize,
    mirror: bool,
) -> (Vec<Decode>, DmrReceiver) {
    let amp = opt.amp;
    let mut g = DmrGen::new(opt);
    let mut rx = DmrReceiver::new();
    let mut rng = Rng::new(99);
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

fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields
        .iter()
        .find(|(a, _)| a == k)
        .map(|(_, v)| v.as_str())
}

fn has(d: &[Decode], s: &str) -> bool {
    d.iter().any(|x| x.summary.contains(s))
}

fn check_bs(d: &[Decode]) {
    let sums: Vec<&str> = d.iter().map(|x| x.summary.as_str()).collect();
    assert!(
        has(
            d,
            &format!("Slot 1: group call {} -> TG {}", CALL1.0, CALL1.1)
        ),
        "{sums:#?}"
    );
    assert!(
        has(d, &format!("talker alias {}: {ALIAS1}", CALL1.0)),
        "{sums:#?}"
    );
    assert!(
        has(
            d,
            &format!(
                "Slot 1: unit to unit call {} -> {}, encrypted",
                CALL2.0, CALL2.1
            )
        ),
        "{sums:#?}"
    );
    assert!(
        has(
            d,
            &format!("Slot 1: end of group call {} -> TG {}", CALL1.0, CALL1.1)
        ),
        "{sums:#?}"
    );
    assert!(
        has(
            d,
            &format!("Slot 2: message {} -> TG {}: {}", SMS.0, SMS.1, SMS.2)
        ),
        "{sums:#?}"
    );
    assert!(
        has(
            d,
            &format!(
                "Slot 2: CSBK unit to unit voice request {} -> {}",
                CSBK_IDS.0, CSBK_IDS.1
            )
        ),
        "{sums:#?}"
    );
    let pos = d
        .iter()
        .find(|x| x.summary.contains("position"))
        .expect("no position");
    let (la, lo) = pos.position.unwrap();
    assert!((la - LRRP.2).abs() < 1e-4 && (lo - LRRP.3).abs() < 1e-4);
    // the call end counts the voice frames (4 superframes: the alias needs two pieces, every second superframe)
    let end = d
        .iter()
        .find(|x| x.summary.contains("end of group call"))
        .unwrap();
    assert_eq!(field(end, "voice_frames"), Some("72"), "{}", end.summary);
    assert_eq!(field(end, "alias"), Some(ALIAS1));
    // nothing wrong: every decode is one of the things sent
    for x in d {
        let s = &x.summary;
        let ok = s.contains(&CALL1.0.to_string())
            || s.contains(&CALL2.0.to_string())
            || s.contains(&SMS.0.to_string())
            || s.contains(&format!("position {}", LRRP.0))
            || s.contains(&CSBK_IDS.0.to_string());
        assert!(ok, "unexpected decode {s}");
    }
}

#[test]
fn base_station_clean() {
    let (d, rx) = run(GenOptions::default(), 7.0, 30.0, 4096);
    check_bs(&d);
    assert!(rx.status().locked);
    assert!(rx.status().text.contains("CC 1"), "{}", rx.status().text);
    let (_ok, bad, _) = rx.counts();
    assert!(bad < 5, "bad bursts {bad}");
}

/// A mirrored spectrum (I and Q swapped) is found from bursts that fail their checks and read turned over; a signal
/// the right way round is never turned over, not even near the decoding limit.
#[test]
fn mirrored_spectrum() {
    let (d, rx) = run_with(GenOptions::default(), 10.0, 30.0, 4096, true);
    assert!(rx.inverted());
    let sums: Vec<&str> = d.iter().map(|x| x.summary.as_str()).collect();
    assert!(
        has(&d, &format!("talker alias {}: {ALIAS1}", CALL1.0)),
        "{sums:#?}"
    );
    assert!(
        has(
            &d,
            &format!("Slot 2: message {} -> TG {}: {}", SMS.0, SMS.1, SMS.2)
        ),
        "{sums:#?}"
    );
    assert!(rx.status().text.contains("CC 1"), "{}", rx.status().text);
    for snr in [30.0, 12.0, 6.0] {
        let (_, rx) = run(GenOptions::default(), 7.0, snr, 4096);
        assert!(!rx.inverted(), "turned over at {snr} dB");
    }
}

#[test]
fn base_station_noise_9db() {
    let (d, _) = run(GenOptions::default(), 7.0, 9.0, 4096);
    check_bs(&d);
}

/// Weak signals: everything decodes at 7 dB; at 5 dB, with the carrier 1 kHz off, the calls, the message and the CSBK
/// still do (the soft decision decoders, the narrow channel filter and the carrier tracking; the hard decision
/// receiver gave a part of them at 7 dB).
#[test]
fn base_station_weak() {
    let (d, _) = run(GenOptions::default(), 7.0, 7.0, 4096);
    check_bs(&d);
    let opt = GenOptions {
        offset_hz: 1000.0,
        ppm: 30.0,
        ..GenOptions::default()
    };
    let (d, rx) = run(opt, 7.0, 5.0, 4096);
    let sums: Vec<&str> = d.iter().map(|x| x.summary.as_str()).collect();
    for want in [
        format!("Slot 1: group call {} -> TG {}", CALL1.0, CALL1.1),
        format!("Slot 1: unit to unit call {} -> {}", CALL2.0, CALL2.1),
        format!("Slot 2: message {} -> TG {}: {}", SMS.0, SMS.1, SMS.2),
        format!("Slot 2: CSBK unit to unit voice request {}", CSBK_IDS.0),
    ] {
        assert!(has(&d, &want), "{want}: {sums:#?}");
    }
    // the receiver has moved most of the way to the carrier
    assert!(
        (rx.carrier_offset_hz() - 1000.0).abs() < 300.0,
        "{}",
        rx.carrier_offset_hz()
    );
}

#[test]
fn offsets() {
    let opt = GenOptions {
        offset_hz: 1200.0,
        ppm: 80.0,
        ..GenOptions::default()
    };
    let (d, _) = run(opt, 7.0, 20.0, 4096);
    check_bs(&d);
    let opt = GenOptions {
        offset_hz: -900.0,
        ppm: -80.0,
        ..GenOptions::default()
    };
    let (d, _) = run(opt, 7.0, 20.0, 4096);
    check_bs(&d);
}

#[test]
fn direct_mode() {
    let opt = GenOptions {
        direct: true,
        ..GenOptions::default()
    };
    let (d, rx) = run(opt, 8.0, 20.0, 4096);
    let sums: Vec<&str> = d.iter().map(|x| x.summary.as_str()).collect();
    assert!(
        has(
            &d,
            &format!("Slot 1: group call {} -> TG {}", CALL1.0, CALL1.1)
        ),
        "{sums:#?}"
    );
    assert!(
        has(&d, &format!("talker alias {}: {ALIAS1}", CALL1.0)),
        "{sums:#?}"
    );
    assert!(
        has(
            &d,
            &format!("unit to unit call {} -> {}, encrypted", CALL2.0, CALL2.1)
        ),
        "{sums:#?}"
    );
    assert!(
        rx.status().text.contains("direct mode"),
        "{}",
        rx.status().text
    );
}

#[test]
fn low_snr_no_wrong_decodes() {
    let (d, _) = run(GenOptions::default(), 5.0, 3.0, 4096);
    for x in &d {
        let s = &x.summary;
        let ok = s.contains(&CALL1.0.to_string())
            || s.contains(&CALL2.0.to_string())
            || s.contains(&SMS.0.to_string())
            || s.contains(&format!("position {}", LRRP.0))
            || s.contains(&CSBK_IDS.0.to_string())
            || s.contains("IDs not received");
        assert!(ok, "wrong decode {s}");
    }
}

#[test]
fn block_sizes_same() {
    let sums = |b| -> Vec<String> {
        run(GenOptions::default(), 4.0, 25.0, b)
            .0
            .into_iter()
            .map(|d| d.summary)
            .collect()
    };
    let a = sums(4096);
    assert!(a.len() >= 4, "{a:?}");
    assert_eq!(a, sums(37));
    assert_eq!(a, sums(1));
}

#[test]
fn bad_input() {
    let mut rx = DmrReceiver::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut r = Rng::new(5);
    let v: Vec<Complex32> = (0..48_000)
        .map(|_| Complex32::new(r.gauss(), r.gauss()))
        .collect();
    rx.process(&v, &mut out);
    let v = vec![Complex32::new(f32::NAN, f32::INFINITY); 5000];
    rx.process(&v, &mut out);
    let v = vec![Complex32::new(1e30, -1e30); 5000];
    rx.process(&v, &mut out);
    let v = vec![Complex32::new(0.0, 0.0); 5000];
    rx.process(&v, &mut out);
    assert!(out.decodes.is_empty());
    let _ = rx.status();
}

/// Real Capacity Plus recordings (403.825 MHz) carry CSBKs with FID 0x10, opcode 0x3E: they are named as in the C++ receiver.
#[test]
fn vendor_csbk_names() {
    use super::rx::vendor_csbk_name;
    assert_eq!(
        vendor_csbk_name(0x10, 0x3E),
        Some("Capacity Plus: channel status")
    );
    assert_eq!(vendor_csbk_name(0x10, 0x01), Some("Capacity Plus"));
    assert_eq!(
        vendor_csbk_name(0x06, 0x03),
        Some("Connect Plus: voice grant")
    );
    assert_eq!(vendor_csbk_name(0, 0x04), None);
}

#[test]
fn voice_to_codec_clear_calls_only() {
    let n = std::sync::Arc::new(std::sync::atomic::AtomicU64::new(0));
    let _g = crate::common::test_codec::install("ambe2", 12, n.clone());
    let (d, rx) = run(GenOptions::default(), 12.0, 30.0, 4096);
    let frames = |enc: &str| -> u64 {
        d.iter()
            .filter(|x| x.summary.contains("end of") && field(x, "encrypted") == Some(enc))
            .filter_map(|x| field(x, "voice_frames")?.parse::<u64>().ok())
            .sum()
    };
    let (clear, enc) = (frames("no"), frames("yes"));
    let got = n.load(std::sync::atomic::Ordering::Relaxed);
    assert!(clear > 0 && enc > 0, "clear {clear}, encrypted {enc}");
    // every frame of the clear calls (the first burst of a call may come before its header), none of the encrypted call
    assert!(
        got <= clear && got + 6 >= clear,
        "decoded {got}, clear {clear}, encrypted {enc}"
    );
    assert_eq!(rx.voice_frames_decoded(), got);
}

/// F9: the live status tables (sync, colour code, carrier offset, SNR, BER, time slots, talkgroups, voice codec).
#[test]
fn live_status_tables() {
    let opt = GenOptions {
        offset_hz: 600.0,
        ..GenOptions::default()
    };
    let mut g = DmrGen::new(opt);
    let mut rx = DmrReceiver::new();
    let mut rng = Rng::new(4);
    let mut buf = vec![Complex32::default(); 4800];
    let mut out = RxOutput::default();
    let mut tables = Vec::new();
    for _ in 0..200 {
        g.generate(&mut buf);
        add_noise(&mut rng, &mut buf, 0.25 * 0.25 / 100.0 * 3.84);
        out.clear();
        Receiver::process(&mut rx, &buf, &mut out);
        tables.append(&mut out.tables);
    }
    let last = |k: &str| tables.iter().rev().find(|t| t.key == k).cloned();
    let st = last("dmr_status").expect("status table");
    let item = |k: &str| {
        st.rows
            .iter()
            .find(|r| r[0] == k)
            .map(|r| r[1].clone())
            .unwrap_or_default()
    };
    assert_eq!(item("Sync"), "locked and decoding", "{:?}", st.rows);
    assert_eq!(item("Link"), "base station");
    assert_eq!(item("Colour code"), "1");
    let cfo: f32 = item("Carrier offset")
        .trim_end_matches(" Hz")
        .parse()
        .unwrap();
    assert!((cfo - 600.0).abs() < 100.0, "{cfo}");
    let dev: f32 = item("Deviation (outer)")
        .split(' ')
        .next()
        .unwrap()
        .parse()
        .unwrap();
    assert!((dev - 1944.0).abs() < 300.0, "{dev}");
    assert!(item("SNR").ends_with(" dB"));
    assert!(item("BER (repaired bits)").ends_with(" %"));
    assert!(item("Voice codec").starts_with("AMBE+2"));
    let sl = last("dmr_slots").expect("slot table");
    assert_eq!(sl.rows.len(), 2);
    assert!(sl.rows.iter().any(|r| r[8] != "0"), "{:?}", sl.rows);
    let gr = last("dmr_groups").expect("talkgroup table");
    assert!(
        gr.rows.iter().any(|r| r[0] == format!("TG {}", CALL1.1)),
        "{:?}",
        gr.rows
    );
}
