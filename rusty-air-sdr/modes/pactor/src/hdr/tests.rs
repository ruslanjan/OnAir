// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! STANAG 4539: the generator through the receiver.

use super::*;
use crate::testutil::{abuse, feed, lines, samples};

const MSG: &[u8] = b"STANAG 4539 TEST: the quick brown fox jumps over the lazy dog 0123456789";

fn signal(
    bps: u32,
    frames: u32,
    snr: f64,
    cfo: f64,
    ppm: f64,
    echo_db: Option<f64>,
) -> Vec<Complex32> {
    let cfg = HdrGenCfg {
        lead_sec: 0.3,
        tail_sec: 0.3,
        ..HdrGenCfg::new(bps, frames)
    };
    let mut x = gen_high_rate(&cfg, &bytes_to_bits(MSG));
    if let Some(e) = echo_db {
        // a second path 1 ms later
        let g = 10f32.powf(e as f32 / 20.0);
        let d = 24;
        for i in (d..x.len()).rev() {
            let v = x[i - d];
            x[i] += v * g;
        }
    }
    let n = x.len();
    let opt = LoopOpt {
        snr_db: Some(snr),
        cfo_hz: cfo,
        ppm,
        gap_sec: 0.5,
        ..default_opt()
    };
    samples(&mut HdrGen(LoopGen::new(x, &opt)), n + (0.2 * FS) as usize)
}

fn check(bps: u32, frames: u32, snr: f64, cfo: f64, ppm: f64, echo: Option<f64>) {
    let what = format!("{bps} bit/s {frames} frames {snr} dB {cfo:+} Hz {ppm:+} ppm echo {echo:?}");
    let x = signal(bps, frames, snr, cfo, ppm, echo);
    let mut rx = HdrReceiver::new();
    let r = feed(&mut rx, &x, 4096);
    let l = lines(&r.decodes);
    let want = format!("message: {}", String::from_utf8_lossy(MSG));
    assert_eq!(l, vec![want], "{what}");
    let d = &r.decodes[0];
    assert!(
        d.fields
            .iter()
            .any(|(k, v)| k == "end" && v == "end of message"),
        "{what}"
    );
    assert!(
        d.fields
            .iter()
            .any(|(k, v)| k == "mode" && v.starts_with(&format!("{bps} bit/s"))),
        "{what}: {:?}",
        d.fields
    );
}

#[test]
fn rates_with_noise_and_offsets() {
    // SNR in 3 kHz over the transmission
    check(3200, 9, 11.0, 0.0, 0.0, None);
    check(4800, 3, 18.0, 75.0, 0.0, None);
    check(6400, 1, 24.0, 12.0, -40.0, None);
    check(8000, 3, 28.0, -30.0, 40.0, None);
    check(9600, 9, 28.0, -75.0, 0.0, None);
    check(12800, 1, 35.0, 20.0, 0.0, None);
}

#[test]
fn echo_through_the_equaliser() {
    check(3200, 3, 25.0, 10.0, 0.0, Some(-6.0));
    check(4800, 1, 25.0, -10.0, 20.0, Some(-3.0));
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let x = signal(6400, 1, 30.0, 5.0, 0.0, None);
    let mut want = None;
    for b in [1usize, 37, 4096] {
        let mut rx = HdrReceiver::new();
        let l: Vec<String> = feed(&mut rx, &x, b)
            .decodes
            .iter()
            .map(|d| format!("{} {:?}", d.summary, d.fields))
            .collect();
        assert_eq!(l.len(), 1, "block {b}: {l:?}");
        match &want {
            None => want = Some(l),
            Some(w) => assert_eq!(w, &l, "block {b}"),
        }
    }
}

#[test]
fn noise_and_garbage_do_not_panic() {
    abuse(&mut HdrReceiver::new(), FS);
    let mut rng = rusty_air_sdr_mode_hfutil::common::Rng::new(8);
    let noise: Vec<Complex32> = (0..(FS * 6.0) as usize)
        .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
        .collect();
    let l = lines(&feed(&mut HdrReceiver::new(), &noise, 4096).decodes);
    assert!(l.is_empty(), "{l:?}");
}

#[test]
fn very_long_interleaver_and_reinserted_preamble() {
    // 72 frames: the block ends at the reinserted preamble; a 3200 bit/s one-frame message of 80 frames crosses it
    check(9600, 72, 30.0, 15.0, 0.0, None);
    let long: Vec<u8> = (0..80 * 48 - 10)
        .map(|i| b"0123456789 ABCDEFGHIJ "[i % 22])
        .collect();
    let x = gen_high_rate(&HdrGenCfg::new(3200, 1), &bytes_to_bits(&long));
    let opt = LoopOpt {
        snr_db: Some(20.0),
        ..default_opt()
    };
    let n = x.len() + (0.2 * FS) as usize;
    let s = samples(&mut HdrGen(LoopGen::new(x, &opt)), n);
    let r = feed(&mut HdrReceiver::new(), &s, 4096);
    let got: Vec<u8> = r
        .decodes
        .iter()
        .flat_map(|d| {
            let h = &d.fields.iter().find(|(k, _)| k == "hex").unwrap().1;
            (0..h.len() / 2).map(move |i| u8::from_str_radix(&h[2 * i..2 * i + 2], 16).unwrap())
        })
        .collect();
    assert_eq!(got, long);
}

#[test]
fn stanag_5066_pdus() {
    let pdu = rusty_air_sdr_mode_hfutil::serial::make_5066_non_arq(b"HELLO 5066 OVER 4539", 0x1234, 0x5678);
    let x = gen_high_rate(&HdrGenCfg::new(4800, 1), &bytes_to_bits(&pdu));
    let n = x.len() + (0.2 * FS) as usize;
    let s = samples(&mut HdrGen(LoopGen::new(x, &default_opt())), n);
    let l = lines(&feed(&mut HdrReceiver::new(), &s, 4096).decodes);
    assert!(
        l.iter()
            .any(|s| s.starts_with("STANAG 5066") && s.contains("CRC ok")),
        "{l:?}"
    );
}
