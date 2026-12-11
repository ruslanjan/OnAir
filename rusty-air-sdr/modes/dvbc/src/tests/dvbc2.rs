// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::common::*;
use crate::c::rx::RxOut;
use crate::c2::bicm::Fec;
use crate::c2::frame::{CARRIER_SPACING, SAMPLE_RATE};
use crate::c2::rx::C2Demod;
use crate::c2::tx::{C2Generator, GenConfig};
use crate::c2::tx::{NotchConfig, PlpConfig};
use rusty_air_sdr_core::Complex32;

pub const TUNE_HZ: f64 = 346e6;

pub fn tune_carrier() -> i64 {
    (TUNE_HZ / CARRIER_SPACING).round() as i64
}

/// Generates `secs`, decodes in blocks of `block`; the number of packets that continue the sent stream.
fn run(cfg: GenConfig, secs: f64, block: usize, center: bool) -> (usize, C2Demod) {
    let (src, sent) = recorded_source();
    let mut src = Some(src);
    let mut g = C2Generator::new(cfg, move |_| {
        src.take().unwrap_or_else(|| Box::new(|| [0x47u8; 188]))
    });
    let mut d = C2Demod::new();
    if center {
        d.set_center_hz(TUNE_HZ);
    }
    let n = (secs * SAMPLE_RATE) as usize;
    let mut x = vec![Complex32::new(0.0, 0.0); n];
    g.generate(&mut x);
    let mut out = Vec::new();
    for c in x.chunks(block) {
        d.feed(c, &mut out);
    }
    let mut got = Vec::new();
    for o in out {
        match o {
            RxOut::Packet(p) => got.push(p),
            RxOut::Loss => {
                assert!(
                    got.is_empty(),
                    "loss after {} packets: {:?}",
                    got.len(),
                    d.status()
                );
            }
        }
    }
    let sent = sent.lock().unwrap();
    eprintln!("{:?}", d.status());
    (check_exact(&sent, &got), d)
}

#[test]
fn c2_default_256qam() {
    let mut c = GenConfig::default_system(1, tune_carrier());
    c.snr_db = 35.0;
    let (n, d) = run(c, 0.6, 8192, true);
    let s = d.status();
    assert_eq!(s.blocks_bad, 0);
    assert!(n > 1000, "{n}");
}

fn fec(fec_type: u8, modulation: u8, cod: u8) -> Fec {
    Fec {
        fec_type,
        modulation,
        cod,
    }
}

fn cfg_with(gi: u8, f: Fec, slice_type: u8, hem: u8, ti: u8, snr: f64) -> GenConfig {
    let mut c = GenConfig::default_system(gi, tune_carrier());
    c.snr_db = snr;
    let s = &mut c.slices[0];
    s.slice_type = slice_type;
    s.fec_header_type = hem;
    s.ti_depth = ti;
    s.plps[0].fec = f;
    c
}

fn assert_clean(n: usize, d: &C2Demod, min: usize) {
    let s = d.status();
    assert_eq!(s.blocks_bad, 0, "{s:?}");
    assert!(n >= min, "{n} packets, {s:?}");
}

#[test]
fn c2_type2_headers_ti_and_16k() {
    // Type 2 robust headers, 64-QAM 4/5 64K, TI 4 symbols, GI 1/128
    let (n, d) = run(cfg_with(0, fec(1, 2, 3), 1, 0, 1, 30.0), 0.5, 8192, true);
    assert_clean(n, &d, 500);
    // Type 2 high efficiency headers, 16-QAM 4/5 16K, TI 8 symbols
    let (n, d) = run(cfg_with(1, fec(0, 1, 3), 1, 1, 2, 22.0), 0.5, 8192, true);
    assert_clean(n, &d, 300);
}

#[test]
fn c2_high_orders() {
    // 1024-QAM 3/4 and 4096-QAM 5/6 (Type 1, 64K), TI 16 symbols for the second
    let (n, d) = run(cfg_with(1, fec(1, 4, 2), 0, 0, 0, 36.0), 0.5, 8192, true);
    assert_clean(n, &d, 1000);
    let (n, d) = run(cfg_with(1, fec(1, 5, 4), 0, 0, 3, 44.0), 0.5, 8192, true);
    assert_clean(n, &d, 1000);
}

#[test]
fn c2_notch_two_plps_offsets() {
    // a notch in the slice, two PLPs in a Type 2 slice (PLP 1 decoded), +37 kHz, +8 ppm, an echo 15 dB down 1 us late
    let mut c = cfg_with(1, fec(1, 3, 2), 1, 0, 0, 33.0);
    let tp = c.slices[0].tune_pos;
    c.notches.push(NotchConfig {
        start: tp / 2,
        width: 3,
    });
    c.slices[0].plps.push(PlpConfig {
        id: 2,
        ts_id: 2,
        ..Default::default()
    });
    c.cfo_hz = 37e3;
    c.clock_ppm = 8.0;
    c.echo_db = 15.0;
    c.echo_us = 1.0;
    c.echo_deg = 40.0;
    let (n, d) = run(c, 0.6, 8192, true);
    assert_clean(n, &d, 400);
    let s = d.status();
    assert_eq!(s.plps.len(), 2);
    assert_eq!(s.l1.as_ref().map(|l| l.notches.len()), Some(1));
}

#[test]
fn c2_negative_offsets_unknown_frequency() {
    // -60 kHz, -6 ppm, 9/10 64-QAM, the absolute carrier index searched over the whole sequence
    let mut c = cfg_with(1, fec(1, 2, 5), 0, 0, 1, 30.0);
    c.cfo_hz = -60e3;
    c.clock_ppm = -6.0;
    let (n, d) = run(c, 0.5, 8192, false);
    assert_clean(n, &d, 500);
    // the spectrum moved down by 26.9 carriers: the centre of the input sees carrier tune + 27
    let tune = tune_carrier() - tune_carrier() % 12;
    assert_eq!(d.status().window_carrier, Some(tune + 27));
}

#[test]
fn c2_block_sizes_agree() {
    let c = cfg_with(1, fec(0, 3, 4), 1, 0, 1, 32.0);
    let (n1, _) = run(c.clone(), 0.3, 1, true);
    let (n37, _) = run(c.clone(), 0.3, 37, true);
    let (n4096, _) = run(c, 0.3, 4096, true);
    assert!(n4096 > 100);
    assert_eq!(n1, n4096);
    assert_eq!(n37, n4096);
}

#[test]
fn c2_garbage_does_not_panic() {
    let mut d = C2Demod::new();
    let mut out = Vec::new();
    d.feed(&[], &mut out);
    let mut s = 3u32;
    let x: Vec<Complex32> = (0..400_000)
        .map(|i| {
            s = s.wrapping_mul(1103515245).wrapping_add(12345);
            match i % 50_000 {
                0 => Complex32::new(f32::NAN, 1.0),
                1 => Complex32::new(f32::INFINITY, 0.0),
                2 => Complex32::new(1e30, -1e30),
                _ => Complex32::new(
                    (s >> 16) as f32 / 65536.0 - 0.5,
                    (s & 0xFFFF) as f32 / 65536.0 - 0.5,
                ),
            }
        })
        .collect();
    for c in x.chunks(5000) {
        d.feed(c, &mut out);
    }
    d.feed(&vec![Complex32::new(0.0, 0.0); 100_000], &mut out);
    d.set_center_hz(f64::NAN);
    d.select_plp(Some(9), Some(200));
    assert!(!d.locked());
}

/// First Es/N0 with every FEC block correct (run with --ignored --nocapture).
#[test]
#[ignore]
fn c2_snr_sweep() {
    for (f, start) in [
        (fec(1, 1, 3), 10.0),
        (fec(1, 2, 1), 13.0),
        (fec(1, 3, 2), 18.0),
        (fec(1, 3, 4), 20.0),
        (fec(1, 4, 2), 22.0),
        (fec(1, 5, 4), 28.0),
        (fec(1, 5, 5), 30.0),
    ] {
        let mut snr: f64 = start;
        loop {
            let c = cfg_with(1, f, 0, 0, 0, snr);
            let (src, _) = recorded_source();
            let mut src = Some(src);
            let mut g = C2Generator::new(c, move |_| src.take().unwrap());
            let mut d = C2Demod::new();
            d.set_center_hz(TUNE_HZ);
            let mut x = vec![Complex32::new(0.0, 0.0); (0.7 * SAMPLE_RATE) as usize];
            g.generate(&mut x);
            let mut out = Vec::new();
            d.feed(&x, &mut out);
            let s = d.status();
            if s.blocks_bad == 0 && s.blocks_ok > 20 {
                eprintln!(
                    "{} {}: {snr:.1} dB (MER {:.1})",
                    crate::c2::bicm::mod_name(f.modulation),
                    crate::c2::bicm::cod_name(f.fec_type, f.cod),
                    s.mer_db
                );
                break;
            }
            snr += 0.5;
            if snr > 50.0 {
                break;
            }
        }
    }
}
