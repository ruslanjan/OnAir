// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The extra links' test scenes through their receivers, with noise and carrier offsets (after tests/xlink). SNR is per sample
//! over the mode's whole input band unless said otherwise.

use super::testsig::*;
use super::*;
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput};

fn snr_db(sigma: f64) -> f64 {
    -10.0 * (2.0 * sigma * sigma).log10()
}

fn feed(id: ModeId, x: &[Complex32], block: usize) -> (Vec<Decode>, rx::XlinkReceiver) {
    let mut rx = receiver(id);
    let mut out = RxOutput::default();
    let mut d = Vec::new();
    for c in x.chunks(block.max(1)) {
        out.clear();
        rx.process(c, &mut out);
        d.append(&mut out.decodes);
    }
    out.clear();
    rx.flush(&mut out);
    d.append(&mut out.decodes);
    (d, rx)
}

fn run(id: ModeId, cfo: f64, sigma: f64, block: usize) -> (Vec<Decode>, rx::XlinkReceiver) {
    let mut x = scene(id, cfo);
    Rng::new(21).add_noise(&mut x, 2.0 * sigma * sigma);
    feed(id, &x, block)
}

fn field<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|f| f.0 == k)
        .map(|f| f.1.as_str())
        .unwrap_or("")
}

fn show(d: &[Decode]) -> Vec<&str> {
    d.iter().map(|x| x.summary.as_str()).collect()
}

#[test]
fn ht_every_mcs_and_gi_with_offsets() {
    for mcs in 0..8 {
        for sgi in [false, true] {
            let cfo = [90e3, -210e3][usize::from(sgi)];
            let mut f: Vec<u8> = (0..100 + mcs * 37)
                .map(|i| (mcs + 1 + i * 3) as u8)
                .collect();
            let c = crate::halow::mac::crc32(&f);
            f.extend(c.to_le_bytes());
            let p = ht::ht_ppdu(&f, mcs, sgi, (0x11 + mcs * 7) as u8);
            let mut x = vec![Complex32::default(); 2000];
            x.extend(p);
            x.resize(x.len() + 2000, Complex32::default());
            for (i, v) in x.iter_mut().enumerate() {
                let ph = 0.7 + 2.0 * std::f64::consts::PI * cfo * i as f64 / ht::RATE;
                *v *= Complex32::new(ph.cos() as f32, ph.sin() as f32);
            }
            Rng::new(mcs as u64).add_noise(&mut x, 2.0 * 0.01 * 0.01);
            let mut rx = ht::HtRx::new();
            let mut out = Vec::new();
            for c in x.chunks(777) {
                rx.feed(c, &mut out);
            }
            assert_eq!(out.len(), 1, "MCS {mcs} sgi {sgi}: {:?}", rx.st);
            assert_eq!(out[0].mpdu, f[..f.len() - 4], "MCS {mcs}");
            assert_eq!((out[0].info.mcs, out[0].info.short_gi), (mcs, sgi));
            assert!(
                (out[0].info.cfo_hz - cfo).abs() < 5e3,
                "{}",
                out[0].info.cfo_hz
            );
        }
    }
}

#[test]
fn wfb_openhd_scene_at_20_db_with_45_khz() {
    let sigma = 0.0707;
    assert!((snr_db(sigma) - 20.0).abs() < 0.1);
    let (d, rx) = run(WFB_ID, 45e3, sigma, 4096);
    let nw = d
        .iter()
        .filter(|x| field(x, "protocol") == "wfb-ng")
        .count();
    let no = d
        .iter()
        .filter(|x| field(x, "protocol") == "OpenHD")
        .count();
    assert_eq!(
        (nw, no, d.len()),
        (1 + 12 + 11 + 12 + 1, 2, 39),
        "{:#?}",
        show(&d)
    );
    assert_eq!(rx.links().len(), 4);
    let a = rx
        .links()
        .iter()
        .find(|l| l.id == "link 123456 port 1")
        .map(|l| (l.count, l.lost));
    assert_eq!(a, Some((36, 13)));
    assert!(
        d.iter().any(|x| x.summary.contains(
            "OpenHD air port 13 frame: MCS 3, long GI, nonce 1234605616436508552, 1200 bytes"
        )),
        "{:#?}",
        show(&d)
    );
    assert!(
        d.iter()
            .any(|x| x.summary.contains("encrypted session key"))
    );
}

#[test]
fn mioty_two_frames_overlapping_at_esn0_8_db() {
    // sigma 2 per component: Es/N0 = 48 / (2 * 4) = 7.8 dB after the matched filter (-9 dB per sample); one frame extended (24 bytes)
    let (d, _) = run(MIOTY_ID, 500.0, 2.0, 4096);
    assert_eq!(d.len(), 2, "{:#?}", show(&d));
    let a = crate::util::hex_compact(&mioty_mpdu(16, 1));
    let b = crate::util::hex_compact(&mioty_mpdu(24, 2));
    assert!(
        d.iter()
            .any(|x| field(x, "hex") == a && field(x, "type") == "uplink UPG1/1"),
        "{:#?}",
        show(&d)
    );
    assert!(
        d.iter()
            .any(|x| field(x, "hex") == b && field(x, "type") == "uplink UPG2/2"),
        "{:#?}",
        show(&d)
    );
    assert!(d.iter().all(|x| field(x, "id") == "short 1234"));
    assert!(
        d[0].summary.contains("short address 1234"),
        "{}",
        d[0].summary
    );
}

#[test]
fn mioty_pattern_groups() {
    // one pattern of each group and the group ends (all 17 take 27 s)
    for p in [0, 7, 8, 15, 16] {
        let m = mioty_mpdu(14 + p % 5, p as u64);
        let t = mioty::SPS as i64;
        let f0 = -12.0 * mioty::CARRIER_STEP + ((p % 3) as f64 - 1.0) * 9000.0 + 37.0 * p as f64;
        let mut x = vec![Complex32::default(); (30 * t + 15000 * t) as usize];
        mioty::add_frame(&mut x, &m, p, mioty::RATE, f0, 30 * t, 0);
        Rng::new(p as u64).add_noise(&mut x, 2.0 * 0.1 * 0.1);
        let (d, _) = feed(MIOTY_ID, &x, 4096);
        assert_eq!(d.len(), 1, "{}: {:#?}", mioty::pattern_name(p), show(&d));
        assert_eq!(field(&d[0], "hex"), crate::util::hex_compact(&m));
        assert_eq!(
            field(&d[0], "type"),
            format!("uplink {}", mioty::pattern_name(p))
        );
    }
}

#[test]
fn nrplus_both_types_at_6_db_with_12_khz() {
    let sigma = 0.354;
    assert!((snr_db(sigma) - 6.0).abs() < 0.1);
    for cfo in [12e3, -40e3] {
        let (d, _) = run(NRPLUS_ID, cfo, sigma, 4096);
        assert_eq!(d.len(), 2, "{:#?}", show(&d));
        assert_eq!(field(&d[0], "id"), "network 5A, RD BEEF");
        assert_eq!(
            field(&d[0], "detail"),
            "Type 1, length 4 subslots, MCS 2, power code 7"
        );
        assert_eq!(field(&d[1], "id"), "network 21, RD 1234");
        assert_eq!(
            field(&d[1], "detail"),
            "Type 2 format 1, to CAFE, length 2 slots, MCS 4, HARQ 5 rv 2, feedback format 1, closed-loop MIMO"
        );
    }
}

#[test]
fn nrplus_coding_round_trip() {
    for h in nr_headers() {
        for mask in [0u16, 0x5555, 0xAAAA] {
            let e = nrplus::pcc_encode(&nrplus::header_bits(&h), mask);
            let s: Vec<f32> = e.iter().map(|&b| if b != 0 { 4.0 } else { -4.0 }).collect();
            assert_eq!(
                nrplus::pcc_decode(&s),
                Some((nrplus::header_bits(&h), mask))
            );
        }
    }
}

#[test]
fn npr_two_rates_at_11_db() {
    let sigma = 0.2;
    assert!((snr_db(sigma) - 11.0).abs() < 0.1);
    let (d, _) = run(NPR_ID, 2e3, sigma, 4096);
    assert_eq!(d.len(), 2, "{:#?}", show(&d));
    assert_eq!(
        d[0].summary,
        "NPR-70 network 5 sync: 500 ksym/s 4GFSK, sync word 45 D2 66, payload whitened"
    );
    assert_eq!(
        d[1].summary,
        "NPR-70 network 12 sync: 100 ksym/s 4GFSK, sync word 45 D2 C3, payload whitened"
    );
}

#[test]
fn winmor_pilot_at_13_db_with_offsets() {
    // sigma 0.15: 13.5 dB over the 12 kHz band (the pilot is a unit carrier), as the C++ test
    assert!((snr_db(0.15) - 13.5).abs() < 0.1);
    for off in [42.0, -83.0, 150.0] {
        let (d, _) = run(WINMOR_ID, off, 0.15, 4096);
        assert_eq!(d.len(), 1, "{off}: {:#?}", show(&d));
        assert!(
            field(&d[0], "detail").contains("tones 1 6 3 4"),
            "{}",
            d[0].summary
        );
        let f: f64 = field(&d[0], "frequency")
            .trim_end_matches(" Hz")
            .parse()
            .unwrap_or(1e9);
        assert!((f - off).abs() <= 6.0, "{f}");
    }
}

#[test]
fn block_sizes_agree() {
    for (id, sigma) in [(NRPLUS_ID, 0.1), (NPR_ID, 0.2), (WINMOR_ID, 0.1)] {
        let a: Vec<String> = run(id, 50.0, sigma, 4096)
            .0
            .into_iter()
            .map(|d| d.summary)
            .collect();
        assert!(!a.is_empty(), "{id:?}");
        for b in [1, 37] {
            let c: Vec<String> = run(id, 50.0, sigma, b)
                .0
                .into_iter()
                .map(|d| d.summary)
                .collect();
            assert_eq!(a, c, "{id:?} block {b}");
        }
    }
}

#[test]
fn noise_gives_nothing() {
    for id in [WFB_ID, MIOTY_ID, NRPLUS_ID, NPR_ID, WINMOR_ID] {
        let n = (rate_of(id) * if id == WFB_ID { 0.02 } else { 0.5 }) as usize;
        let mut x = vec![Complex32::default(); n];
        Rng::new(4).add_noise(&mut x, 2.0 * 0.3 * 0.3);
        let (d, _) = feed(id, &x, 4096);
        assert!(d.is_empty(), "{id:?}: {:#?}", show(&d));
    }
}

#[test]
fn bad_input_does_not_panic() {
    for id in [WFB_ID, MIOTY_ID, NRPLUS_ID, NPR_ID, WINMOR_ID] {
        let mut r = Rng::new(3);
        let x: Vec<Complex32> = (0..60_000)
            .map(|i| match i % 997 {
                0 => Complex32::new(f32::NAN, 1.0),
                1 => Complex32::new(f32::INFINITY, 0.0),
                2 => Complex32::new(1e30, -1e30),
                _ => Complex32::new(r.gauss() as f32, r.gauss() as f32),
            })
            .collect();
        let (_, mut rx) = feed(id, &x, 4096);
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        let _ = rx.status();
    }
}
