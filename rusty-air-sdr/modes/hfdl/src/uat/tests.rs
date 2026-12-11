// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! UAT tests: the DO-282 test vector, frame layouts, FIS-B products, then generated signals through the receiver with
//! carrier offsets, clock errors, other sample rates, noise, and blocks of any size. Simulated signals only.

use super::demod::*;
use super::signal::*;
use super::*;
use crate::util::{Noise, chunks, unhex};
use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};

fn run(rx: &mut UatRx, x: &[Complex32], block: usize) -> Vec<rusty_air_sdr_core::Decode> {
    let mut out = RxOutput::default();
    let mut dec = Vec::new();
    chunks(x, block, |c| {
        out.clear();
        rx.process(c, &mut out);
        dec.append(&mut out.decodes);
    });
    let z = vec![Complex32::default(); 20_000];
    out.clear();
    rx.process(&z, &mut out);
    dec.append(&mut out.decodes);
    dec
}

fn field<'a>(d: &'a rusty_air_sdr_core::Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|f| f.0 == k)
        .map(|f| f.1.as_str())
        .unwrap_or("")
}

/// `n` copies of a basic frame of the DO-282 vector, 2 ms apart.
fn vector_scene(fs: f64, n: usize, cfo: f64, amp: f32, ppm: f64) -> Vec<Complex32> {
    let p = unhex("007E6987D2D74238C1453855F89980C7524F");
    let txs: Vec<Tx> = (0..n)
        .map(|i| Tx {
            time_sec: 0.001 + 0.002 * i as f64 + 1.3e-7 * (i % 5) as f64,
            uplink: false,
            payload: p.clone(),
            cfo,
            amp,
        })
        .collect();
    scene(fs, 0.004 + 0.002 * n as f64, &txs, ppm)
}

#[test]
fn vector_decodes() {
    let raw = RawFrame {
        uplink: false,
        data: unhex("007E6987D2D74238C1453855F89980C7524F"),
        rs_errors: 0,
        time_sec: 1.0,
        level_db: -20.0,
    };
    let d = decode_frame(&raw);
    assert_eq!(d.kind, Kind::Adsb);
    let ac = d.ac.unwrap();
    assert_eq!(ac.icao, 0x7E6987);
    assert!(ac.pos.is_some());
    assert!(d.text.starts_with("HDR:\n MDB Type:          0\n Address:           7E6987 (ICAO address via ADS-B)\nSV:\n"), "{}", d.text);
}

#[test]
fn built_frames_round_trip() {
    for a in demo_aircraft() {
        let m = rusty_air_sdr_uat::downlink::decode_adsb(&long_payload(&a), &MATH);
        assert_eq!(m.address, a.address);
        assert!((m.lat - a.lat).abs() < 1e-4 && (m.lon - a.lon).abs() < 1e-4);
        assert_eq!(m.altitude, a.alt_ft);
        assert_eq!((m.ns_vel as i32, m.ew_vel as i32), (a.ns_kt, a.ew_kt));
        assert_eq!(m.vert_rate as i32, a.vrate_fpm);
        assert_eq!(display::callsign(&m).trim(), a.callsign);
        let t = display::display_adsb(&m);
        assert!(
            t.contains("MS:\n Emitter category:  Light <= 7000kg"),
            "{t}"
        );
        assert!(t.contains("AUXSV:\n Sec. altitude:"), "{t}");
    }
    let u = demo_uplink();
    let m = rusty_air_sdr_uat::uplink::decode_uplink(&u);
    assert_eq!(m.num_info_frames, 2);
    assert_eq!(m.slot_id, 7);
    let t = display::display_uplink(&m, &u[8..]);
    assert!(
        t.contains(" Product ID:        0 (METAR and SPECI) - Text"),
        "{t}"
    );
    assert!(t.contains(" Product time:      17:53"), "{t}");
    // the codewords pass their checks and the interleaving inverts
    let cw = uplink_codeword(&u);
    for b in 0..BLOCKS {
        let mut blk: Vec<u8> = (0..BLOCK_BYTES).map(|i| cw[i * BLOCKS + b]).collect();
        assert_eq!(rs::UPLINK.decode(&mut blk, &[]), Some(0));
        assert_eq!(&blk[..BLOCK_DATA], &u[b * BLOCK_DATA..(b + 1) * BLOCK_DATA]);
    }
}

#[test]
fn dlac_text() {
    // "METAR" in DLAC: M=13 E=5 T=20 A=1 R=18
    let codes = [13u8, 5, 20, 1, 18, 0, 0, 0];
    let mut d = Vec::new();
    for c in codes.chunks(4) {
        let v = ((c[0] as u32) << 18) | ((c[1] as u32) << 12) | ((c[2] as u32) << 6) | c[3] as u32;
        d.extend_from_slice(&v.to_be_bytes()[1..]);
    }
    assert!(display::decode_dlac(&d).starts_with("METAR\x03"));
    assert_eq!(fisb::dlac_to_text(&d), "METAR");
}

#[test]
fn nexrad_blocks() {
    let mut r = Noise::new(1);
    for _ in 0..200 {
        let mut b = demo_nexrad();
        b.block = (r.next_u64() % 100_000) as u32;
        let mut run = 0;
        let mut v = 0;
        for i in 0..128 {
            if run == 0 {
                run = r.next_u64() % 40 + 1;
                v = (r.next_u64() % 8) as u8;
            }
            run -= 1;
            b.bins[i] = v;
        }
        let d = fisb::nexrad_encode_rle(&b, 0, false);
        let mut o = Vec::new();
        assert!(fisb::nexrad_decode(63, &d, &mut o));
        assert_eq!(o.len(), 1);
        assert_eq!((o[0].bins, o[0].block), (b.bins, b.block));
    }
    let mut b = demo_nexrad();
    b.block = 450 * 30 + 12;
    let mut o = Vec::new();
    assert!(fisb::nexrad_decode(
        64,
        &fisb::nexrad_encode_rle(&b, 0, false),
        &mut o
    ));
    assert!(
        (o[0].lat_north - (30.0 * 4.0 + 4.0) / 60.0).abs() < 1e-9
            && (o[0].lon_west - 9.6).abs() < 1e-9
    );
    b.block = 405_001;
    let mut o = Vec::new();
    assert!(fisb::nexrad_decode(
        63,
        &fisb::nexrad_encode_rle(&b, 1, true),
        &mut o
    ));
    assert!(o[0].block == 405_000 && (o[0].lon_size - 8.0).abs() < 1e-9 && o[0].lat_north < 0.0);
    let mut o = Vec::new();
    assert!(fisb::nexrad_decode(64, &[0, 0, 0x64, 0x11, 0x08], &mut o));
    assert_eq!(
        o.iter().map(|b| b.block).collect::<Vec<_>>(),
        [100, 101, 108]
    );
    assert_eq!(o[0].bins[50], 1);
    let mut o = Vec::new();
    assert!(!fisb::nexrad_decode(63, &[0x80, 0, 0, 0xFF], &mut o));
    assert!(!fisb::nexrad_decode(8, &[0x80, 0, 0, 0xFF], &mut o));
}

fn dlac(s: &str) -> Vec<u8> {
    let a = "~ABCDEFGHIJKLMNOPQRSTUVWXYZ~\t~\n| !\"#$%&'()*+,-./0123456789:;<=>?";
    let mut o = Vec::new();
    let mut acc = 0u32;
    let mut n = 0;
    for c in s.chars() {
        acc = (acc << 6) | a.find(c).unwrap() as u32;
        n += 6;
        while n >= 8 {
            o.push((acc >> (n - 8)) as u8);
            n -= 8;
            acc &= (1 << n) - 1;
        }
    }
    if n > 0 {
        o.push((acc << (8 - n)) as u8);
    }
    o
}

#[test]
fn twgo_records() {
    let loc = dlac("LAX");
    let mut tx = vec![0x20, 0x10];
    tx.extend(&loc);
    tx.push(0);
    let body = dlac("NOTAM TFR ACTIVE");
    let len = body.len() + 5;
    let (number, year, status) = (1234u32, 26u32, 1u32);
    tx.extend([
        (len >> 8) as u8,
        len as u8,
        (number >> 6) as u8,
        (((number & 0x3F) << 2) | (year >> 5)) as u8,
        (((year & 31) << 3) | (status << 2)) as u8,
    ]);
    tx.extend(&body);
    let mut ov = Vec::new();
    let t = fisb::twgo_decode(8, &tx, &mut ov).unwrap();
    assert!(t.contains("NOTAM TFR ACTIVE") && t.contains("#1234"), "{t}");
    let mut o = vec![0x80, 0x10];
    o.extend(&loc);
    o.push(0);
    let vlen = 5 + 2 + 2 + 1 + 1 + 12;
    o.extend([
        (vlen >> 2) as u8,
        ((vlen & 3) << 6) as u8,
        99,
        26 << 1,
        3 << 1,
        0,
        0,
        0,
        0xE0 | 15,
        3,
        1,
    ]);
    let mut vtx = |lon: f64, lat: f64, alt: i32| {
        let lon = if lon < 0.0 { lon + 360.0 } else { lon };
        let lat = if lat < 0.0 { lat + 180.0 } else { lat };
        let lo = (lon * 524288.0 / 360.0).round() as u32;
        let la = (lat * 524288.0 / 360.0).round() as u32;
        let a = (alt / 100) as u32;
        o.extend([
            (lo >> 11) as u8,
            (lo >> 3) as u8,
            (((lo & 7) << 5) | (la >> 14)) as u8,
            (la >> 6) as u8,
            (((la & 63) << 2) | (a >> 8)) as u8,
            a as u8,
        ]);
    };
    vtx(-118.4, 33.9, 3000);
    vtx(-118.3, 34.1, 5000);
    let mut ov = Vec::new();
    assert!(fisb::twgo_decode(11, &o, &mut ov).is_some());
    assert_eq!(ov.len(), 1);
    assert!(
        ov[0].report_number == 99
            && ov[0].record_id == 4
            && ov[0].pts.len() == 2
            && ov[0].object_type == 14
    );
    assert!(
        (ov[0].pts[0].lon + 118.4).abs() < 0.002
            && (ov[0].pts[0].lat - 33.9).abs() < 0.002
            && ov[0].pts[0].alt_ft == 3000
    );
    let mut bad = tx.clone();
    bad[6] = 0x7F;
    assert!(fisb::twgo_decode(8, &bad, &mut Vec::new()).is_none());
}

/// The demonstration scene: every aircraft, its call sign and position, the uplink's products and NEXRAD block.
#[test]
fn demo_scene_decodes() {
    let x = demo_scene(WORK_RATE);
    let mut rx = UatRx::default();
    let d = run(&mut rx, &x, 4096);
    assert_eq!(
        d.len(),
        7,
        "{:?}",
        d.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
    let ac = rx.aircraft();
    assert_eq!(ac.len(), 3);
    let a = &ac[&0xADF00D];
    assert_eq!(a.callsign, "UAL42");
    assert_eq!(a.alt_ft, Some(17000));
    let (la, lo) = a.pos.unwrap();
    assert!((la - 40.1).abs() < 1e-4 && (lo + 105.0).abs() < 1e-4);
    assert!(ac[&0x123456].tisb);
    let p = rx.products();
    assert_eq!(p[0], ("METAR".to_owned(), DEMO_METAR.to_owned()));
    assert_eq!(rx.nexrad_blocks(), 1);
    let up = d.iter().find(|d| field(d, "kind") == "FIS-B").unwrap();
    assert!(up.position.is_some());
    assert_eq!(field(up, "slot"), "7");
    assert!(
        d.iter()
            .filter(|d| field(d, "kind") == "ADS-B")
            .all(|d| d.position.is_some())
    );
}

#[test]
fn rates_offsets_and_clock() {
    let n = 10;
    for fs in [WORK_RATE, 2.0e6, 2.4e6, 4e6] {
        for (cfo, ppm) in [(0.0, 0.0), (50e3, 50.0), (-50e3, -50.0)] {
            let x = vector_scene(fs, n, cfo, 0.3, ppm);
            let mut rx = UatRx::new(fs);
            let got = run(&mut rx, &x, 4096).len();
            assert_eq!(got, n, "{fs} S/s, {cfo} Hz, {ppm} ppm");
        }
    }
    // a weak input level: 1e-3 of full scale
    let mut x = vector_scene(WORK_RATE, n, 10e3, 1e-3, 0.0);
    Noise::new(2).add(&mut x, 1e-6 / 10f64.powf(2.0) * (WORK_RATE / 1.3e6));
    assert!(run(&mut UatRx::default(), &x, 4096).len() >= n - 1);
}

/// Frames decoded at an SNR in 1.3 MHz, with and without erasures.
fn at_snr(snr: f64, soft: bool, seed: u64) -> usize {
    let n = 20;
    let mut x = vector_scene(WORK_RATE, n, 20e3, 0.1, 0.0);
    Noise::new(seed).add(&mut x, 0.01 / 10f64.powf(snr / 10.0) * (WORK_RATE / 1.3e6));
    let mut rx = UatRx::default();
    rx.demod_mut().soft = soft;
    run(&mut rx, &x, 4096).len()
}

#[test]
fn noise_threshold() {
    // 12 dB in 1.3 MHz: nearly every frame
    let got: usize = (1..=3).map(|s| at_snr(12.0, true, s)).sum();
    assert!(got >= 57, "12 dB: {got} of 60");
    // 8 dB: the erasures recover more than the hard decoder
    let soft: usize = (1..=3).map(|s| at_snr(8.0, true, 100 + s)).sum();
    let hard: usize = (1..=3).map(|s| at_snr(8.0, false, 100 + s)).sum();
    assert!(
        soft >= hard && soft >= 30,
        "8 dB: soft {soft} hard {hard} of 60"
    );
    // uplink at 14 dB
    let mut x = scene(
        WORK_RATE,
        0.01,
        &[Tx {
            time_sec: 0.001,
            uplink: true,
            payload: demo_uplink(),
            cfo: 3000.0,
            amp: 0.1,
        }],
        0.0,
    );
    Noise::new(4).add(&mut x, 0.01 / 10f64.powf(1.4) * (WORK_RATE / 1.3e6));
    assert_eq!(run(&mut UatRx::default(), &x, 4096).len(), 1);
    // noise alone: nothing
    for soft in [false, true] {
        let mut x = vec![Complex32::default(); (WORK_RATE * 0.4) as usize];
        Noise::new(9).add(&mut x, 0.01);
        let mut rx = UatRx::default();
        rx.demod_mut().soft = soft;
        assert_eq!(run(&mut rx, &x, 4096).len(), 0);
    }
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let x = demo_scene(WORK_RATE);
    let mut first: Option<Vec<String>> = None;
    for b in [1, 37, 4096] {
        let d: Vec<String> = run(&mut UatRx::default(), &x, b)
            .iter()
            .map(|d| d.summary.clone())
            .collect();
        assert_eq!(d.len(), 7);
        if let Some(f) = &first {
            assert_eq!(f, &d, "block {b}");
        }
        first = Some(d);
    }
}

#[test]
fn junk_frames_do_not_panic() {
    let mut r = Noise::new(3);
    for n in [0usize, 1, 17, 18, 34, 100, 432] {
        for _ in 0..50 {
            let data: Vec<u8> = (0..n).map(|_| r.next_u64() as u8).collect();
            for uplink in [false, true] {
                if n == 0 && !uplink {
                    continue;
                }
                let d = decode_frame(&RawFrame {
                    uplink,
                    data: data.clone(),
                    rs_errors: 0,
                    time_sec: 0.0,
                    level_db: 0.0,
                });
                let _ = d.summary.len();
            }
            let _ = fisb::twgo_decode(8, &data, &mut Vec::new());
            let _ = fisb::nexrad_decode(64, &data, &mut Vec::new());
            let _ = display::decode_dlac(&data);
        }
    }
}
