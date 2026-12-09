// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DGPS tests: the message layers against the decoded examples of the public
//! "RTCM SC-104 transmission characteristics of marine DGPS stations" paper,
//! and the generator through noise, offsets and block sizes.

use super::rtcm::{self, Almanac, Body, Header, SatCorr, SatHealth};
use super::*;
use crate::util::Rng;

fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields
        .iter()
        .find(|(a, _)| a == k)
        .map(|(_, v)| v.as_str())
}

/// SNR: carrier power over the noise power in the 4800 Hz band.
fn run(o: GenOptions, seconds: f64, snr_db: f32, block: usize, seed: u64) -> (Vec<Decode>, DgpsRx) {
    let mut g = DgpsGen::new(o);
    let mut rx = DgpsRx::new();
    let mut noise = Rng::new(seed);
    let var = o.amp * o.amp / 10f32.powf(snr_db / 10.0);
    let total = (seconds * FS) as usize;
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut decodes = Vec::new();
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        noise.add_noise(&mut buf[..n], var);
        out.clear();
        rx.process(&buf[..n], &mut out);
        decodes.append(&mut out.decodes);
        done += n;
    }
    (decodes, rx)
}

/// Messages of `bits` (with leading junk) through the MSK demodulator alone.
fn demod_bits(msg: &[u8], offset: f64) -> Vec<rtcm::Message> {
    let mut bits: Vec<u8> = (0..137).map(|i| ((i * 7 + (i >> 3)) & 1) as u8).collect();
    bits.extend_from_slice(msg);
    bits.extend((0..60).map(|i| (i & 1) as u8));
    let sps = FS / 200.0;
    let mut iq = Vec::new();
    let mut ph = 0f64;
    for (k, &b) in bits.iter().enumerate() {
        let n = ((k + 1) as f64 * sps).round() as usize - (k as f64 * sps).round() as usize;
        for _ in 0..n {
            iq.push(Complex32::new(0.5 * ph.cos() as f32, 0.5 * ph.sin() as f32));
            ph += 2.0 * PI * (offset + if b != 0 { 50.0 } else { -50.0 }) / FS;
        }
    }
    let mut d = msk::RateDemod::new(200.0, FS);
    let mut out = Vec::new();
    for c in iq.chunks(BLOCK) {
        out.extend(d.process(c).into_iter().filter_map(|f| match f {
            msk::Frame::Good(m) => Some(m),
            msk::Frame::Damaged(..) => None,
        }));
    }
    out
}

fn one(h: Header, words: &[u32], offset: f64) -> rtcm::Message {
    let mut h = h;
    h.length = words.len() as u8;
    let m = demod_bits(&rtcm::encode_message(&h, words, 0, &mut (0, 0)), offset);
    assert_eq!(m.len(), 1, "{m:?}");
    assert_eq!(m[0].header, h);
    m[0].clone()
}

#[test]
fn paper_type1_example() {
    // Id 815 Type 1 Z 4083 Seq 1: Sat 24 PRC -4.76 m +.012 m/s IOD 207 ...
    let h = Header {
        msg_type: 1,
        station: 815,
        zcount: 4083,
        seq: 1,
        ..Header::default()
    };
    let add = |sat, prc: f64, rrc: f64, iod, udre| SatCorr {
        sat,
        prc_raw: (prc / 0.02).round() as i32,
        rrc_raw: (rrc / 0.002).round() as i32,
        iod,
        udre,
        sf: false,
    };
    let sats = [
        add(24, -4.76, 0.012, 207, 1),
        add(4, 1.66, -0.022, 0, 0),
        add(25, -2.54, 0.050, 120, 1),
        add(1, 4.52, -0.008, 58, 0),
        add(19, -6.62, 0.010, 181, 1),
    ];
    let m = one(h, &rtcm::body_type1(&sats), 12.0);
    let Body::Corrections(s) = m.body else {
        panic!()
    };
    assert_eq!(s.len(), 5);
    assert_eq!(s[0].sat, 24);
    assert!(
        (s[0].prc() + 4.76).abs() < 1e-6 && (s[0].rrc() - 0.012).abs() < 1e-9 && s[0].iod == 207
    );
    assert!(s[1].sat == 4 && (s[1].prc() - 1.66).abs() < 1e-6 && (s[1].rrc() + 0.022).abs() < 1e-9);
    assert!(s[4].sat == 19 && (s[4].prc() + 6.62).abs() < 1e-6 && s[4].iod == 181);
    // scale factor bit, satellite 32 coded as 0
    let big = SatCorr {
        sat: 32,
        sf: true,
        prc_raw: -300,
        rrc_raw: 100,
        iod: 9,
        udre: 0,
    };
    let m = one(h, &rtcm::body_type1(&[big, big, big]), 0.0);
    let Body::Corrections(s) = m.body else {
        panic!()
    };
    assert!(
        s.len() == 3
            && s[0].sat == 32
            && (s[0].prc() + 96.0).abs() < 1e-9
            && (s[0].rrc() - 3.2).abs() < 1e-9
    );
}

#[test]
fn paper_type3_and_type7_examples() {
    let ex = [
        (
            3_705_136.80,
            514_898.59,
            5_148_735.87,
            54.0 + 10.0 / 60.0 + 59.0 / 3600.0,
            7.0 + 54.0 / 60.0 + 42.0 / 3600.0,
            52.2,
        ),
        (
            3_579_683.44,
            508_397.25,
            5_236_838.89,
            55.0 + 33.0 / 60.0 + 28.0 / 3600.0,
            8.0 + 5.0 / 60.0,
            99.9,
        ),
        (
            3_252_028.07,
            277_209.65,
            5_461_558.56,
            59.0 + 18.0 / 60.0 + 24.0 / 3600.0,
            4.0 + 52.0 / 60.0 + 20.0 / 3600.0,
            121.2,
        ),
    ];
    for (x, y, z, la, lo, hh) in ex {
        let h = Header {
            msg_type: 3,
            station: 492,
            zcount: 5021,
            seq: 7,
            ..Header::default()
        };
        let m = one(h, &rtcm::body_type3(x, y, z), -5.0);
        let Body::Position {
            ecef,
            lat,
            lon,
            height,
        } = m.body
        else {
            panic!()
        };
        assert!(
            (ecef[0] - x).abs() < 0.006
                && (ecef[1] - y).abs() < 0.006
                && (ecef[2] - z).abs() < 0.006
        );
        assert!(
            (lat - la).abs() < 1.0 / 3600.0
                && (lon - lo).abs() < 1.0 / 3600.0
                && (height - hh).abs() < 0.2
        );
    }
    // "52°00'n 4°07'e 120 km 287.5 kHz Health 0 Tx 425 200 bps"
    let a = Almanac {
        latitude: 52.0,
        longitude: 4.0 + 7.0 / 60.0,
        range_km: 120,
        frequency_khz: 287.5,
        station: 425,
        bit_rate: 200,
        ..Almanac::default()
    };
    let c = Almanac {
        latitude: -33.9,
        longitude: -151.2,
        range_km: 300,
        frequency_khz: 310.0,
        station: 1023,
        bit_rate: 50,
        sync_type: 1,
        ..Almanac::default()
    };
    let h = Header {
        msg_type: 7,
        station: 469,
        zcount: 5547,
        seq: 3,
        ..Header::default()
    };
    let m = one(h, &rtcm::body_type7(&[a, c]), 3.0);
    let Body::Almanac(v) = m.body else { panic!() };
    assert_eq!(v.len(), 2);
    assert!((v[0].latitude - 52.0).abs() < 0.006 && (v[0].longitude - a.longitude).abs() < 0.006);
    assert!(
        v[0].range_km == 120
            && (v[0].frequency_khz - 287.5).abs() < 1e-9
            && v[0].station == 425
            && v[0].bit_rate == 200
    );
    assert!((v[1].latitude + 33.9).abs() < 0.006 && (v[1].longitude + 151.2).abs() < 0.006);
    assert!(v[1].station == 1023 && v[1].bit_rate == 50 && v[1].sync_type == 1);
}

#[test]
fn types_16_5_6() {
    let h = Header {
        msg_type: 16,
        station: 3,
        zcount: 100,
        ..Header::default()
    };
    let m = one(h, &rtcm::body_type16("HELLO FROM THE BEACON"), 0.0);
    assert_eq!(m.body, Body::Text("HELLO FROM THE BEACON".into()));
    let a = SatHealth {
        sat: 7,
        data_health: 3,
        cn0: 20,
        health_enable: true,
        time_to_unhealthy: 9,
        loss_warning: true,
        ..SatHealth::default()
    };
    let b = SatHealth {
        sat: 32,
        cn0: 31,
        new_nav_data: true,
        iod_link: true,
        ..SatHealth::default()
    };
    let m = one(Header { msg_type: 5, ..h }, &rtcm::body_type5(&[a, b]), 0.0);
    assert_eq!(m.body, Body::Health(vec![a, b]));
    // a null frame needs the next header to follow before it is believed
    let mut prev = (0, 0);
    let mut bits = rtcm::encode_message(&Header { msg_type: 6, ..h }, &[], 0, &mut prev);
    bits.extend(rtcm::encode_message(
        &Header {
            msg_type: 6,
            seq: 1,
            ..h
        },
        &[],
        0,
        &mut prev,
    ));
    let m = demod_bits(&bits, 0.0);
    assert!(!m.is_empty() && m[0].body == Body::Null);
}

fn types(d: &[Decode]) -> Vec<u8> {
    d.iter()
        .filter_map(|d| field(d, "type")?.parse().ok())
        .collect()
}

#[test]
fn generator_through_noise() {
    // 200 bit/s: 30 s holds 13 messages
    let (d, rx) = run(GenOptions::default(), 30.0, 0.0, 4096, 1);
    let t = types(&d);
    assert!(t.len() >= 11, "{t:?}");
    for want in [3, 9, 1, 5, 7, 16] {
        assert!(t.contains(&want), "type {want} missing: {t:?}");
    }
    let p = d.iter().find(|d| field(d, "type") == Some("3")).unwrap();
    let (lat, lon) = p.position.unwrap();
    assert!(
        (lat - 54.6872).abs() < 0.01 && (lon - 25.2797).abs() < 0.01,
        "{lat} {lon}"
    );
    assert!(
        d.iter()
            .all(|d| field(d, "station") == Some("425") && field(d, "bit_rate") == Some("200"))
    );
    let st = rx.status();
    assert!(st.locked && st.text.contains("station 425"), "{}", st.text);
}

#[test]
fn offset_clock_and_rates() {
    // carrier 40 Hz off, bit clock 200 ppm fast, inverted channel, at 100 and 50 bit/s
    for (rate, secs) in [(200.0, 30.0), (100.0, 40.0), (50.0, 60.0)] {
        let o = GenOptions {
            bit_rate: rate,
            offset_hz: 40.0,
            rate_scale: 1.0002,
            inverted: true,
            ..GenOptions::default()
        };
        let (d, rx) = run(o, secs, 3.0, 4096, 2);
        let n = types(&d).len();
        let min = (secs * rate / 600.0) as usize;
        assert!(n >= min, "{rate} bit/s: {n} messages, want {min}");
        assert!(
            d.iter()
                .all(|x| field(x, "bit_rate") == Some(&format!("{rate}")[..]))
        );
        let c = rx
            .demods
            .iter()
            .find(|m| m.bit_rate == rate)
            .unwrap()
            .carrier_hz;
        assert!((c - 40.0).abs() < 5.0, "carrier {c}");
    }
}

#[test]
fn snr_threshold() {
    // carrier over noise in 4800 Hz; Eb/N0 is 13.8 dB more at 200 bit/s
    let (d, _) = run(GenOptions::default(), 30.0, -3.0, 4096, 3);
    assert!(types(&d).len() >= 9, "{:?}", types(&d));
    // noise only: nothing
    let (d, _) = run(
        GenOptions {
            amp: 0.0,
            ..GenOptions::default()
        },
        60.0,
        0.0,
        4096,
        4,
    );
    assert!(d.is_empty(), "{d:?}");
}

#[test]
fn block_sizes_agree() {
    let sum = |b| {
        let (d, _) = run(GenOptions::default(), 12.0, 3.0, b, 5);
        d.iter().map(|d| d.summary.clone()).collect::<Vec<_>>()
    };
    let a = sum(4096);
    assert!(a.len() >= 4);
    assert_eq!(a, sum(1));
    assert_eq!(a, sum(37));
}

#[test]
fn bad_input_and_params() {
    let mut rx = DgpsRx::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    rx.process(
        &vec![Complex32::new(f32::NAN, f32::INFINITY); 10_000],
        &mut out,
    );
    rx.process(&vec![Complex32::new(1e30, -1e30); 10_000], &mut out);
    let mut r = Rng::new(9);
    let junk: Vec<Complex32> = (0..50_000)
        .map(|_| Complex32::new(r.uni() as f32 - 0.5, r.uni() as f32 - 0.5))
        .collect();
    rx.process(&junk, &mut out);
    assert!(out.decodes.is_empty());
    assert!(rx.set_param("bit_rate", "100").is_ok());
    assert!(rx.set_param("bit_rate", "75").is_err());
    assert!(rx.set_param("x", "1").is_err());
    assert_eq!(rx.params()[0].value, "100");
    rx.reset();
    assert_eq!(rx.params()[0].value, "100");
}
