// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the aviation, rail and road modes: protocol vectors, then generated signals with noise, offsets and clock errors.
//! Signals are simulated except the end-of-train recording of PyEOT.

use super::*;
use crate::util::{Noise, chunks, mix};
use onair_core::{Complex32, Receiver, RxOutput};

fn run_blocks(rx: &mut AvRx, x: &[Complex32], block: usize, fs: f64) {
    let mut out = RxOutput::default();
    chunks(x, block, |c| {
        out.clear();
        rx.process(c, &mut out);
    });
    let tail = vec![Complex32::default(); (fs * 0.3) as usize];
    rx.process(&tail, &mut out);
}
fn run(mut rx: AvRx, x: &[Complex32], fs: f64) -> AvRx {
    run_blocks(&mut rx, x, 4096, fs);
    rx
}
fn kinds(rx: &AvRx) -> Vec<String> {
    rx.rows()
        .iter()
        .map(|r| format!("{} {} {}", r.kind, r.id, r.text))
        .collect()
}
fn noisy(mut x: Vec<Complex32>, snr_db: f64, seed: u64) -> Vec<Complex32> {
    Noise::new(seed).add_snr(&mut x, snr_db, 1.0);
    x
}

// ---------------------------------------------------------------- EOT

fn eot_rx() -> AvRx {
    AvRx::new(crate::EOT, "eot", eot::RATE, Box::new(eot::Eot::new()))
}

#[test]
fn eot_bch_repairs_two_bits() {
    let bits = eot::eot_frame_bits(&eot::eot_data_bits(&eot::EotFields::default()), 69);
    let body: [u8; 63] = bits[80..].try_into().unwrap();
    let mut b2 = body;
    b2[3] ^= 1;
    b2[50] ^= 1;
    assert_eq!(eot::eot_check(&mut b2), Some(2));
    assert_eq!(b2[..45], body[..45]);
    let mut ok = body;
    assert_eq!(eot::eot_check(&mut ok), Some(0));
}

#[test]
fn eot_fields_and_noise() {
    for psi in [0, 45, 127] {
        for kind in [0, 7] {
            let f = eot::EotFields {
                psi,
                kind,
                unit: 1 + psi * 1000,
                conf: (kind == 7) as u8,
                ..Default::default()
            };
            let rx = run(eot_rx(), &eot::scene(eot::RATE, &[f], 0.05, 0.0), eot::RATE);
            assert_eq!(rx.good(), 1, "psi {psi} type {kind}");
            assert!(rx.rows()[0].text.contains(&format!("{psi} psi")));
            assert_eq!(rx.rows()[0].id, format!("{:05}", f.unit));
        }
    }
    // carrier offset and clock error
    for cfo in [-4000.0, 2500.0] {
        for ppm in [-200.0, 200.0] {
            let mut x = eot::scene(eot::RATE, &[eot::EotFields::default()], 0.05, ppm);
            let mut p = 0.0;
            mix(&mut x, cfo, eot::RATE, &mut p);
            assert_eq!(
                run(eot_rx(), &x, eot::RATE).good(),
                1,
                "cfo {cfo} ppm {ppm}"
            );
        }
    }
    // 12 dB in 12.5 kHz: SNR in 48 kHz is 12 - 5.8 dB
    for s in 1..=5 {
        let x = noisy(
            eot::scene(eot::RATE, &[eot::EotFields::default()], 0.05, 0.0),
            12.0 - 10.0 * (48000.0f64 / 12500.0).log10(),
            s,
        );
        assert_eq!(run(eot_rx(), &x, eot::RATE).good(), 1, "seed {s}");
    }
    // back to back
    let v: Vec<_> = (0..4)
        .map(|i| eot::EotFields {
            unit: 100 + i,
            ..Default::default()
        })
        .collect();
    assert_eq!(
        run(eot_rx(), &eot::scene(eot::RATE, &v, 0.01, 0.0), eot::RATE).good(),
        4
    );
    let x = noisy(vec![Complex32::default(); 48000 * 5], 0.0, 7);
    assert_eq!(run(eot_rx(), &x, eot::RATE).good(), 0);
}

#[test]
fn eot_real_recording() {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../../tests/avroad/data/demo3eot.wav"
    );
    let Ok(b) = std::fs::read(path) else {
        eprintln!("skipped: {path} not found");
        return;
    };
    let mut x = Vec::new();
    let mut p = 0.0f64;
    for &v in &b[44..] {
        let a = (v as f64 - 128.0) / 128.0;
        p += 2.0 * std::f64::consts::PI * 3000.0 * a / 48000.0;
        x.push(Complex32::new(p.cos() as f32, p.sin() as f32));
    }
    let rx = run(eot_rx(), &x, eot::RATE);
    assert!(rx.good() >= 3, "{} frames: {:?}", rx.good(), kinds(&rx));
}

// ---------------------------------------------------------------- ERMES

fn ermes_rx() -> AvRx {
    AvRx::new(
        crate::ERMES,
        "ermes",
        ermes::RATE,
        Box::new(ermes::Ermes::new()),
    )
}

#[test]
fn ermes_code_and_text() {
    assert_eq!(ermes::ermes_encode(1), 0b000000000000000001101011001101);
    assert_eq!(
        ermes::ermes_encode(0x3FFFF),
        0b111111111111111111110001001011
    );
    let w = ermes::ermes_encode(0x12345) ^ (1 << 3) ^ (1 << 20);
    assert_eq!(ermes::ermes_decode(w), Some((0x12345, 2)));
    assert_eq!(ermes::ermes_decode(w ^ (1 << 28)), None);
    assert_eq!(
        ermes::ermes_message_text(2, &ermes::ermes_alpha("HELLO")),
        "HELLO"
    );
}

#[test]
fn ermes_batches() {
    for (cfo, ppm) in [(0.0, 0.0), (-1500.0, 50.0), (1200.0, -50.0)] {
        let mut x = ermes::test_scene(ermes::RATE, ppm);
        let mut p = 0.0;
        mix(&mut x, cfo, ermes::RATE, &mut p);
        let rx = run(ermes_rx(), &x, ermes::RATE);
        let r = kinds(&rx);
        assert_eq!(rx.good(), 1, "cfo {cfo} ppm {ppm}: {r:?}");
        assert_eq!(r.len(), 3, "{r:?}");
        assert_eq!(rx.rows()[1].text, "HELLO WORLD");
        assert_eq!(rx.rows()[1].id, (0x2ABCD5u32).to_string());
        assert!(rx.rows()[0].text.starts_with("1234567890"), "{r:?}");
        assert_eq!(rx.rows()[2].text, "1000 200 30 ");
        assert!(rx.facts().get("network").contains(
            "country 40 operator 2 area 5, cycle 12 subsequence 3 batch E, zone 3 hour 18 day 21"
        ));
    }
    // 20 dB in 25 kHz
    for s in 1..=3 {
        let x = noisy(ermes::test_scene(ermes::RATE, 0.0), 20.0, s);
        assert_eq!(run(ermes_rx(), &x, ermes::RATE).good(), 1, "seed {s}");
    }
    let x = noisy(vec![Complex32::default(); 25000 * 4], 0.0, 2);
    assert_eq!(run(ermes_rx(), &x, ermes::RATE).good(), 0);
}

// ---------------------------------------------------------------- OGN

fn ogn_rx(fs: f64) -> AvRx {
    AvRx::new(crate::OGN, "ogn", fs, Box::new(ogn::Ogn::new(fs)))
}

#[test]
fn ogn_format_and_repair() {
    let p = ogn::ogn_packet(0x123456, 1, 54.68, 25.28, 1500);
    assert_eq!(ogn::ogn_parity_errors(&p), 0);
    let mut q = p;
    q[3] ^= 1;
    assert!(ogn::ogn_parity_errors(&q) > 0);
    let o = ogn::ogn_parse(&p);
    assert_eq!(
        (o.address, o.addr_type, o.acft_type, o.alt_m),
        (0x123456, 3, 1, 1500)
    );
    assert!((o.lat - 54.68).abs() < 0.002 && (o.lon - 25.28).abs() < 0.002);
    assert!((o.speed_ms - 12.3).abs() < 0.01 && (o.heading_deg - 180.0).abs() < 0.2);
    assert!(o.addr_parity_ok);
    let p = ogn::ogn_packet(0xABCDEF, 7, -33.9, 151.2, 800);
    let mut soft = [0f32; 208];
    for i in 0..208 {
        soft[i] = if (p[i / 8] >> (7 - i % 8)) & 1 != 0 {
            1.0
        } else {
            -1.0
        };
    }
    for nb in 1..=4 {
        let mut q = p;
        let mut s = soft;
        for i in 0..nb {
            let k = 7 + i * 37;
            q[k / 8] ^= 1 << (7 - k % 8);
            s[k] = -s[k] * 0.1;
        }
        assert!(ogn::ogn_repair(&mut q, &s, 30) && q == p, "{nb} bits");
    }
}

#[test]
fn ogn_signals() {
    let fs = 1e6;
    let a = ogn::ogn_packet(0x111111, 1, 54.0, 25.0, 1000);
    let b = ogn::ogn_packet(0x222222, 7, 55.0, 24.0, 2000);
    for chan in [-100e3, 100e3] {
        for (cfo, ppm) in [(0.0, 0.0), (-20e3, 40.0), (15e3, -40.0)] {
            let x = ogn::ogn_scene(fs, chan + cfo, &[a], ppm, 0.02);
            let rx = run(ogn_rx(fs), &x, fs);
            assert_eq!(rx.good(), 1, "chan {chan} cfo {cfo} ppm {ppm}");
        }
    }
    // a different centre: the capture holds the channel at another offset
    let x = ogn::ogn_scene(2e6, 868.2e6 - 868.875e6, &[a], 0.0, 0.02);
    let mut rx = ogn_rx(2e6);
    rx.set_tuning(868.875e6, 0.0);
    let rx = run(rx, &x, 2e6);
    assert_eq!(rx.good(), 1);
    // inverted spectrum
    let x: Vec<_> = ogn::ogn_scene(fs, 100e3, &[a], 0.0, 0.02)
        .iter()
        .map(|v| v.conj())
        .collect();
    assert_eq!(run(ogn_rx(fs), &x, fs).good(), 1);
    // 14 dB in 200 kHz
    for s in 1..=4 {
        let x = noisy(
            ogn::ogn_scene(fs, 100e3, &[a], 0.0, 0.02),
            14.0 - 10.0 * (fs / 200e3).log10(),
            s,
        );
        assert_eq!(run(ogn_rx(fs), &x, fs).good(), 1, "seed {s}");
    }
    // two at once on the two channels
    let mut x = ogn::ogn_scene(fs, -100e3, &[a], 0.0, 0.02);
    let y = ogn::ogn_scene(fs, 100e3, &[b], 0.0, 0.02);
    for (u, v) in x.iter_mut().zip(y) {
        *u += v;
    }
    let rx = run(ogn_rx(fs), &x, fs);
    assert_eq!(rx.good(), 2);
    assert!(rx.rows().iter().all(|r| r.pos.is_some()));
    let x = noisy(vec![Complex32::default(); 2_000_000], 0.0, 3);
    assert_eq!(run(ogn_rx(fs), &x, fs).good(), 0);
}

// ---------------------------------------------------------------- FANET

fn fanet_rx(fs: f64) -> AvRx {
    AvRx::new(crate::FANET, "fanet", fs, Box::new(fanet::Fanet::new(fs)))
}

#[test]
fn fanet_format() {
    let p = fanet::fanet_track(0x11, 0x2233, 47.5, -8.25, 1200);
    let f = fanet::fanet_parse(&p);
    assert!(
        f.valid
            && f.kind == 1
            && f.manufacturer == 0x11
            && f.device == 0x2233
            && f.alt_m == 1200
            && f.aircraft_type == 1
    );
    let (la, lo) = f.pos.unwrap();
    assert!((la - 47.5).abs() < 2e-5 && (lo + 8.25).abs() < 3e-5);
    assert!(
        (f.speed_kmh - 20.0).abs() < 0.01
            && (f.climb_ms - 1.2).abs() < 0.01
            && (f.heading_deg - 90.0).abs() < 0.01
    );
    assert_eq!(
        fanet::fanet_parse(&[2, 1, 2, 0, b'B', b'o', b'b']).text,
        "name: Bob"
    );
    let m = fanet::fanet_parse(&[0x83, 1, 2, 0, 0x20, 9, 8, 7, 0, b'h', b'i']);
    assert!(
        m.unicast && m.dest_manufacturer == 9 && m.dest_device == 0x0708 && m.text == "message: hi"
    );
    let s = fanet::fanet_parse(&[
        4, 1, 2, 0, 0xE0, 0x10, 0x20, 0x30, 0x10, 0x20, 0x30, 40, 64, 10, 20,
    ]);
    assert!(
        s.pos.is_some() && s.text.contains("internet gateway") && s.text.contains("20.0 C"),
        "{}",
        s.text
    );
    assert!(!fanet::fanet_parse(&[2, 1]).valid);
}

#[test]
fn fanet_signals() {
    let fs = 1e6;
    for (cfo, ppm) in [(0.0, 0.0), (-30e3, 30.0), (25e3, -30.0)] {
        let x = fanet::fanet_iq(
            fs,
            &[fanet::fanet_track(1, 77, 54.0, 25.0, 900)],
            250e3,
            cfo,
            ppm,
        );
        let rx = run(fanet_rx(fs), &x, fs);
        assert_eq!(rx.good(), 1, "cfo {cfo} ppm {ppm}");
        assert!(rx.rows()[0].pos.is_some());
    }
    // the 500 kHz zone
    let x = fanet::fanet_iq(
        fs,
        &[fanet::fanet_track(1, 88, 40.0, -100.0, 900)],
        500e3,
        0.0,
        0.0,
    );
    let mut rx = fanet_rx(fs);
    rx.set_tuning(920.8e6, 0.0);
    assert_eq!(run(rx, &x, fs).good(), 1);
    // -4 dB in 250 kHz
    for s in 1..=3 {
        let x = noisy(
            fanet::fanet_iq(
                fs,
                &[fanet::fanet_track(1, 77, 54.0, 25.0, 900)],
                250e3,
                2000.0,
                0.0,
            ),
            -4.0 - 10.0 * (fs / 250e3).log10(),
            s,
        );
        assert_eq!(run(fanet_rx(fs), &x, fs).good(), 1, "seed {s}");
    }
    let x = noisy(vec![Complex32::default(); 1_000_000], 0.0, 3);
    assert_eq!(run(fanet_rx(fs), &x, fs).good(), 0);
}

// ---------------------------------------------------------------- radar

fn radar_rx(weather: bool, fs: f64) -> AvRx {
    AvRx::new(
        crate::MRADAR,
        "radar",
        fs,
        Box::new(radar::Radar::new(weather, fs)),
    )
}
fn scene(
    fs: f64,
    secs: f64,
    beam: fn(f64) -> radar::Beam,
    pri: fn(u64) -> f64,
    seed: u64,
) -> Vec<Complex32> {
    let mut x = vec![Complex32::default(); (fs * secs) as usize];
    radar::RadarScene::new(fs, beam, pri, seed).fill(&mut x);
    x
}

#[test]
fn marine_radar() {
    let fs = 1e6;
    let x = scene(fs, 2.5 * 5.2, radar::marine_beam, |_| 1e-3, 1);
    let rx = run(radar_rx(false, fs), &x, fs);
    let f = rx.facts();
    assert!(f.headline.starts_with("rotation 2.5"), "{}", f.headline);
    assert!(f.get("PRF").starts_with("1000 Hz"), "{}", f.get("PRF"));
    let bw: f64 = f
        .get("beamwidth")
        .split(' ')
        .next()
        .unwrap()
        .parse()
        .unwrap_or(0.0);
    assert!(bw > 1.2 && bw < 5.0, "beamwidth {bw}");
    // weak: main lobe 18 dB over the noise, no sidelobes
    fn weak(_t: f64) -> radar::Beam {
        radar::Beam {
            peak_db: 18.0,
            side_db: -40.0,
            ..radar::marine_beam(0.0)
        }
    }
    let x = scene(fs, 12.5, weak, |_| 1.0 / 1500.0, 3);
    assert!(
        run(radar_rx(false, fs), &x, fs)
            .facts()
            .headline
            .starts_with("rotation")
    );
    let x = noisy(vec![Complex32::default(); 4_000_000], 0.0, 11);
    let rx = run(radar_rx(false, fs), &x, fs);
    assert_eq!(rx.good(), 0);
}

#[test]
fn weather_radar() {
    let fs = 1e6;
    let x = scene(
        fs,
        6.0 * 8.5,
        radar::weather_beam,
        |i| {
            if i % 2 == 1 {
                1.0 / 900.0
            } else {
                1.0 / 1200.0
            }
        },
        4,
    );
    let mut rx = radar_rx(true, fs);
    run_blocks(&mut rx, &x, 65536, fs);
    let f = rx.facts();
    assert!(
        f.headline.starts_with("rotation 6.0") || f.headline.starts_with("rotation 5.9"),
        "{}",
        f.headline
    );
    assert!(f.get("PRF").starts_with("dual"), "{}", f.get("PRF"));
    let sp = f.get("scan pattern");
    assert!(
        sp.contains(" 1 volumes") || sp.contains(" 2 volumes"),
        "{sp}"
    );
}

#[test]
fn sweep_series() {
    let mut s = radar::SweepSeries::default();
    let pk = [38.0, 34.0, 30.0, 26.0, 38.0, 34.0];
    let flags: Vec<bool> = pk
        .iter()
        .enumerate()
        .map(|(i, &p)| s.push(6.0 * i as f64, p))
        .collect();
    assert_eq!(flags, [false, false, false, false, true, false]);
    for i in 0..500 {
        s.push(100.0 + i as f64, 30.0);
    }
    assert_eq!(s.sweeps().len(), radar::SweepSeries::KEEP);
    s.clear();
    assert!(!s.push(0.0, 50.0));
}

// ---------------------------------------------------------------- OFDM structure

fn ofdm_rx(nu: detect::Numerology) -> AvRx {
    AvRx::new(
        crate::LDACS,
        nu.name,
        nu.rate,
        Box::new(detect::OfdmDetect::new(nu)),
    )
}

#[test]
fn ofdm_structure() {
    let cases = [
        (detect::LDACS, 0.0, 1.0),
        (detect::AEROMACS, 5e-3, 0.6),
        (detect::CV2X, 0.0, 1.0),
    ];
    for (nu, frame, duty) in cases {
        for (cfo, snr) in [(0.0, 25.0), (2000.0, 5.0)] {
            let n = (nu.rate * 0.3) as usize;
            let x = noisy(detect::ofdm_signal(&nu, n, frame, duty, cfo, 3), snr, 4);
            let rx = run(ofdm_rx(nu), &x, nu.rate);
            let f = rx.facts();
            assert!(rx.good() > 0, "{} cfo {cfo} snr {snr}: {:?}", nu.name, f);
            if cfo != 0.0 {
                let g: f64 = f
                    .get("carrier offset")
                    .split(' ')
                    .next()
                    .unwrap()
                    .parse()
                    .unwrap();
                assert!((g - cfo).abs() < 200.0, "{} cfo {g}", nu.name);
            }
        }
        let x = noisy(vec![Complex32::default(); (nu.rate * 0.3) as usize], 0.0, 5);
        assert_eq!(run(ofdm_rx(nu), &x, nu.rate).good(), 0, "{} noise", nu.name);
    }
    let nu = detect::AEROMACS;
    let x = noisy(
        detect::ofdm_signal(&nu, (nu.rate * 0.5) as usize, 5e-3, 0.6, 0.0, 2),
        20.0,
        2,
    );
    let rx = run(ofdm_rx(nu), &x, nu.rate);
    assert!(
        rx.facts().get("frame structure").starts_with("bursts"),
        "{:?}",
        rx.facts()
    );
    // wrong numerology: AeroMACS-shaped OFDM at the LDACS rate
    let wrong = detect::Numerology {
        nfft: 512,
        ncp: 64,
        ..detect::LDACS
    };
    let x = noisy(
        detect::ofdm_signal(&wrong, 250_000, 0.0, 1.0, 0.0, 2),
        20.0,
        2,
    );
    assert_eq!(
        run(ofdm_rx(detect::LDACS), &x, detect::LDACS.rate).good(),
        0
    );
}

// ---------------------------------------------------------------- GBAS, DSRC

#[test]
fn gbas_bursts() {
    let fs = gbas::RATE;
    let mk = || AvRx::new(crate::GBAS, "gbas", fs, Box::new(gbas::Gbas::new()));
    let mut x = gbas::gbas_scene(fs, &[1, 3, 5], 10, 2);
    let mut p = 0.0;
    mix(&mut x, 500.0, fs, &mut p);
    Noise::new(2).add_snr(&mut x, 20.0, 0.5);
    let rx = run(mk(), &x, fs);
    let h = rx.facts().headline;
    assert!(rx.good() >= 25, "{} {h}", rx.good());
    assert!(h.starts_with("3 of 8") && h.contains("10 500"), "{h}");
    let x = noisy(
        gbas::gbas_scene(fs, &[0, 1, 2, 3, 4, 5, 6, 7], 6, 3),
        15.0,
        3,
    );
    assert!(run(mk(), &x, fs).facts().headline.starts_with("8 of 8"));
    let x = noisy(vec![Complex32::default(); 300_000], 0.0, 4);
    assert_eq!(run(mk(), &x, fs).good(), 0);
}

#[test]
fn dsrc_frames() {
    let f = dsrc::dsrc_test_frames();
    let mut v = f[1].clone();
    let c = dsrc::dsrc_fcs(&v);
    v.extend([c as u8, (c >> 8) as u8]);
    let d = dsrc::dsrc_frame(&v).unwrap();
    assert!(!d.broadcast && d.bytes == f[1].len());
    v[2] ^= 1;
    assert!(dsrc::dsrc_frame(&v).is_none());
    let fs = crate::DSRC_RATE;
    let mk = || AvRx::new(crate::DSRC, "dsrc", fs, Box::new(dsrc::Dsrc::new(fs)));
    for cfo in [0.0, 50e3] {
        let x = noisy(dsrc::dsrc_scene(fs, &f, cfo, 1.0), 25.0, 2);
        let rx = run(mk(), &x, fs);
        assert_eq!(rx.good(), 2, "cfo {cfo}");
        assert_eq!(rx.rows()[1].kind, "Beacon broadcast");
        assert_eq!(rx.rows()[0].kind, "Private link");
    }
    for s in 1..=4 {
        let x = noisy(dsrc::dsrc_scene(fs, &f[..1], 2000.0, 1.0), 18.0, s);
        assert_eq!(run(mk(), &x, fs).good(), 1, "seed {s}");
    }
    let x = noisy(dsrc::dsrc_scene(fs, &f[..1], 0.0, 0.5), 30.0, 2);
    assert_eq!(run(mk(), &x, fs).good(), 1, "depth 50 %");
    let x = noisy(vec![Complex32::default(); 4_000_000], 0.0, 7);
    assert_eq!(run(mk(), &x, fs).good(), 0);
}

// ---------------------------------------------------------------- 802.11p

#[test]
fn its_messages() {
    let real = its::unhex(its::BSM_EXAMPLE);
    let b = its::bsm_parse(&real).unwrap();
    assert_eq!(
        (b.msg_cnt, b.id, b.lat, b.lon, b.elev, b.heading),
        (72, 0x2894, 402364127, -833667351, 2750, 22000)
    );
    let c = its::cam_parse(&its::cam_bytes(77, -12.3, 45.6)[4..]).unwrap();
    assert!(c.station == 77 && (c.lat + 123000000).abs() <= 2 && (c.lon - 456000000).abs() <= 2);
    // short or random input never panics
    let mut r = Noise::new(9);
    for n in 0..200 {
        let v: Vec<u8> = (0..n).map(|_| r.next_u64() as u8).collect();
        let _ = its::its_message_parse(&v);
        let _ = its::bsm_parse(&v);
        let _ = its::its_frame(&v);
    }
}

#[test]
fn its_signals() {
    let fs = crate::ITS_RATE;
    let mk = || AvRx::new(crate::ITS, "its", fs, Box::new(its::Its::new(fs)));
    for qpsk in [true, false] {
        for cfo in [0.0, 40e3] {
            let mut x = its::its_scene(fs, &its::test_frames(), qpsk);
            let mut p = 0.0;
            mix(&mut x, cfo, fs, &mut p);
            let x = noisy(x, 30.0, 3);
            let rx = run(mk(), &x, fs);
            assert_eq!(rx.good(), 2, "qpsk {qpsk} cfo {cfo}");
            let r = rx.rows();
            assert_eq!(r[1].kind, "BSM");
            assert_eq!(r[1].id, "00002894");
            assert!((r[1].pos.unwrap().0 - 40.2364127).abs() < 1e-6);
            assert_eq!(r[0].kind, "CAM");
            assert!((r[0].pos.unwrap().0 - 54.68).abs() < 1e-6);
        }
    }
    for s in 1..=4 {
        let x = noisy(its::its_scene(fs, &its::test_frames()[..1], true), 8.0, s);
        assert_eq!(run(mk(), &x, fs).good(), 1, "seed {s}");
    }
    let x = noisy(vec![Complex32::default(); 2_000_000], 0.0, 2);
    assert_eq!(run(mk(), &x, fs).good(), 0);
}

// ---------------------------------------------------------------- all modes

/// The same decodes whatever the block size.
#[test]
fn block_sizes_give_the_same_decodes() {
    let x = ermes::test_scene(ermes::RATE, 0.0);
    let eot_x = eot::scene(eot::RATE, &[eot::EotFields::default()], 0.05, 0.0);
    let ogn_x = ogn::ogn_scene(
        1e6,
        100e3,
        &[ogn::ogn_packet(0x111111, 1, 54.0, 25.0, 1000)],
        0.0,
        0.02,
    );
    for b in [1, 37, 4096] {
        let mut rx = ermes_rx();
        run_blocks(&mut rx, &x, b, ermes::RATE);
        assert_eq!(kinds(&rx).len(), 3, "ermes block {b}");
        let mut rx = eot_rx();
        run_blocks(&mut rx, &eot_x, b, eot::RATE);
        assert_eq!(rx.good(), 1, "eot block {b}");
        let mut rx = ogn_rx(1e6);
        run_blocks(&mut rx, &ogn_x, b, 1e6);
        assert_eq!(rx.good(), 1, "ogn block {b}");
    }
}

/// Every mode's generator through its receiver.
#[test]
fn generators_decode() {
    for d in crate::MODES {
        let Some(g) = d.generator else { continue };
        let mut g = g();
        let mut rx = (d.receiver)();
        rx.set_tuning(d.info.default_frequency, 0.0);
        let secs = match d.info.id.0 {
            "marine_radar" => 9.0,
            "weather_radar" => 20.0,
            "ermes" | "eot" | "fanet" | "gbas_vdb" => 2.0,
            "hfdl" => 3.0,
            _ => 0.5,
        };
        let n = (secs * d.info.sample_rate) as usize;
        let mut block = vec![Complex32::default(); 65536];
        let mut out = RxOutput::default();
        let mut decodes = 0;
        let mut done = 0;
        while done < n {
            g.generate(&mut block);
            out.clear();
            rx.process(&block, &mut out);
            decodes += out.decodes.len();
            done += block.len();
        }
        assert!(
            rx.status().locked || decodes > 0,
            "{}: {:?}",
            d.info.id,
            rx.status()
        );
    }
}

#[test]
fn bad_input_never_panics() {
    for d in crate::MODES {
        let mut rx = (d.receiver)();
        let mut out = RxOutput::default();
        let mut junk = vec![Complex32::new(f32::NAN, f32::INFINITY); 5000];
        junk[100] = Complex32::new(1e30, -1e30);
        rx.process(&junk, &mut out);
        rx.process(&[], &mut out);
        let mut r = Noise::new(1);
        let mut v = vec![Complex32::default(); 100_000];
        r.add(&mut v, 1e6);
        rx.process(&v, &mut out);
        rx.process(&vec![Complex32::new(1.0, 0.0); 10_000], &mut out);
        let _ = rx.status();
    }
}
