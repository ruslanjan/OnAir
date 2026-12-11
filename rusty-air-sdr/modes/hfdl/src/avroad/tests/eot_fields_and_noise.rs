// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn run_blocks(rx: &mut AvRx, x: &[Complex32], block: usize, fs: f64) {
    let mut out = RxOutput::default();
    chunks(x, block, |c| {
        out.clear();
        rx.process(c, &mut out);
    });
    let tail = vec![Complex32::default(); (fs * 0.3) as usize];
    rx.process(&tail, &mut out);
}

pub(super) fn run(mut rx: AvRx, x: &[Complex32], fs: f64) -> AvRx {
    run_blocks(&mut rx, x, 4096, fs);
    rx
}

pub(super) fn kinds(rx: &AvRx) -> Vec<String> {
    rx.rows()
        .iter()
        .map(|r| format!("{} {} {}", r.kind, r.id, r.text))
        .collect()
}

pub(super) fn noisy(mut x: Vec<Complex32>, snr_db: f64, seed: u64) -> Vec<Complex32> {
    Noise::new(seed).add_snr(&mut x, snr_db, 1.0);
    x
}

// ---------------------------------------------------------------- EOT

pub(super) fn eot_rx() -> AvRx {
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
        "/tests/data/demo3eot.wav"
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

pub(super) fn ermes_rx() -> AvRx {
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
    // the last one with the spectrum mirrored (I and Q swapped)
    for (cfo, ppm, mirror) in [
        (0.0, 0.0, false),
        (-1500.0, 50.0, false),
        (1200.0, -50.0, false),
        (-1500.0, 50.0, true),
    ] {
        let mut x = ermes::test_scene(ermes::RATE, ppm);
        let mut p = 0.0;
        mix(&mut x, cfo, ermes::RATE, &mut p);
        if mirror {
            x.iter_mut().for_each(|v| *v = v.conj());
        }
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

pub(super) fn ogn_rx(fs: f64) -> AvRx {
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

pub(super) fn fanet_rx(fs: f64) -> AvRx {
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

pub(super) fn radar_rx(weather: bool, fs: f64) -> AvRx {
    AvRx::new(
        crate::MRADAR,
        "radar",
        fs,
        Box::new(radar::Radar::new(weather, fs)),
    )
}

pub(super) fn scene(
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
