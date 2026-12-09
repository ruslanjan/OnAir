// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

pub(super) fn ofdm_rx(nu: detect::Numerology) -> AvRx {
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
