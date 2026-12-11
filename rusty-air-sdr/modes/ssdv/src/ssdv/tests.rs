// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SSDV: the codec, and the test signal through the receiver (as C++ tests/ssdv/test_ssdv_proto.cpp,
//! test_ssdv_rx.cpp, test_ssdv_gapfill.cpp and test_ssdv_highbytes.cpp).

use super::codec::{PKT_SIZE, check, encode_packets, header};
use super::synth::{GenConfig, SsdvGen};
use super::{Assembler, RATE, Rgb, SsdvRx, decode_jpeg, fill_gaps, test_jpeg};
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, Receiver, RxOutput};

fn diff(a: &Rgb, b: &Rgb) -> f64 {
    assert_eq!((a.w, a.h), (b.w, b.h));
    a.rgb
        .iter()
        .zip(&b.rgb)
        .map(|(&x, &y)| (x as f64 - y as f64).abs())
        .sum::<f64>()
        / a.rgb.len() as f64
}

fn packets() -> Vec<[u8; PKT_SIZE]> {
    encode_packets(&test_jpeg(48, 32), "ONAIR", 3, 5, false)
}

#[test]
fn codec_round_trip_and_repair() {
    let jpg = test_jpeg(96, 64);
    let orig = decode_jpeg(&jpg).expect("test JPEG decodes");
    assert_eq!((orig.w, orig.h), (96, 64));
    let pk = encode_packets(&jpg, "ONAIR", 7, 5, false);
    assert!(pk.len() >= 5 && pk.len() < 60, "packet count {}", pk.len());
    let mut asm = Assembler::default();
    for (i, p) in pk.iter().enumerate() {
        let mut q = *p;
        assert_eq!(check(&mut q), Some(0), "packet {i}");
        let h = header(&q);
        assert!(
            h.packet_id as usize == i
                && h.image_id == 7
                && h.call == "ONAIR"
                && h.width == 96
                && h.height == 64
        );
        assert_eq!(h.typ, 0);
        assert_eq!(h.eoi, i + 1 == pk.len());
        assert!(asm.add(p));
    }
    assert!(asm.complete() && asm.missing() == 0 && asm.packets() == pk.len());
    assert!(asm.gap_mcus().is_empty());
    let full = asm.jpeg();
    let got = decode_jpeg(&full).expect("rebuilt JPEG decodes");
    let d0 = diff(&orig, &got);
    assert!(d0 < 20.0, "picture differs by {d0:.2}");

    // Reed-Solomon: up to 16 bytes, refused at 40
    for k in [1usize, 5, 10, 16] {
        let mut p = pk[2];
        for j in 0..k {
            p[2 + j * 13] ^= 0xA5;
        }
        assert_eq!(check(&mut p), Some(k), "{k} bytes");
        assert_eq!(p, pk[2]);
    }
    let mut rng = Rng::new(5);
    let mut refused = 0;
    for _ in 0..20 {
        let mut p = pk[2];
        for _ in 0..40 {
            p[1 + (rng.next_u64() % 255) as usize] ^= 1 + (rng.next_u64() % 255) as u8;
        }
        refused += check(&mut p).is_none() as i32;
    }
    assert_eq!(refused, 20);
    let mut p = pk[0];
    p[0] = 0x12;
    assert!(
        check(&mut p).is_some(),
        "the sync byte value does not matter"
    );

    // out of order, duplicated, one late
    let mut a2 = Assembler::default();
    let mut added = 0;
    for &i in [3usize, 0, 1, 1, 0]
        .iter()
        .chain((4..pk.len()).collect::<Vec<_>>().iter())
    {
        added += a2.add(&pk[i]) as usize;
    }
    assert_eq!(added, pk.len() - 1);
    assert!(!a2.complete() && a2.missing() == 1);
    let g2 = decode_jpeg(&a2.jpeg()).expect("a picture with a gap decodes");
    let d = diff(&orig, &g2);
    assert!(d >= d0 - 1e-9 && d < 60.0, "gap picture differs by {d:.2}");
    a2.add(&pk[2]);
    assert!(a2.complete() && a2.jpeg() == full);

    // no FEC
    let nf = encode_packets(&jpg, "ONAIR", 7, 5, true);
    assert!(!nf.is_empty() && nf.len() <= pk.len());
    let mut p = nf[0];
    assert_eq!(check(&mut p), Some(0));
    assert_eq!(header(&p).typ, 1);
    p[100] ^= 1;
    assert!(
        check(&mut p).is_none(),
        "a damaged no-FEC packet is refused"
    );
}

#[test]
fn random_packets_fail_and_nothing_panics() {
    let mut rng = Rng::new(9);
    let mut accepted = 0;
    for _ in 0..3000 {
        let mut p = [0u8; PKT_SIZE];
        p.iter_mut().for_each(|b| *b = rng.next_u64() as u8);
        p[0] = 0x55;
        p[1] = 0x66 + (rng.next_u64() & 1) as u8;
        if check(&mut p).is_some() {
            accepted += 1;
            let _ = header(&p);
        }
    }
    assert_eq!(accepted, 0);
    // garbage into the JPEG rebuild and decoder
    let mut a = Assembler::default();
    for _ in 0..5 {
        let mut p = [0u8; PKT_SIZE];
        p.iter_mut().for_each(|b| *b = rng.next_u64() as u8);
        a.add(&p);
    }
    let j = a.jpeg();
    let _ = decode_jpeg(&j);
    assert!(decode_jpeg(&[]).is_none());
    assert!(decode_jpeg(&[0xFF, 0xD8, 0xFF]).is_none());
}

fn mse(a: &Rgb, b: &Rgb) -> f64 {
    a.rgb
        .iter()
        .zip(&b.rgb)
        .map(|(&x, &y)| (x as f64 - y as f64).powi(2))
        .sum::<f64>()
        / a.rgb.len() as f64
}

#[test]
fn gap_fill_improves_the_picture() {
    let jpg = test_jpeg(320, 240);
    let pk = encode_packets(&jpg, "TEST", 1, 4, true);
    assert!(pk.len() > 12, "packets {}", pk.len());
    let mut a = Assembler::default();
    pk.iter().for_each(|p| {
        a.add(p);
    });
    assert!(a.gap_mcus().is_empty(), "no gap when complete");
    let reference = decode_jpeg(&a.jpeg()).expect("reference");
    let h = pk.len() / 2;
    for drop in [vec![5], vec![3, 4, 9], vec![h, h + 2]] {
        let mut b = Assembler::default();
        for (i, p) in pk.iter().enumerate() {
            if !drop.contains(&i) {
                b.add(p);
            }
        }
        let mut im = decode_jpeg(&b.jpeg()).expect("decode");
        let g = b.gap_mcus();
        assert!(!g.is_empty(), "{drop:?}: gaps found");
        let before = mse(&im, &reference);
        let n = fill_gaps(&mut im, &g, 16);
        let after = mse(&im, &reference);
        assert!(
            n > 0 && after < before * 0.7,
            "{drop:?}: filled {n}: {before:.0} -> {after:.0}"
        );
    }
    // a detailed MCU in a gap range stays
    let mut t = Rgb {
        w: 32,
        h: 32,
        rgb: vec![128; 32 * 32 * 3],
    };
    for i in 0..16 {
        t.rgb[i * 3] = if i % 2 == 1 { 0 } else { 255 };
    }
    let keep = t.rgb[0];
    fill_gaps(&mut t, &[(0, 0)], 16);
    assert_eq!(t.rgb[0], keep);
}

struct Run {
    rx: SsdvRx,
    decodes: Vec<String>,
    images: usize,
}

fn run(c: GenConfig, sec: f64, block: usize, fixed: Option<&str>) -> Run {
    let mut g = SsdvGen::new(c);
    let mut rx = SsdvRx::new();
    if let Some(b) = fixed {
        rx.set_param("baud", b).unwrap();
    }
    let total = (sec * RATE) as usize;
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let (mut decodes, mut images) = (Vec::new(), 0);
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        out.clear();
        rx.process(&buf[..n], &mut out);
        decodes.extend(out.decodes.iter().map(|d| d.summary.clone()));
        images += out.images.len();
        done += n;
    }
    out.clear();
    rx.flush(&mut out);
    decodes.extend(out.decodes.iter().map(|d| d.summary.clone()));
    Run {
        rx,
        decodes,
        images,
    }
}

fn sec_for(baud: f64, asyn: bool, npk: usize) -> f64 {
    npk as f64 * 264.0 * if asyn { 11.0 } else { 8.0 } / baud + 1.0
}

fn cfg(baud: f64, asyn: bool) -> GenConfig {
    GenConfig {
        baud,
        asyn,
        gauss_bt: if asyn { 0.0 } else { 0.5 },
        packets: packets(),
        ..GenConfig::default()
    }
}

/// The picture came complete, and it is the JPEG the packets carry.
fn picture_ok(r: &Run) -> bool {
    let Some(im) = r.rx.pictures().next() else {
        return false;
    };
    let mut a = Assembler::default();
    packets().iter().for_each(|p| {
        a.add(p);
    });
    im.call == "ONAIR" && im.image_id == 3 && im.asm.complete() && im.asm.jpeg() == a.jpeg()
}

#[test]
fn every_speed_clean() {
    let n = packets().len();
    assert!(n >= 2);
    for baud in [1200.0, 2400.0, 4800.0, 9600.0, 19200.0] {
        let r = run(cfg(baud, false), sec_for(baud, false, n) * 1.25, 4096, None);
        assert!(picture_ok(&r), "{baud} baud: {:?}", r.decodes);
        assert_eq!(r.rx.last_speed(), (baud as u32, false), "{baud} baud");
        assert_eq!(r.rx.counts().1, 0, "{baud}: failed packets");
        assert!(
            r.decodes
                .iter()
                .any(|d| d.starts_with("Complete picture 3 from ONAIR")),
            "{:?}",
            r.decodes
        );
        assert!(r.images > 0);
    }
    for baud in [300.0, 600.0, 1200.0] {
        let r = run(cfg(baud, true), sec_for(baud, true, n) * 1.2, 4096, None);
        assert!(picture_ok(&r), "{baud} baud RTTY: {:?}", r.decodes);
        assert_eq!(r.rx.last_speed(), (baud as u32, true), "{baud} baud RTTY");
    }
}

#[test]
fn impairments_at_9600() {
    let n = packets().len();
    // name, cfo, drift, ppm, Eb/N0, swapped
    let cases = [
        ("carrier +3 kHz", 3000.0, 0.0, 0.0, 99.0, false),
        ("carrier -3 kHz", -3000.0, 0.0, 0.0, 99.0, false),
        ("swapped frequencies", 0.0, 0.0, 0.0, 99.0, true),
        ("clock +1000 ppm", 0.0, 0.0, 1000.0, 99.0, false),
        ("clock -1000 ppm", 0.0, 0.0, -1000.0, 99.0, false),
        ("drift 200 Hz/s", 0.0, 200.0, 0.0, 99.0, false),
        ("noise Eb/N0 16 dB", 0.0, 0.0, 0.0, 16.0, false),
        (
            "all: +2 kHz, 500 ppm, drift, 17 dB, swapped",
            2000.0,
            100.0,
            500.0,
            17.0,
            true,
        ),
    ];
    for (name, cfo, drift, ppm, ebn0, inv) in cases {
        let c = GenConfig {
            cfo_hz: cfo,
            drift_hz_per_sec: drift,
            clock_ppm: ppm,
            ebn0_db: ebn0,
            invert: inv,
            seed: 7,
            ..cfg(9600.0, false)
        };
        let r = run(c, sec_for(9600.0, false, n) * 1.4, 4096, None);
        assert!(
            picture_ok(&r),
            "{name}: {:?} {:?}",
            r.rx.counts(),
            r.decodes
        );
    }
}

#[test]
fn weak_signals() {
    // the C++ asks 16 dB at 9600 (above); measured limits (3 seeds): 1200 baud 18 dB, 2400 16 dB, 9600 14-16 dB
    let n = packets().len();
    for (baud, ebn0) in [(1200.0, 18.0), (2400.0, 16.0), (9600.0, 16.0)] {
        let c = GenConfig {
            ebn0_db: ebn0,
            seed: 3,
            cfo_hz: 700.0,
            ..cfg(baud, false)
        };
        let r = run(c, sec_for(baud, false, n) * 1.4, 4096, None);
        assert!(
            picture_ok(&r),
            "{baud} baud at {ebn0} dB: {:?}",
            r.rx.counts()
        );
    }
}

#[test]
fn fixed_speed() {
    let n = packets().len();
    let r = run(
        cfg(4800.0, false),
        sec_for(4800.0, false, n) * 1.25,
        4096,
        Some("4800"),
    );
    assert!(picture_ok(&r));
    let w = run(
        cfg(4800.0, false),
        sec_for(4800.0, false, n) * 1.25,
        4096,
        Some("9600"),
    );
    assert_eq!(w.rx.counts().0, 0);
    let mut rx = SsdvRx::new();
    assert!(rx.set_param("baud", "1234").is_err());
    assert!(rx.set_param("baud", "auto").is_ok());
    assert!(rx.set_param("nope", "1").is_err());
}

#[test]
fn reed_solomon_repairs_in_the_stream() {
    let n = packets().len();
    let mut c = cfg(9600.0, false);
    for (i, p) in c.packets.iter_mut().enumerate() {
        for k in 0..6 {
            p[20 + 17 * k + i] ^= 0x5A;
        }
    }
    let r = run(c, sec_for(9600.0, false, n) * 1.3, 4096, None);
    assert!(picture_ok(&r));
    assert!(
        r.rx.counts().2 as usize >= n,
        "corrected {:?}",
        r.rx.counts()
    );
}

#[test]
fn noise_and_wrong_signals_give_nothing() {
    let mut c = cfg(9600.0, false);
    c.ebn0_db = 8.0;
    c.packets = vec![[0xA5; PKT_SIZE]];
    let r = run(c, 10.0, 4096, None);
    assert!(r.rx.counts().0 == 0 && r.rx.pictures().next().is_none() && r.decodes.is_empty());
    let c = GenConfig {
        ebn0_db: -40.0,
        ..cfg(9600.0, false)
    };
    let r = run(c, 10.0, 4096, None);
    assert!(r.rx.counts().0 == 0 && r.decodes.is_empty());

    // random, NaN, huge, empty input
    let mut rx = SsdvRx::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut rng = Rng::new(2);
    let v: Vec<Complex32> = (0..50_000)
        .map(|i| match i % 7 {
            0 => Complex32::new(f32::NAN, 0.0),
            1 => Complex32::new(f32::INFINITY, -f32::INFINITY),
            2 => Complex32::new(1e30, -1e30),
            _ => Complex32::new(rng.gauss() as f32, rng.gauss() as f32),
        })
        .collect();
    rx.process(&v, &mut out);
    let mut g = SsdvGen::new(cfg(9600.0, false));
    let mut buf =
        vec![Complex32::default(); (sec_for(9600.0, false, packets().len()) * 1.3 * RATE) as usize];
    g.generate(&mut buf);
    rx.process(&buf, &mut out);
    assert!(
        rx.pictures().next().is_some_and(|p| p.asm.complete()),
        "decodes again after garbage"
    );
    let _ = rx.status();
    rx.reset();
}

#[test]
fn block_sizes_agree() {
    let n = packets().len();
    let c = || GenConfig {
        ebn0_db: 20.0,
        cfo_hz: -1500.0,
        seed: 11,
        ..cfg(4800.0, false)
    };
    let sec = sec_for(4800.0, false, n) * 1.3;
    let a = run(c(), sec, 1, None);
    let b = run(c(), sec, 37, None);
    let d = run(c(), sec, 4096, None);
    assert!(picture_ok(&d));
    assert_eq!(a.decodes, d.decodes);
    assert_eq!(b.decodes, d.decodes);
    assert_eq!(a.rx.counts(), d.rx.counts());
    assert_eq!(b.rx.counts(), d.rx.counts());
}

#[test]
fn the_default_test_signal_decodes() {
    let g = SsdvGen::new(GenConfig::default());
    let sec = g.pass_sec() * 1.3 + 1.0;
    let r = run(GenConfig::default(), sec, 65536, None);
    let im = r.rx.pictures().next().expect("a picture");
    assert!(
        im.call == "ONAIR" && im.image_id == 7 && im.asm.complete(),
        "{:?}",
        r.decodes
    );
    assert_eq!((im.asm.width(), im.asm.height()), (96, 64));
}

#[test]
fn saves_the_picture() {
    let dir = std::env::temp_dir().join(format!("rusty-air-sdr-ssdv-test-{}", std::process::id()));
    let mut rx = SsdvRx::new();
    rx.set_param("save_dir", dir.to_str().unwrap_or_default())
        .unwrap();
    let mut g = SsdvGen::new(cfg(9600.0, false));
    let mut buf =
        vec![Complex32::default(); (sec_for(9600.0, false, packets().len()) * 1.2 * RATE) as usize];
    g.generate(&mut buf);
    let mut out = RxOutput::default();
    rx.process(&buf, &mut out);
    rx.flush(&mut out);
    let want = rx
        .pictures()
        .next()
        .map(|p| p.jpeg.clone())
        .unwrap_or_default();
    let file = std::fs::read(dir.join("ONAIR-3.jpg")).unwrap_or_default();
    let _ = std::fs::remove_dir_all(&dir);
    assert!(!want.is_empty() && file == want);
}
