// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! End-to-end tests: the generator through the receiver for every link, the CADU layer, the instruments
//! against the test picture, bad input.

use crate::instr::test_pixel;
use crate::link::{ALL, Fec, Profile};
use crate::rx::XbandRx;
use crate::signal::{GenConfig, XbandGen, test_cadus};
use onair_core::{Complex32, Receiver, RxOutput};

struct Run {
    snr: f64,
    cfo: f64,
    ppm: f64,
    amb: u32,
    secs: f64,
    block: usize,
}

impl Default for Run {
    fn default() -> Self {
        Run {
            snr: 20.0,
            cfo: 5000.0,
            ppm: 0.0,
            amb: 0,
            secs: 0.0,
            block: 4096,
        }
    }
}

fn run(p: Profile, r: &Run) -> (XbandRx, RxOutput) {
    let mut c = GenConfig::new(p);
    c.snr_db = r.snr;
    c.cfo_hz = r.cfo;
    c.clock_ppm = r.ppm;
    c.ambiguity = r.amb;
    c.seed = 7;
    let mut g = XbandGen::new(c);
    let mut rx = XbandRx::new(p);
    let total = (r.secs * p.link().sample_rate) as usize;
    let mut buf = vec![Complex32::default(); r.block];
    let mut all = RxOutput::default();
    let mut out = RxOutput::default();
    let mut done = 0;
    while done < total {
        g.generate_into(&mut buf);
        out.clear();
        rx.process(&buf, &mut out);
        all.decodes.append(&mut out.decodes);
        done += buf.len();
    }
    out.clear();
    rx.finish(&mut out);
    all.decodes.append(&mut out.decodes);
    all.tables = std::mem::take(&mut out.tables);
    all.images = std::mem::take(&mut out.images);
    (rx, all)
}

/// Seconds of signal for `frames` frames after the acquisition.
fn secs_for(p: Profile, frames: f64) -> f64 {
    let l = p.link();
    let bits = match p {
        Profile::Oceansat2 => 737_760.0 * 2.0,
        Profile::Dmsp => 150.0,
        Profile::Kanopus => 24_576.0,
        _ => l.cadu as f64 * 8.0 * if l.fec == Fec::Conv { 2.0 } else { 1.0 },
    };
    let syms = bits
        / if l.md == crate::link::Mod::Bpsk {
            1.0
        } else {
            2.0
        };
    let acq = (1 << 17) as f64 * 1.3 / l.sample_rate
        * (l.sample_rate / (4.0 * l.symbol_rate)).floor().max(1.0);
    acq + syms * frames / l.symbol_rate
}

#[test]
fn cadu_layer_every_link() {
    for p in ALL {
        let l = p.link();
        if l.cadu == 0 {
            continue;
        }
        let v = test_cadus(p, 30);
        let mut rx = XbandRx::new(p);
        let mut out = RxOutput::default();
        for (i, f) in v.chunks(l.cadu).enumerate() {
            let mut f = f.to_vec();
            if l.rs_i > 0 && i % 3 == 0 {
                f[40 + i] ^= 0x5A;
            }
            rx.push_cadu(&f, &mut out);
        }
        assert_eq!((rx.frames_ok(), rx.frames_bad()), (30, 0), "{}", l.name);
        if l.rs_i > 0 {
            assert_eq!(rx.rs_corrected(), 10, "{}", l.name);
        }
        assert!(!out.decodes.is_empty(), "{}", l.name);
    }
}

#[test]
fn every_link_over_the_air() {
    for p in ALL {
        let frames = match p {
            Profile::Oceansat2 => 4.0,
            Profile::Dmsp => 491.0 * 4.0,
            Profile::Kanopus => 40.0,
            _ => 6.0,
        };
        let t0 = std::time::Instant::now();
        let (rx, out) = run(
            p,
            &Run {
                secs: secs_for(p, frames),
                ..Default::default()
            },
        );
        eprintln!(
            "{:28} {:6} ok {:4} bad, {} lines, cfo {:.0}, {} ({:.2} s)",
            p.link().name,
            rx.frames_ok(),
            rx.frames_bad(),
            rx.inst.lines(),
            rx.cfo(),
            rx.lock_phase(),
            t0.elapsed().as_secs_f64()
        );
        assert!(rx.frames_ok() >= 2, "{}", p.link().name);
        let _ = out;
    }
}

fn via_cadu(p: Profile, n: usize) -> (XbandRx, RxOutput) {
    let v = test_cadus(p, n);
    let mut rx = XbandRx::new(p);
    let mut out = RxOutput::default();
    for f in v.chunks(p.link().cadu) {
        rx.push_cadu(f, &mut out);
    }
    rx.finish(&mut out);
    (rx, out)
}

/// Pixels of a plane against the expected picture (`want` returns None to skip a pixel).
fn pixels(rx: &XbandRx, name: &str, min_lines: usize, want: impl Fn(usize, usize) -> Option<u16>) {
    let p = rx
        .inst
        .store
        .find(name)
        .unwrap_or_else(|| panic!("no plane {name}"));
    let (mut good, mut seen) = (0, 0);
    for y in (p.base..p.lines).step_by(3) {
        for x in (0..p.width).step_by(7) {
            let Some(e) = want(x, y) else { continue };
            seen += 1;
            if (p.get(y, x).unwrap_or(0) as i32 - e as i32).abs() <= 16 {
                good += 1;
            }
        }
    }
    eprintln!(
        "    {name}: {} lines, {good} of {seen} pixels right",
        p.lines
    );
    assert!(p.lines >= min_lines, "{name}: {} lines", p.lines);
    assert!(
        seen > 0 && good * 100 > seen * 99,
        "{name}: {good} of {seen}"
    );
}

#[test]
fn viirs_channels() {
    let (rx, out) = via_cadu(Profile::Npp, 40_000);
    assert_eq!(rx.inst.sat, "NOAA-20");
    for c in [3usize, 0, 4, 9, 7, 13, 16, 17, 20] {
        let k = &crate::instr::VIIRS[c];
        pixels(&rx, &format!("VIIRS {}", k.name), k.zh, |x, y| {
            Some((((test_pixel(c, x, y) as u32 * 2) & 0x3FFF) * k.scale).min(65535) as u16)
        });
    }
    let keys: Vec<&str> = out.images.iter().map(|i| i.key.as_str()).collect();
    assert!(
        keys.contains(&"xb_natural") && keys.contains(&"xb_true"),
        "{keys:?}"
    );
    assert!(out.images.iter().all(|i| i.is_valid()));
    assert!(
        out.tables
            .iter()
            .any(|t| t.key == "xb_apid" && t.rows.len() == 22)
    );
}

#[test]
fn modis_channels() {
    let (rx, out) = via_cadu(Profile::AquaAura, 7000);
    assert_eq!(rx.inst.sat, "Aqua");
    let names = [
        "MODIS 1", "MODIS 2", "MODIS 3", "MODIS 7", "MODIS 8", "MODIS 29", "MODIS 36",
    ];
    for (c, n) in [0usize, 1, 2, 6, 7, 30, 37].into_iter().zip(names) {
        let sub = if c < 2 {
            4
        } else if c < 7 {
            2
        } else {
            1
        };
        pixels(&rx, n, 10 * sub, |x, y| {
            (y < 10 * sub).then(|| test_pixel(c, x, y) << 4)
        });
    }
    assert!(out.images.iter().any(|i| i.key == "xb_natural"));
}

#[test]
fn avhrr_channels_and_maps() {
    let (rx, out) = via_cadu(Profile::MetopDump, 400);
    assert_eq!(rx.inst.sat, "MetOp-B");
    for c in 0..5 {
        pixels(&rx, &format!("AVHRR {}", c + 1), 10, |x, y| {
            Some((test_pixel(c, x, y) >> 2) << 6)
        });
    }
    let keys: Vec<&str> = out.images.iter().map(|i| i.key.as_str()).collect();
    assert!(
        keys.contains(&"xb_cloudtop") && keys.contains(&"xb_sst"),
        "{keys:?}"
    );
}

#[test]
fn amsr2_tirs_vegetation_channels() {
    let (rx, _) = via_cadu(Profile::GcomW1, 400);
    for c in [0usize, 7, 19] {
        pixels(&rx, &format!("AMSR2 {}", c + 1), 8, |x, y| {
            (x < 243 && y < 20).then(|| test_pixel(c, x, y) << 4)
        });
    }
    let (rx, _) = via_cadu(Profile::LandsatX, 400);
    pixels(&rx, "TIRS 1", 8, |x, y| Some(test_pixel(0, x, y) << 4));
    let (rx, _) = via_cadu(Profile::ProbaS, 300);
    pixels(&rx, "VEG-1 1", 8, |x, y| Some(test_pixel(0, x, y) << 4));
}

#[test]
fn metimage_channels() {
    let (rx, _) = via_cadu(Profile::MetopSg, 12_000);
    assert_eq!(rx.inst.sat, "MetOp-SG A1");
    for c in [0usize, 7, 13] {
        pixels(&rx, &format!("METimage {}", c + 1), 24, |x, y| {
            Some(test_pixel(c, x, y) << 4)
        });
    }
}

#[test]
fn oceansat_kanopus_dmsp_pictures_over_the_air() {
    // Oceansat-2: the first frames go by while the demodulator settles and the deframer confirms its lock
    let (rx, _) = run(
        Profile::Oceansat2,
        &Run {
            secs: secs_for(Profile::Oceansat2, 5.0),
            cfo: 8000.0,
            ..Default::default()
        },
    );
    let p = rx.inst.store.find("OCM 3").unwrap();
    let dy = (0..4)
        .max_by_key(|&d| {
            (0..p.width)
                .step_by(97)
                .filter(|&x| p.get(0, x) == Some(test_pixel(2, x, d) << 4))
                .count()
        })
        .unwrap_or(0);
    eprintln!("    OCM rows start at signal line {dy}");
    pixels(&rx, "OCM 3", 3, |x, y| Some(test_pixel(2, x, y + dy) << 4));
    // Kanopus-V: a whole PMSS image (495 frames) of the first CCD
    let (rx, _) = run(
        Profile::Kanopus,
        &Run {
            secs: secs_for(Profile::Kanopus, 340.0),
            snr: 22.0,
            ..Default::default()
        },
    );
    eprintln!(
        "    Kanopus-V: {} frames, {} lines",
        rx.frames_ok(),
        rx.inst.lines()
    );
    assert!(rx.frames_ok() > 400 && rx.inst.lines() > 400);
    // the image rows 30..493 of the frames, first CCD (PSS swath 1)
    pixels(&rx, "PSS swath 1", 400, |x, y| {
        Some((test_pixel(1, x + 4, y + 30) >> 4) << 8)
    });
    // DMSP: the OLS line is mirrored; the rows start a line or two into the signal
    let (rx, _) = run(
        Profile::Dmsp,
        &Run {
            secs: secs_for(Profile::Dmsp, 491.0 * 24.0),
            snr: 16.0,
            cfo: 3000.0,
            ..Default::default()
        },
    );
    let w = 490 * 15;
    let p = rx.inst.store.find("OLS visible").unwrap();
    let dy = (0..3)
        .max_by_key(|&d| {
            (2..p.lines.saturating_sub(3))
                .flat_map(|y| (100..w - 100).step_by(23).map(move |ox| (y, ox)))
                .filter(|&(y, ox)| {
                    p.get(y, w - 1 - ox) == Some((test_pixel(0, ox, y + d) >> 6 & 63) << 10)
                })
                .count()
        })
        .unwrap_or(0);
    pixels(&rx, "OLS visible", 20, |x, y| {
        let ox = w - 1 - x;
        (ox >= 16 && ox < w - 16 && (1..20).contains(&y))
            .then(|| (test_pixel(0, ox, y + dy) >> 6 & 63) << 10)
    });
}

#[test]
fn every_ambiguity_and_offsets() {
    for amb in 0..8 {
        let (rx, _) = run(
            Profile::SaralL,
            &Run {
                secs: 0.25,
                snr: 12.0,
                cfo: 3000.0,
                amb,
                ..Default::default()
            },
        );
        assert!(rx.frames_ok() >= 5, "ambiguity {amb}: {}", rx.frames_ok());
    }
    // OQPSK and BPSK links with a rotated constellation
    for (p, amb) in [
        (Profile::GcomW1, 5),
        (Profile::Jpss2, 3),
        (Profile::Terra, 2),
        (Profile::AquaAura, 3),
        (Profile::ProbaS, 2),
        (Profile::GcomC1, 1),
    ] {
        let (rx, _) = run(
            p,
            &Run {
                secs: secs_for(p, 6.0),
                amb,
                ..Default::default()
            },
        );
        assert!(rx.frames_ok() >= 2, "{} ambiguity {amb}", p.link().name);
    }
    // a frequency offset and a clock error
    for (p, cfo, ppm) in [
        (Profile::SaralL, -8000.0, 20.0),
        (Profile::Npp, 50_000.0, -15.0),
        (Profile::MetopDump, 30_000.0, 25.0),
    ] {
        let (rx, _) = run(
            p,
            &Run {
                secs: secs_for(p, 8.0),
                cfo,
                ppm,
                ..Default::default()
            },
        );
        eprintln!(
            "    {} cfo {cfo} ppm {ppm}: {} frames, cfo estimate {:.0}",
            p.link().name,
            rx.frames_ok(),
            rx.cfo()
        );
        assert!(rx.frames_ok() >= 3, "{} cfo {cfo} ppm {ppm}", p.link().name);
        assert!((rx.cfo() - cfo).abs() < 2000.0);
    }
}

#[test]
fn snr_thresholds() {
    // the coded link at 5 dB Es/N0, the uncoded MetOp link at 12 dB
    let (rx, _) = run(
        Profile::SaralL,
        &Run {
            secs: 0.4,
            snr: 5.0,
            cfo: 6000.0,
            ppm: 15.0,
            ..Default::default()
        },
    );
    eprintln!("    Saral L-band at 5 dB: {} frames", rx.frames_ok());
    assert!(rx.frames_ok() >= 8);
    let (rx, _) = run(
        Profile::MetopDump,
        &Run {
            secs: 0.03,
            snr: 12.0,
            cfo: 2000.0,
            ..Default::default()
        },
    );
    eprintln!(
        "    MetOp dump at 12 dB: {} frames, {} failing",
        rx.frames_ok(),
        rx.frames_bad()
    );
    assert!(rx.frames_ok() >= 10);
}

#[test]
fn block_sizes_give_the_same_frames() {
    let mut seen = Vec::new();
    for block in [1usize, 37, 4096] {
        let (rx, out) = run(
            Profile::SaralL,
            &Run {
                secs: 0.2,
                block,
                ..Default::default()
            },
        );
        let d: Vec<String> = out.decodes.iter().map(|d| d.summary.clone()).collect();
        seen.push((rx.frames_ok(), d));
    }
    assert!(seen[0].0 >= 4);
    // the last block may hold part of a frame more or less
    for s in &seen[1..] {
        assert!(
            s.0.abs_diff(seen[0].0) <= 1,
            "{:?}",
            seen.iter().map(|s| s.0).collect::<Vec<_>>()
        );
        assert_eq!(s.1, seen[0].1);
    }
}

#[test]
fn noise_and_bad_input() {
    let mut rng = crate::util::Rng::new(11);
    let mut z = vec![Complex32::default(); 1 << 16];
    for p in ALL {
        let mut rx = XbandRx::new(p);
        let mut out = RxOutput::default();
        let total = 2_000_000;
        let mut done = 0;
        while done < total {
            for v in z.iter_mut() {
                *v = rng.cgauss(0.2);
            }
            rx.process(&z, &mut out);
            done += z.len();
        }
        rx.finish(&mut out);
        assert_eq!(rx.frames_ok(), 0, "{}: frames on noise", p.link().name);
        assert!(out.decodes.is_empty());
        // NaN, infinities, huge values, empty blocks
        let mut junk = vec![Complex32::new(f32::NAN, f32::INFINITY); 5000];
        junk[100] = Complex32::new(1e30, -1e30);
        rx.process(&junk, &mut out);
        rx.process(&[], &mut out);
        rx.process(&vec![Complex32::new(1.0, 0.0); 10_000], &mut out);
        rx.push_cadu(&[0u8; 3], &mut out);
        rx.push_cadu(&vec![0xFFu8; 3000], &mut out);
        let _ = rx.status();
        rx.reset();
    }
}

/// What the registry test costs (0.2 s of every mode at its rate); run by hand.
#[test]
#[ignore]
fn registry_cost() {
    for d in crate::MODES {
        let t = std::time::Instant::now();
        let mut g = (d.generator.unwrap())();
        let mut rx = (d.receiver)();
        let total = (0.2 * d.info.sample_rate) as usize;
        let mut b = vec![Complex32::default(); 4096];
        let mut out = RxOutput::default();
        let (mut done, mut tg) = (0, 0.0);
        while done < total {
            let t1 = std::time::Instant::now();
            g.generate(&mut b);
            tg += t1.elapsed().as_secs_f64();
            out.clear();
            rx.process(&b, &mut out);
            done += b.len();
        }
        eprintln!(
            "{:28} {:6.2} s (generator {:.2} s) {}",
            d.info.name,
            t.elapsed().as_secs_f64(),
            tg,
            rx.status().text
        );
    }
}

#[test]
#[ignore]
fn profile_parts() {
    let p = Profile::MetopSg;
    let mut g = XbandGen::new(GenConfig {
        snr_db: 20.0,
        ..GenConfig::new(p)
    });
    let n_samp: usize = std::env::var("XB_N")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(4_000_000);
    let mut buf = vec![Complex32::default(); n_samp];
    g.generate_into(&mut buf);
    let l = p.link();
    let mut d = crate::demod::Demod::new(l.sample_rate, l.symbol_rate, l.md, l.alpha);
    let t = std::time::Instant::now();
    let mut n = 0;
    d.feed(&buf, &mut |_, _| n += 1);
    eprintln!("demod: {:.3} s, {n} symbols", t.elapsed().as_secs_f64());
    let mut v = crate::ccsds::Viterbi::new();
    let t = std::time::Instant::now();
    for i in 0..n {
        v.push(if i & 1 == 0 { 30 } else { -30 }, 20);
        v.out().clear();
    }
    eprintln!("viterbi: {:.3} s", t.elapsed().as_secs_f64());
    let mut rx = XbandRx::new(p);
    let mut out = RxOutput::default();
    let t = std::time::Instant::now();
    for c in buf.chunks(4096) {
        rx.process(c, &mut out);
    }
    eprintln!(
        "receiver: {:.3} s, {} frames",
        t.elapsed().as_secs_f64(),
        rx.frames_ok()
    );
}
