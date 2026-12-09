// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
