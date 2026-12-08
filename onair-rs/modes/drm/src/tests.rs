// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use crate::defs::*;
use crate::fec::*;
use crate::txgen::*;
use crate::*;
use num_complex::Complex32;
use onair_core::Generator;

fn run(
    cfg: TxConfig,
    imp: Impair,
    secs: f64,
    block: usize,
) -> (DrmReceiver, Vec<Decode>, Vec<ImageOut>) {
    let mut g = DrmGen::new(cfg, imp);
    let mut rx = DrmReceiver::new();
    let total = (secs * RATE) as usize;
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let (mut decodes, mut images) = (Vec::new(), Vec::new());
    let mut done = 0;
    while done < total {
        g.generate(&mut buf);
        out.clear();
        rx.process(&buf, &mut out);
        decodes.append(&mut out.decodes);
        images.append(&mut out.images);
        done += block;
    }
    (rx, decodes, images)
}

fn summaries(d: &[Decode]) -> Vec<String> {
    d.iter().map(|x| x.summary.clone()).collect()
}

/// Audio frames that came out exactly as the generator made them (pattern frames, matched by their super frame and frame number).
fn check_frames(rx: &DrmReceiver, cfg: &TxConfig) -> usize {
    let Some(t) = Transmitter::new(cfg.clone()) else {
        return 0;
    };
    let (n, payload) = (t.audio_frames(), t.audio_payload());
    let mut good = 0;
    for f in rx.recent_audio_frames() {
        if f.bytes.len() < 4 || f.bytes[3] != 0xA5 {
            continue;
        }
        let index = ((f.bytes[0] as u64) << 8) | f.bytes[1] as u64;
        let (frames, crc) = pattern_frames(cfg.seed, index, n, payload);
        let k = f.bytes[2] as usize;
        if k < n && frames[k] == f.bytes && crc[k] == f.crc {
            good += 1;
        }
    }
    good
}

#[test]
fn mlc_roundtrip_all_rates() {
    for (levels, rx, ry) in [
        (1, [1, 1, 1], [2, 2, 2]),
        (2, [1, 2, 1], [3, 3, 2]),
        (3, [1, 2, 4], [3, 3, 5]),
    ] {
        let p = MlcParams {
            levels,
            rx_b: rx,
            ry_b: ry,
            rx_a: rx,
            ry_a: ry,
            n1: if levels == 3 { 300 } else { 0 },
            n2: 1500,
            ..Default::default()
        };
        let c = MlcCode::new(p).unwrap();
        let mut r = Rng::new(3);
        let u: Vec<u8> = (0..c.info_bits())
            .map(|_| (r.next_u64() & 1) as u8)
            .collect();
        let mut cells = Vec::new();
        c.encode(&u, &mut cells);
        let noisy: Vec<Complex32> = cells.iter().map(|z| z + r.gauss(0.01)).collect();
        let w = vec![10.0; cells.len()];
        assert_eq!(c.decode(&noisy, &w, 2), u, "levels {levels}");
    }
}

#[test]
fn text_and_super_frame_builders() {
    let mut e = crate::msg::TextEncoder::default();
    e.set("Hello DRM world, a longer message");
    let mut d = crate::msg::TextDecoder::new();
    for _ in 0..40 {
        d.feed(&e.next_unit());
    }
    assert_eq!(d.text(), "Hello DRM world, a longer message");
    let (frames, crc) = pattern_frames(1, 5, 10, 900);
    let len = onair_drm::aac::header_bytes(10) as usize + 10 + 900;
    let lf = crate::msg::aac_super_frame_build(&frames, &crc, 0, len).unwrap();
    let got = audio::aac_frames(&lf, 0, false, 24000).unwrap();
    assert_eq!(got.len(), 10);
    for (a, b) in got.iter().zip(&frames) {
        assert_eq!(&a.bytes, b);
    }
}

#[test]
fn xhe_super_frames_roundtrip() {
    let mut p = audio::XhePacker::default();
    let mut q = audio::XheParser::default();
    let mut r = Rng::new(9);
    let mut sent = Vec::new();
    let mut got = Vec::new();
    for _ in 0..40 {
        while p.queued() < 400 {
            let n = 20 + (r.next_u64() % 150) as usize;
            let au: Vec<u8> = (0..n).map(|_| r.next_u64() as u8).collect();
            p.push(&au);
            sent.push(au);
        }
        let sf = p.pack(400).unwrap();
        got.extend(q.parse(&sf).unwrap());
    }
    assert!(got.len() > 50);
    assert!(got.iter().all(|f| f.crc_ok == Some(true)));
    assert_eq!(
        got.iter().map(|f| f.bytes.clone()).collect::<Vec<_>>(),
        sent[..got.len()].to_vec()
    );
}

struct Expect {
    label: &'static str,
    text: bool,
    slide: bool,
    frames: usize,
    /// Audio frames that may be lost.
    bad: u64,
}

fn expect(cfg: TxConfig, imp: Impair, secs: f64, block: usize, e: Expect) -> Vec<String> {
    let (rx, d, img) = run(cfg.clone(), imp, secs, block);
    let s = summaries(&d);
    let st = rx.status().text;
    let ctx = format!("{:?} {:?}: {st} {s:?}", cfg.mode, imp);
    assert!(
        s.iter()
            .any(|x| x.starts_with("service 0: ") && x.contains(e.label)),
        "label: {ctx}"
    );
    if e.text {
        assert!(
            s.iter().any(|x| x == "text: OnAir DRM test signal"),
            "text: {ctx}"
        );
    }
    if e.slide {
        assert!(
            img.iter()
                .any(|i| i.rgba == test_picture(48, 32, 1) || i.rgba == test_picture(48, 32, 2)),
            "slide: {ctx}"
        );
    }
    let good = check_frames(&rx, &cfg);
    assert!(good >= e.frames, "frames {good}: {ctx}");
    let (_, bad) = rx.audio_counts();
    assert!(bad <= e.bad, "bad frames {bad}: {ctx}");
    s
}

fn short(mode: usize) -> TxConfig {
    let base = if mode == MODE_E {
        TxConfig::drm_plus()
    } else {
        TxConfig {
            mode,
            ..TxConfig::default()
        }
    };
    TxConfig {
        long_interleave: false,
        ..base
    }
}

#[test]
fn mode_b_clean() {
    expect(
        short(MODE_B),
        Impair {
            snr_db: 30.0,
            ..Default::default()
        },
        10.0,
        4096,
        Expect {
            label: "OnAir DRM",
            text: true,
            slide: true,
            frames: 60,
            bad: 0,
        },
    );
}

#[test]
fn mode_b_long_interleave_noise() {
    expect(
        TxConfig::default(),
        Impair {
            snr_db: 20.0,
            ..Default::default()
        },
        12.0,
        4096,
        Expect {
            label: "OnAir DRM",
            text: true,
            slide: true,
            frames: 40,
            bad: 0,
        },
    );
}

#[test]
fn modes_a_c_d() {
    for (mode, occ) in [(MODE_A, 3), (MODE_C, 3), (MODE_D, 3), (MODE_A, 5)] {
        let cfg = TxConfig {
            occupancy: occ,
            ..short(mode)
        };
        expect(
            cfg,
            Impair {
                snr_db: 25.0,
                ..Default::default()
            },
            10.0,
            4096,
            Expect {
                label: "OnAir DRM",
                text: true,
                slide: false,
                frames: 30,
                bad: 0,
            },
        );
    }
}

#[test]
fn mode_e_drm_plus() {
    expect(
        short(MODE_E),
        Impair {
            snr_db: 20.0,
            ..Default::default()
        },
        5.0,
        4096,
        Expect {
            label: "OnAir DRM+",
            text: true,
            slide: false,
            frames: 30,
            bad: 0,
        },
    );
}

#[test]
fn sixteen_qam_and_sdc_4qam() {
    let cfg = TxConfig {
        msc_qam: 16,
        prot_b: 0,
        sdc_mode: 1,
        ..short(MODE_B)
    };
    expect(
        cfg,
        Impair {
            snr_db: 15.0,
            ..Default::default()
        },
        10.0,
        4096,
        Expect {
            label: "OnAir DRM",
            text: true,
            slide: true,
            frames: 30,
            bad: 0,
        },
    );
}

#[test]
fn frequency_and_clock_offsets() {
    for (cfo, sro) in [(37.0, 0.0), (-1234.5, 0.0), (250.0, 40.0), (0.0, -60.0)] {
        expect(
            short(MODE_B),
            Impair {
                snr_db: 25.0,
                cfo_hz: cfo,
                sro_ppm: sro,
                ..Default::default()
            },
            10.0,
            4096,
            Expect {
                label: "OnAir DRM",
                text: true,
                slide: false,
                frames: 30,
                bad: 0,
            },
        );
    }
    expect(
        short(MODE_E),
        Impair {
            snr_db: 25.0,
            cfo_hz: 3000.0,
            sro_ppm: 30.0,
            ..Default::default()
        },
        5.0,
        4096,
        Expect {
            label: "OnAir DRM+",
            text: true,
            slide: false,
            frames: 30,
            bad: 0,
        },
    );
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let mut all = Vec::new();
    for b in [1usize, 37, 4096] {
        let (_, d, _) = run(
            short(MODE_B),
            Impair {
                snr_db: 30.0,
                ..Default::default()
            },
            8.0,
            b,
        );
        all.push(summaries(&d));
    }
    assert!(!all[0].is_empty());
    assert_eq!(all[0], all[1]);
    assert_eq!(all[0], all[2]);
}

#[test]
fn bad_input_does_not_panic() {
    let mut rx = DrmReceiver::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut r = Rng::new(5);
    let noise: Vec<Complex32> = (0..400_000).map(|_| r.gauss(1.0)).collect();
    rx.process(&noise, &mut out);
    let mut junk = vec![Complex32::new(f32::NAN, f32::INFINITY); 50_000];
    junk[10] = Complex32::new(1e30, -1e30);
    rx.process(&junk, &mut out);
    rx.process(&vec![Complex32::new(1.0, 0.0); 300_000], &mut out);
    assert!(out.decodes.is_empty());
    assert!(!rx.status().locked);
    // random bytes into the parsers
    let mut q = audio::XheParser::default();
    let mut m = data::MotDecoder::default();
    let mut d = data::PacketDemux::default();
    d.configure(45, 1);
    for n in 0..2000usize {
        let v: Vec<u8> = (0..n % 300).map(|_| r.next_u64() as u8).collect();
        let _ = q.parse(&v);
        let mut o = Vec::new();
        m.data_group(&v, &mut o);
        let mut u = Vec::new();
        d.feed(&v, &mut u);
        let _ = audio::aac_frames(&v, n % 50, n % 2 == 0, 24000);
        let _ = data::decode_image(&v);
    }
}

/// AWGN thresholds (SNR in the nominal channel width, noise seed 3; `snr_sweep` prints the whole curve): no audio frame lost at
/// 18 dB for 64-QAM rate 0.6 (mode B), 10 dB for 16-QAM rate 0.5 (mode B, SDC 4-QAM), 10 dB for DRM+ 16-QAM rate 0.5, 6 dB for DRM+ 4-QAM rate 1/3.
#[test]
fn noise_thresholds() {
    let x = |frames| Expect {
        label: "OnAir DRM",
        text: true,
        slide: false,
        frames,
        bad: 0,
    };
    expect(
        short(MODE_B),
        Impair {
            snr_db: 18.0,
            noise_seed: 3,
            ..Default::default()
        },
        10.0,
        4096,
        x(60),
    );
    expect(
        TxConfig {
            msc_qam: 16,
            prot_b: 0,
            sdc_mode: 1,
            ..short(MODE_B)
        },
        Impair {
            snr_db: 10.0,
            noise_seed: 3,
            ..Default::default()
        },
        10.0,
        4096,
        x(60),
    );
    expect(
        short(MODE_E),
        Impair {
            snr_db: 10.0,
            noise_seed: 3,
            ..Default::default()
        },
        5.0,
        4096,
        x(60),
    );
    expect(
        TxConfig {
            msc_qam: 4,
            prot_b: 1,
            ..short(MODE_E)
        },
        Impair {
            snr_db: 6.0,
            noise_seed: 3,
            ..Default::default()
        },
        5.0,
        4096,
        x(60),
    );
}

#[test]
#[ignore]
fn snr_sweep() {
    for (name, cfg) in [
        ("B 64-QAM", short(MODE_B)),
        (
            "B 16-QAM",
            TxConfig {
                msc_qam: 16,
                prot_b: 0,
                ..short(MODE_B)
            },
        ),
        ("E 16-QAM", short(MODE_E)),
        (
            "E 4-QAM",
            TxConfig {
                msc_qam: 4,
                prot_b: 1,
                ..short(MODE_E)
            },
        ),
    ] {
        for snr in [6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0] {
            let (rx, d, _) = run(
                cfg.clone(),
                Impair {
                    snr_db: snr,
                    noise_seed: 3,
                    ..Default::default()
                },
                10.0,
                4096,
            );
            let (ok, bad) = rx.audio_counts();
            eprintln!(
                "{name} {snr} dB: frames ok {ok} bad {bad} exact {} decodes {}  {}",
                check_frames(&rx, &cfg),
                d.len(),
                rx.status().text
            );
        }
    }
}

#[test]
fn xhe_aac_stream_frames_pass_their_crc() {
    for cfg in [
        TxConfig {
            audio_coding: 3,
            ..short(MODE_B)
        },
        TxConfig {
            audio_coding: 3,
            msc_qam: 4,
            prot_b: 1,
            ..short(MODE_E)
        },
    ] {
        let (rx, d, _) = run(
            cfg,
            Impair {
                snr_db: 25.0,
                ..Default::default()
            },
            6.0,
            4096,
        );
        let (ok, bad) = rx.audio_counts();
        assert!(
            ok > 20 && bad <= 2,
            "ok {ok} bad {bad}: {}",
            rx.status().text
        );
        assert!(rx.recent_audio_frames().all(|f| f.crc_ok == Some(true)));
        assert!(
            summaries(&d)
                .iter()
                .any(|s| s.contains("xHE-AAC") || s.starts_with("service 0"))
        );
    }
}
