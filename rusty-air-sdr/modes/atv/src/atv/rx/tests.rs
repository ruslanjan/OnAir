// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::atv::card::Pattern;
use crate::atv::tx::{AtvGen, AtvGenConfig, Sound2};
use crate::atv::video::tests::bar_error;
use rusty_air_sdr_core::{Generator, ImageOut};

pub struct Run {
    pub rx: AtvRx,
    pub images: Vec<ImageOut>,
    pub decodes: Vec<String>,
    pub left: Vec<f32>,
    pub right: Vec<f32>,
}

pub fn run(cfg: AtvGenConfig, secs: f64, block: usize) -> Run {
    let fs = cfg.rate;
    let mut g = AtvGen::new(ModeId("analog_tv"), cfg).unwrap();
    let mut rx = AtvRx::new(ModeId("analog_tv"), fs);
    let mut buf = vec![Complex32::new(0.0, 0.0); block];
    let mut out = RxOutput::default();
    let mut r = Run {
        rx: AtvRx::new(ModeId("analog_tv"), fs),
        images: Vec::new(),
        decodes: Vec::new(),
        left: Vec::new(),
        right: Vec::new(),
    };
    let mut n = 0;
    while (n as f64) < secs * fs {
        g.generate(&mut buf);
        out.clear();
        rx.process(&buf, &mut out);
        r.images.append(&mut out.images);
        r.decodes
            .extend(out.decodes.iter().map(|d| d.summary.clone()));
        if let Some(a) = out.audio.take() {
            assert_eq!(a.channels, 2);
            for c in a.samples.chunks(2) {
                r.left.push(c[0]);
                r.right.push(c[1]);
            }
        }
        n += block;
    }
    r.rx = rx;
    r
}

/// Amplitude of a tone in the last half second of 48 kHz audio.
pub fn tone(x: &[f32], f: f64) -> f64 {
    let x = &x[x.len().saturating_sub(24_000)..];
    if x.is_empty() {
        return 0.0;
    }
    let w = 2.0 * PI * f / 48_000.0;
    let (mut re, mut im) = (0.0, 0.0);
    for (i, &v) in x.iter().enumerate() {
        re += v as f64 * (w * i as f64).cos();
        im += v as f64 * (w * i as f64).sin();
    }
    2.0 * re.hypot(im) / x.len() as f64
}

fn last_bars(r: &Run) -> f32 {
    let im = r.images.last().expect("a picture");
    assert!(im.is_valid() && im.width <= 960);
    bar_error(&im.rgba, im.width as usize, im.height as usize)
}

fn has(r: &Run, s: &str) -> bool {
    r.decodes.iter().any(|d| d.contains(s))
}

#[test]
fn pal_bg_nicam_teletext_cnr30() {
    let cfg = AtvGenConfig {
        cnr_db: 30.0,
        teletext: true,
        wss: Some(8),
        sound2: Sound2::NicamStereo,
        ..Default::default()
    };
    let r = run(cfg, 0.8, 4096);
    let i = r.rx.video.info();
    assert!(i.line_locked && i.field_locked && i.lines == 625, "{i:?}");
    assert_eq!(i.colour, "PAL B/G 625/50");
    let e = last_bars(&r);
    assert!(e < 6.0, "bar error {e}");
    assert!(has(&r, "Teletext P100: ONAIR TELETEXT"), "{:?}", r.decodes);
    assert!(has(&r, "Teletext P101"));
    assert!(has(&r, "WSS: box 14:9 centre"));
    assert_eq!(r.rx.sound_now, "NICAM stereo");
    let (l1, l15, r1, r15) = (
        tone(&r.left, 1000.0),
        tone(&r.left, 1500.0),
        tone(&r.right, 1000.0),
        tone(&r.right, 1500.0),
    );
    assert!(
        l1 > 0.1 && l15 < 0.02 && r15 > 0.1 && r1 < 0.02,
        "{l1} {l15} {r1} {r15}"
    );
    // pictures at most about 10 per second
    assert!(r.images.len() <= 8, "{}", r.images.len());
    let st = r.rx.status();
    assert!(st.locked && st.snr_db.unwrap_or(0.0) > 20.0, "{st:?}");
}

#[test]
fn ntsc_m_captions_fm_cnr30() {
    let cfg = AtvGenConfig {
        sys: Sys::M,
        colour: Colour::Ntsc,
        cnr_db: 30.0,
        captions: true,
        sound: 1,
        ..Default::default()
    };
    let r = run(cfg, 0.8, 4096);
    let i = r.rx.video.info();
    assert!(i.line_locked && i.lines == 525, "{i:?}");
    assert_eq!(i.colour, "NTSC M 525/59.94");
    let e = last_bars(&r);
    assert!(e < 8.0, "bar error {e}");
    assert!(has(&r, "Caption: ONAIR CAPTION 1"), "{:?}", r.decodes);
    assert_eq!(r.rx.sound_now, "FM mono");
    let t = tone(&r.left, 1000.0);
    assert!(t > 0.2, "{t}");
}

#[test]
fn secam_l_positive_am_sound() {
    let cfg = AtvGenConfig {
        sys: Sys::L,
        colour: Colour::Secam,
        cnr_db: 35.0,
        sound: 1,
        ..Default::default()
    };
    let r = run(cfg, 0.8, 4096);
    let i = r.rx.video.info();
    assert!(i.line_locked && i.positive, "{i:?}");
    assert_eq!(i.colour, "SECAM L 625/50");
    let e = last_bars(&r);
    assert!(e < 8.0, "bar error {e}");
    assert_eq!(r.rx.sound_now, "AM mono");
    let t = tone(&r.left, 1000.0);
    assert!(t > 0.2, "{t}");
}

#[test]
fn pal_dk_a2_frequency_and_clock_offset() {
    let cfg = AtvGenConfig {
        sys: Sys::DK,
        cnr_db: 35.0,
        cfo_hz: 150e3,
        sro_ppm: 40.0,
        sound2: Sound2::A2Stereo,
        ..Default::default()
    };
    let r = run(cfg, 1.0, 4096);
    let i = r.rx.video.info();
    assert!(i.line_locked && !i.positive, "{i:?}");
    assert_eq!(i.colour, "PAL D/K 625/50");
    let e = last_bars(&r);
    assert!(e < 6.0, "bar error {e}");
    assert_eq!(r.rx.sound_now, "A2 stereo");
    let (l1, r15) = (tone(&r.left, 1000.0), tone(&r.right, 1500.0));
    assert!(
        l1 > 3.0 * tone(&r.left, 1500.0) && r15 > 3.0 * tone(&r.right, 1000.0),
        "{l1} {r15}"
    );
}

#[test]
fn locks_at_cnr_20() {
    let cfg = AtvGenConfig {
        sys: Sys::I,
        cnr_db: 20.0,
        pattern: Pattern::Bars,
        ..Default::default()
    };
    let r = run(cfg, 0.6, 4096);
    let i = r.rx.video.info();
    assert!(i.line_locked && i.colour_on, "{i:?}");
    let e = last_bars(&r);
    assert!(e < 20.0, "bar error {e}");
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let mut sets = Vec::new();
    for b in [1usize, 37, 4096] {
        let cfg = AtvGenConfig {
            sys: Sys::I,
            teletext: true,
            wss: Some(3),
            ..Default::default()
        };
        let r = run(cfg, 0.35, b);
        let mut d = r.decodes.clone();
        d.sort();
        sets.push(d);
    }
    assert!(
        sets[0].iter().any(|d| d.starts_with("Teletext P100")),
        "{:?}",
        sets[0]
    );
    assert_eq!(sets[0], sets[1]);
    assert_eq!(sets[1], sets[2]);
}

#[test]
fn bad_input_does_not_panic() {
    let mut rx = AtvRx::new(ModeId("analog_tv"), 10e6);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut rng = crate::util::Prng::new(9);
    let mut v = vec![Complex32::new(0.0, 0.0); 100_000];
    for _ in 0..8 {
        rng.add_noise(&mut v, 1.0);
        rx.process(&v, &mut out);
    }
    let nan = vec![Complex32::new(f32::NAN, f32::INFINITY); 70_000];
    rx.process(&nan, &mut out);
    let big = vec![Complex32::new(1e30, -1e30); 70_000];
    rx.process(&big, &mut out);
    assert!(!rx.status().locked);
    for p in rx.params() {
        assert!(rx.set_param(&p.key, &p.value).is_ok());
    }
    assert!(rx.set_param("system", "nonsense").is_err());
    assert!(rx.set_param("system", "M").is_ok());
    rx.process(&v, &mut out);
}

#[test]
fn vsb_chain_is_flat() {
    let fs: f64 = 10e6;
    let fmt = Format::new(Sys::G, Colour::Pal).unwrap();
    let g = AtvGen::new(ModeId("x"), AtvGenConfig::default()).unwrap();
    let vsb = g.vsb_taps();
    let mut ny = Nyquist::new(fs, fmt.vestigial_mhz * 1e6, fmt.video_bw_mhz * 1e6, None);
    for fm in [0.2, 0.6, 0.9, 1.5, 3.0, 4.0, 4.43] {
        let n = 3000;
        let e: Vec<f32> = (0..n)
            .map(|i| 1.0 + 0.1 * (2.0 * PI * fm * 1e6 * i as f64 / fs).cos() as f32)
            .collect();
        let y: Vec<Complex32> = (0..n)
            .map(|i| {
                let mut z = Complex32::new(0.0, 0.0);
                for (k, c) in vsb.iter().enumerate() {
                    let j = i as i64 - (vsb.len() - 1 - k) as i64;
                    if j >= 0 {
                        z += c * e[j as usize];
                    }
                }
                z
            })
            .collect();
        let mut v = Vec::new();
        ny.reset();
        ny.process(&y, &mut v);
        let s = &v[500..];
        let m = s.iter().sum::<f32>() / s.len() as f32;
        let a =
            (2.0 * s.iter().map(|x| (x - m) * (x - m)).sum::<f32>() / s.len() as f32).sqrt() / 0.1;
        assert!((a - 1.0).abs() < 0.05, "{fm} MHz: {a}");
    }
}
