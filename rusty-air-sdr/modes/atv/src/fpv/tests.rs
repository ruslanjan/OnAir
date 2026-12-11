// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::atv::rx::tests::tone;
use crate::atv::video::tests::bar_error;

fn run(
    c: FpvGenConfig,
    secs: f64,
    block: usize,
) -> (FpvRx, Vec<rusty_air_sdr_core::ImageOut>, Vec<f32>, Vec<String>) {
    let mut g = FpvGen::new(c);
    let mut rx = FpvRx::default();
    rx.set_tuning(5806e6, 0.0);
    let mut buf = vec![Complex32::new(0.0, 0.0); block];
    let mut out = RxOutput::default();
    let (mut im, mut au, mut de) = (Vec::new(), Vec::new(), Vec::new());
    let mut n = 0usize;
    while (n as f64) < secs * RATE {
        g.generate(&mut buf);
        out.clear();
        rx.process(&buf, &mut out);
        im.append(&mut out.images);
        if let Some(a) = out.audio.take() {
            au.extend(a.samples);
        }
        de.extend(out.decodes.iter().map(|d| d.summary.clone()));
        n += block;
    }
    (rx, im, au, de)
}

#[test]
fn channel_plan() {
    assert_eq!(all_channels().len(), 56);
    assert_eq!(names_near(5806e6, 2e6), "A4 / R5");
    assert_eq!(names_near(1200e6, 1e6), "G4");
}

#[test]
fn pal_picture_and_sound_cnr20() {
    let c = FpvGenConfig {
        cnr_db: 20.0,
        cfo_hz: 300e3,
        ..Default::default()
    };
    let (rx, im, au, de) = run(c, 0.6, 8192);
    let i = rx.video.info();
    assert!(i.line_locked && i.field_locked && i.colour_on, "{i:?}");
    assert_eq!(i.colour, "PAL B/G 625/50");
    let p = im.last().expect("picture");
    let e = bar_error(&p.rgba, p.width as usize, p.height as usize);
    assert!(e < 10.0, "bar error {e}");
    assert_eq!(rx.sub_hz, 6.5e6);
    let t = tone(&au, 1000.0);
    assert!(t > 0.3, "{t}");
    assert!(de.iter().any(|d| d.contains("A4 / R5")), "{de:?}");
}

#[test]
fn ntsc_sync_high_and_6_mhz_sound() {
    let c = FpvGenConfig {
        ntsc: true,
        sync_low: false,
        sound: 2,
        cnr_db: 25.0,
        ..Default::default()
    };
    let (rx, im, au, _) = run(c, 0.6, 4096);
    let i = rx.video.info();
    assert!(i.line_locked && i.lines == 525 && i.colour_on, "{i:?}");
    let p = im.last().expect("picture");
    let e = bar_error(&p.rgba, p.width as usize, p.height as usize);
    assert!(e < 10.0, "bar error {e}");
    assert_eq!(rx.sub_hz, 6.0e6);
    assert!(tone(&au, 1000.0) > 0.3);
}

#[test]
fn block_sizes_and_bad_input() {
    let mut first: Option<(bool, u32)> = None;
    for b in [1usize, 37, 4096] {
        let (rx, _, _, _) = run(
            FpvGenConfig {
                pattern: Pattern::Bars,
                ..Default::default()
            },
            0.2,
            b,
        );
        let i = rx.video.info();
        let k = (i.field_locked, i.lines);
        assert!(k.0, "block {b}");
        if let Some(f) = first {
            assert_eq!(f, k);
        }
        first = Some(k);
    }
    let mut rx = FpvRx::default();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    rx.process(&vec![Complex32::new(f32::NAN, 1.0); 50_000], &mut out);
    let mut v = vec![Complex32::new(0.0, 0.0); 200_000];
    Prng::new(4).add_noise(&mut v, 1.0);
    rx.process(&v, &mut out);
    assert!(!rx.status().locked);
    assert!(rx.set_param("deviation", "99").is_err());
}
