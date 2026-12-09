// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::atv::card::{BARS_END, Pattern};
use crate::atv::tx::Composite;
use crate::util::Prng;

/// Mean colour error (0..255) of the eight bars in a picture.
pub fn bar_error(pic: &[u8], w: usize, h: usize) -> f32 {
    let mut err = 0.0;
    for (b, want) in EBU_BARS.iter().enumerate() {
        let (mut acc, mut n) = ([0f32; 3], 0);
        let y0 = (h as f64 * 0.15) as usize;
        let y1 = (h as f64 * BARS_END * 0.9) as usize;
        for y in y0..y1 {
            for x in (w * b / 8 + w / 40)..(w * (b + 1) / 8 - w / 40) {
                for c in 0..3 {
                    acc[c] += pic[(y * w + x) * 4 + c] as f32;
                }
                n += 1;
            }
        }
        for c in 0..3 {
            err += (acc[c] / n as f32 - want[c] * 255.0).abs();
        }
    }
    err / 24.0
}

fn run(
    sys: Sys,
    colour: Colour,
    fs: f64,
    secs: f64,
    noise: f32,
) -> (VideoDecoder, Vec<(Vec<u8>, usize, usize)>) {
    let fmt = Format::new(sys, colour).unwrap();
    let mut c = Composite::new(fmt, Pattern::Card, fs, true, Some(8), true);
    let mut d = VideoDecoder::new(fs);
    d.sys_hint = sys;
    let mut rng = Prng::new(5);
    let mut pics = Vec::new();
    let n = (fs * secs) as usize;
    let mut buf = Vec::with_capacity(4096);
    for i in 0..n {
        buf.push(c.value(i as f64 / fs) + noise * rng.gauss() as f32);
        if buf.len() == 4096 {
            d.process(&buf);
            buf.clear();
            pics.extend(d.take_events().frames);
        }
    }
    (d, pics)
}

#[test]
fn composite_decodes_every_colour_system() {
    let cases = [
        (Sys::G, Colour::Pal, "PAL B/G 625/50"),
        (Sys::M, Colour::Ntsc, "NTSC M 525/59.94"),
        (Sys::L, Colour::Secam, "SECAM L 625/50"),
        (Sys::N, Colour::Pal, "PAL-N 625/50"),
        (Sys::M, Colour::Pal, "PAL-M 525/59.94"),
        (Sys::G, Colour::Ntsc, "NTSC 4.43 B/G 625/50"),
    ];
    for (sys, col, name) in cases {
        let (d, pics) = run(sys, col, 10e6, if sys == Sys::M { 0.6 } else { 0.4 }, 0.0);
        let i = d.info();
        assert_eq!(i.colour, name);
        assert!(i.colour_on && i.field_locked, "{i:?}");
        let (p, w, h) = pics.last().expect("picture");
        let e = bar_error(p, *w, *h);
        assert!(e < 3.0, "{name}: bar error {e}");
        if sys == Sys::M && col == Colour::Ntsc {
            assert!(d.captions.at(d.t_sec).contains("ONAIR CAPTION 1"));
        }
        if sys == Sys::G {
            assert_eq!(i.wss, Some(8));
            assert!(i.ttx_packets > 50);
        }
    }
    // a black and white picture stays grey
    let (d, pics) = run(Sys::M, Colour::Mono, 10e6, 0.3, 0.0);
    assert!(!d.info().colour_on);
    assert!(!pics.is_empty());
}
