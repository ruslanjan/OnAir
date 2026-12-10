// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The generator: GSC pages, single and batch.

use super::*;

// ---- generator ----

#[derive(Clone, Copy)]
pub struct GscPath {
    pub offset_hz: f64,
    pub drift_hz_s: f64,
    pub ppm: f64,
    pub ppm_per_s: f64,
    pub dev_hz: f64,
    pub invert: bool,
}
impl Default for GscPath {
    fn default() -> Self {
        GscPath {
            offset_hz: 0.0,
            drift_hz_s: 0.0,
            ppm: 0.0,
            ppm_per_s: 0.0,
            dev_hz: 4500.0,
            invert: false,
        }
    }
}

#[derive(Clone, Default)]
pub struct GscSeg {
    pub bits: Vec<u8>,
    pub voice_sec: f64,
}

#[derive(Clone, Copy, PartialEq)]
pub enum PageType {
    Tone,
    Numeric,
    Alpha,
    Voice,
}

#[derive(Clone)]
pub struct Page {
    pub code: u32,
    pub function: u32,
    pub ty: PageType,
    pub text: String,
}

pub(super) fn address_of(b: &mut Vec<u8>, pg: &Page) {
    let (_, w1, w2, _) = words_of_code(pg.code);
    push_address(b, w1, w2, pg.function);
}

/// Each page sent alone: preamble, start code, address, message or activation + voice + activation.
pub fn single(pages: &[Page]) -> Vec<GscSeg> {
    let mut s = Vec::new();
    for pg in pages {
        let mut g = GscSeg::default();
        push_preamble(&mut g.bits, words_of_code(pg.code).0, false);
        push_start_code(&mut g.bits);
        address_of(&mut g.bits, pg);
        match pg.ty {
            PageType::Numeric | PageType::Alpha => {
                push_message(&mut g.bits, &pg.text, pg.ty == PageType::Numeric);
            }
            PageType::Voice => {
                push_activation(&mut g.bits);
                g.voice_sec = 2.0;
                s.push(g);
                g = GscSeg::default();
                push_activation(&mut g.bits);
            }
            PageType::Tone => {}
        }
        push_comma(&mut g.bits, 2 * BLOCK_BITS, 1);
        s.push(g);
    }
    s
}

/// A batch: one inverted preamble, a start code, then the pages back to back.
pub fn batch(preamble: u32, pages: &[Page]) -> Vec<GscSeg> {
    let mut g = GscSeg::default();
    push_preamble(&mut g.bits, preamble, true);
    push_start_code(&mut g.bits);
    let mut blocks = 0;
    for pg in pages {
        address_of(&mut g.bits, pg);
        blocks += 1;
        if pg.ty == PageType::Numeric || pg.ty == PageType::Alpha {
            blocks += push_message(&mut g.bits, &pg.text, pg.ty == PageType::Numeric);
        }
    }
    while blocks < 16 {
        push_comma(&mut g.bits, BLOCK_BITS, 1);
        blocks += 1;
    }
    push_comma(&mut g.bits, BLOCK_BITS, 1);
    vec![g]
}

/// Non-battery-saver: a 75 Hz square-wave preamble, no start code.
pub fn no_preamble(pages: &[Page]) -> Vec<GscSeg> {
    let mut g = GscSeg::default();
    for i in 0..225 {
        let v = ((i / 2) & 1) as u8;
        g.bits.extend_from_slice(&[v; 4]);
    }
    for pg in pages {
        address_of(&mut g.bits, pg);
        if pg.ty == PageType::Numeric || pg.ty == PageType::Alpha {
            push_message(&mut g.bits, &pg.text, pg.ty == PageType::Numeric);
        }
    }
    push_comma(&mut g.bits, 2 * BLOCK_BITS, 1);
    vec![g]
}

pub fn gsc_signal(segs: &[GscSeg], fs: f64, p: &GscPath, seed: u64) -> Vec<C32> {
    let mut fr: Vec<f32> = vec![0.0; fs as usize];
    let mut t = 1.0;
    let mut r = Rng::new(seed);
    for s in segs {
        let mut acc = 0.0;
        for &v in &s.bits {
            let ppm = p.ppm + p.ppm_per_s * t;
            let dur = (1.0 / FAST_BAUD) * (1.0 + ppm * 1e-6);
            acc += dur * fs;
            let n = acc.floor();
            acc -= n;
            let sgn = if v != 0 { 1.0 } else { -1.0 } * if p.invert { -1.0 } else { 1.0 };
            fr.extend(std::iter::repeat_n((sgn * p.dev_hz) as f32, n as usize));
            t += dur;
        }
        if s.voice_sec > 0.0 {
            let n = (s.voice_sec * fs) as usize;
            let (mut p1, mut p2, mut env) = (0f64, 0f64, 0f64);
            for i in 0..n {
                if i % 2000 == 0 {
                    env = 0.3 + 0.7 * r.gauss().abs();
                }
                p1 += 2.0 * PI * 430.0 / fs;
                p2 += 2.0 * PI * 1170.0 / fs;
                fr.push((env * 1800.0 * (p1.sin() + 0.6 * p2.sin())) as f32);
            }
            t += s.voice_sec;
        }
    }
    fr.extend(std::iter::repeat_n(0.0, fs as usize));
    let a = 1.0 - (-2.0 * PI * 900.0 / fs).exp();
    let mut y = 0.0;
    let mut m = FmMod::default();
    fr.iter()
        .enumerate()
        .map(|(i, &f)| {
            y += a * (f as f64 - y);
            let tt = i as f64 / fs;
            m.step(y + p.offset_hz + p.drift_hz_s * tt, fs)
        })
        .collect()
}

/// Noise for an SNR in 12.5 kHz (unit-amplitude signal).
pub fn gsc_noise(x: &mut [C32], snr_db: f64, fs: f64, seed: u64) {
    let power = 10f64.powf(-snr_db / 10.0) * fs / 12500.0;
    let mut r = Rng::new(seed);
    for v in x.iter_mut() {
        *v += r.cnoise((power / 2.0).sqrt());
    }
}

pub fn mix_pages() -> Vec<Page> {
    vec![
        Page {
            code: 954853,
            function: 1,
            ty: PageType::Tone,
            text: String::new(),
        },
        Page {
            code: 10362,
            function: 2,
            ty: PageType::Numeric,
            text: "555 1234-99".into(),
        },
        Page {
            code: 123456,
            function: 3,
            ty: PageType::Alpha,
            text: "CALL THE OFFICE AT 9".into(),
        },
        Page {
            code: 789012,
            function: 4,
            ty: PageType::Voice,
            text: String::new(),
        },
    ]
}

pub fn generator() -> Box<dyn Generator> {
    let mut x = gsc_signal(&single(&mix_pages()), RATE, &GscPath::default(), 7);
    x.truncate(x.len().saturating_sub((RATE * 0.5) as usize));
    Box::new(LoopGen::new(ID, x, 0.05, 7))
}
