// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::super::phy::{FrameEncoder, header, su_set_crc};
use super::*;
use crate::util::Noise;

fn run(rate: u32, cfo: f64, ppm: f64, ebn0: f64, frames: usize) -> (usize, usize) {
    let fs = 48000.0;
    let f = frame_format(rate).unwrap();
    let mut enc = FrameEncoder::new(f);
    let mut m = Modulator::new(rate, fs, ppm);
    let mut sent = Vec::new();
    for k in 0..frames {
        let mut info: Vec<u8> = (0..f.info_bytes())
            .map(|i| (i * 31 + k * 7) as u8)
            .collect();
        for su in info.chunks_exact_mut(12) {
            su_set_crc(su);
        }
        let bits = enc.frame(&info, header(1, 0, 0, k as u16));
        m.push_bits(&bits);
        sent.push(info);
    }
    let n = (m.queued_bits() as f64 * fs / rate as f64) as usize;
    let mut x = vec![C::new(0.0, 0.0); n];
    m.generate(&mut x);
    let mut nz = Noise::new(5);
    let w = 2.0 * PI * cfo / fs;
    for (i, v) in x.iter_mut().enumerate() {
        let ph = w * i as f64;
        *v *= C::new(ph.cos() as f32, ph.sin() as f32);
    }
    // N0 = 2 sigma^2 / fs; Eb = 1 / rate  =>  sigma^2 = fs / (2 rate Eb/N0)
    let s2 = fs / (2.0 * rate as f64 * 10f64.powf(ebn0 / 10.0));
    nz.add_sigma(&mut x, s2.sqrt());
    let mut d = Demod::new(rate, fs, if rate == 10500 { 1500.0 } else { 700.0 });
    let mut ev = Vec::new();
    for c in x.chunks(1000) {
        d.feed(c, &mut ev);
    }
    let good = ev
        .iter()
        .filter(|e| e.sus_bad == 0 && sent.contains(&e.bytes))
        .count();
    (good, ev.len())
}

#[test]
fn demod_each_rate() {
    for (rate, frames) in [(600u32, 8), (1200, 12), (10500, 30)] {
        let (good, all) = run(rate, 230.0, 30.0, 9.0, frames);
        assert!(
            good + 5 >= frames,
            "rate {rate}: {good} good of {all}, {frames} sent"
        );
    }
}
