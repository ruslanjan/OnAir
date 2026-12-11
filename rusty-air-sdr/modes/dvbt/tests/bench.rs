// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Speed of the parts (run with --ignored --nocapture).

use rusty_air_sdr_mode_dvbt::dvbt::core::*;
use std::time::Instant;

#[test]
#[ignore]
fn bench_viterbi() {
    let n = 2_000_000usize;
    let mut soft = vec![0i8; 2 * n];
    let mut s = 1u32;
    for v in soft.iter_mut() {
        s = s.wrapping_mul(1103515245).wrapping_add(12345);
        *v = if (s >> 16) & 1 == 0 { 40 } else { -40 };
    }
    let mut bits = Vec::new();
    let t = Instant::now();
    viterbi(&soft, &mut bits);
    let el = t.elapsed().as_secs_f64();
    eprintln!("viterbi {:.1} Mbit/s", n as f64 / el / 1e6);
}

#[test]
#[ignore]
fn bench_viterbi_1core() {
    let n = 2_000_000usize;
    let mut soft = vec![0i8; 2 * n];
    let mut s = 1u32;
    for v in soft.iter_mut() {
        s = s.wrapping_mul(1103515245).wrapping_add(12345);
        *v = if (s >> 16) & 1 == 0 { 40 } else { -40 };
    }
    let mut bits = vec![0u8; n];
    let mut dec = Vec::new();
    let t = Instant::now();
    for (c, b) in soft.chunks(32768).zip(bits.chunks_mut(16384)) {
        rusty_air_sdr_mode_dvbt::viterbi::decode(c, b, &mut dec);
    }
    let el = t.elapsed().as_secs_f64();
    eprintln!("viterbi 1 core {:.1} Mbit/s", n as f64 / el / 1e6);
}

#[test]
#[ignore]
fn bench_dvbt_8k64() {
    use rusty_air_sdr_core::Complex32;
    use rusty_air_sdr_mode_dvbt::dvbt::fec::FecOut;
    use rusty_air_sdr_mode_dvbt::dvbt::modulator::DvbtModulator;
    use rusty_air_sdr_mode_dvbt::dvbt::rx::DvbtDemod;
    use rusty_air_sdr_mode_tvcore::tsgen::{TsGen, TsGenConfig};
    let fs = 64e6 / 7.0;
    let secs: f64 = std::env::var("BENCH_SECS")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(1.0);
    let p = Params {
        mode: MODE_8K,
        guard: 2,
        modulation: 2,
        cr_hp: 1,
        cr_lp: 1,
        ..Default::default()
    };
    let mut ts = TsGen::new(TsGenConfig::default());
    let mut m = DvbtModulator::new(p, Box::new(move || ts.next_packet()));
    let mut x: Vec<Complex32> = Vec::new();
    while x.len() < (secs * fs) as usize {
        m.next_symbol(&mut x);
    }
    let mut d = DvbtDemod::new(fs);
    let mut out = Vec::new();
    let t = Instant::now();
    for c in x.chunks(8192) {
        d.feed(c, &mut out);
    }
    let el = t.elapsed().as_secs_f64();
    let n = out
        .iter()
        .filter(|o| matches!(o, FecOut::Packet(_)))
        .count();
    eprintln!("dvbt 8k 64qam: {n} packets, {:.2}x real time", secs / el);
}

#[test]
#[ignore]
fn bench_t2_8k64() {
    use rusty_air_sdr_core::Complex32;
    use rusty_air_sdr_mode_dvbt::t2::modulator::{T2Modulator, T2TxParams};
    use rusty_air_sdr_mode_dvbt::t2::rx::T2Demod;
    use rusty_air_sdr_mode_tvcore::tsgen::{TsGen, TsGenConfig};
    let fs = 64e6 / 7.0;
    let frames: usize = std::env::var("BENCH_FRAMES")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(4);
    let mut ts = TsGen::new(TsGenConfig::default());
    let mut m =
        T2Modulator::new(T2TxParams::default(), Box::new(move || ts.next_packet())).unwrap();
    let mut x: Vec<Complex32> = vec![Complex32::new(0.0, 0.0); 3000];
    for _ in 0..frames {
        m.next_frame(&mut x);
    }
    x.extend(std::iter::repeat_n(Complex32::new(0.0, 0.0), 3000));
    let mut d = T2Demod::new(fs);
    let mut out = Vec::new();
    let t = Instant::now();
    for c in x.chunks(8192) {
        d.feed(c, &mut out);
    }
    let el = t.elapsed().as_secs_f64();
    eprintln!(
        "t2 8k 64qam: {} outputs, {:.2}x real time",
        out.len(),
        x.len() as f64 / fs / el
    );
}
