// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ISDB-T and ISDB-TSB: generator -> offsets and noise -> receiver, bit-exact transport packets per layer.

mod common;

use common::*;
use onair_core::Complex32;
use onair_mode_isdbt::isdbt::core::*;
use onair_mode_isdbt::isdbt::rx::IsdbtRx;
use onair_mode_isdbt::isdbt::tx::{Generator, counting_source};

struct Case {
    p: Params,
    frames: usize,
    snr: f64,
    cfo: f64,
    ppm: f64,
    block: usize,
}

fn run(c: &Case) -> ([Check; 3], IsdbtRx) {
    let seed = 7;
    let mut g = Generator::new(c.p, counting_source(seed)).expect("valid params");
    let fs = g.sample_rate();
    let mut rx = IsdbtRx::new(fs, c.p.bw_mhz, c.p.tsb);
    let mut noise = Noise::new(11);
    let mut ph = 0.0;
    let mut clk = (c.ppm != 0.0).then(|| clock(fs, c.ppm));
    let mut frame = Vec::new();
    let mut out = Vec::new();
    for _ in 0..c.frames {
        frame.clear();
        g.next_frame(&mut frame);
        let x: &mut Vec<Complex32> = if let Some(r) = clk.as_mut() {
            out.clear();
            r.process(&frame, &mut out);
            &mut out
        } else {
            &mut frame
        };
        impair(x, fs, c.snr, c.cfo, &mut noise, &mut ph);
        for blk in x.chunks(c.block) {
            rx.feed(blk);
        }
    }
    let pk = std::mem::take(&mut rx.packets);
    (check(&pk, seed), rx)
}

fn default_params() -> Params {
    Params {
        mode: 3,
        guard: GI8,
        partial: true,
        layer: [
            Layer::new(1, QPSK, R23, 2),
            Layer::new(12, QAM64, R34, 1),
            Layer::default(),
        ],
        ..Params::default()
    }
}

fn expect(c: &[Check; 3], p: &Params, min_frames: usize) {
    for l in 0..3 {
        if !p.layer[l].used() {
            continue;
        }
        let k = packets_per_frame(p.mode, &p.layer[l]);
        assert!(c[l].exact, "layer {l}: {:?}", c[l]);
        assert_eq!(c[l].bad_after, 0, "layer {l}: {:?}", c[l]);
        assert!(c[l].good >= k * min_frames, "layer {l}: {:?}, {} per frame", c[l], k);
    }
}

#[test]
fn mode3_partial_64qam_clean() {
    let p = default_params();
    let (c, rx) = run(&Case { p, frames: 9, snr: 30.0, cfo: 0.0, ppm: 0.0, block: 4096 });
    eprintln!("{c:?} snr {:.1} {:?}", rx.snr_db(), rx.params());
    expect(&c, &p, 2);
}
