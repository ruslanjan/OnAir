// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::util::Noise;
use crate::wifi::proto::append_fcs;

fn frame(n: usize) -> Vec<u8> {
    let mut f: Vec<u8> = (0..n).map(|i| (i * 37 + 5) as u8).collect();
    append_fcs(&mut f);
    f
}

fn run(qpsk: bool, snr: f64, cfo: f64, lead: usize, blk: usize) -> Vec<OfdmFrame> {
    let f = frame(100);
    let mut x = vec![Complex32::new(0., 0.); lead];
    for _ in 0..3 {
        x.extend(tx_ppdu(&f, 0x5D, qpsk).iter().map(|v| v * 0.25));
        x.extend(std::iter::repeat_n(Complex32::new(0., 0.), 3000));
    }
    for (i, v) in x.iter_mut().enumerate() {
        *v *= Complex32::from_polar(1., (2. * PI * cfo * i as f64 / RATE) as f32);
    }
    Noise::new(7).add(&mut x, 0.0625 / 10f64.powf(snr / 10.));
    let mut rx = OfdmRx::new();
    rx.allow_qpsk = qpsk;
    let mut out = Vec::new();
    for c in x.chunks(blk) {
        rx.feed(c, &mut out);
    }
    assert!(out.iter().all(|o| o.data == f));
    out
}

#[test]
fn loopback() {
    assert_eq!(run(false, 40., 0., 500, 4096).len(), 3);
    let o = run(false, 12., 80e3, 777, 37);
    assert_eq!(o.len(), 3);
    assert!(
        (o[0].info.cfo_hz - 80e3).abs() < 3e3,
        "{}",
        o[0].info.cfo_hz
    );
    assert_eq!(run(true, 15., -60e3, 100, 1).len(), 3);
    assert_eq!(run(true, 15., -60e3, 100, 1)[0].info.rate_mbps, 12);
}
