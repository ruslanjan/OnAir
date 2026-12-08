// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ISDB-S: test signal -> noise, carrier and clock offsets -> receiver; the packets of the chosen stream bit-exact.

use onair_core::Complex32;
use onair_mode_isdbt::isdbs::core::*;
use onair_mode_isdbt::isdbs::rx::IsdbsRx;
use onair_mode_isdbt::isdbs::tx::{GenConfig, Generator, StreamSource};

fn source(id: u8, seed: u32) -> StreamSource {
    let mut c = 0u32;
    Box::new(move |p: &mut [u8; 188]| {
        p[1] = 0x01;
        p[2] = id;
        p[3] = 0x10 | (c & 15) as u8;
        let mut x = c.wrapping_mul(0x9E37_79B9) ^ seed ^ ((id as u32) << 24);
        p[4..8].copy_from_slice(&c.to_be_bytes());
        for b in p[8..].iter_mut() {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            *b = x as u8;
        }
        c += 1;
    })
}

fn expected(p: &[u8; 188], seed: u32) -> Option<(u8, u32)> {
    let id = p[2];
    let c = u32::from_be_bytes([p[4], p[5], p[6], p[7]]);
    let mut q = [0u8; 188];
    source_at(id, seed, c, &mut q);
    (q == *p).then_some((id, c))
}

fn source_at(id: u8, seed: u32, c: u32, p: &mut [u8; 188]) {
    p[0] = 0x47;
    p[1] = 0x01;
    p[2] = id;
    p[3] = 0x10 | (c & 15) as u8;
    let mut x = c.wrapping_mul(0x9E37_79B9) ^ seed ^ ((id as u32) << 24);
    p[4..8].copy_from_slice(&c.to_be_bytes());
    for b in p[8..].iter_mut() {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        *b = x as u8;
    }
}

struct Case {
    snr: f64,
    cfo: f64,
    ppm: f64,
    secs: f64,
    block: usize,
    select: Option<u8>,
    rate: f64,
}

impl Default for Case {
    fn default() -> Self {
        Case { snr: 200.0, cfo: 0.0, ppm: 0.0, secs: 0.12, block: 65536, select: None, rate: 2.0 * SYMBOL_RATE }
    }
}

/// (good packets in order, bad packets after the first good one, stream ids seen)
fn run(c: Case) -> (usize, usize, Vec<u8>, IsdbsRx) {
    let seed = 77;
    let cfg = GenConfig {
        sample_rate: c.rate,
        snr_db: c.snr,
        cfo_hz: c.cfo,
        clock_ppm: c.ppm,
        seed: 5,
        streams: vec![
            StreamCfg { modulation: TC8PSK23, slots: 36, ts_id: 0x4010 },
            StreamCfg { modulation: QPSK34, slots: 8, ts_id: 0x4011 },
            StreamCfg { modulation: BPSK12, slots: 4, ts_id: 0x4012 },
        ],
        sources: vec![source(1, seed), source(2, seed), source(3, seed)],
        ..Default::default()
    };
    let mut g = Generator::new(cfg).unwrap();
    let mut rx = IsdbsRx::new(c.rate);
    rx.select = c.select;
    let n = (c.secs * c.rate) as usize;
    let mut buf = vec![Complex32::default(); c.block];
    let mut done = 0;
    let (mut good, mut bad, mut ids) = (0, 0, Vec::new());
    let mut last: Option<(u8, u32)> = None;
    while done < n {
        let k = c.block.min(n - done);
        g.generate(&mut buf[..k]);
        rx.feed(&buf[..k]);
        done += k;
        for p in rx.packets.drain(..) {
            match expected(&p.data, seed) {
                Some((id, cnt)) => {
                    if !ids.contains(&id) {
                        ids.push(id);
                    }
                    if let Some((lid, lc)) = last
                        && lid == id
                        && cnt != lc + 1
                    {
                        bad += 1;
                    }
                    last = Some((id, cnt));
                    good += 1;
                }
                None if good > 0 => bad += 1,
                None => {}
            }
        }
    }
    (good, bad, ids, rx)
}

#[test]
fn clean_tc8psk() {
    let (good, bad, ids, rx) = run(Case::default());
    eprintln!("good {good} bad {bad} ids {ids:?} tmcc {} sf {} snr {:.1}", rx.tmcc_good, rx.super_frames, rx.snr_db());
    assert!(good > 1000);
    assert_eq!(bad, 0);
    assert_eq!(ids, vec![1]);
}
