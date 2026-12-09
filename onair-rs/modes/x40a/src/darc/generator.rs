// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The generator: a DARC subcarrier on an FM carrier.

use super::*;

/// A DARC test signal: `blocks` information blocks (channels 8, 9, A, B in turn) as MSK on 76 kHz in an FM multiplex
/// with a 19 kHz pilot and a 1 kHz tone; `errs` bit errors per block; `inv` inverts the data.
pub fn darc_signal(
    fs: f64,
    blocks: usize,
    errs: usize,
    inv: bool,
    scr: usize,
    no_data: bool,
    seed: u64,
) -> Vec<C32> {
    let mut rng = Rng::new(seed);
    let seq = scramble_seq(scr);
    let ch = [8u8, 9, 0xA, 0xB];
    let mut bits = Vec::with_capacity(blocks * BLOCK_BITS);
    for b in 0..blocks {
        let mut info = [0u8; INFO_BITS];
        for v in info.iter_mut() {
            *v = rng.bit();
        }
        let si = ch[b % 4];
        for k in 0..4 {
            info[k] = (si >> (3 - k)) & 1;
        }
        let mut body = encode_info(&info);
        for i in 0..BODY_BITS {
            body[i] ^= seq[i];
        }
        for e in 0..errs {
            body[(rng.next_u64() % 136) as usize + e * 136] ^= 1;
        }
        for k in 0..16 {
            bits.push(((BIC[b % 4] >> (15 - k)) & 1) as u8);
        }
        bits.extend_from_slice(&body);
    }
    let n = (bits.len() as f64 / 16000.0 * fs) as usize + (fs / 4.0) as usize;
    let (mut pm, mut ps, mut pp, mut pa) = (0f64, 0f64, 0f64, 0f64);
    (0..n)
        .map(|i| {
            let t = i as f64 / fs;
            let bi = (t * 16000.0) as usize;
            let mut f = 0.0;
            if !no_data && bi < bits.len() {
                let one = (bits[bi] != 0) != inv;
                f = 76000.0 + if one { 4000.0 } else { -4000.0 };
            }
            ps += 2.0 * PI * f / fs;
            pp += 2.0 * PI * 19000.0 / fs;
            pa += 2.0 * PI * 1000.0 / fs;
            let mpx = 20000.0 * pa.sin()
                + 7500.0 * pp.sin()
                + if f != 0.0 { 7500.0 * ps.sin() } else { 0.0 };
            pm = (pm + 2.0 * PI * mpx / fs).rem_euclid(2.0 * PI);
            C32::new(pm.cos() as f32, pm.sin() as f32)
        })
        .collect()
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(LoopGen::new(
        ID,
        darc_signal(RATE, 120, 0, false, 0, false, 5),
        0.02,
        6,
    ))
}
