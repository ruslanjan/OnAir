// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The encoder (test signals): picks the cheapest option per block.
pub fn rice_encode(input: &[u16], p: &RiceParams) -> Vec<u8> {
    let bps = p.bits_per_sample.clamp(1, 16);
    let j = p.block_size.clamp(1, 64);
    let rsi_b = p.rsi_blocks.max(1);
    let id_len = id_length(bps);
    let id_uncomp = (1u32 << id_len) - 1;
    let k_max = (1u32 << id_len) - 3;
    let xmax = (1i64 << bps) - 1;
    let mut bw = BitWr::default();
    let total = input.len().div_ceil(j) * j;
    let v: Vec<u32> = (0..total)
        .map(|i| (*input.get(i).or(input.last()).unwrap_or(&0) as u32).min(xmax as u32))
        .collect();
    let mut start = 0;
    while start < total {
        let len = (rsi_b * j).min(total - start);
        let r: Vec<u32> = (0..len)
            .map(|i| {
                if !p.preprocess || i == 0 {
                    v[start + i]
                } else {
                    map_residual(v[start + i] as i64, v[start + i - 1] as i64, xmax)
                }
            })
            .collect();
        let blocks = len / j;
        let mut b = 0;
        while b < blocks {
            let reference = p.preprocess && b == 0;
            let o = &r[b * j..(b + 1) * j];
            let i0 = if reference { 1 } else { 0 };
            if o[i0..].iter().all(|&x| x == 0) {
                let mut run = 1;
                while b + run < blocks && run < SEGMENT - (b % SEGMENT) {
                    if r[(b + run) * j..(b + run + 1) * j].iter().any(|&x| x != 0) {
                        break;
                    }
                    run += 1;
                }
                let to_end = (blocks - b).min(SEGMENT - (b % SEGMENT));
                bw.put(0, id_len);
                bw.put(0, 1);
                if reference {
                    bw.put(o[0], bps);
                }
                if run < ROS {
                    bw.fs(run as u32 - 1);
                } else if run == to_end {
                    bw.fs(ROS as u32 - 1);
                } else {
                    bw.fs(run as u32);
                }
                b += run;
                continue;
            }
            let mut best = (j as u64) * bps as u64;
            let mut opt: i32 = -2;
            let mut k = 0;
            while k <= k_max && k < bps {
                let mut c: u64 = o[i0..]
                    .iter()
                    .map(|&x| (x >> k) as u64 + 1 + k as u64)
                    .sum();
                if reference {
                    c += bps as u64;
                }
                if c < best {
                    best = c;
                    opt = k as i32;
                }
                k += 1;
            }
            {
                let mut c = 1 + if reference { bps as u64 } else { 0 };
                let mut ok = true;
                let mut i = 0;
                while i < j && ok {
                    let a = if reference && i == 0 { 0 } else { o[i] } as u64;
                    let bb = if i + 1 < j { o[i + 1] } else { 0 } as u64;
                    let g = (a + bb) * (a + bb + 1) / 2 + bb;
                    if g > SE_MAX as u64 {
                        ok = false;
                    } else {
                        c += g + 1;
                    }
                    i += 2;
                }
                if ok && c < best && j.is_multiple_of(2) {
                    opt = -1;
                }
            }
            if opt == -2 {
                bw.put(id_uncomp, id_len);
                for &x in o {
                    bw.put(x, bps);
                }
            } else if opt == -1 {
                bw.put(0, id_len);
                bw.put(1, 1);
                if reference {
                    bw.put(o[0], bps);
                }
                let mut i = 0;
                while i < j {
                    let a = if reference && i == 0 { 0 } else { o[i] };
                    let bb = o[i + 1];
                    bw.fs((a + bb) * (a + bb + 1) / 2 + bb);
                    i += 2;
                }
            } else {
                let k = opt as u32;
                bw.put(k + 1, id_len);
                if reference {
                    bw.put(o[0], bps);
                }
                for &x in &o[i0..] {
                    bw.fs(x >> k);
                }
                if k > 0 {
                    for &x in &o[i0..] {
                        bw.put(x & ((1 << k) - 1), k);
                    }
                }
            }
            b += 1;
        }
        if p.byte_align_rsi {
            bw.align();
        }
        start += rsi_b * j;
    }
    bw.out
}
