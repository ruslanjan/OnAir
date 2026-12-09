// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// CCSDS pieces, copied from the wxsat crate (modes/wxsat/src/ccsds.rs; port of core/src/meteor/meteor_proto.cpp's
// frame layer, core/src/hrpt/hrpt_proto.cpp's Viterbi and core/src/ccsds/ccsds_rice.cpp), with the Rice coder's
// plain CCSDS 121 bit stream (no byte alignment between reference sample intervals, as VIIRS sends it) added:
// the randomiser, Reed-Solomon (255,223) in the dual or the conventional basis, the K = 7 r = 1/2
// convolutional code and a soft Viterbi decoder, a bit deframer, CRC-16, space packets across
// M_PDU zones (both directions) and the CCSDS 121 Rice coder.

use super::*;

impl BitWr {
    pub(super) fn put(&mut self, v: u32, k: u32) {
        for i in (0..k).rev() {
            if self.fill == 0 {
                self.out.push(0);
            }
            if (v >> i) & 1 != 0 {
                if let Some(l) = self.out.last_mut() {
                    *l |= 0x80 >> self.fill;
                }
            }
            self.fill = (self.fill + 1) & 7;
        }
    }
    pub(super) fn fs(&mut self, z: u32) {
        for _ in 0..z {
            self.put(0, 1);
        }
        self.put(1, 1);
    }
    pub(super) fn align(&mut self) {
        self.fill = 0;
    }
}

/// Decodes up to `samples` samples (each reference sample interval byte aligned, as SZIP). Returns
/// the samples decoded (fewer when the data ran out or were corrupt).
pub fn rice_decode(input: &[u8], p: &RiceParams, samples: usize) -> Vec<u16> {
    let bps = p.bits_per_sample.clamp(1, 16);
    let j = p.block_size.clamp(1, 64);
    let rsi_b = p.rsi_blocks.clamp(1, 4096);
    let id_len = id_length(bps);
    let id_uncomp = (1u32 << id_len) - 1;
    let xmax = (1i64 << bps) - 1;
    let mut br = BitRd {
        p: input,
        pos: 0,
        bad: false,
    };
    let samples = samples.min(1 << 24);
    let mut out = Vec::with_capacity(samples);
    let mut res = vec![0u32; rsi_b * j];
    while out.len() < samples {
        let left = samples - out.len();
        let want = (rsi_b * j).min(left.div_ceil(j) * j);
        let blocks = want / j;
        let mut got = 0usize;
        let mut b = 0usize;
        while b < blocks && !br.bad {
            let reference = p.preprocess && b == 0;
            let base = b * j;
            let id = br.get(id_len);
            if id == 0 {
                let se = br.get(1);
                if reference {
                    res[base] = br.get(bps);
                }
                if se != 0 {
                    let mut i = if reference { 1 } else { 0 };
                    while i < j {
                        let m = br.fs();
                        if m > SE_MAX || br.bad {
                            br.bad = true;
                            break;
                        }
                        let mut s = 0u32;
                        while (s + 1) * (s + 2) / 2 <= m {
                            s += 1;
                        }
                        let bb = m - s * (s + 1) / 2;
                        let aa = s - bb;
                        if i & 1 == 0 {
                            res[base + i] = aa;
                            i += 1;
                            if i < j {
                                res[base + i] = bb;
                                i += 1;
                            }
                        } else {
                            res[base + i] = bb;
                            i += 1;
                        }
                    }
                    b += 1;
                } else {
                    let f = br.fs() as usize;
                    let mut zb = f + 1;
                    if zb == ROS {
                        zb = (blocks - b).min(SEGMENT - (b % SEGMENT));
                    } else if zb > ROS {
                        zb -= 1;
                    }
                    zb = zb.min(blocks - b).max(1);
                    let from = if reference { 1 } else { 0 };
                    for v in res[base + from..base + zb * j].iter_mut() {
                        *v = 0;
                    }
                    b += zb;
                }
            } else if id == id_uncomp {
                for i in 0..j {
                    res[base + i] = br.get(bps);
                }
                b += 1;
            } else {
                let k = id - 1;
                let mut i0 = 0;
                if reference {
                    res[base] = br.get(bps);
                    i0 = 1;
                }
                for i in i0..j {
                    let f = br.fs();
                    res[base + i] = if k < 32 {
                        f.checked_shl(k).unwrap_or(0)
                    } else {
                        0
                    };
                }
                if k > 0 {
                    for i in i0..j {
                        res[base + i] |= br.get(k);
                    }
                }
                b += 1;
            }
            if !br.bad {
                got = b.min(blocks) * j;
            }
        }
        let take = got.min(want).min(left);
        if p.preprocess {
            let mut x = 0i64;
            for (i, &r) in res.iter().enumerate().take(take) {
                x = if i == 0 {
                    (r as i64).min(xmax)
                } else {
                    unmap_residual(r, x, xmax)
                };
                x = x.clamp(0, xmax);
                out.push(x as u16);
            }
        } else {
            for &r in res.iter().take(take) {
                out.push((r as i64).min(xmax) as u16);
            }
        }
        if br.bad || got < want {
            break;
        }
        if p.byte_align_rsi {
            br.align();
        }
    }
    out
}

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
