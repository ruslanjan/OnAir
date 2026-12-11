// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The test signal: 24 kHz complex, the sub-carrier at +1800 Hz, no noise.
pub fn gen_high_rate(c: &HdrGenCfg, data_bits: &[u8]) -> Vec<Cf> {
    if !valid(c.bps, c.frames) {
        return Vec::new();
    }
    let bpsym = bits_per_symbol(c.bps);
    let k = input_bits(c.bps, c.frames);
    let mut sy: Vec<Cf> = Vec::new();
    for _ in 0..c.agc_blocks.min(7) {
        sy.extend(SYNC184.iter().map(|&s| psk8(s as i32).conj()));
    }
    sy.extend(SYNC184.iter().map(|&s| psk8(s as i32)));
    let blk = block103(d_values(c.bps, c.frames));
    sy.extend(blk.iter().map(|&s| psk8(s as i32)));
    let mut bits = data_bits.to_vec();
    if c.eom {
        bits.extend((0..32).rev().map(|i| ((EOM >> i) & 1) as u8));
    }
    while bits.is_empty() || !bits.len().is_multiple_of(k) {
        bits.push(0);
    }
    let it = scr_iters(c.bps);
    let mut f = 1usize;
    for b0 in (0..bits.len()).step_by(k) {
        let tx = encode_block(&bits[b0..b0 + k], c.bps, c.frames);
        let last_block = b0 + k >= bits.len();
        for fr in 0..c.frames as usize {
            for i in 0..DATA {
                let mut label = 0usize;
                for q in 0..bpsym {
                    label = (label << 1) | tx[(fr * DATA + i) * bpsym + q] as usize;
                }
                sy.push(data_point(c.bps, label, scramble(i, it)));
            }
            let last = last_block && fr == c.frames as usize - 1;
            if f < FRAMES_PER_SUPER || last {
                let sg = if f < FRAMES_PER_SUPER {
                    probe_sign(f, c.bps, c.frames)
                } else {
                    1
                };
                sy.extend(
                    PROBE_PLUS
                        .iter()
                        .map(|&p| psk8(p as i32 + if sg < 0 { 4 } else { 0 })),
                );
            } else {
                sy.extend(blk.iter().map(|&s| psk8(s as i32)));
            }
            f = f % FRAMES_PER_SUPER + 1;
        }
    }
    modulate_points(&sy, c.lead_sec, c.tail_sec)
}
