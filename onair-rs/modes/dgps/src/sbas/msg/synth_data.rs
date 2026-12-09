// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// SBAS L1 message content (RTCA DO-229, public description), ported from
// core/src/sbas/sbas_msg.cpp. Bit numbers are offsets into the 250 message
// bits from 0: preamble 0..7, type 8..13, data 14..225, CRC 226..249.
// Receive only: the corrections are shown, not applied.

use super::*;

/// Plausible data bits (212, d[0] is message bit 14) for a type; false when
/// the generator has no content for it (the caller keeps random bits).
pub fn synth_data(prn: u8, m: u64, t: u8, d: &mut [u8; 212]) -> bool {
    let put = |d: &mut [u8; 212], bit: usize, len: usize, v: i64| {
        put_bits(d, bit - 14, len, (v as u64 & ((1u64 << len) - 1)) as u32);
    };
    let period = (m / 16) as i64;
    let prn = usize::from(prn);
    match t {
        1 => {
            d.fill(0);
            for i in 1..=14 {
                put(d, 13 + i, 1, 1);
            }
            if (120..=138).contains(&prn) {
                put(d, 13 + prn, 1, 1);
            }
            put(d, 224, 2, 1);
        }
        2..=5 => {
            d.fill(0);
            let blk = usize::from(t - 2);
            put(d, 14, 2, 1);
            put(d, 16, 2, 1);
            for i in 0..13 {
                let slot = (13 * blk + i) as i64;
                put(d, 18 + 12 * i, 12, (slot * 23 + period * 3) % 120 - 60);
                put(d, 174 + 4 * i, 4, slot % 12);
            }
        }
        7 => {
            d.fill(0);
            put(d, 14, 4, 3);
            put(d, 18, 2, 1);
            for i in 0..MAX_SLOTS {
                put(d, 22 + 4 * i, 4, (i % 16) as i64);
            }
        }
        9 => {
            d.fill(0);
            let lon = (prn as f64 - 120.0) * 0.22;
            let r0 = 42_164_169.0;
            put(d, 14, 8, 17);
            put(d, 22, 13, (m % 5400) as i64);
            put(d, 35, 4, 2);
            put(d, 39, 30, (r0 * lon.cos() / 0.08).round() as i64);
            put(d, 69, 30, (r0 * lon.sin() / 0.08).round() as i64);
            put(d, 99, 25, 120);
            put(d, 206, 12, 40 - (m % 5) as i64);
            put(d, 218, 8, 3);
        }
        10 => {
            d.fill(0);
            for (bit, len, v) in [
                (14, 10, 80),
                (24, 10, 20),
                (34, 10, 60),
                (44, 9, 90),
                (53, 10, 30),
                (63, 9, 60),
                (72, 10, 40),
                (82, 10, 20),
                (92, 9, 100),
                (101, 6, 10),
                (107, 10, 300),
                (117, 9, 200),
                (126, 10, 50),
            ] {
                put(d, bit, len, v);
            }
        }
        12 => {
            d.fill(0);
            put(d, 14, 24, 7);
            put(d, 38, 32, -1100);
            for (bit, len, v) in [
                (70, 8, 5),
                (78, 8, 100),
                (86, 8, 18),
                (94, 8, 100),
                (102, 8, 7),
                (110, 8, 18),
                (118, 3, 1),
            ] {
                put(d, bit, len, v);
            }
            put(d, 121, 20, (m % 604_800) as i64);
            put(d, 141, 10, 400);
        }
        17 => {
            d.fill(0);
            for k in 0..3 {
                let p = 14 + 67 * k;
                put(d, p + 2, 8, 120 + k as i64);
                put(d, p + 18, 15, 16000 - 5000 * k as i64);
                put(d, p + 33, 15, 3000 + 2000 * k as i64);
                put(d, p + 48, 9, 1);
            }
            put(d, 215, 11, 900);
        }
        18 => {
            d.fill(0);
            put(d, 14, 4, 2);
            for i in 1..=75 {
                put(d, 23 + i, 1, i64::from(i % 5 != 0));
            }
        }
        24 => {
            d.fill(0);
            put(d, 110, 2, 1);
            put(d, 114, 2, 1);
            for i in 0..6 {
                put(d, 14 + 12 * i, 12, i as i64 * 9 - 20 + period % 5);
                put(d, 86 + 4 * i, 4, (i % 8) as i64);
            }
        }
        25 => {
            d.fill(0);
            for (bit, len, v) in [
                (15, 6, 1),
                (21, 8, 33),
                (29, 9, 12),
                (38, 9, -7),
                (47, 9, 3),
                (56, 10, 20),
                (66, 6, 2),
                (72, 8, 33),
                (80, 9, -4),
                (89, 9, 9),
                (98, 9, -2),
                (107, 10, -15),
                (117, 2, 1),
            ] {
                put(d, bit, len, v);
            }
        }
        26 => {
            d.fill(0);
            let blk = period % 4;
            put(d, 18, 4, blk);
            for i in 0..15 {
                put(d, 22 + 13 * i, 9, 24 + blk * 3 + i as i64);
                put(d, 31 + 13 * i, 4, (i % 9) as i64);
            }
        }
        _ => return false,
    }
    true
}
