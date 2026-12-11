// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Adapted from nrsc5 (GPL-3.0, Theori, Clayton Smith and contributors, https://github.com/theori-io/nrsc5): the reverse of src/frame.c,
// src/pids.c and src/output.c. Port of the encoder half of `core/src/hdr/hdr_l2_enc.cpp`.

use super::*;

impl SisEncoder {
    pub fn new(c: &SisConfig) -> Self {
        let mut msgs: Vec<(u32, Vec<u8>)> = Vec::new();
        {
            let mut b = Vec::new();
            let cc = c.country.to_ascii_uppercase().into_bytes();
            for i in 0..2 {
                put_bits(&mut b, char5(cc.get(i).copied().unwrap_or(b' ')), 5);
            }
            put_bits(&mut b, 0, 3);
            put_bits(&mut b, c.facility_id & 0x7FFFF, 19);
            msgs.push((0, b));
        }
        {
            let mut b = Vec::new();
            let cs = c.call_sign.as_bytes();
            for i in 0..4 {
                put_bits(&mut b, char5(cs.get(i).copied().unwrap_or(b' ')), 5);
            }
            put_bits(&mut b, c.fm_suffix as u32, 2);
            msgs.push((1, b));
        }
        if !c.name.is_empty() {
            let n = &c.name.as_bytes()[..c.name.len().min(12)];
            let frames = if n.len() > 6 { 2 } else { 1 };
            for f in 0..frames {
                let mut b = Vec::new();
                put_bits(&mut b, f as u32, 4);
                put_bits(&mut b, 0, 1);
                if f == 0 {
                    put_bits(&mut b, 0, 3);
                    put_bits(&mut b, c.fm_suffix as u32, 1);
                    put_bits(&mut b, frames as u32 - 1, 1);
                } else {
                    put_bits(&mut b, 0, 5);
                }
                for j in 0..6 {
                    put_bits(&mut b, byte_at(n, f * 6 + j), 8);
                }
                msgs.push((8, b));
            }
        }
        if !c.slogan.is_empty() {
            let s = &c.slogan.as_bytes()[..c.slogan.len().min(95)];
            let len = s.len();
            let frames = (len + 6) / 6;
            for f in 0..frames {
                let mut b = Vec::new();
                put_bits(&mut b, f as u32, 4);
                put_bits(&mut b, 1, 1);
                let first = if f == 0 {
                    put_bits(&mut b, 0, 3);
                    put_bits(&mut b, 0, 3);
                    put_bits(&mut b, len as u32, 7);
                    0
                } else {
                    put_bits(&mut b, 0, 5);
                    f * 6 - 1
                };
                let cnt = if f == 0 { 5 } else { 6 };
                for j in 0..cnt {
                    put_bits(&mut b, byte_at(s, first + j), 8);
                }
                msgs.push((8, b));
            }
        }
        if !c.long_name.is_empty() {
            let s = &c.long_name.as_bytes()[..c.long_name.len().min(56)];
            let frames = s.len().div_ceil(7).max(1);
            for f in 0..frames {
                let mut b = Vec::new();
                put_bits(&mut b, frames as u32 - 1, 3);
                put_bits(&mut b, f as u32, 3);
                for j in 0..7 {
                    put_bits(&mut b, byte_at(s, f * 7 + j) & 0x7F, 7);
                }
                put_bits(&mut b, 0, 3); // sequence
                msgs.push((2, b));
            }
        }
        if let Some((lat, lon, alt)) = c.location {
            let la = (lat * 8192.0).round() as i32;
            let lo = (lon * 8192.0).round() as i32;
            let mut b = Vec::new();
            put_bits(&mut b, 1, 1);
            put_bits(&mut b, la as u32 & 0x3FFFFF, 22);
            put_bits(&mut b, (alt >> 8) as u32 & 0xF, 4);
            msgs.push((4, b));
            let mut b = Vec::new();
            put_bits(&mut b, 0, 1);
            put_bits(&mut b, lo as u32 & 0x3FFFFF, 22);
            put_bits(&mut b, (alt >> 4) as u32 & 0xF, 4);
            msgs.push((4, b));
        }
        for &(prog, ty, acc, se) in &c.audio {
            let mut b = Vec::new();
            put_bits(&mut b, 0, 2);
            put_bits(&mut b, acc, 1);
            put_bits(&mut b, prog, 6);
            put_bits(&mut b, ty, 8);
            put_bits(&mut b, 0, 5);
            put_bits(&mut b, se, 5);
            msgs.push((6, b));
        }
        for &(ty, mime, acc) in &c.data {
            let mut b = Vec::new();
            put_bits(&mut b, 1, 2);
            put_bits(&mut b, acc, 1);
            put_bits(&mut b, ty, 9);
            put_bits(&mut b, 0, 3);
            put_bits(&mut b, mime, 12);
            msgs.push((6, b));
        }
        if !c.message.is_empty() {
            let s = &c.message.as_bytes()[..c.message.len().min(190)];
            let len = s.len();
            let sum: u32 = s.iter().map(|&x| x as u32).sum();
            let ck = (((sum >> 8) & 0x7F) + (sum & 0xFF)) & 0x7F;
            let frames = (len + 7) / 6;
            for f in 0..frames {
                let mut b = Vec::new();
                put_bits(&mut b, f as u32, 5);
                put_bits(&mut b, 0, 2);
                let (first, cnt);
                if f == 0 {
                    put_bits(&mut b, 0, 1);
                    put_bits(&mut b, 0, 3);
                    put_bits(&mut b, len as u32, 8);
                    put_bits(&mut b, ck, 7);
                    first = 0;
                    cnt = 4;
                } else {
                    put_bits(&mut b, 0, 3);
                    first = f * 6 - 2;
                    cnt = 6;
                }
                for j in 0..cnt {
                    put_bits(&mut b, byte_at(s, first + j), 8);
                }
                msgs.push((5, b));
            }
        }
        if let Some(text) = &c.alert {
            // emergency alert (the reverse of nrsc5 pids.c): 7 control bytes (count 1 + 2 * 3), then the text
            let mut a = vec![0u8; 7];
            a.extend_from_slice(&text.as_bytes()[..text.len().min(400)]);
            let len = a.len();
            let crc = crc7(&a);
            let frames = (len + 8) / 6;
            for f in 0..frames {
                let mut b = Vec::new();
                put_bits(&mut b, f as u32, 6);
                put_bits(&mut b, 0, 2);
                put_bits(&mut b, 0, 2);
                if f == 0 {
                    put_bits(&mut b, 0, 3);
                    put_bits(&mut b, len as u32, 9);
                    put_bits(&mut b, crc, 7);
                    put_bits(&mut b, 3, 5);
                    for j in 0..3 {
                        put_bits(&mut b, byte_at(&a, j), 8);
                    }
                } else {
                    for j in 0..6 {
                        put_bits(&mut b, byte_at(&a, f * 6 - 3 + j), 8);
                    }
                }
                msgs.push((9, b));
            }
        }
        SisEncoder { msgs, pos: 0 }
    }

    pub fn next(&mut self, bits: &mut [u8; 80]) {
        bits.fill(0);
        if !self.msgs.is_empty() {
            let n = self.msgs.len();
            let a = &self.msgs[self.pos % n];
            let b = &self.msgs[(self.pos + 1) % n];
            let two = n > 1 && a.1.len() + b.1.len() <= 54;
            let mut off = 2; // bit 0: SIS frame, bit 1: one or two messages
            bits[1] = two as u8;
            let mut put = |m: &(u32, Vec<u8>)| {
                for i in (0..4).rev() {
                    bits[off] = ((m.0 >> i) & 1) as u8;
                    off += 1;
                }
                for &x in &m.1 {
                    bits[off] = x;
                    off += 1;
                }
            };
            put(a);
            if two {
                put(b);
            }
            self.pos += if two { 2 } else { 1 };
        }
        put_crc12(bits);
    }
}
