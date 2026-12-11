// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Frequency lists: decode and encode the range W coding.

pub(super) fn smod(n: i32, m: i32) -> i32 {
    ((n - 1) % m + m) % m + 1
}

pub(super) fn level(k: usize) -> u32 {
    usize::BITS - 1 - k.leading_zeros()
}

/// The tree of Annex J: the value of node k from W(1) .. W(k).
pub(super) fn range_value(w: &[i32], k: usize, root_bits: u32) -> i32 {
    let mut res = w[k];
    let mut child = k;
    while child != 1 {
        let lvl = level(child);
        let j = child - (1 << lvl);
        let up = 1 << (lvl - 1);
        let parent = up + (j % up);
        let left = j / up == 0;
        let plvl = level(parent);
        let m = (1i32 << (root_bits - plvl)) - 1;
        let half = (m + 1) / 2;
        res = smod(w[parent] + if left { -half } else { 0 } + res, m);
        child = parent;
    }
    res
}

pub(super) struct BitReader<'a> {
    pub(super) d: &'a [u8],
    pub(super) pos: usize,
}
impl BitReader<'_> {
    fn get(&mut self, n: u32) -> i32 {
        let mut v = 0;
        for _ in 0..n {
            let b = self
                .d
                .get(self.pos >> 3)
                .map_or(0, |x| (x >> (7 - (self.pos & 7))) & 1);
            v = (v << 1) | b as i32;
            self.pos += 1;
        }
        v
    }
}

/// The 16-octet frequency list of SI1 / SI2 (44.018 10.5.2.13 and Annex J): bit map 0, the 1024 / 512 / 256 / 128 range
/// formats and the variable bit map. None for another format.
pub fn decode_freq_list(cd: &[u8]) -> Option<Vec<u32>> {
    if cd.len() < 16 {
        return None;
    }
    let mut inn = [false; 1024];
    if cd[0] & 0xC0 == 0 {
        for n in 1..=124 {
            if cd[15 - ((n - 1) >> 3)] & (1 << ((n - 1) & 7)) != 0 {
                inn[n] = true;
            }
        }
    } else {
        let (root_bits, nw, start_bit, r1024, var_map) = match cd[0] {
            c if c & 0xC8 == 0x80 => (10, 16, 6, true, false),
            c if c & 0xCE == 0x88 => (9, 17, 7, false, false),
            c if c & 0xCE == 0x8A => (8, 21, 7, false, false),
            c if c & 0xCE == 0x8C => (7, 28, 7, false, false),
            c if c & 0xCE == 0x8E => (0, 0, 7, false, true),
            _ => return None,
        };
        let mut br = BitReader {
            d: &cd[..16],
            pos: start_bit,
        };
        let read_w = |br: &mut BitReader| {
            let mut w = vec![0i32; nw + 1];
            for (k, v) in w.iter_mut().enumerate().skip(1) {
                *v = br.get(root_bits - level(k));
            }
            w
        };
        if r1024 {
            if cd[0] & 0x04 != 0 {
                inn[0] = true;
            }
            let w = read_w(&mut br);
            for k in 1..=nw {
                if w[k] != 0 {
                    let v = if k == 1 {
                        w[1]
                    } else {
                        range_value(&w, k, root_bits)
                    };
                    inn[(v.rem_euclid(1024)) as usize] = true;
                }
            }
        } else if var_map {
            let orig = br.get(10) as usize;
            inn[orig] = true;
            let mut i = 1;
            while br.pos < 128 {
                if br.get(1) != 0 {
                    inn[(orig + i) % 1024] = true;
                }
                i += 1;
            }
        } else {
            let orig = br.get(10);
            inn[orig as usize] = true;
            let w = read_w(&mut br);
            for k in 1..=nw {
                if w[k] != 0 {
                    let v = if k == 1 {
                        w[1]
                    } else {
                        range_value(&w, k, root_bits)
                    };
                    inn[((orig + v).rem_euclid(1024)) as usize] = true;
                }
            }
        }
    }
    Some((0..1024u32).filter(|&n| inn[n as usize]).collect())
}

/// The extended neighbour list of SI2ter (10.5.2.22a), octets 3 - 18.
pub fn decode_si2ter_list(m: &[u8; 23]) -> Option<Vec<u32>> {
    let mut cd = [0u8; 16];
    cd.copy_from_slice(&m[3..19]);
    cd[0] &= !0x70;
    decode_freq_list(&cd)
}

/// The encoder of the test signal: the bit map when every ARFCN is 1 - 124, else the 1024 range format (up to 17
/// channels); false when the list does not fit.
pub fn encode_freq_list(list: &[u32], cd: &mut [u8; 16]) -> bool {
    *cd = [0; 16];
    let mut t: Vec<i32> = list.iter().map(|&v| v as i32).collect();
    t.sort_unstable();
    t.dedup();
    if t.iter().all(|&n| (1..=124).contains(&n)) {
        for &n in &t {
            let n = n as usize;
            cd[15 - ((n - 1) >> 3)] |= 1 << ((n - 1) & 7);
        }
        return true;
    }
    cd[0] = 0x80;
    if t.first() == Some(&0) {
        cd[0] |= 0x04;
        t.remove(0);
    }
    if t.is_empty() {
        return true;
    }
    if t.iter().any(|&n| n > 1023) || t.len() > 16 {
        return false;
    }
    fn go(t: &[i32], w: &mut [i32; 17], done: &mut [bool], k: usize, left: usize) -> bool {
        if left == 0 {
            return true;
        }
        if k > 16 || 17 - k < left {
            return false;
        }
        let max_w = (1 << (10 - level(k))) - 1;
        for i in 0..t.len() {
            if done[i] {
                continue;
            }
            for x in 1..=max_w {
                w[k] = x;
                if range_value(&w[..], k, 10).rem_euclid(1024) != t[i] {
                    continue;
                }
                done[i] = true;
                if go(t, w, done, k + 1, left - 1) {
                    return true;
                }
                done[i] = false;
                break;
            }
            w[k] = 0;
        }
        w[k] = 0;
        go(t, w, done, k + 1, left)
    }
    let mut w = [0i32; 17];
    let mut ok = false;
    for r in 0..t.len() {
        w = [0; 17];
        let mut done = vec![false; t.len()];
        w[1] = t[r];
        done[r] = true;
        if go(&t, &mut w, &mut done, 2, t.len() - 1) {
            ok = true;
            break;
        }
    }
    if !ok {
        return false;
    }
    let mut pos = 6;
    for k in 1..=16 {
        for b in (0..(10 - level(k))).rev() {
            if (w[k] >> b) & 1 != 0 {
                cd[pos >> 3] |= 0x80 >> (pos & 7);
            }
            pos += 1;
        }
    }
    true
}
